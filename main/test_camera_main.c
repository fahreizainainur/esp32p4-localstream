#include "driver/i2c_master.h"
#include "driver/isp.h"
#include "driver/jpeg_encode.h"
#include "esp_cache.h"
#include "esp_cam_ctlr.h"
#include "esp_cam_ctlr_csi.h"
#include "esp_cam_sensor.h"
#include "esp_cam_sensor_detect.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_ldo_regulator.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_sccb_i2c.h"
#include "esp_sccb_intf.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "usb/usb_host.h"
#include "usb/uvc_host.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "CAM_WEB";

#define CAM_SCCB_SDA_IO 7
#define CAM_SCCB_SCL_IO 8
#define CAM_LDO_CHAN_ID 3
#define CAM_LDO_VOLTAGE_MV 2500

// CAM1 diputar 180 derajat lewat sensor (mirror + vflip OV5647, tanpa beban
// CPU). Flip di sensor ikut membalik urutan pola Bayer: GBRG -> GRBG. Kalau
// warna jadi aneh (ungu/hijau), coba ganti CAM1_BAYER_ORDER ke BGGR atau RGGB.
#define CAM1_ROTATE_180 1
#if CAM1_ROTATE_180
#define CAM1_BAYER_ORDER COLOR_RAW_ELEMENT_ORDER_BGGR
#else
#define CAM1_BAYER_ORDER COLOR_RAW_ELEMENT_ORDER_RGGB
#endif

#define STREAM_WIDTH 1280
#define STREAM_HEIGHT 960
#define STREAM_PART_BOUNDARY "123456789000000000000987654321"

static const char *_STREAM_CONTENT_TYPE =
    "multipart/x-mixed-replace;boundary=" STREAM_PART_BOUNDARY;
static const char *_STREAM_BOUNDARY = "\r\n--" STREAM_PART_BOUNDARY "\r\n";
static const char *_STREAM_PART =
    "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static uint8_t *s_raw_frame_buf = NULL;
static size_t s_raw_frame_size = 0;
static uint8_t *s_jpeg_buf = NULL;
static size_t s_jpeg_buf_size = 0;

static SemaphoreHandle_t s_frame_ready_sem = NULL;
static SemaphoreHandle_t s_jpeg_mutex = NULL;
static jpeg_encoder_handle_t s_jpeg_handle = NULL;
static httpd_handle_t s_httpd = NULL;
static httpd_handle_t s_stream_httpd = NULL;
static esp_cam_sensor_device_t *s_sensor_dev = NULL;

// ---- Pemilihan Kamera: CAM1 = MIPI-CSI (OV5647), CAM2 = USB UVC ----
#define CAM_ID_MIPI 1
#define CAM_ID_USB 2

static volatile int s_active_cam = CAM_ID_MIPI;
static bool s_cam1_ready = false;

// ---- CAM2: USB UVC (dari test_usbcam) ----
// Catatan: banyak webcam di High-Speed memilih endpoint isochronous
// "high-bandwidth" (>1024 B/microframe) yang belum didukung host ESP32-P4 di
// IDF v6.0.2 (stream terbuka tapi tidak ada frame). Driver UVC lokal di
// components/usb_host_uvc sudah ditambal agar melewati endpoint itu.
#define UVC_USB_HOST_PRIORITY 15
#define UVC_FRAME_BUF_SIZE                                                     \
  (1024 * 1024) // Maks ukuran 1 frame MJPEG yang diterima
#define CAM2_FRAME_WAIT_TIMEOUT_MS 1500
#define CAM2_NO_FRAME_WATCHDOG_MS                                              \
  5000 // stream dianggap gagal jika tidak ada frame
// Batas FPS yang dikirim ke browser untuk CAM2. Kamera tetap 30 fps, frame
// kelebihan dilewati. Turunkan jika stream tersendat (bandwidth WiFi kurang).
#define CAM2_STREAM_MAX_FPS 15

typedef struct {
  uint16_t w;
  uint16_t h;
  float fps;
} uvc_mode_t;

// Mode cadangan, dicoba berurutan setelah mode hasil deteksi descriptor
static const uvc_mode_t k_uvc_modes[] = {
    {640, 480, 30}, {640, 480, 15}, {1280, 720, 15},
    {800, 600, 15}, {320, 240, 30},
};

static volatile bool s_cam2_connected = false;
static uvc_mode_t s_cam2_mode = {0};
// Frame MJPEG terbaru dari kamera (dilindungi s_uvc_mutex)
static uint8_t *s_uvc_frame_buf = NULL;
static size_t s_uvc_frame_len = 0;
static volatile uint32_t s_uvc_frame_seq = 0; // naik setiap ada frame baru
static SemaphoreHandle_t s_uvc_mutex = NULL;

// Diagnostik frame CAM2 (untuk log serial & watchdog)
static volatile uint32_t s_cam2_frames_ok = 0;
static volatile uint32_t s_cam2_frames_bad_size = 0;
static volatile uint32_t s_cam2_frames_bad_soi = 0;

// Mode MJPEG terbaik yang dilaporkan kamera saat dicolok (dari descriptor)
static volatile bool s_cam2_has_detected_mode = false;
static uvc_mode_t s_cam2_detected_mode = {0};
static volatile int s_cam2_dev_events = 0;

// FPS frame yang benar-benar diterima dari kamera USB
static uint32_t s_cam2_fps_count = 0;
static int64_t s_cam2_fps_start_us = 0;
static volatile float s_cam2_fps = 0.0f;

static void cam2_fps_tick(void) {
  int64_t now = esp_timer_get_time();
  if (s_cam2_fps_start_us == 0) {
    s_cam2_fps_start_us = now;
  }
  s_cam2_fps_count++;
  int64_t elapsed = now - s_cam2_fps_start_us;
  if (elapsed >= 1000000) {
    s_cam2_fps = (float)s_cam2_fps_count * 1000000.0f / (float)elapsed;
    s_cam2_fps_count = 0;
    s_cam2_fps_start_us = now;
  }
}

static void cam2_fps_reset(void) {
  s_cam2_fps_count = 0;
  s_cam2_fps_start_us = 0;
  s_cam2_fps = 0.0f;
}

// ---- Simulasi Sensor LDR (Flow sama persis dengan LdrAutoBrightness di
// firmware) ----
#define LDR_RAW_DARK 300.0f
#define LDR_RAW_BRIGHT 3800.0f
#define LDR_GAIN_MIN 4.0f
#define LDR_GAIN_MAX 64.0f
#define LDR_EMA_ALPHA 0.35f
#define LDR_GAIN_HYSTERESIS 1.5f

static volatile int s_virtual_ldr_raw = 1800; // nilai awal (indoor/sedang)
static float s_ldr_ema_raw = -1.0f;
static float s_last_applied_gain = -1.0f;

static float ldr_map_raw_to_gain(float raw) {
  float norm = (raw - LDR_RAW_DARK) / (LDR_RAW_BRIGHT - LDR_RAW_DARK);
  if (norm < 0.0f)
    norm = 0.0f;
  if (norm > 1.0f)
    norm = 1.0f;
  return LDR_GAIN_MAX - norm * (LDR_GAIN_MAX - LDR_GAIN_MIN);
}

static void ov5647_set_analog_gain(float gain) {
  if (!s_sensor_dev || !s_sensor_dev->sccb_handle)
    return;
  if (gain < 1.0f)
    gain = 1.0f;
  const float max_gain = 1023.0f / 16.0f;
  if (gain > max_gain)
    gain = max_gain;
  uint16_t reg = (uint16_t)(gain * 16.0f + 0.5f);
  esp_err_t r = ESP_OK;
  r |= esp_sccb_transmit_reg_a16v8(s_sensor_dev->sccb_handle, 0x350A,
                                   (uint8_t)((reg >> 8) & 0xFF));
  r |= esp_sccb_transmit_reg_a16v8(s_sensor_dev->sccb_handle, 0x350B,
                                   (uint8_t)(reg & 0xFF));
  ESP_LOGI(TAG,
           "LDR Auto-Brightness: raw=%.0f -> analog_gain=%.1fx (reg=0x%03x, "
           "err=0x%x)",
           s_ldr_ema_raw, gain, reg, r);
}

static void ldr_auto_task(void *arg) {
  while (1) {
    if (s_sensor_dev != NULL) {
      float raw = (float)s_virtual_ldr_raw;
      if (s_ldr_ema_raw < 0.0f) {
        s_ldr_ema_raw = raw;
      } else {
        s_ldr_ema_raw =
            LDR_EMA_ALPHA * raw + (1.0f - LDR_EMA_ALPHA) * s_ldr_ema_raw;
      }

      float target_gain = ldr_map_raw_to_gain(s_ldr_ema_raw);
      if (s_last_applied_gain < 0.0f ||
          fabsf(target_gain - s_last_applied_gain) >= LDR_GAIN_HYSTERESIS) {
        ov5647_set_analog_gain(target_gain);
        s_last_applied_gain = target_gain;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(250));
  }
}

// Callback: Driver meminta pointer buffer untuk menyimpan frame baru dari
// kamera
static bool s_cam_get_new_trans(esp_cam_ctlr_handle_t handle,
                                esp_cam_ctlr_trans_t *trans, void *user_data) {
  trans->buffer = s_raw_frame_buf;
  trans->buflen = s_raw_frame_size;
  return false;
}

// Callback: Driver selesai menulis satu frame penuh ke buffer
static bool s_cam_trans_finished_cb(esp_cam_ctlr_handle_t handle,
                                    esp_cam_ctlr_trans_t *trans,
                                    void *user_data) {
  BaseType_t high_task_woken = pdFALSE;
  if (s_frame_ready_sem) {
    xSemaphoreGiveFromISR(s_frame_ready_sem, &high_task_woken);
  }
  return high_task_woken == pdTRUE;
}

// Handler Halaman Utama Web (HTML Player)
static esp_err_t index_handler(httpd_req_t *req) {
  static const char index_html[] =
      "<!DOCTYPE html>"
      "<html lang='id'>"
      "<head>"
      "<meta charset='UTF-8'>"
      "<meta name='viewport' content='width=device-width, initial-scale=1.0'>"
      "<title>PurrStation - Local Camera Stream</title>"
      "<style>"
      "  body { font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', "
      "Roboto, sans-serif; background: #0f172a; color: #f8fafc; margin: 0; "
      "display: flex; flex-direction: column; align-items: center; min-height: "
      "100vh; padding: 20px; box-sizing: border-box; }"
      "  .card { background: #1e293b; border-radius: 16px; padding: 20px; "
      "box-shadow: 0 10px 25px rgba(0,0,0,0.5); max-width: 900px; width: 100%; "
      "text-align: center; border: 1px solid #334155; }"
      "  h1 { font-size: 1.5rem; margin-top: 0; color: #38bdf8; }"
      "  .badge { display: inline-flex; align-items: center; gap: 6px; "
      "background: rgba(34, 197, 94, 0.2); color: #4ade80; padding: 4px 12px; "
      "border-radius: 9999px; font-size: 0.85rem; font-weight: bold; "
      "margin-bottom: 16px; }"
      "  .dot { width: 8px; height: 8px; background: #22c55e; border-radius: "
      "50%; animation: pulse 1.5s infinite; }"
      "  @keyframes pulse { 0%, 100% { opacity: 1; transform: scale(1); } 50% "
      "{ opacity: 0.4; transform: scale(0.8); } }"
      "  .video-container { width: 100%; min-height: 360px; border-radius: "
      "12px; overflow: hidden; background: #020617; border: 2px solid #475569; "
      "position: relative; display: flex; justify-content: center; "
      "align-items: center; }"
      "  img { width: 100%; max-height: 70vh; object-fit: contain; display: "
      "block; }"
      "  .btn-group { margin-top: 14px; display: flex; gap: 10px; "
      "justify-content: center; }"
      "  button, a.btn { background: #0284c7; color: white; border: none; "
      "padding: 8px 18px; border-radius: 8px; font-size: 0.9rem; cursor: "
      "pointer; text-decoration: none; display: inline-block; transition: "
      "0.2s; }"
      "  button:hover, a.btn:hover { background: #0369a1; }"
      "  .footer { margin-top: 16px; font-size: 0.85rem; color: #94a3b8; "
      "display: flex; justify-content: space-between; }"
      "  .ldr-box { margin-top: 16px; background: #0f172a; border: 1px solid "
      "#334155; border-radius: 12px; padding: 14px 18px; text-align: left; }"
      "  .ldr-header { display: flex; justify-content: space-between; "
      "align-items: center; margin-bottom: 8px; font-size: 0.95rem; }"
      "  .ldr-slider { width: 100%; accent-color: #38bdf8; cursor: pointer; }"
      "  .ldr-meta { display: flex; justify-content: space-between; font-size: "
      "0.82rem; color: #94a3b8; margin-top: 6px; }"
      "  .cam-tabs { display: flex; gap: 10px; justify-content: center; "
      "margin-bottom: 14px; }"
      "  .cam-tab { background: #0f172a; color: #cbd5e1; border: 2px solid "
      "#334155; padding: 10px 20px; border-radius: 10px; min-width: 180px; "
      "text-align: left; }"
      "  .cam-tab:hover { background: #1e293b; }"
      "  .cam-tab.active { border-color: #38bdf8; background: "
      "rgba(56,189,248,0.15); "
      "color: #f8fafc; }"
      "  .cam-tab b { display: block; font-size: 1rem; }"
      "  .cam-tab small { font-size: 0.75rem; color: #94a3b8; }"
      "  .st-ok { color: #4ade80; } .st-off { color: #f87171; }"
      "  .ldr-box.disabled { opacity: 0.4; pointer-events: none; }"
      "</style>"
      "</head>"
      "<body>"
      "  <div class='card'>"
      "    <h1>PurrStation Camera Viewer</h1>"
      "    <div class='badge'><span class='dot'></span> AUTO-BRIGHTNESS "
      "(VIRTUAL LDR)</div>"
      "    <div class='cam-tabs'>"
      "      <button id='tab-1' class='cam-tab' onclick='selectCam(1)'>"
      "<b>CAM1</b><small>MIPI-CSI OV5647 &middot; <span "
      "id='st-1'>...</span></small></button>"
      "      <button id='tab-2' class='cam-tab' onclick='selectCam(2)'>"
      "<b>CAM2</b><small>USB UVC &middot; <span "
      "id='st-2'>...</span></small></button>"
      "    </div>"
      "    <div class='video-container'>"
      "      <img id='stream-view' src='' alt='Memuat video "
      "streaming...' onerror='setTimeout(reloadStream, 1500)'>"
      "    </div>"
      "    <div class='ldr-box' id='ldr-box'>"
      "      <div class='ldr-header'>"
      "        <strong>Simulasi Sensor LDR (0 = Gelap, 4095 = Terang)</strong>"
      "        <span id='ldr-info' "
      "style='color:#38bdf8;font-weight:bold;'>RAW: 1800 | Gain: ~38.3x</span>"
      "      </div>"
      "      <input id='ldr-slider' class='ldr-slider' type='range' min='0' "
      "max='4095' value='1800' oninput='onLdrSlide(this.value)'>"
      "      <div class='ldr-meta'>"
      "        <span>Gelap (Gain 64x)</span>"
      "        <label style='cursor:pointer;color:#e2e8f0;'>"
      "          <input type='checkbox' id='auto-wave' "
      "onchange='toggleWave(this.checked)'> "
      "Simulasi Perubahan Cahaya Otomatis"
      "        </label>"
      "        <span>Terang (Gain 4x)</span>"
      "      </div>"
      "    </div>"
      "    <div class='btn-group'>"
      "      <button onclick='reloadStream()'>Reload Stream</button>"
      "      <a class='btn' href='/capture' target='_blank'>Snapshot Foto "
      "(/capture)</a>"
      "    </div>"
      "    <div class='footer'>"
      "      <span id='ft-cam'>Board: Waveshare ESP32-P4</span>"
      "      <span id='ft-res'>Resolusi: -</span>"
      "    </div>"
      "  </div>"
      "  <script>"
      "    const streamUrl = 'http://' + window.location.hostname + "
      "':81/stream';"
      "    function reloadStream() {"
      "      var img = document.getElementById('stream-view');"
      "      img.src = streamUrl + '?t=' + new Date().getTime();"
      "    }"
      "    function renderCam(d) {"
      "      [1, 2].forEach(i => {"
      "        document.getElementById('tab-' + i).classList.toggle('active', "
      "d.active === i);"
      "        const ok = i === 1 ? d.cam1 : d.cam2;"
      "        const st = document.getElementById('st-' + i);"
      "        st.textContent = ok ? (i === 1 ? 'siap' : 'terhubung') "
      ": (i === 1 ? 'tidak terdeteksi' : 'belum dicolok');"
      "        st.className = ok ? 'st-ok' : 'st-off';"
      "      });"
      "      document.getElementById('ldr-box').classList.toggle('disabled', "
      "d.active !== 1);"
      "      document.getElementById('ft-cam').textContent = d.active === 1 ? "
      "'Board: Waveshare ESP32-P4 (CAM1 OV5647 MIPI)' : 'Board: Waveshare "
      "ESP32-P4 (CAM2 USB UVC)';"
      "      document.getElementById('ft-res').textContent = 'Resolusi: ' + "
      "d.res + "
      "(d.active === 2 && d.cam2 ? ' | FPS kamera: ' + d.cam2_fps.toFixed(1) + "
      "' / ' + "
      "d.cam2_target_fps + ' (stream maks ' + d.cam2_stream_max + ')' : '');"
      "    }"
      "    async function selectCam(id) {"
      "      try {"
      "        const res = await fetch('/cam?id=' + id);"
      "        renderCam(await res.json());"
      "        reloadStream();"
      "      } catch (e) {}"
      "    }"
      "    async function pollCam() {"
      "      try {"
      "        const res = await fetch('/cam');"
      "        renderCam(await res.json());"
      "      } catch (e) {}"
      "    }"
      "    window.addEventListener('load', () => { "
      "pollCam().then(reloadStream); "
      "setInterval(pollCam, 3000); });"
      "    let ldrTimer = null;"
      "    function onLdrSlide(val) {"
      "      clearTimeout(ldrTimer);"
      "      ldrTimer = setTimeout(async () => {"
      "        try {"
      "          const res = await fetch('/ldr?raw=' + val);"
      "          const d = await res.json();"
      "          document.getElementById('ldr-info').textContent = "
      "            'RAW: ' + d.raw + ' | Gain: ' + d.gain.toFixed(1) + 'x';"
      "        } catch (e) {}"
      "      }, 80);"
      "    }"
      "    let waveInterval = null, waveDir = 1;"
      "    function toggleWave(on) {"
      "      if (!on) { clearInterval(waveInterval); return; }"
      "      const s = document.getElementById('ldr-slider');"
      "      waveInterval = setInterval(() => {"
      "        let v = parseInt(s.value, 10) + waveDir * 250;"
      "        if (v >= 4095) { v = 4095; waveDir = -1; }"
      "        if (v <= 0) { v = 0; waveDir = 1; }"
      "        s.value = v;"
      "        onLdrSlide(v);"
      "      }, 600);"
      "    }"
      "  </script>"
      "</body>"
      "</html>";

  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, index_html, HTTPD_RESP_USE_STRLEN);
}

// Handler input Virtual LDR dari slider web (/ldr?raw=0..4095)
static esp_err_t ldr_handler(httpd_req_t *req) {
  char query[64] = {0};
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
    char param[16] = {0};
    if (httpd_query_key_value(query, "raw", param, sizeof(param)) == ESP_OK) {
      int val = atoi(param);
      if (val < 0)
        val = 0;
      if (val > 4095)
        val = 4095;
      s_virtual_ldr_raw = val;
    }
  }
  float gain = ldr_map_raw_to_gain((float)s_virtual_ldr_raw);
  char resp[96];
  snprintf(resp, sizeof(resp), "{\"raw\":%d,\"gain\":%.2f}", s_virtual_ldr_raw,
           gain);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

// Handler pemilihan kamera (/cam?id=1|2). Tanpa query: hanya status.
static esp_err_t cam_handler(httpd_req_t *req) {
  char query[32] = {0};
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
    char param[8] = {0};
    if (httpd_query_key_value(query, "id", param, sizeof(param)) == ESP_OK) {
      int id = atoi(param);
      if (id == CAM_ID_MIPI || id == CAM_ID_USB) {
        if (id != s_active_cam) {
          ESP_LOGI(TAG, "Kamera aktif diganti: CAM%d -> CAM%d", s_active_cam,
                   id);
        }
        s_active_cam = id;
      }
    }
  }

  char res_str[24];
  if (s_active_cam == CAM_ID_MIPI) {
    snprintf(res_str, sizeof(res_str), "%dx%d", STREAM_WIDTH, STREAM_HEIGHT);
  } else if (s_cam2_connected) {
    snprintf(res_str, sizeof(res_str), "%ux%u MJPEG", s_cam2_mode.w,
             s_cam2_mode.h);
  } else {
    snprintf(res_str, sizeof(res_str), "-");
  }

  char resp[192];
  snprintf(resp, sizeof(resp),
           "{\"active\":%d,\"cam1\":%s,\"cam2\":%s,\"res\":\"%s\","
           "\"cam2_fps\":%.1f,\"cam2_target_fps\":%.0f,\"cam2_stream_max\":%d}",
           s_active_cam, s_cam1_ready ? "true" : "false",
           s_cam2_connected ? "true" : "false", res_str,
           s_cam2_connected ? s_cam2_fps : 0.0f, s_cam2_mode.fps,
           CAM2_STREAM_MAX_FPS);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

// CAM2: Kamera UVC sudah mengirim MJPEG, jadi cukup salin frame terbaru
// ke s_jpeg_buf (tanpa encode ulang). Menunggu frame yang lebih baru dari
// frame terakhir yang diambil, supaya frame yang sama tidak dikirim dua kali.
static esp_err_t capture_cam2_jpeg(uint32_t *out_size) {
  static uint32_t s_last_seq = 0;
  if (!s_jpeg_buf || !s_uvc_frame_buf) {
    return ESP_ERR_INVALID_STATE;
  }
  if (!s_cam2_connected) {
    vTaskDelay(pdMS_TO_TICKS(200));
    return ESP_ERR_INVALID_STATE;
  }
  int waited = 0;
  while (s_uvc_frame_seq == s_last_seq) {
    if (waited >= CAM2_FRAME_WAIT_TIMEOUT_MS || !s_cam2_connected) {
      return ESP_ERR_TIMEOUT;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
    waited += 5;
  }
  if (xSemaphoreTake(s_jpeg_mutex, pdMS_TO_TICKS(1500)) != pdTRUE) {
    return ESP_ERR_TIMEOUT;
  }
  esp_err_t err = ESP_ERR_TIMEOUT;
  if (xSemaphoreTake(s_uvc_mutex, pdMS_TO_TICKS(500)) == pdTRUE) {
    if (s_uvc_frame_len > 0 && s_uvc_frame_len <= s_jpeg_buf_size) {
      memcpy(s_jpeg_buf, s_uvc_frame_buf, s_uvc_frame_len);
      *out_size = s_uvc_frame_len;
      s_last_seq = s_uvc_frame_seq;
      err = ESP_OK;
    } else {
      err = ESP_ERR_INVALID_SIZE;
    }
    xSemaphoreGive(s_uvc_mutex);
  }
  xSemaphoreGive(s_jpeg_mutex);
  return err;
}

// CAM1: Helper untuk mengambil 1 frame JPEG ter-encode dari MIPI-CSI
static esp_err_t capture_cam1_jpeg(uint32_t *out_size) {
  if (!s_cam1_ready) {
    vTaskDelay(pdMS_TO_TICKS(200));
    return ESP_ERR_INVALID_STATE;
  }
  if (!s_jpeg_handle || !s_raw_frame_buf || !s_jpeg_buf) {
    return ESP_ERR_INVALID_STATE;
  }
  if (xSemaphoreTake(s_jpeg_mutex, pdMS_TO_TICKS(1500)) != pdTRUE) {
    return ESP_ERR_TIMEOUT;
  }
  if (xSemaphoreTake(s_frame_ready_sem, pdMS_TO_TICKS(1500)) != pdTRUE) {
    xSemaphoreGive(s_jpeg_mutex);
    return ESP_ERR_TIMEOUT;
  }

  // Invalidate Cache CPU agar membaca data terbaru yang ditulis DMA ke PSRAM
  esp_cache_msync((void *)s_raw_frame_buf, s_raw_frame_size,
                  ESP_CACHE_MSYNC_FLAG_DIR_M2C);

  jpeg_encode_cfg_t enc_config = {
      .src_type = JPEG_ENCODE_IN_FORMAT_RGB565,
      .sub_sample = JPEG_DOWN_SAMPLING_YUV422,
      .image_quality = 70,
      .width = STREAM_WIDTH,
      .height = STREAM_HEIGHT,
  };

  esp_err_t err = jpeg_encoder_process(s_jpeg_handle, &enc_config,
                                       s_raw_frame_buf, s_raw_frame_size,
                                       s_jpeg_buf, s_jpeg_buf_size, out_size);
  xSemaphoreGive(s_jpeg_mutex);
  return err;
}

// Ambil 1 frame JPEG dari kamera yang sedang aktif (CAM1 / CAM2)
static esp_err_t capture_single_jpeg(uint32_t *out_size) {
  if (s_active_cam == CAM_ID_USB) {
    return capture_cam2_jpeg(out_size);
  }
  return capture_cam1_jpeg(out_size);
}

// Handler Snapshot Foto Tunggal (/capture)
static esp_err_t capture_handler(httpd_req_t *req) {
  uint32_t jpeg_size = 0;
  esp_err_t ret = capture_single_jpeg(&jpeg_size);
  if (ret != ESP_OK || jpeg_size == 0) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition",
                     "inline; filename=capture.jpg");
  return httpd_resp_send(req, (const char *)s_jpeg_buf, jpeg_size);
}

// Handler MJPEG Video Stream (/stream)
static esp_err_t stream_handler(httpd_req_t *req) {
  esp_err_t res = ESP_OK;
  char part_buf[128];

  res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if (res != ESP_OK)
    return res;

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  ESP_LOGI(TAG, "Client connected ke live /stream!");

  const int64_t cam2_min_interval_us = 1000000 / CAM2_STREAM_MAX_FPS;
  int64_t last_send_us = 0;

  while (1) {
    // CAM2: batasi FPS kirim agar bandwidth WiFi cukup
    if (s_active_cam == CAM_ID_USB) {
      int64_t since = esp_timer_get_time() - last_send_us;
      if (since < cam2_min_interval_us) {
        vTaskDelay(pdMS_TO_TICKS((cam2_min_interval_us - since) / 1000 + 1));
      }
    }

    uint32_t out_jpeg_size = 0;
    esp_err_t enc_ret = capture_single_jpeg(&out_jpeg_size);

    if (enc_ret != ESP_OK || out_jpeg_size == 0) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    last_send_us = esp_timer_get_time();

    res =
        httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
    if (res != ESP_OK)
      break;

    size_t hlen = snprintf(part_buf, sizeof(part_buf), _STREAM_PART,
                           (unsigned int)out_jpeg_size);
    res = httpd_resp_send_chunk(req, part_buf, hlen);
    if (res != ESP_OK)
      break;

    res = httpd_resp_send_chunk(req, (const char *)s_jpeg_buf, out_jpeg_size);
    if (res != ESP_OK)
      break;

    if (s_active_cam == CAM_ID_MIPI) {
      vTaskDelay(pdMS_TO_TICKS(20)); // ~25 FPS
    }
  }

  ESP_LOGI(TAG, "Client disconnected dari /stream");
  return res;
}

// Start HTTP Web Server
static void start_webserver(void) {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  config.ctrl_port = 32768;
  config.max_uri_handlers = 8;
  config.stack_size = 8192;
  config.lru_purge_enable = true;

  httpd_uri_t index_uri = {.uri = "/",
                           .method = HTTP_GET,
                           .handler = index_handler,
                           .user_ctx = NULL};

  httpd_uri_t capture_uri = {.uri = "/capture",
                             .method = HTTP_GET,
                             .handler = capture_handler,
                             .user_ctx = NULL};

  httpd_uri_t ldr_uri = {.uri = "/ldr",
                         .method = HTTP_GET,
                         .handler = ldr_handler,
                         .user_ctx = NULL};

  httpd_uri_t cam_uri = {.uri = "/cam",
                         .method = HTTP_GET,
                         .handler = cam_handler,
                         .user_ctx = NULL};

  if (httpd_start(&s_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(s_httpd, &index_uri);
    httpd_register_uri_handler(s_httpd, &capture_uri);
    httpd_register_uri_handler(s_httpd, &ldr_uri);
    httpd_register_uri_handler(s_httpd, &cam_uri);
    ESP_LOGI(TAG, "Web Server utama berjalan di port 80!");
  }

  // Server stream dipisah ke port 81 agar slider LDR tetap responsif tanpa
  // terblokir
  httpd_config_t stream_config = HTTPD_DEFAULT_CONFIG();
  stream_config.server_port = 81;
  stream_config.ctrl_port = 32769;
  stream_config.max_uri_handlers = 4;
  stream_config.stack_size = 8192;
  stream_config.lru_purge_enable = true;
  // Default 5 detik: saat WiFi sesaat lambat, send timeout memutus stream
  // (gambar hilang lalu reload). Diperpanjang agar stream bertahan.
  stream_config.send_wait_timeout = 15;
  stream_config.recv_wait_timeout = 15;

  httpd_uri_t stream_uri = {.uri = "/stream",
                            .method = HTTP_GET,
                            .handler = stream_handler,
                            .user_ctx = NULL};

  if (httpd_start(&s_stream_httpd, &stream_config) == ESP_OK) {
    httpd_register_uri_handler(s_stream_httpd, &stream_uri);
    ESP_LOGI(TAG, "Stream Server berjalan di port 81!");
  }
}

// ======================= CAM2: USB UVC =======================
static const char *uvc_format_name(enum uvc_host_stream_format f) {
  switch (f) {
  case UVC_VS_FORMAT_MJPEG:
    return "MJPEG";
  case UVC_VS_FORMAT_YUY2:
    return "YUY2";
  case UVC_VS_FORMAT_H264:
    return "H264";
  case UVC_VS_FORMAT_H265:
    return "H265";
  case UVC_VS_FORMAT_NV12:
    return "NV12";
  default:
    return "LAIN";
  }
}

// Skor pemilihan resolusi: 640x480 paling diutamakan, lalu yang terdekat
// dengannya dan tidak lebih besar dari 1280x720.
static int uvc_mode_score(unsigned w, unsigned h) {
  if (w == 640 && h == 480)
    return 0;
  if (w > 1280 || h > 720)
    return 1000000 + (int)(w * h);
  int diff = (int)(w * h) - 640 * 480;
  return 10 + (diff < 0 ? -diff : diff) / 1000;
}

// Callback driver UVC: kamera UVC dicolok. Cetak semua format yang didukung
// dan pilih mode MJPEG terbaik.
static void uvc_driver_event_cb(const uvc_host_driver_event_data_t *event,
                                void *ctx) {
  if (event->type != UVC_HOST_DRIVER_EVENT_DEVICE_CONNECTED) {
    return;
  }
  s_cam2_dev_events++;
  uint8_t addr = event->device_connected.dev_addr;
  uint8_t idx = event->device_connected.uvc_stream_index;
  size_t n = event->device_connected.frame_info_num;
  ESP_LOGI(TAG,
           "CAM2: Kamera UVC terdeteksi (addr=%u, stream=%u), %u format frame:",
           addr, idx, (unsigned)n);
  if (n == 0) {
    return;
  }

  uvc_host_frame_info_t *list = calloc(n, sizeof(uvc_host_frame_info_t));
  if (!list) {
    return;
  }
  if (uvc_host_get_frame_list(addr, idx, (uvc_host_frame_info_t(*)[])list,
                              &n) == ESP_OK) {
    int best = -1, best_score = 0x7fffffff;
    for (size_t i = 0; i < n; i++) {
      float fps =
          list[i].default_interval ? 10000000.0f / list[i].default_interval : 0;
      ESP_LOGI(TAG, "  [%u] %s %ux%u @%.0f fps", (unsigned)i,
               uvc_format_name(list[i].format), list[i].h_res, list[i].v_res,
               fps);
      if (list[i].format == UVC_VS_FORMAT_MJPEG) {
        int sc = uvc_mode_score(list[i].h_res, list[i].v_res);
        if (sc < best_score) {
          best_score = sc;
          best = (int)i;
        }
      }
    }
    if (best >= 0) {
      s_cam2_detected_mode.w = list[best].h_res;
      s_cam2_detected_mode.h = list[best].v_res;
      s_cam2_detected_mode.fps = list[best].default_interval
                                     ? 10000000.0f / list[best].default_interval
                                     : 30.0f;
      s_cam2_has_detected_mode = true;
      ESP_LOGI(TAG, "CAM2: Mode dipilih: MJPEG %ux%u@%.0ffps",
               s_cam2_detected_mode.w, s_cam2_detected_mode.h,
               s_cam2_detected_mode.fps);
    } else {
      ESP_LOGE(
          TAG,
          "CAM2: Kamera ini TIDAK mendukung MJPEG! Hanya MJPEG yang didukung.");
    }
  } else {
    ESP_LOGW(TAG, "CAM2: Gagal membaca daftar format kamera");
  }
  free(list);
}

// Callback frame dari driver UVC (dipanggil dari task driver, bukan ISR)
static bool uvc_frame_cb(const uvc_host_frame_t *frame, void *user_ctx) {
  if (frame->data_len < 2 || frame->data_len > UVC_FRAME_BUF_SIZE) {
    s_cam2_frames_bad_size++;
    return true; // kembalikan frame ke driver
  }
  // Lewati frame MJPEG yang korup (harus diawali SOI 0xFFD8)
  if (frame->data[0] != 0xFF || frame->data[1] != 0xD8) {
    s_cam2_frames_bad_soi++;
    return true;
  }
  if (s_cam2_frames_ok++ == 0) {
    ESP_LOGI(TAG, "CAM2: Frame MJPEG pertama diterima (%u byte)",
             (unsigned)frame->data_len);
  }
  cam2_fps_tick();
  // Hanya salin frame jika CAM2 sedang dipilih (hemat bandwidth PSRAM)
  if (s_active_cam != CAM_ID_USB) {
    return true;
  }
  if (xSemaphoreTake(s_uvc_mutex, 0) == pdTRUE) {
    memcpy(s_uvc_frame_buf, frame->data, frame->data_len);
    s_uvc_frame_len = frame->data_len;
    s_uvc_frame_seq++;
    xSemaphoreGive(s_uvc_mutex);
  }
  return true; // data sudah disalin, frame langsung dikembalikan
}

static void uvc_stream_event_cb(const uvc_host_stream_event_data_t *event,
                                void *user_ctx) {
  switch (event->type) {
  case UVC_HOST_TRANSFER_ERROR:
    ESP_LOGE(TAG, "CAM2: USB transfer error, err_no=%i",
             event->transfer_error.error);
    break;
  case UVC_HOST_DEVICE_DISCONNECTED:
    ESP_LOGW(TAG, "CAM2: Kamera USB dicabut");
    s_cam2_connected = false;
    s_cam2_has_detected_mode = false;
    s_cam2_dev_events = 0;
    cam2_fps_reset();
    uvc_host_stream_close(event->device_disconnected.stream_hdl);
    break;
  case UVC_HOST_FRAME_BUFFER_OVERFLOW:
    ESP_LOGW(TAG, "CAM2: Frame buffer overflow");
    break;
  case UVC_HOST_FRAME_BUFFER_UNDERFLOW:
    ESP_LOGW(TAG, "CAM2: Frame buffer underflow");
    break;
  default:
    ESP_LOGW(TAG, "CAM2: Event UVC tidak dikenal: %d", event->type);
    break;
  }
}

static void usb_lib_task(void *arg) {
  while (1) {
    uint32_t event_flags;
    usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
    if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
      usb_host_device_free_all();
    }
  }
}

// Task yang menunggu kamera USB dicolok, membuka stream, dan membuka ulang
// otomatis jika kamera dicabut lalu dicolok lagi.
static void uvc_manager_task(void *arg) {
  while (1) {
    if (s_cam2_connected) {
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    // Urutan percobaan: mode hasil deteksi descriptor dulu, lalu daftar tetap
    const size_t n_fixed = sizeof(k_uvc_modes) / sizeof(k_uvc_modes[0]);
    uvc_mode_t tries[1 + sizeof(k_uvc_modes) / sizeof(k_uvc_modes[0])];
    size_t n_tries = 0;
    if (s_cam2_has_detected_mode) {
      tries[n_tries++] = s_cam2_detected_mode;
    }
    for (size_t i = 0; i < n_fixed; i++) {
      const uvc_mode_t *k = &k_uvc_modes[i];
      if (s_cam2_has_detected_mode && k->w == s_cam2_detected_mode.w &&
          k->h == s_cam2_detected_mode.h &&
          k->fps == s_cam2_detected_mode.fps) {
        continue; // sudah ada di urutan pertama
      }
      tries[n_tries++] = *k;
    }

    // Mode yang sebelumnya terbuka tapi tidak menghasilkan frame dilewati.
    // Direset saat kamera dicabut (dicolok ulang = mulai dari awal lagi).
    static size_t s_skip = 0;
    if (s_cam2_dev_events == 0 || s_skip >= n_tries) {
      s_skip = 0;
    }

    uvc_host_stream_hdl_t stream = NULL;
    for (size_t i = s_skip; i < n_tries; i++) {
      const uvc_mode_t *m = &tries[i];
      uvc_host_stream_config_t cfg = {
          .event_cb = uvc_stream_event_cb,
          .frame_cb = uvc_frame_cb,
          .user_ctx = NULL,
          .usb =
              {
                  .vid = UVC_HOST_ANY_VID,
                  .pid = UVC_HOST_ANY_PID,
                  .uvc_stream_index = 0,
              },
          .vs_format =
              {
                  .h_res = m->w,
                  .v_res = m->h,
                  .fps = m->fps,
                  .format = UVC_VS_FORMAT_MJPEG,
              },
          .advanced =
              {
                  .frame_size = 0, // pakai dwMaxVideoFrameSize dari kamera
                  .number_of_frame_buffers = 3,
                  .number_of_urbs = 3,
                  .urb_size = 10 * 1024,
                  .frame_heap_caps = MALLOC_CAP_SPIRAM,
              },
      };
      esp_err_t err = uvc_host_stream_open(&cfg, pdMS_TO_TICKS(2000), &stream);
      if (err == ESP_OK) {
        s_cam2_mode = *m;
        s_skip = i;
        break;
      }
      stream = NULL;
      if (err == ESP_ERR_TIMEOUT && s_cam2_dev_events == 0) {
        break; // belum ada kamera sama sekali, tidak perlu coba mode lain
      }
      ESP_LOGW(TAG, "CAM2: Buka MJPEG %ux%u@%.0ffps gagal: %s", m->w, m->h,
               m->fps, esp_err_to_name(err));
    }

    if (!stream) {
      static int s_wait_count = 0;
      if (s_cam2_dev_events == 0) {
        if (s_wait_count++ % 5 == 0) {
          ESP_LOGW(
              TAG,
              "CAM2: Belum ada kamera UVC di port USB. Cek: kamera dicolok "
              "ke port USB-A (USB 2.0 HS), dan board diberi daya cukup.");
        }
      } else {
        ESP_LOGE(TAG, "CAM2: Kamera terdeteksi tapi tidak ada mode MJPEG yang "
                      "bisa dibuka");
      }
      vTaskDelay(pdMS_TO_TICKS(3000));
      continue;
    }

    cam2_fps_reset();
    s_cam2_frames_ok = s_cam2_frames_bad_size = s_cam2_frames_bad_soi = 0;
    esp_err_t start_err = uvc_host_stream_start(stream);
    if (start_err != ESP_OK) {
      ESP_LOGE(TAG, "CAM2: Gagal memulai stream UVC: %s",
               esp_err_to_name(start_err));
      uvc_host_stream_close(stream);
      vTaskDelay(pdMS_TO_TICKS(3000));
      continue;
    }

    s_cam2_connected = true;
    ESP_LOGI(TAG, "CAM2: Kamera USB UVC terhubung, MJPEG %ux%u@%.0ffps",
             s_cam2_mode.w, s_cam2_mode.h, s_cam2_mode.fps);

    // Watchdog: stream terbuka tapi tidak ada frame sama sekali -> tutup,
    // lalu coba mode berikutnya.
    int64_t t0 = esp_timer_get_time();
    while (s_cam2_connected && (s_cam2_frames_ok + s_cam2_frames_bad_size +
                                s_cam2_frames_bad_soi) == 0) {
      if (esp_timer_get_time() - t0 > CAM2_NO_FRAME_WATCHDOG_MS * 1000LL) {
        ESP_LOGE(
            TAG,
            "CAM2: Tidak ada frame dalam %d ms pada %ux%u. Stream ditutup, "
            "coba mode berikutnya.",
            CAM2_NO_FRAME_WATCHDOG_MS, s_cam2_mode.w, s_cam2_mode.h);
        s_cam2_connected = false;
        uvc_host_stream_stop(stream);
        uvc_host_stream_close(stream);
        s_skip++;
        vTaskDelay(pdMS_TO_TICKS(500));
        break;
      }
      vTaskDelay(pdMS_TO_TICKS(200));
    }
  }
}

// Log status CAM2 berkala (frame diterima/ditolak, FPS)
static void cam2_report_task(void *arg) {
  while (1) {
    vTaskDelay(pdMS_TO_TICKS(10000));
    if (s_cam2_connected) {
      ESP_LOGI(
          TAG,
          "CAM2: frame ok=%lu, ditolak(ukuran)=%lu, ditolak(bukan JPEG)=%lu, "
          "FPS kamera=%.1f",
          (unsigned long)s_cam2_frames_ok,
          (unsigned long)s_cam2_frames_bad_size,
          (unsigned long)s_cam2_frames_bad_soi, s_cam2_fps);
    }
  }
}

static void init_cam2_usb_uvc(void) {
  s_uvc_mutex = xSemaphoreCreateMutex();
  s_uvc_frame_buf = heap_caps_malloc(UVC_FRAME_BUF_SIZE, MALLOC_CAP_SPIRAM);
  if (!s_uvc_mutex || !s_uvc_frame_buf) {
    ESP_LOGE(TAG, "CAM2: Gagal alokasi buffer frame UVC di PSRAM");
    return;
  }

  const usb_host_config_t host_config = {
      .skip_phy_setup = false,
      .intr_flags = ESP_INTR_FLAG_LOWMED,
  };
  esp_err_t err = usb_host_install(&host_config);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "CAM2: usb_host_install gagal: %s", esp_err_to_name(err));
    return;
  }
  xTaskCreatePinnedToCore(usb_lib_task, "usb_lib", 4096, NULL,
                          UVC_USB_HOST_PRIORITY, NULL, tskNO_AFFINITY);

  const uvc_host_driver_config_t uvc_driver_config = {
      .driver_task_stack_size = 4 * 1024,
      .driver_task_priority = UVC_USB_HOST_PRIORITY + 1,
      .xCoreID = tskNO_AFFINITY,
      .create_background_task = true,
      .event_cb = uvc_driver_event_cb,
      .user_ctx = NULL,
  };
  ESP_ERROR_CHECK(uvc_host_install(&uvc_driver_config));

  xTaskCreatePinnedToCore(uvc_manager_task, "uvc_mgr", 4096, NULL,
                          UVC_USB_HOST_PRIORITY - 2, NULL, tskNO_AFFINITY);
  xTaskCreate(cam2_report_task, "cam2_report", 3072, NULL, 3, NULL);
  ESP_LOGI(TAG, "CAM2: USB Host UVC siap, menunggu kamera dicolok...");
}

// ======================= WiFi Station (dari test_usbcam)
// ESP32-P4 dan laptop tersambung ke WiFi yang sama. SSID/password ada di
// main/wifi_credentials.h (tidak ikut di-push). Salin dari wifi_credentials.h.example.
#include "wifi_credentials.h"
#define WIFI_RETRY_DELAY_MS 3000

static char s_ip_str[16] = "0.0.0.0";
static volatile bool s_wifi_connected = false;

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id,
                               void *data) {
  if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
    ESP_LOGI(TAG, "WiFi: menyambung ke SSID \"%s\"...", WIFI_STA_SSID);
    esp_wifi_connect();
  } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
    const wifi_event_sta_disconnected_t *ev = data;
    s_wifi_connected = false;
    ESP_LOGW(TAG, "WiFi: terputus (reason=%d), coba lagi dalam %d ms",
             ev->reason, WIFI_RETRY_DELAY_MS);
    vTaskDelay(pdMS_TO_TICKS(WIFI_RETRY_DELAY_MS));
    esp_wifi_connect();
  } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
    const ip_event_got_ip_t *ev = data;
    snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&ev->ip_info.ip));
    s_wifi_connected = true;
    ESP_LOGI(TAG, "=================================================");
    ESP_LOGI(TAG, "  WiFi tersambung ke: [ %s ]", WIFI_STA_SSID);
    ESP_LOGI(TAG, "  IP ESP32-P4      : %s", s_ip_str);
    ESP_LOGI(TAG, "  Buka di browser  : http://%s", s_ip_str);
    ESP_LOGI(TAG, "  Stream langsung  : http://%s:81/stream", s_ip_str);
    ESP_LOGI(TAG, "=================================================");
  }
}

// Cetak ulang IP berkala, berguna jika serial monitor dibuka belakangan
static void ip_report_task(void *arg) {
  while (1) {
    vTaskDelay(pdMS_TO_TICKS(10000));
    if (s_wifi_connected) {
      ESP_LOGI(TAG, "IP: http://%s | kamera aktif: CAM%d | CAM1: %s | CAM2: %s",
               s_ip_str, s_active_cam,
               s_cam1_ready ? "siap" : "tidak terdeteksi",
               s_cam2_connected ? "terhubung" : "belum dicolok");
    } else {
      ESP_LOGW(TAG, "WiFi belum tersambung ke \"%s\"", WIFI_STA_SSID);
    }
  }
}

static void init_wifi_sta(void) {
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_create_default_wifi_sta();

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));

  ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                             wifi_event_handler, NULL));
  ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                             wifi_event_handler, NULL));

  wifi_config_t wifi_config = {
      .sta =
          {
              .ssid = WIFI_STA_SSID,
              .password = WIFI_STA_PASS,
              .threshold.authmode =
                  WIFI_AUTH_OPEN, // terima WPA/WPA2/WPA3 maupun open
          },
  };

  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
  ESP_ERROR_CHECK(esp_wifi_start());

  // Matikan power save: mode default (modem sleep) menahan paket sampai
  // beacon berikutnya sehingga stream video patah-patah.
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

  xTaskCreate(ip_report_task, "ip_report", 3072, NULL, 3, NULL);
}

// ======================= CAM1: MIPI-CSI OV5647 =======================
static bool init_cam1_mipi(void) {
  // 3. Power LDO 2.5V untuk MIPI D-PHY
  esp_ldo_channel_handle_t ldo_mipi_phy = NULL;
  esp_ldo_channel_config_t ldo_cfg = {
      .chan_id = CAM_LDO_CHAN_ID,
      .voltage_mv = CAM_LDO_VOLTAGE_MV,
  };
  ESP_ERROR_CHECK(esp_ldo_acquire_channel(&ldo_cfg, &ldo_mipi_phy));

  // 4. Inisialisasi I2C Master Bus (SDA: 7, SCL: 8)
  i2c_master_bus_config_t i2c_bus_cfg = {
      .clk_source = I2C_CLK_SRC_DEFAULT,
      .i2c_port = 0,
      .sda_io_num = CAM_SCCB_SDA_IO,
      .scl_io_num = CAM_SCCB_SCL_IO,
      .flags.enable_internal_pullup = true,
  };
  i2c_master_bus_handle_t i2c_bus = NULL;
  ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus));

  // 5. Deteksi Sensor OV5647
  esp_cam_sensor_config_t sensor_cfg = {
      .reset_pin = GPIO_NUM_NC,
      .pwdn_pin = GPIO_NUM_NC,
      .xclk_pin = GPIO_NUM_NC,
  };

  esp_cam_sensor_device_t *sensor_dev = NULL;
  for (esp_cam_sensor_detect_fn_t *p = &__esp_cam_sensor_detect_fn_array_start;
       p < &__esp_cam_sensor_detect_fn_array_end; ++p) {
    sccb_i2c_config_t sccb_cfg = {
        .scl_speed_hz = 100 * 1000,
        .device_address = p->sccb_addr,
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
    };
    if (sccb_new_i2c_io(i2c_bus, &sccb_cfg, &sensor_cfg.sccb_handle) !=
        ESP_OK) {
      continue;
    }

    sensor_cfg.sensor_port = p->port;
    sensor_dev = (*(p->detect))(&sensor_cfg);
    if (sensor_dev) {
      ESP_LOGI(TAG, "Sensor terdeteksi: %s",
               esp_cam_sensor_get_name(sensor_dev));
      break;
    }
    esp_sccb_del_i2c_io(sensor_cfg.sccb_handle);
  }

  if (!sensor_dev) {
    ESP_LOGE(TAG, "CAM1: Kamera MIPI tidak terdeteksi! Periksa kabel pita.");
    return false;
  }

  // Set Format Sensor OV5647
  esp_cam_sensor_format_array_t fmt_array = {};
  esp_cam_sensor_query_format(sensor_dev, &fmt_array);
  const esp_cam_sensor_format_t *cur_fmt = NULL;
  for (int i = 0; i < fmt_array.count; ++i) {
    if (strcmp(fmt_array.format_array[i].name,
               "MIPI_2lane_24Minput_RAW10_1280x960_binning_45fps") == 0) {
      cur_fmt = &fmt_array.format_array[i];
      break;
    }
  }
  if (!cur_fmt && fmt_array.count > 0) {
    cur_fmt = &fmt_array.format_array[0];
  }
  if (cur_fmt) {
    ESP_LOGI(TAG, "Menerapkan format sensor: %s", cur_fmt->name);
    esp_cam_sensor_set_format(sensor_dev, cur_fmt);
  }

#if CAM1_ROTATE_180
  // Rotasi 180 derajat = mirror horizontal + flip vertikal (setelah set_format,
  // karena set_format menulis ulang register sensor)
  int flip_on = 1;
  esp_err_t rot_err = esp_cam_sensor_set_para_value(
      sensor_dev, ESP_CAM_SENSOR_HMIRROR, &flip_on, sizeof(flip_on));
  rot_err |= esp_cam_sensor_set_para_value(sensor_dev, ESP_CAM_SENSOR_VFLIP,
                                           &flip_on, sizeof(flip_on));
  ESP_LOGI(TAG, "CAM1: rotasi 180 derajat (mirror+vflip) %s",
           rot_err == ESP_OK ? "aktif" : "GAGAL");
#endif

  // 6. Inisialisasi MIPI-CSI Controller
  esp_cam_ctlr_csi_config_t csi_cfg = {
      .ctlr_id = 0,
      .h_res = STREAM_WIDTH,
      .v_res = STREAM_HEIGHT,
      .lane_bit_rate_mbps = 442,
      .input_data_color_type = CAM_CTLR_COLOR_RAW10,
      .output_data_color_type = CAM_CTLR_COLOR_RAW10,
      .data_lane_num = 2,
      .byte_swap_en = false,
      .queue_items = 1,
  };

  esp_cam_ctlr_handle_t cam_handle = NULL;
  ESP_ERROR_CHECK(esp_cam_new_csi_ctlr(&csi_cfg, &cam_handle));

  esp_cam_ctlr_evt_cbs_t cbs = {
      .on_get_new_trans = s_cam_get_new_trans,
      .on_trans_finished = s_cam_trans_finished_cb,
  };
  ESP_ERROR_CHECK(
      esp_cam_ctlr_register_event_callbacks(cam_handle, &cbs, NULL));
  ESP_ERROR_CHECK(esp_cam_ctlr_enable(cam_handle));

  // 7. Inisialisasi ISP Processor: Mengubah RAW10 Bayer Sensor -> RGB565
  // Berwarna
  isp_proc_handle_t isp_proc = NULL;
  esp_isp_processor_cfg_t isp_config = {
      .clk_src = ISP_CLK_SRC_DEFAULT,
      .clk_hz = 80 * 1000 * 1000,
      .input_data_source = ISP_INPUT_DATA_SOURCE_CSI,
      .input_data_color_type = ISP_COLOR_RAW10,
      .bayer_order = CAM1_BAYER_ORDER,
      .output_data_color_type = ISP_COLOR_RGB565,
      .h_res = STREAM_WIDTH,
      .v_res = STREAM_HEIGHT,
      .intr_priority = 0,
  };
  ESP_ERROR_CHECK(esp_isp_new_processor(&isp_config, &isp_proc));
  ESP_ERROR_CHECK(esp_isp_enable(isp_proc));

  // Demosaic (Wajib agar RAW Bayer menjadi warna RGB)
  esp_isp_demosaic_config_t demosaic_cfg = {
      .grad_ratio = {.integer = 2, .decimal = 5}};
  ESP_ERROR_CHECK(esp_isp_demosaic_configure(isp_proc, &demosaic_cfg));
  ESP_ERROR_CHECK(esp_isp_demosaic_enable(isp_proc));

  // Start Controller & Sensor Stream
  ESP_ERROR_CHECK(esp_cam_ctlr_start(cam_handle));

  int stream_enable = 1;
  esp_cam_sensor_ioctl(sensor_dev, ESP_CAM_SENSOR_IOC_S_STREAM, &stream_enable);

  // Kunci exposure 10ms (anti-flicker) & aktifkan AGC manual (sama seperti
  // firmware-esp32p4)
  s_sensor_dev = sensor_dev;
  if (s_sensor_dev && s_sensor_dev->sccb_handle) {
    esp_sccb_transmit_reg_a16v8(s_sensor_dev->sccb_handle, 0x3503, 0x03);
    esp_sccb_transmit_reg_a16v8(s_sensor_dev->sccb_handle, 0x3500, 0x01);
    esp_sccb_transmit_reg_a16v8(s_sensor_dev->sccb_handle, 0x3501, 0xEC);
    esp_sccb_transmit_reg_a16v8(s_sensor_dev->sccb_handle, 0x3502, 0x00);
  }
  xTaskCreate(ldr_auto_task, "ldr_auto_task", 4096, NULL, 5, NULL);
  ESP_LOGI(TAG, "CAM1: Kamera MIPI-CSI siap");
  return true;
}

void app_main(void) {
  ESP_LOGI(TAG, "Memulai Test Camera Web Streaming...");

  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
      ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    nvs_flash_init();
  }

  s_frame_ready_sem = xSemaphoreCreateBinary();
  s_jpeg_mutex = xSemaphoreCreateMutex();

  // 1. Alokasi Buffer Gambar di PSRAM
  s_raw_frame_size = STREAM_WIDTH * STREAM_HEIGHT * 2; // RGB565 (2 byte/pixel)
  s_raw_frame_buf = heap_caps_aligned_alloc(64, s_raw_frame_size,
                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
  if (!s_raw_frame_buf) {
    ESP_LOGE(TAG, "Gagal mengalokasikan frame buffer di PSRAM!");
    return;
  }

  jpeg_encode_memory_alloc_cfg_t rx_mem_cfg = {
      .buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER,
  };
  s_jpeg_buf = (uint8_t *)jpeg_alloc_encoder_mem(
      STREAM_WIDTH * STREAM_HEIGHT * 2, &rx_mem_cfg, &s_jpeg_buf_size);

  // 2. Inisialisasi Hardware JPEG Encoder
  jpeg_encode_engine_cfg_t encode_eng_cfg = {
      .intr_priority = 0,
      .timeout_ms = 40,
  };
  ESP_ERROR_CHECK(jpeg_new_encoder_engine(&encode_eng_cfg, &s_jpeg_handle));

  // 3. CAM1: MIPI-CSI (gagal tidak menghentikan program, agar CAM2 tetap bisa
  // dites)
  s_cam1_ready = init_cam1_mipi();

  // 4. CAM2: USB UVC
  init_cam2_usb_uvc();

  s_active_cam = s_cam1_ready ? CAM_ID_MIPI : CAM_ID_USB;
  ESP_LOGI(TAG, "Kamera aktif awal: CAM%d", s_active_cam);

  // 5. Mulai WiFi Station & Web Server
  init_wifi_sta();
  start_webserver();
}
