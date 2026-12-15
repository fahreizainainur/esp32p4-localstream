# PurrStation – Test Camera Web Stream (ESP32-P4)

Firmware uji untuk menampilkan video dari **dua sumber kamera** di
**Waveshare ESP32-P4** langsung di browser melalui WiFi:

| Input | Kamera | Jalur |
|---|---|---|
| **CAM1** | OV5647 MIPI-CSI (2-lane) | Sensor RAW10 → ISP (demosaic → RGB565) → JPEG encoder hardware |
| **CAM2** | Webcam USB **UVC** (MJPEG) | USB Host → frame MJPEG dikirim apa adanya (tanpa encode ulang) |

Kamera aktif dipilih dari halaman web (tab **CAM1 / CAM2**).

---

## Fitur

- **Pemilihan kamera** CAM1 (MIPI-CSI) / CAM2 (USB UVC) dari web, tanpa reboot.
- **CAM1 diputar 180°** lewat sensor (mirror + vflip OV5647, tanpa beban CPU).
- **CAM1 anti-flicker**: exposure dikunci 10 ms + AGC manual, dengan
  **simulasi sensor LDR** (slider di web) yang mengatur analog gain 4x–64x.
- **CAM2 USB UVC** (diambil dari proyek `test_usbcam`):
  - kamera dideteksi otomatis saat dicolok, stream dibuka ulang otomatis bila
    kamera dicabut lalu dicolok lagi;
  - resolusi dipilih otomatis dari descriptor kamera (prioritas 640x480 MJPEG,
    maksimal 1280x720), dengan daftar mode cadangan;
  - watchdog: jika stream terbuka tapi tidak ada frame dalam 5 detik, mode
    berikutnya dicoba;
  - pembatas FPS stream (default 15 fps) untuk menghemat bandwidth WiFi;
  - log statistik frame & FPS setiap 10 detik.
- **WiFi Station**: ESP32-P4 tersambung ke WiFi yang sama dengan laptop,
  reconnect otomatis, power save dimatikan agar stream lancar.
- Live stream MJPEG di port terpisah (81) agar halaman & kontrol tetap responsif.
- Snapshot foto JPEG tunggal.

## Hardware

| Komponen | Keterangan |
|---|---|
| Board | Waveshare ESP32-P4 (chip rev v3.x, flash 32 MB, PSRAM 32 MB) |
| WiFi | ESP32-C6 companion on-board, lewat **esp-hosted** (SDIO) |
| CAM1 | OV5647 di konektor MIPI-CSI (SCCB: SDA=GPIO7, SCL=GPIO8) |
| CAM2 | Webcam USB **UVC** yang mendukung **MJPEG**, di port **USB-A (USB 2.0 HS)** |

> Pastikan board mendapat daya yang cukup, karena kamera USB mengambil daya dari board.

## Software

- **ESP-IDF v6.0.2**
- Dependensi (diunduh otomatis oleh IDF Component Manager, lihat `main/idf_component.yml`):
  `esp_wifi_remote`, `esp_hosted`, `esp_cam_sensor`, `esp_sccb_intf`, `usb`.
- Driver UVC **lokal yang sudah ditambal** di `components/usb_host_uvc`
  (salinan `espressif/usb_host_uvc` v2.6.1). Driver ini melewati endpoint
  isochronous *high-bandwidth* yang belum didukung host USB ESP32-P4 di IDF v6.0.2
  (tanpa tambalan: stream terbuka tapi tidak ada frame). Detail di
  [`components/usb_host_uvc/README_PATCH.md`](components/usb_host_uvc/README_PATCH.md).

## Struktur Folder

```
test_camera/
├── CMakeLists.txt
├── sdkconfig.defaults              # esp-hosted, PSRAM, flash, kamera, USB, buffer TCP
├── dependencies.lock
├── main/
│   ├── CMakeLists.txt
│   ├── idf_component.yml           # dependensi component manager
│   ├── test_camera_main.c          # program utama (CAM1 + CAM2 + WiFi + web server)
│   ├── wifi_credentials.h.example  # template kredensial WiFi
│   └── wifi_credentials.h          # kredensial WiFi lokal (TIDAK ikut di repo)
└── components/
    └── usb_host_uvc/               # driver UVC lokal (ditambal)
```

Folder `build/`, `managed_components/`, `.cache/`, file `sdkconfig`, dan
`main/wifi_credentials.h` tidak ikut di repo.

## Konfigurasi

### WiFi

Salin template lalu isi SSID & password (ESP32-P4 dan laptop harus tersambung
ke WiFi yang sama):

```bash
cp main/wifi_credentials.h.example main/wifi_credentials.h
```

```c
#define WIFI_STA_SSID "NAMA_WIFI"
#define WIFI_STA_PASS "PASSWORD_WIFI"
```

### Pengaturan lain (`main/test_camera_main.c`)

| Konstanta | Default | Fungsi |
|---|---|---|
| `CAM1_ROTATE_180` | `1` | Putar CAM1 180° (mirror + vflip sensor). `0` = orientasi asli |
| `CAM1_BAYER_ORDER` | `GRBG` (rotasi) / `GBRG` | Urutan pola Bayer untuk ISP. Ganti ke `BGGR`/`RGGB` jika warna aneh |
| `STREAM_WIDTH` x `STREAM_HEIGHT` | 1280x960 | Resolusi CAM1 |
| `CAM2_STREAM_MAX_FPS` | `15` | Batas FPS CAM2 yang dikirim ke browser |
| `k_uvc_modes[]` | 640x480@30, 640x480@15, 1280x720@15, 800x600@15, 320x240@30 | Mode cadangan CAM2 |
| `UVC_FRAME_BUF_SIZE` | 1 MB | Ukuran maksimal satu frame MJPEG CAM2 |
| `CAM2_NO_FRAME_WATCHDOG_MS` | 5000 | Batas waktu tanpa frame sebelum mencoba mode lain |

### Catatan `sdkconfig.defaults`

- Buffer TCP diperbesar (65534 B) karena satu frame JPEG (~30–60 KB) jauh lebih
  besar dari buffer default (5760 B) sehingga stream tersendat.
- `CONFIG_ESP_HOSTED_HOST_SDIO_RX_NONE=y`: workaround untuk firmware esp-hosted
  lama di ESP32-C6 (log: `coprocessor=0.0.0 … major version mismatch`). Di mode RX
  *streaming* muncul `SDIO RX read (…) exceeds staging target` lalu WiFi macet.
  Kembalikan ke mode streaming setelah firmware C6 di-update (OTA) ke esp-hosted 3.x.

Jika mengubah `sdkconfig.defaults`, hapus file `sdkconfig` lalu build ulang agar
perubahan diterapkan.

## Build & Flash

Dari terminal ESP-IDF v6.0.2:

```bash
cd test_camera
idf.py set-target esp32p4
idf.py build
idf.py -p COMx flash monitor
```

Ganti `COMx` dengan port serial board.

## Cara Pakai

1. Isi `main/wifi_credentials.h`, lalu build & flash.
2. Tunggu log WiFi tersambung, akan muncul alamat IP, contoh:
   ```
   IP ESP32-P4      : 192.168.1.50
   Buka di browser  : http://192.168.1.50
   Stream langsung  : http://192.168.1.50:81/stream
   ```
   IP juga dicetak ulang setiap 10 detik beserta status kedua kamera.
3. (Opsional) Colok kamera USB ke port USB-A untuk CAM2.
4. Buka `http://<IP>` di browser, pilih **CAM1** atau **CAM2**.

Saat boot, kamera aktif awal adalah CAM1 jika OV5647 terdeteksi, selain itu CAM2.

### Endpoint

| URL | Port | Keterangan |
|---|---|---|
| `/` | 80 | Halaman viewer (pilih kamera, stream, slider LDR, snapshot) |
| `/cam` | 80 | JSON status kamera. `/cam?id=1` atau `/cam?id=2` untuk ganti kamera aktif |
| `/ldr?raw=0..4095` | 80 | Set nilai sensor LDR virtual (hanya berpengaruh ke CAM1) |
| `/capture` | 80 | Snapshot satu foto JPEG dari kamera aktif |
| `/stream` | 81 | Live stream MJPEG (`multipart/x-mixed-replace`) dari kamera aktif |

## Troubleshooting

| Gejala | Kemungkinan penyebab / solusi |
|---|---|
| `CAM1: Kamera MIPI tidak terdeteksi` | Periksa kabel pita CSI (arah & kuncian konektor). CAM2 tetap bisa dipakai. |
| Warna CAM1 aneh (ungu/hijau) setelah rotasi | Ganti `CAM1_BAYER_ORDER` ke `COLOR_RAW_ELEMENT_ORDER_BGGR` atau `..._RGGB`. |
| `CAM2: Belum ada kamera UVC di port USB` | Pastikan kamera di port USB-A, kabel baik, dan daya board cukup. |
| `CAM2: Kamera ini TIDAK mendukung MJPEG` | Hanya MJPEG yang didukung; gunakan webcam lain. |
| CAM2 terbuka tapi tidak ada frame | Pastikan driver lokal `components/usb_host_uvc` yang dipakai. Program otomatis mencoba mode lain. |
| `WiFi belum tersambung` | Cek SSID/password di `main/wifi_credentials.h` dan jarak ke router. |
| `exceeds staging target` / WiFi macet | Firmware esp-hosted C6 lama; lihat catatan `sdkconfig.defaults` di atas. |
| Stream patah-patah | Turunkan `CAM2_STREAM_MAX_FPS` atau resolusi; pastikan sinyal WiFi bagus. |
