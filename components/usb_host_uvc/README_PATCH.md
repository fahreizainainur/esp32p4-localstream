# usb_host_uvc (salinan lokal, ditambal)

Salinan dari `espressif/usb_host_uvc` v2.6.1 (esp-usb commit 59e49b9a).

## Perubahan

`uvc_descriptor_parsing.c` -> `uvc_desc_get_streaming_intf_and_ep()`:
endpoint isochronous **high-bandwidth** (lebih dari 1 transaksi per microframe,
mis. `wMaxPacketSize` = 3 x 1024 = 3072 B) dilewati saat memilih alternate setting.

## Alasan

Host USB DWC ESP32-P4 di ESP-IDF v6.0.2 / esp-usb 1.6.1 tidak memprogram field
multi-count (HCCHAR.EC) untuk channel isochronous. Jika kamera ditaruh di alternate
setting high-bandwidth, stream terbuka tanpa error tetapi tidak ada satu frame pun
yang diterima. Dengan tambalan ini kamera dipakai pada alternate setting <= 1024 B
per microframe (maks ~8 MB/s di High-Speed, cukup untuk MJPEG 640x480).

Opsi `usb_host_config_t.fsls_only` (paksa Full-Speed) juga tidak bisa dipakai karena
belum didukung oleh ESP-IDF v6.0.2 (`ESP_ERR_NOT_SUPPORTED`).

Hapus folder ini (dan kembalikan dependency `espressif/usb_host_uvc` di
`main/idf_component.yml`) setelah versi esp-usb yang mendukung high-bandwidth ISOC rilis.
