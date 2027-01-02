idf_component_register(SRCS "main.c" "hsi_camera.c" "storage.c" "net.c" "web.c" "webcam.c" "usb_diag.c" "scan.c" "calibration.c"
                            "calib_math.c" "cal_steps.c" "c6_update.c" "huff_deflate.c"
                       INCLUDE_DIRS "."
                       EMBED_TXTFILES "index.html"
                       # ESP-Hosted firmware for the ESP32-C6 Wi-Fi chip (tools/build_c6_firmware.sh)
                       EMBED_FILES "../c6_firmware/esp_hosted_c6.bin"
                       REQUIRES imx477 ov9281 stepper esp_driver_gpio esp_driver_cam esp_driver_isp esp_driver_i2c esp_driver_sdmmc
                                fatfs sdmmc esp_http_server esp_netif esp_event esp_wifi mdns nvs_flash
                                esp_timer esp_mm usb usb_host_uvc esp_driver_jpeg json esp_app_format bootloader_support)

# Runs over every byte of a download: fast even in a debug build.
set_source_files_properties(huff_deflate.c PROPERTIES COMPILE_OPTIONS "-O2")
