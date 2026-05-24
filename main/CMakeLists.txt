idf_component_register(SRCS "_main.c"
                             "wifi_manager.c"
                             "camera_controller.c"
                             "image_processor.c"
                             "mjpeg_server.c"
                             "gesture_task.cpp"
                             # camera_dsi_main.c removed: had duplicate app_main()
                       INCLUDE_DIRS "."
                       REQUIRES esp_mm esp_driver_isp esp_driver_cam esp_driver_i2c sensor_init esp_driver_jpeg esp_wifi nvs_flash esp_http_server esp_driver_ppa hand_gesture_recognition
                       )

# Force model binary data into the final binary.
# --gc-sections eliminates .rodata.embedded sections because the reference chain
# through virtual dispatch is not visible to the linker GC. Adding --undefined
# makes these symbols GC roots so their sections are preserved.
target_link_options(${COMPONENT_LIB} INTERFACE
    "-Wl,--undefined=_binary_hand_detect_espdl_start"
    "-Wl,--undefined=_binary_hand_gesture_cls_espdl_start"
)
