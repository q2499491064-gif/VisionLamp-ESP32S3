idf_component_register(
    SRCS
        "app_main.cpp"
        "pose_classifier.cpp"
    INCLUDE_DIRS "."
    REQUIRES
        esp32-camera
        esp_http_server
        esp_http_client
        esp_wifi
        esp_netif
        esp_event
        nvs_flash
        human_face_detect
        esp-dl
)
