cmake_minimum_required(VERSION 3.16)

if(DEFINED IDF_TARGET)
    # --- ESP-IDF Configuration ---
    message(STATUS "Registering serial_interface for ESP32.")
    
    idf_component_register(
        SRCS "src/esp32/esp32_serial.c" 
        
        INCLUDE_DIRS "include"
        
        PRIV_INCLUDE_DIRS "src/esp32"
        REQUIRES esp_driver_uart driver        
    )

else()
    # --- Linux Configuration ---
    message(STATUS "Configuring serial_interface for Linux.")
    
    project(serial_interface C)

    add_library(serial_interface STATIC
        src/linux/linux_serial.c
    )

    target_include_directories(serial_interface PUBLIC 
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    )

    target_include_directories(serial_interface PRIVATE 
        src/linux
    )
endif()
