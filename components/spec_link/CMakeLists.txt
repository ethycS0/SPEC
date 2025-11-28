cmake_minimum_required(VERSION 3.16)

if(DEFINED IDF_TARGET)
    # --- ESP-IDF Configuration ---
    message(STATUS "Registering spec_link as ESP-IDF component.")
    
    idf_component_register(
        SRCS 
            "src/esp32/esp32_link.c"
            "src/common/session_messages.pb.c"
            "src/common/user_messages.pb.c"
        
        INCLUDE_DIRS "include" "src/common"
        
        PRIV_INCLUDE_DIRS 
            "src/esp32"
        
        REQUIRES spec_lib serial_interface esp_timer
    )

else()
    # --- Linux Configuration ---
    message(STATUS "Configuring spec_link for Linux.")
    
    project(spec_link C)

    add_library(spec_link STATIC
        src/linux/linux_link.c
        src/common/session_messages.pb.c
        src/common/user_messages.pb.c
    )

    target_include_directories(spec_link PUBLIC 
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/common>
        $<INSTALL_INTERFACE:include>
    )

    target_include_directories(spec_link PRIVATE 
        src/common
        src/linux
    )

    target_link_libraries(spec_link PUBLIC 
        spec_lib 
        serial_interface
    )

endif()
