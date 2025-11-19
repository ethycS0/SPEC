cmake_minimum_required(VERSION 3.16)

if(DEFINED IDF_TARGET)
    # --- ESP-IDF Configuration ---
    message(STATUS "Registering spec_lib as ESP-IDF component.")
    
    idf_component_register(
        SRCS 
            "src/spec.c" 
            "src/cobs.c" 
            "src/pb_encode.c" 
            "src/pb_decode.c" 
            "src/pb_common.c"
        
        INCLUDE_DIRS "include" 
        PRIV_INCLUDE_DIRS "src"
    )

else()
    # --- Linux Configuration ---
    message(STATUS "Configuring spec_lib for Linux.")
    
    project(spec_lib C)

    add_library(spec_lib STATIC
        src/spec.c
        src/cobs.c
        src/pb_encode.c
        src/pb_decode.c
        src/pb_common.c
    )

    target_include_directories(spec_lib PUBLIC 
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    )
    
endif()
