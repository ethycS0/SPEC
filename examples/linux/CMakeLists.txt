cmake_minimum_required(VERSION 3.16)
project(linux_example C)

# If this was run standalone (not from root), we need to find the components manually
if(NOT TARGET spec_link)
    message(STATUS "Building standalone Linux example...")
    set(COMPONENTS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../components)
    add_subdirectory(${COMPONENTS_DIR}/spec_lib spec_lib_build)
    add_subdirectory(${COMPONENTS_DIR}/serial_interface serial_interface_build)
    add_subdirectory(${COMPONENTS_DIR}/spec_link spec_link_build)
endif()

# Create the App
add_executable(linux_app main.c)

# Link against the Middleware (spec_link brings in the others automatically)
target_link_libraries(linux_app PRIVATE spec_link)
