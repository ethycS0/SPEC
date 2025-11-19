cmake_minimum_required(VERSION 3.16)

# 1. Tell ESP-IDF where your custom components are (Up 2 levels)
get_filename_component(PROJECT_ROOT_DIR "${CMAKE_CURRENT_LIST_DIR}/../../" ABSOLUTE)
set(EXTRA_COMPONENT_DIRS "${PROJECT_ROOT_DIR}/components")

# 2. Standard ESP-IDF Boilerplate
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp32_example)
