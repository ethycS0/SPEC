cmake_minimum_required(VERSION 3.16)
project(SPEC C)

# 1. Add the Components (This builds the libraries)
add_subdirectory(components/spec_lib)
add_subdirectory(components/serial_interface)
add_subdirectory(components/spec_link)

# 2. Add the Linux Example (This builds the executable)
add_subdirectory(examples/linux)
