cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

# 任务书 2.2：打开 -Wall -Wextra。工具链文件由 CubeMX 生成不得手改，
# 故只给业务目标追加 -Wextra；-Wall 已由 CubeMX 工具链文件全局打开。
# （ST 官方 HAL/USB 库对 -Wextra 有 unused-parameter 噪声，故不对其追加。）


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME s)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# 任务书 2.2：Release 配置 -O2、Debug 可用 -Og。
# 工具链文件 gcc-arm-none-eabi.cmake 由 CubeMX 生成、不得手改（其默认 Release 为 -Os），
# 故在顶层 CMakeLists（CubeMX 明示 "User is free to modify"）覆盖 Release 优化级别。
# 不改工具链文件本身，只覆盖缓存变量，满足任务书 -O2 要求。
set(CMAKE_C_FLAGS_RELEASE "-O2 -g0")

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/servo.c
    Core/Src/imu.c
    Core/Src/usb_report.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# 业务目标打开 -Wextra（任务书 2.2；库文件保持 CubeMX 默认，避免第三方噪声）
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE -Wextra)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
