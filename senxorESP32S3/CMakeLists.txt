# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.24)
add_compile_options(-fdiagnostics-color=always)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Up to 512 bytes (8 full-speed packets) per USB transfer instead of stock's single 64-byte packet.
# TinyUSB only arms the OUT endpoint when its RX ring has room for a whole transfer, so
# CONFIG_TINYUSB_CDC_RX_BUFSIZE (sdkconfig) must be at least twice this or host commands stall.
idf_build_set_property(COMPILE_DEFINITIONS "CFG_TUD_CDC_EP_BUFSIZE=512" APPEND)
# Clock the sensor at its rated 3 MHz with the regular SenXorLib instead of 4 MHz with SenXorLib4M
set(TV_SYSCLK_3M 1)
idf_build_set_property(TV_SYSCLK_3M ${TV_SYSCLK_3M})
idf_build_set_property(COMPILE_DEFINITIONS "TV_SYSCLK_3M=${TV_SYSCLK_3M}" APPEND)
get_filename_component(ProjectId ${CMAKE_CURRENT_LIST_DIR} NAME)
string(REPLACE " " "_" ProjectId ${ProjectId})
project(senxorESP32S3)
