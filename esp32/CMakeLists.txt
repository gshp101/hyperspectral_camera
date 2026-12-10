cmake_minimum_required(VERSION 3.16)

# Personal settings (Wi-Fi, time zone, pins...) live in sdkconfig.local, which git ignores.
# They are applied on top of sdkconfig.defaults whenever a new sdkconfig is made, so
# deleting sdkconfig after a pull keeps them. tools/save_local_config.py writes the file.
if(NOT DEFINED SDKCONFIG_DEFAULTS AND NOT DEFINED ENV{SDKCONFIG_DEFAULTS}
   AND EXISTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.local")
    set(SDKCONFIG_DEFAULTS "sdkconfig.defaults;sdkconfig.local")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(hsi_scanner)
