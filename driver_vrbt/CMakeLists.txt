cmake_minimum_required(VERSION 3.16)
project(driver_vrbt)

set(CMAKE_CXX_STANDARD 17)

# ── Путь к OpenVR SDK ──────────────────────────────────────────
# Скачать: https://github.com/ValveSoftware/openvr/releases
# Распакуй рядом с этим CMakeLists.txt в папку "openvr"
set(OPENVR_SDK_PATH "${CMAKE_SOURCE_DIR}/../openvr"
    CACHE PATH "Path to OpenVR SDK root")

set(OPENVR_INCLUDE "${OPENVR_SDK_PATH}/headers")
set(OPENVR_LIB     "${OPENVR_SDK_PATH}/lib/win64/openvr_api.lib")

# ── Исходники ───────────────────────────────────────────────────
add_library(driver_vrbt SHARED
    src/driver_vrbt.cpp
)

target_include_directories(driver_vrbt PRIVATE
    ${OPENVR_INCLUDE}
)

target_link_libraries(driver_vrbt PRIVATE
    ${OPENVR_LIB}
    ws2_32
)

# Убираем префикс "lib" у DLL
set_target_properties(driver_vrbt PROPERTIES PREFIX "")

# ── Вывод DLL в нужную папку ────────────────────────────────────
set_target_properties(driver_vrbt PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/bin/win64"
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/bin/win64"
)
