file(
    GLOB_RECURSE app_sources
    ${CMAKE_CURRENT_SOURCE_DIR}/*.c
    ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp
)

set(app_requires
    bt
    bt_protocol
    driver
    nvs_flash
)

# `esp_psram` became a standalone component in newer ESP-IDF releases.
# Older 4.4-based stacks expose the same runtime via core support code,
# so only require the component when it actually exists.
if(EXISTS "${IDF_PATH}/components/esp_psram")
    list(APPEND app_requires esp_psram)
endif()

idf_component_register(
    SRCS ${app_sources}
    INCLUDE_DIRS "."
    REQUIRES ${app_requires}
)
