file(
    GLOB_RECURSE controller_sources
    ${CMAKE_CURRENT_LIST_DIR}/../firmware/main_controller/main/*.c
    ${CMAKE_CURRENT_LIST_DIR}/../firmware/main_controller/main/*.cpp
)

idf_component_register(
    SRCS ${controller_sources}
    INCLUDE_DIRS
        "."
        "../firmware/main_controller/main"
)
