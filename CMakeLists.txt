cmake_minimum_required(VERSION 3.15)
project(VPK_Project VERSION 2.0.0)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Для Windows установить кодировку UTF-8
if(WIN32 AND MSVC)
    add_compile_options("$<$<C_COMPILER_ID:MSVC>:/utf-8>")
    add_compile_options("$<$<CXX_COMPILER_ID:MSVC>:/utf-8>")
endif()

# Включаем поддиректории
include_directories(${CMAKE_SOURCE_DIR}/include)

# Создаем папки для выходных данных
file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/visualize)
file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/results)
file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/data)

# Создаем исполняемый файл для объединенного приложения (основной)
add_executable(vpk_project
    ${CMAKE_SOURCE_DIR}/src/main.cpp
    ${CMAKE_SOURCE_DIR}/src/trajectory_io.cpp
    ${CMAKE_SOURCE_DIR}/src/rdp_simplifier.cpp
    ${CMAKE_SOURCE_DIR}/src/bspline_smoother.cpp
    ${CMAKE_SOURCE_DIR}/src/constraints.cpp
    ${CMAKE_SOURCE_DIR}/src/rdp_simplifier_constrained.cpp
    ${CMAKE_SOURCE_DIR}/src/bspline_smoother_constrained.cpp
)

# Создаем исполняемый файл для отдельного B-сплайн сглаживания (для совместимости)
add_executable(vpk_smoothing
    ${CMAKE_SOURCE_DIR}/src/main_smoothing.cpp
    ${CMAKE_SOURCE_DIR}/src/trajectory_io.cpp
    ${CMAKE_SOURCE_DIR}/src/bspline_smoother.cpp
)

# Для Windows: настройка свойств
if(WIN32 AND MSVC)
    # Для основного проекта
    set_target_properties(vpk_project PROPERTIES
        LINK_FLAGS "/SUBSYSTEM:CONSOLE"
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
    )
    
    # Для модуля сглаживания
    set_target_properties(vpk_smoothing PROPERTIES
        LINK_FLAGS "/SUBSYSTEM:CONSOLE"
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
    )
endif()

message(STATUS "VPK Project configured successfully")
message(STATUS "Main executable: vpk_project (unified application)")
message(STATUS "Legacy executable: vpk_smoothing (compatibility mode)")
message(STATUS "Output directories will be created in: ${CMAKE_BINARY_DIR}")