cmake_minimum_required(VERSION 3.22)

if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/cmake/gcc-arm-none-eabi.cmake CACHE FILEPATH "Default toolchain")
endif()

# Fix compiler test for bare-metal builds
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

project(CM4_stm32_RTOS LANGUAGES C CXX ASM)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build configuration" FORCE)
endif()

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

# Keep C++ available for Task sources
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(KUN2_CONTROL_TIMING "Collect control-loop cycle counts for on-target profiling" OFF)

add_subdirectory(Board)

file(GLOB TASK_SOURCES CONFIGURE_DEPENDS
	${CMAKE_CURRENT_SOURCE_DIR}/Task/*.c
	${CMAKE_CURRENT_SOURCE_DIR}/Task/*.cpp
)

file(GLOB TASK_HEADERS CONFIGURE_DEPENDS
	${CMAKE_CURRENT_SOURCE_DIR}/Task/*.h
	${CMAKE_CURRENT_SOURCE_DIR}/Task/*.hpp
)

file(GLOB COMPONENT_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/Component/*.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Component/*.cpp
)

file(GLOB COMPONENT_HEADERS CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/Component/*.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Component/*.hpp
)

file(GLOB COMMUNICATION_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/Communication/*.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Communication/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Communication/can/*.cpp
)

file(GLOB COMMUNICATION_HEADERS CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/Communication/*.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Communication/*.hpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Communication/can/*.h
    ${CMAKE_CURRENT_SOURCE_DIR}/Communication/can/*.hpp
)

file(GLOB GENERAL_HEADERS CONFIGURE_DEPENDS
	${CMAKE_CURRENT_SOURCE_DIR}/*.h
	${CMAKE_CURRENT_SOURCE_DIR}/*.hpp
)

# Shared motion kernel (also compiled by Kun2 and by the host runners).
set(KUN2_MOTION_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../motion)
set(MOTION_SOURCES
    ${KUN2_MOTION_DIR}/src/controller.cpp
    ${KUN2_MOTION_DIR}/src/estimator.cpp
    ${KUN2_MOTION_DIR}/src/kinematics.cpp
    ${KUN2_MOTION_DIR}/src/motion_core.cpp
    ${KUN2_MOTION_DIR}/src/physical_trajectory.cpp
    ${KUN2_MOTION_DIR}/src/protocol.cpp
    ${KUN2_MOTION_DIR}/src/trajectory.cpp
)

if(TARGET CM4_stm32_RTOS)
    if(KUN2_CONTROL_TIMING)
        target_compile_definitions(CM4_stm32_RTOS PRIVATE KUN2_CONTROL_TIMING=1)
    endif()
    target_sources(CM4_stm32_RTOS PRIVATE
        ${TASK_SOURCES}
        ${TASK_HEADERS}
        ${COMPONENT_SOURCES}
        ${COMPONENT_HEADERS}
        ${COMMUNICATION_SOURCES}
        ${COMMUNICATION_HEADERS}
        ${GENERAL_HEADERS}
        ${MOTION_SOURCES}
    )
    target_include_directories(CM4_stm32_RTOS PRIVATE
        ${TASK_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/Component
        ${CMAKE_CURRENT_SOURCE_DIR}/Communication
        ${CMAKE_CURRENT_SOURCE_DIR}/Communication/can
        ${KUN2_MOTION_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}
    )
else()
	message(FATAL_ERROR "Target CM4_stm32_RTOS not found after adding Board directory.")
endif()
