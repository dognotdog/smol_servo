# Host simulator of the smol-servo loop (notes/simulator-design.md).
# cmake -S firmware_rpico/sim -B firmware_rpico/sim/build && cmake --build firmware_rpico/sim/build
cmake_minimum_required(VERSION 3.16)
project(smol_sim C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_EXTENSIONS ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

set(FW_SRC ${CMAKE_CURRENT_LIST_DIR}/../src)

# littlefs: the copy of the firmware build, else the same version as the firmware (download)
set(SIM_LITTLEFS_DIR ${CMAKE_CURRENT_LIST_DIR}/../build/_deps/littlefs-src CACHE PATH "littlefs source")
if(NOT EXISTS ${SIM_LITTLEFS_DIR}/lfs.c)
    include(FetchContent)
    FetchContent_Declare(littlefs
        GIT_REPOSITORY https://github.com/littlefs-project/littlefs.git
        GIT_TAG        v2.11.2
    )
    FetchContent_Populate(littlefs)
    set(SIM_LITTLEFS_DIR ${littlefs_SOURCE_DIR})
endif()

add_executable(smol_sim
    src/sim_main.c
    src/sim_engine.c
    src/sim_periph.c
    src/sim_plant.c
    # firmware files, without changes
    ${FW_SRC}/smol_servo_loop.c
    ${FW_SRC}/smol_servo_pwm.c
    ${FW_SRC}/smol_motor_id.c
    ${FW_SRC}/smol_motor_id_math.c
    ${FW_SRC}/smol_isense_cal.c
    ${SIM_LITTLEFS_DIR}/lfs.c
    ${SIM_LITTLEFS_DIR}/lfs_util.c
)
# the fake SDK first, so that its headers replace the Pico SDK headers
target_include_directories(smol_sim PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include ${FW_SRC} ${SIM_LITTLEFS_DIR})
target_compile_options(smol_sim PRIVATE -UNDEBUG -Wall -Wno-c23-extensions -Wno-unknown-warning-option)
set_source_files_properties(${FW_SRC}/smol_servo_loop.c PROPERTIES COMPILE_OPTIONS "-Wno-parentheses")
target_link_libraries(smol_sim PRIVATE m)
