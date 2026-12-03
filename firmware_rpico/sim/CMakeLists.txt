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

set(SIM_SOURCES
    src/sim_cmd.c
    src/sim_engine.c
    src/sim_periph.c
    src/sim_plant.c
    # firmware files, without changes
    ${FW_SRC}/smol_servo_loop.c
    ${FW_SRC}/smol_mag_period.c
    ${FW_SRC}/smol_servo_pwm.c
    ${FW_SRC}/smol_motor_id.c
    ${FW_SRC}/smol_cal_mem.c
    ${FW_SRC}/smol_motor_id_math.c
    ${FW_SRC}/smol_motor_id_kf.c
    ${FW_SRC}/smol_motor_dyn.c
    ${FW_SRC}/smol_motor_jstore.c
    ${FW_SRC}/smol_motor_pstore.c
    ${FW_SRC}/smol_foc.c
    ${FW_SRC}/smol_ctl.c
    ${FW_SRC}/smol_motion.c
    ${FW_SRC}/smol_motion_seg.c
    src/sim_usb_time.c
    ${FW_SRC}/smol_lqg.c
    ${FW_SRC}/smol_isense_cal.c
    ${FW_SRC}/smol_isense_sel.c
    ${SIM_LITTLEFS_DIR}/lfs.c
    ${SIM_LITTLEFS_DIR}/lfs_util.c
)
set_source_files_properties(${FW_SRC}/smol_servo_loop.c PROPERTIES COMPILE_OPTIONS "-Wno-parentheses")

# the CLI
add_executable(smol_sim src/sim_main.c ${SIM_SOURCES})
# the fake SDK first, so that its headers replace the Pico SDK headers
target_include_directories(smol_sim PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include ${FW_SRC} ${SIM_LITTLEFS_DIR})
target_compile_options(smol_sim PRIVATE -UNDEBUG -Wall -Wno-c23-extensions -Wno-unknown-warning-option)
target_link_libraries(smol_sim PRIVATE m)

# the library of the app (sim/app, notes/simulator-design.md section 9): one exported symbol, sim_api_get
add_library(smol_sim_api SHARED src/sim_api.c ${SIM_SOURCES})
target_include_directories(smol_sim_api PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include ${FW_SRC} ${SIM_LITTLEFS_DIR})
target_compile_options(smol_sim_api PRIVATE -UNDEBUG -Wall -Wno-c23-extensions -Wno-unknown-warning-option -fvisibility=hidden)
target_link_libraries(smol_sim_api PRIVATE m pthread)
