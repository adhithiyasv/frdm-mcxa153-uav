cmake_minimum_required(VERSION 3.22.0)

set(FC_MODE "HIL" CACHE STRING "Firmware execution mode")
set_property(CACHE FC_MODE PROPERTY STRINGS HIL HARDWARE)
if(FC_MODE STREQUAL "HIL")
    set(FC_MODE_DEFINE FC_MODE_HIL=1)
elseif(FC_MODE STREQUAL "HARDWARE")
    message(FATAL_ERROR
        "FC_MODE_HARDWARE is unavailable: physical sensor drivers, actuator PWM, "
        "and an independently validated arming interlock are not implemented.")
else()
    message(FATAL_ERROR "FC_MODE must be HIL or HARDWARE.")
endif()

include(${SdkRootDirPath}/cmake/extension/mcux.cmake)

project(frdm_mcxa153_uav LANGUAGES C CXX ASM
    PROJECT_BOARD_PORT_PATH ${board_root}/${board}/demo_apps/led_blinky
)

include(${SdkRootDirPath}/CMakeLists.txt)

mcux_add_source(
    SOURCES
        frdm_mcxa153_uav.c
        led_pwm_sim.c
        rgb_led_pins.c
        hardware_init.c
        system_time.c
        uart.c
        protocol.c
        hil_protocol.c
        imu_processing.c
        pilot_mapper.c
        pid.c
        motor_mixer.c
        failsafe.c
        flight_controller.c
        sensor_hal_hil.c
        actuator_hal_hil.c
        self_test.c
)

target_compile_definitions(${MCUX_SDK_PROJECT_NAME} PRIVATE ${FC_MODE_DEFINE})
target_link_options(${MCUX_SDK_PROJECT_NAME} PRIVATE
    "-Wl,--defsym=__stack_size__=0x1000"
)

include(${SdkRootDirPath}/${board_root}/${board}/demo_apps/led_blinky/reconfig.cmake OPTIONAL)

if(CMAKE_HOST_WIN32)
    # MCUX appends -T without quoting; quote the linker-script path for Windows.
    string(FIND "${CMAKE_EXE_LINKER_FLAGS}" "-T " FC_LINKER_FLAG_START)
    if(NOT FC_LINKER_FLAG_START EQUAL -1)
        math(EXPR FC_LINKER_PATH_START "${FC_LINKER_FLAG_START} + 3")
        string(SUBSTRING "${CMAKE_EXE_LINKER_FLAGS}" ${FC_LINKER_PATH_START} -1
            FC_LINKER_REMAINDER)
        string(FIND "${FC_LINKER_REMAINDER}" ".ld" FC_LINKER_PATH_END)
        if(NOT FC_LINKER_PATH_END EQUAL -1)
            math(EXPR FC_LINKER_PATH_LENGTH "${FC_LINKER_PATH_END} + 3")
            string(SUBSTRING "${FC_LINKER_REMAINDER}" 0 ${FC_LINKER_PATH_LENGTH}
                FC_LINKER_PATH)
            string(SUBSTRING "${FC_LINKER_REMAINDER}" ${FC_LINKER_PATH_LENGTH} -1
                FC_LINKER_SUFFIX)
            string(SUBSTRING "${CMAKE_EXE_LINKER_FLAGS}" 0 ${FC_LINKER_FLAG_START}
                FC_LINKER_PREFIX)
            set(CMAKE_EXE_LINKER_FLAGS
                "${FC_LINKER_PREFIX}-T \"${FC_LINKER_PATH}\"${FC_LINKER_SUFFIX}")
            set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS}" CACHE STRING
                "The Linker flags" FORCE)
        endif()
    endif()
endif()

mcux_convert_binary(BINARY ${APPLICATION_BINARY_DIR}/${MCUX_SDK_PROJECT_NAME}.bin)