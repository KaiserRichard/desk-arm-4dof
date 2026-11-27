cmake_minimum_required(VERSION 3.16)
project(arm_a5_firmware C)

# Layout follows WBR FW11_integrate/fw/CMakeLists.txt: one portable core list,
# a host static lib + ctypes shared lib for FIL, per-scenario CTest entries and a
# side-by-side STM32H723 cross-compile with -Wall -Wextra -Werror (custom commands).

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(ARM_FW_WARNINGS -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror -ffp-contract=off)
set(ARM_TEST_WARNINGS -Wall -Wextra -Wpedantic -Wshadow -Werror -ffp-contract=off)

set(ARM_CORE_SOURCES
    firmware/crc32c.c
    firmware/cobs.c
    firmware/usb_link.c
    firmware/damiao_mit.c
    firmware/arm_dyn.c
    firmware/arm_traj.c
    firmware/arm_ctrl.c
    firmware/arm_safety.c
    firmware/arm_proto.c
    firmware/arm_can.c
    firmware/arm_app.c
)

set(ARM_TARGET_SOURCES
    target/startup_stm32h723.c
    target/target_io.c
    target/main.c
)

# ---------------------------------------------------------------- host build
add_library(arm_fw STATIC ${ARM_CORE_SOURCES})
set_target_properties(arm_fw PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(arm_fw PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/firmware")
target_compile_options(arm_fw PRIVATE ${ARM_FW_WARNINGS})
target_link_libraries(arm_fw PUBLIC m)

add_library(arm_fil SHARED ${ARM_CORE_SOURCES} firmware/arm_fil.c)
target_include_directories(arm_fil PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/firmware")
target_compile_options(arm_fil PRIVATE ${ARM_FW_WARNINGS})
target_link_libraries(arm_fil PUBLIC m)

enable_testing()

function(arm_add_test exe src)
    add_executable(${exe} ${src})
    target_link_libraries(${exe} PRIVATE arm_fw)
    target_include_directories(${exe} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/tests")
    target_compile_options(${exe} PRIVATE ${ARM_TEST_WARNINGS} -UNDEBUG)
    foreach(scenario IN LISTS ARGN)
        add_test(NAME ${exe}.${scenario} COMMAND ${exe} ${scenario})
    endforeach()
endfunction()

arm_add_test(test_arm_safety tests/test_arm_safety.c
    power_on_idle arm_gating homing_to_run estop_any_state joint_limit_fault
    velocity_fault tracking_saturation_nonfinite host_loss_brake
    host_loss_during_homing stop_cmd fault_latch_reset disarm_needs_rest)
arm_add_test(test_arm_traj tests/test_arm_traj.c
    quintic_endpoints min_duration_caps queue_continuity queue_full brake_profile)
arm_add_test(test_arm_ctrl tests/test_arm_ctrl.c
    dyn_vs_mujoco mass_matrix_spd fk_known pd_at_ref_is_gravity ct_matches_inverse
    clamp_nonfinite closed_loop_tracking)
arm_add_test(test_arm_proto tests/test_arm_proto.c
    arm_ack_status move_rejected_before_homing home_then_moves joint_limit_nack
    move_pose_check queue_full_nack crc_error_ignored host_loss_via_app
    estop_same_tick payload_and_mode can_tunnel damiao_torque_frames)

# ------------------------------------------------------ STM32H723 cross build
find_program(ARM_NONE_EABI_GCC arm-none-eabi-gcc)
find_program(ARM_NONE_EABI_SIZE arm-none-eabi-size)
if(ARM_NONE_EABI_GCC)
    set(STM32_MCU_FLAGS -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard)
    set(STM32_CFLAGS ${STM32_MCU_FLAGS} -std=c11 -O2 -g -ffp-contract=off
        -ffunction-sections -fdata-sections -fno-common
        -Wall -Wextra -Wshadow -Wconversion -Werror
        -DSTM32H723xx
        "-I${CMAKE_CURRENT_SOURCE_DIR}/firmware"
        "-I${CMAKE_CURRENT_SOURCE_DIR}/target")
    set(STM32_OBJ_DIR "${CMAKE_CURRENT_BINARY_DIR}/stm32h723_objs")
    file(MAKE_DIRECTORY "${STM32_OBJ_DIR}")
    set(STM32_OBJECTS "")
    foreach(src_rel IN LISTS ARM_CORE_SOURCES ARM_TARGET_SOURCES)
        string(REPLACE "/" "_" obj_flat "${src_rel}")
        set(obj "${STM32_OBJ_DIR}/${obj_flat}.o")
        set(src "${CMAKE_CURRENT_SOURCE_DIR}/${src_rel}")
        add_custom_command(
            OUTPUT "${obj}"
            COMMAND "${ARM_NONE_EABI_GCC}" ${STM32_CFLAGS} -c "${src}" -o "${obj}"
            DEPENDS "${src}"
            IMPLICIT_DEPENDS C "${src}"
            COMMENT "[STM32H723] Cross-compiling ${src_rel} (-Wall -Wextra -Werror)"
            VERBATIM)
        list(APPEND STM32_OBJECTS "${obj}")
    endforeach()
    set(STM32_LD "${CMAKE_CURRENT_SOURCE_DIR}/target/STM32H723VGTX_FLASH.ld")
    set(STM32_ELF "${CMAKE_CURRENT_BINARY_DIR}/arm_a5_stm32h723.elf")
    set(STM32_MAP "${CMAKE_CURRENT_BINARY_DIR}/arm_a5_stm32h723.map")
    set(STM32_SIZE_CMD "")
    if(ARM_NONE_EABI_SIZE)
        set(STM32_SIZE_CMD COMMAND "${ARM_NONE_EABI_SIZE}" "${STM32_ELF}")
    endif()
    add_custom_command(
        OUTPUT "${STM32_ELF}"
        COMMAND "${ARM_NONE_EABI_GCC}" ${STM32_MCU_FLAGS} -nostartfiles
                -specs=nano.specs -specs=nosys.specs -Wl,--gc-sections
                "-Wl,-T,${STM32_LD}" "-Wl,-Map=${STM32_MAP}" -Wl,--fatal-warnings
                ${STM32_OBJECTS} -lm -o "${STM32_ELF}"
        ${STM32_SIZE_CMD}
        DEPENDS ${STM32_OBJECTS} "${STM32_LD}"
        COMMENT "[STM32H723] Linking arm_a5_stm32h723.elf"
        VERBATIM)
    add_custom_target(arm_a5_stm32h723 ALL DEPENDS "${STM32_ELF}")
else()
    message(STATUS "arm-none-eabi-gcc not found; skipping STM32H723 cross build")
endif()
