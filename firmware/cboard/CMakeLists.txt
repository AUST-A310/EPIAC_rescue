cmake_minimum_required(VERSION 3.20)
project(rescue_cboard VERSION 1.0 LANGUAGES C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED YES)
set(CMAKE_C_EXTENSIONS NO)
add_compile_options($<$<COMPILE_LANGUAGE:C>:-Wall> $<$<COMPILE_LANGUAGE:C>:-Wextra>
                    $<$<COMPILE_LANGUAGE:C>:-Werror> $<$<COMPILE_LANGUAGE:C>:-Wpedantic>)
add_library(rescue_core STATIC src/app.c src/control.c src/devices.c src/link.c)
target_include_directories(rescue_core PUBLIC include)
target_link_libraries(rescue_core PUBLIC m)

if(CMAKE_CROSSCOMPILING)
    enable_language(ASM)
    find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter)
    set(source_id_header "${CMAKE_CURRENT_BINARY_DIR}/rescue_source_id.h")
    # Git metadata and tracked edits can change between two incremental builds.
    # Recheck on every build; the helper rewrites the header only when its contents change.
    add_custom_target(rescue_source_id
        COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/source_identity.py"
                "${CMAKE_CURRENT_SOURCE_DIR}" "${source_id_header}"
        BYPRODUCTS "${source_id_header}" VERBATIM)
    add_dependencies(rescue_core rescue_source_id)
    target_include_directories(rescue_core PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
    target_compile_definitions(rescue_core PRIVATE RESCUE_SOURCE_HEADER=1)
    set(RESCUE_PROFILE "" CACHE FILEPATH "Header defining the APP_PROFILE configuration initializer")
    add_executable(rescue.elf src/main.c src/config.c
        board/startup.S board/board.c board/serial.c board/i2c.c board/sensors.c)
    if(RESCUE_PROFILE)
        get_filename_component(profile "${RESCUE_PROFILE}" REALPATH)
        if(NOT EXISTS "${profile}")
            message(FATAL_ERROR "Missing RESCUE_PROFILE: ${profile}")
        endif()
        target_compile_definitions(rescue.elf PRIVATE RESCUE_PROFILE="${profile}")
    endif()
    target_compile_options(rescue_core PRIVATE -g3 -ffunction-sections -fdata-sections)
    target_compile_options(rescue.elf PRIVATE -g3 -ffunction-sections -fdata-sections)
    set(script "${CMAKE_CURRENT_SOURCE_DIR}/board/stm32f407.ld")
    target_link_options(rescue.elf PRIVATE -nostartfiles "--specs=nosys.specs"
                        "-T${script}" "-Wl,--gc-sections,-Map,rescue.map")
    set_property(TARGET rescue.elf APPEND PROPERTY LINK_DEPENDS "${script}")
    target_link_libraries(rescue.elf PRIVATE rescue_core)
    add_custom_command(TARGET rescue.elf POST_BUILD
        COMMAND "${CMAKE_OBJCOPY}" -O binary $<TARGET_FILE:rescue.elf> rescue.bin
        COMMAND "${CMAKE_OBJCOPY}" -O ihex $<TARGET_FILE:rescue.elf> rescue.hex
        BYPRODUCTS rescue.bin rescue.hex VERBATIM)
else()
    enable_testing()
    foreach(name link devices control app)
        add_executable(test_${name} tests/test_${name}.c)
        target_compile_options(test_${name} PRIVATE -UNDEBUG)
        target_link_libraries(test_${name} PRIVATE rescue_core)
        add_test(NAME ${name} COMMAND test_${name})
    endforeach()
    find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter)
    add_test(NAME host_protocol COMMAND "${Python3_EXECUTABLE}" -B -m unittest discover
             -s "${CMAKE_CURRENT_SOURCE_DIR}/tests" -p "test_*.py")
    add_executable(test_board tests/test_board.c)
    target_include_directories(test_board PRIVATE include)
    # The host memory bank is viewed through the F407 hardware register layout.
    target_compile_options(test_board PRIVATE -UNDEBUG -fno-strict-aliasing)
    add_test(NAME board_tb6612 COMMAND test_board tb6612)
    add_test(NAME board_tb6612_compact COMMAND test_board compact)
    add_test(NAME board_guide_pwm COMMAND test_board guide)
    add_test(NAME board_drv8874 COMMAND test_board drv8874)
endif()
