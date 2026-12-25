cmake_minimum_required(VERSION 3.16)
project(switch_usb_simwheel VERSION 0.1.0 LANGUAGES CXX)

add_library(switch_usb_simwheel INTERFACE)
add_library(switch_usb_simwheel::switch_usb_simwheel ALIAS switch_usb_simwheel)

target_include_directories(switch_usb_simwheel
    INTERFACE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_compile_features(switch_usb_simwheel INTERFACE cxx_std_17)

option(SWITCH_USB_SIMWHEEL_BUILD_TESTS "Build host C++17 unit tests" ON)

if(SWITCH_USB_SIMWHEEL_BUILD_TESTS AND NOT NINTENDO_SWITCH)
    include(CTest)
    if(BUILD_TESTING)
        function(add_simwheel_test target source)
            add_executable(${target} ${source})
            target_link_libraries(${target} PRIVATE switch_usb_simwheel::switch_usb_simwheel)
            if(MSVC)
                target_compile_options(${target} PRIVATE /W4 /permissive-)
            else()
                target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
            endif()
            add_test(NAME ${target} COMMAND ${target})
        endfunction()

        add_simwheel_test(test_usb_gamepad_and_wheel tests/test_usb_gamepad_and_wheel.cpp)
        add_simwheel_test(test_drive_device_owner    tests/test_drive_device_owner.cpp)
        add_simwheel_test(test_external_drive_profile tests/test_external_drive_profile.cpp)
        add_simwheel_test(test_external_drive_store  tests/test_external_drive_store.cpp)
        add_simwheel_test(test_external_drive_wizard tests/test_external_drive_wizard.cpp)
    endif()
endif()
