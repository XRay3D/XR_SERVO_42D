# Настройщик привода XR_SERVO_42D (прошивка для MKS SERVO42D_485): Qt 6 Widgets, связь по Modbus RTU через RS485.
# Отдельный проект: у прошивки свои флаги (без исключений, с санитайзерами на ПК),
# а отсюда нужны только constexpr-таблицы ядра — параметры, карта регистров, сигналы.
cmake_minimum_required(VERSION 3.25)
project(xr_servo_42d_gui VERSION 0.1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 26)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Qt6 6.8 REQUIRED COMPONENTS Widgets SerialPort)
qt_standard_project_setup(REQUIRES 6.8)

set(FW_DIR ${CMAKE_CURRENT_SOURCE_DIR}/..)

# Версия прошивки, под таблицы которой собран клиент, — из CMakeLists.txt прошивки.
file(STRINGS ${FW_DIR}/CMakeLists.txt fw_version_line REGEX "^set\\(FW_VERSION ")
string(REGEX MATCH "0x[0-9A-Fa-f]+" FW_VERSION "${fw_version_line}")
if(NOT FW_VERSION)
    message(FATAL_ERROR "не найдена FW_VERSION в ${FW_DIR}/CMakeLists.txt")
endif()

qt_add_executable(xr_servo_42d_gui
    src/main.cpp
    src/fw.hpp
    src/modbus_rtu.cpp
    src/modbus_rtu.hpp
    src/device.cpp
    src/device.hpp
    src/plot_widget.cpp
    src/plot_widget.hpp
    src/param_model.cpp
    src/param_model.hpp
    src/status_panel.cpp
    src/status_panel.hpp
    src/params_page.cpp
    src/params_page.hpp
    src/motion_page.cpp
    src/motion_page.hpp
    src/calib_page.cpp
    src/calib_page.hpp
    src/flux_fit.cpp
    src/flux_fit.hpp
    src/fit_page.cpp
    src/fit_page.hpp
    src/scope_page.cpp
    src/scope_page.hpp
    src/main_window.cpp
    src/main_window.hpp
    src/help_window.cpp
    src/help_window.hpp
)

# Руководство (gui/doc/README.md со снимками) → :/doc/…, окно «Справка → Руководство»
file(GLOB HELP_FILES RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} CONFIGURE_DEPENDS
    doc/README.md doc/images/*.png doc/images/*.svg)
qt_add_resources(xr_servo_42d_gui "doc"
    PREFIX "/doc"
    BASE doc
    FILES ${HELP_FILES})

target_include_directories(xr_servo_42d_gui PRIVATE ${FW_DIR}/src)
target_compile_definitions(xr_servo_42d_gui PRIVATE
    HOST_BUILD=1
    FW_VERSION=${FW_VERSION}
    APP_VERSION="${PROJECT_VERSION}"
    QT_NO_KEYWORDS
    QT_NO_CAST_FROM_ASCII
)
target_compile_options(xr_servo_42d_gui PRIVATE -Wall -Wextra -Wshadow -Wnon-virtual-dtor)
target_link_libraries(xr_servo_42d_gui PRIVATE
    Qt6::Widgets
    Qt6::SerialPort
)

# Проверка обмена без железа: device_check запускает виртуальную плату sim_pty
# (собирается пресетом host в корне) и проводит Device через весь путь настройки.
qt_add_executable(device_check
    tests/device_check.cpp
    src/device.cpp
    src/device.hpp
    src/flux_fit.cpp
    src/flux_fit.hpp
    src/modbus_rtu.cpp
    src/modbus_rtu.hpp
)
target_include_directories(device_check PRIVATE src ${FW_DIR}/src)
target_compile_definitions(device_check PRIVATE HOST_BUILD=1 FW_VERSION=${FW_VERSION} QT_NO_KEYWORDS QT_NO_CAST_FROM_ASCII)
target_compile_options(device_check PRIVATE -Wall -Wextra -Wshadow)
target_link_libraries(device_check PRIVATE
    Qt6::Core
    Qt6::SerialPort
)

# Подбор отставания потока (вкладка «Подбор») из командной строки — для платы без окна.
qt_add_executable(fit_cli
    tools/fit_cli.cpp
    src/device.cpp
    src/device.hpp
    src/flux_fit.cpp
    src/flux_fit.hpp
    src/modbus_rtu.cpp
    src/modbus_rtu.hpp
)
target_include_directories(fit_cli PRIVATE src ${FW_DIR}/src)
target_compile_definitions(fit_cli PRIVATE HOST_BUILD=1 FW_VERSION=${FW_VERSION} QT_NO_KEYWORDS QT_NO_CAST_FROM_ASCII)
target_compile_options(fit_cli PRIVATE -Wall -Wextra -Wshadow)
target_link_libraries(fit_cli PRIVATE
    Qt6::Core
    Qt6::SerialPort
)

enable_testing()
set(SIM_PTY "$ENV{HOME}/build/servo42d-fw/host/sim_pty" CACHE FILEPATH "Виртуальная плата (пресет host прошивки)")
add_test(NAME device COMMAND device_check ${SIM_PTY})
set_tests_properties(device PROPERTIES TIMEOUT 300)
