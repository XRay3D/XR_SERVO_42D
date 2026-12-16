cmake_minimum_required(VERSION 3.25)
project(xr_servo_42d CXX)

set(CMAKE_CXX_STANDARD 26)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Версия прошивки: старший байт — major, младший — minor.
set(FW_VERSION 0x0001)

# Переносимое ядро: собирается и для МК, и для ПК (тесты, модель).
set(CORE_SRC
    src/core/params.cpp
    src/core/storage.cpp
    src/core/calib.cpp
    src/core/calrun.cpp
    src/core/ctl.cpp
    src/core/scope.cpp
    src/core/modbus.cpp
    src/core/regs.cpp
    src/core/ssd1306.cpp
    src/core/ui.cpp
    src/core/app.cpp
    src/core/xrbus.cpp
)

# Без исключений, RTTI и кучи — одинаково для прошивки и для тестов.
add_compile_options(-fno-exceptions -fno-rtti -fno-threadsafe-statics)
set(WARN_FLAGS -Wall -Wextra -Wshadow -Wundef -Wnon-virtual-dtor)

if(CMAKE_CROSSCOMPILING)
    # ---------------------------------------------------------------- прошивка
    option(KEEP_SWD "Оставить SWD включённым (кнопки MENU и NEXT не работают)" OFF)
    # Прошивка — за загрузчиком (8 КБ, src/boot); адрес повторяет boot::APP_BASE, совпадение
    # проверяет startup.cpp.
    set(APP_BASE 0x08002000)

    set(HAL_SRC
        src/hal/clock.cpp
        src/hal/gpio.cpp
        src/hal/pwm_adc.cpp
        src/hal/enc_mt6816.cpp
        src/hal/stepdir.cpp
        src/hal/uart485.cpp
        src/hal/i2c_oled.cpp
        src/hal/flash.cpp
        src/hal/misc.cpp
        src/hal/fast_isr.cpp
        src/hal/startup.cpp
        src/main.cpp
    )

    # Две сборки из одного ядра (doc/xrbus.md): вход STEP/DIR и задание по шине XRbus. У второй
    # вместо счёта шагов и Modbus-драйвера по байту — bus485.cpp.
    set(HAL_SRC_BUS ${HAL_SRC})
    list(REMOVE_ITEM HAL_SRC_BUS src/hal/stepdir.cpp src/hal/uart485.cpp)
    list(APPEND HAL_SRC_BUS src/hal/bus485.cpp)

    add_executable(xr_servo_42d.elf ${CORE_SRC} ${HAL_SRC})
    add_executable(xr_servo_42d_bus.elf ${CORE_SRC} ${HAL_SRC_BUS})
    target_compile_definitions(xr_servo_42d_bus.elf PRIVATE XR_BUS=1)
    foreach(fw xr_servo_42d xr_servo_42d_bus)
    target_include_directories(${fw}.elf PRIVATE src)
    # Заголовки производителя — как системные: их предупреждения не показываются.
    target_include_directories(${fw}.elf SYSTEM PRIVATE vendor/n32l40x vendor/cmsis)
    target_compile_definitions(${fw}.elf PRIVATE
        N32L40X FW_VERSION=${FW_VERSION} APP_LOAD_ADDR=${APP_BASE}
        $<$<BOOL:${KEEP_SWD}>:KEEP_SWD=1>)
    # -Wdouble-promotion: случайный double на МК без FPU двойной точности — это программная
    # арифметика в быстром контуре.
    # -ffp-contract=off: «склеенное» умножение со сложением на Cortex-M4 идёт три такта, а
    # умножение и сложение порознь — два; заодно счёт на плате совпадает со счётом в тестах на ПК.
    target_compile_options(${fw}.elf PRIVATE ${WARN_FLAGS} -Wdouble-promotion -ffp-contract=off)
    target_link_options(${fw}.elf PRIVATE
        -T${CMAKE_SOURCE_DIR}/ld/n32l403kb.ld
        -Wl,--defsym=APP_BASE=${APP_BASE}
        -Wl,-Map=${CMAKE_BINARY_DIR}/${fw}.map
        -Wl,--gc-sections -Wl,--print-memory-usage -Wl,--no-warn-rwx-segments)
    set_target_properties(${fw}.elf PROPERTIES LINK_DEPENDS ${CMAKE_SOURCE_DIR}/ld/n32l403kb.ld)
    # Оптимизация при компоновке: части быстрого контура лежат в разных файлах (ядро и драйвер
    # прерывания), без неё между ними остаются вызовы с сохранением регистров. На стенде
    # (tools/fastloop_emu.py) это 6 % длительности контура. -ffast-math пробовали: ещё 1 %,
    # но пропадают проверки на NaN и счёт расходится с тестами на ПК — не включать.
    set_target_properties(${fw}.elf PROPERTIES INTERPROCEDURAL_OPTIMIZATION ON)

    add_custom_command(TARGET ${fw}.elf POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary ${fw}.elf ${fw}.bin
        COMMAND ${CMAKE_OBJCOPY} -O ihex   ${fw}.elf ${fw}.hex
        COMMAND ${CMAKE_SIZE} ${fw}.elf
        WORKING_DIRECTORY ${CMAKE_BINARY_DIR})
    endforeach()

    # ---------------------------------------------------------------- загрузчик
    add_executable(xr_servo_42d_boot.elf src/boot/boot_main.cpp src/boot/loader.cpp src/hal/clock.cpp)
    target_include_directories(xr_servo_42d_boot.elf PRIVATE src)
    target_include_directories(xr_servo_42d_boot.elf SYSTEM PRIVATE vendor/n32l40x vendor/cmsis)
    target_compile_definitions(xr_servo_42d_boot.elf PRIVATE N32L40X)
    target_compile_options(xr_servo_42d_boot.elf PRIVATE ${WARN_FLAGS} -Os)
    target_link_options(xr_servo_42d_boot.elf PRIVATE
        -T${CMAKE_SOURCE_DIR}/ld/boot.ld
        -Wl,-Map=${CMAKE_BINARY_DIR}/xr_servo_42d_boot.map
        -Wl,--gc-sections -Wl,--print-memory-usage -Wl,--no-warn-rwx-segments)
    set_target_properties(xr_servo_42d_boot.elf PROPERTIES LINK_DEPENDS ${CMAKE_SOURCE_DIR}/ld/boot.ld)

    # Полный образ для программатора: загрузчик и прошивка одним файлом.
    # xr_servo_42d.bin — образ для обновления по RS485 (настройщик, servoctl.py flash).
    add_custom_target(full_image ALL
        COMMAND ${CMAKE_OBJCOPY} -O ihex xr_servo_42d_boot.elf xr_servo_42d_boot.hex
        COMMAND ${CMAKE_COMMAND} -DOUT=xr_servo_42d_full.hex -DIN1=xr_servo_42d_boot.hex -DIN2=xr_servo_42d.hex
                -P ${CMAKE_SOURCE_DIR}/cmake/merge_hex.cmake
        COMMAND ${CMAKE_COMMAND} -DOUT=xr_servo_42d_bus_full.hex -DIN1=xr_servo_42d_boot.hex -DIN2=xr_servo_42d_bus.hex
                -P ${CMAKE_SOURCE_DIR}/cmake/merge_hex.cmake
        DEPENDS xr_servo_42d_boot.elf xr_servo_42d.elf xr_servo_42d_bus.elf
        WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
        BYPRODUCTS xr_servo_42d_full.hex xr_servo_42d_bus_full.hex xr_servo_42d_boot.hex)
else()
    # ------------------------------------------------------------ ПК: тесты и модель
    enable_testing()
    option(SANITIZE "Сборка с AddressSanitizer и UBSan" ON)
    if(SANITIZE)
        add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined)
        add_link_options(-fsanitize=address,undefined)
    endif()

    add_library(core STATIC ${CORE_SRC} sim/hal_host.cpp)
    target_include_directories(core PUBLIC src sim)
    target_compile_definitions(core PUBLIC HOST_BUILD=1 FW_VERSION=${FW_VERSION})
    target_compile_options(core PRIVATE ${WARN_FLAGS} -Wdouble-promotion)

    add_library(simlib STATIC sim/motor_model.cpp sim/sim_rig.cpp)
    target_compile_options(simlib PRIVATE ${WARN_FLAGS})
    target_link_libraries(simlib PUBLIC core)

    add_executable(sim_run sim/sim_main.cpp)
    target_link_libraries(sim_run PRIVATE simlib)

    # Виртуальная плата за псевдотерминалом — для проверки gui/ и servoctl.py без железа.
    add_executable(sim_pty sim/sim_pty.cpp src/boot/loader.cpp)
    target_compile_options(sim_pty PRIVATE ${WARN_FLAGS})
    target_link_libraries(sim_pty PRIVATE simlib)

    add_executable(gen_map tools/gen_map.cpp)
    target_link_libraries(gen_map PRIVATE core)

    add_executable(test_boot tests/test_boot.cpp src/boot/loader.cpp)
    target_compile_options(test_boot PRIVATE ${WARN_FLAGS})
    target_link_libraries(test_boot PRIVATE core)
    add_test(NAME boot COMMAND test_boot)

    foreach(t units modbus ui loop regen xrbus)
        add_executable(test_${t} tests/test_${t}.cpp)
        target_compile_options(test_${t} PRIVATE ${WARN_FLAGS})
        target_link_libraries(test_${t} PRIVATE simlib)
        add_test(NAME ${t} COMMAND test_${t})
    endforeach()
    set_tests_properties(loop PROPERTIES TIMEOUT 900)
endif()
