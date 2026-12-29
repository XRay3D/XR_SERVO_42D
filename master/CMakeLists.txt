# Испытательный мастер XRbus на мосту GD32F303CGT6 (doc/bridge_gd32f303.md, doc/xrbus.md):
# цикл шины, ходы по командам с ПК (USB, виртуальный COM-порт), замеры окон и потерь.
# grblHAL на этом же мосту — отдельная программа (GPL-3.0), позже.
cmake_minimum_required(VERSION 3.25)
set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../cmake/arm-none-eabi.cmake CACHE FILEPATH "")
project(xr_master C CXX)

set(CMAKE_CXX_STANDARD 26)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(GD ${ROOT}/vendor/gd32f30x)

# Файлы GigaDevice — как есть, без наших предупреждений.
set(GD_SRC
    ${GD}/cmsis/system_gd32f30x.c
    ${GD}/spl/src/gd32f30x_rcu.c
    ${GD}/spl/src/gd32f30x_gpio.c
    ${GD}/spl/src/gd32f30x_misc.c
    ${GD}/spl/src/gd32f30x_pmu.c
    ${GD}/usbd/src/usbd_core.c
    ${GD}/usbd/src/usbd_enum.c
    ${GD}/usbd/src/usbd_transc.c
    ${GD}/usbd/src/usbd_pwr.c
    ${GD}/usbd/src/usbd_lld_core.c
    ${GD}/usbd/src/usbd_lld_int.c
)
set_source_files_properties(${GD_SRC} PROPERTIES COMPILE_OPTIONS "-w")

add_executable(xr_master.elf
    src/startup.cpp
    src/board.cpp
    src/cdc.cpp
    src/usb_cdc2.c
    src/bus.cpp
    src/motion.cpp
    src/pass.cpp
    src/shell.cpp
    src/sigline.cpp
    src/main.cpp
    ${GD_SRC}
)
target_include_directories(xr_master.elf PRIVATE src ${ROOT}/src)
target_include_directories(xr_master.elf SYSTEM PRIVATE
    ${GD}/cmsis ${GD}/spl/inc ${GD}/usbd/inc ${ROOT}/vendor/cmsis)
# GD32F303CG — 1 МБ flash: семейство XD. Кварц 25 МГц, ядро 100 МГц (src/board.cpp;
# SystemInit из system_gd32f30x.c не зовётся — он рассчитан на 8 МГц).
target_compile_definitions(xr_master.elf PRIVATE GD32F30X_XD HXTAL_VALUE=25000000U)
target_compile_options(xr_master.elf PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti -fno-threadsafe-statics
        -Wall -Wextra -Wshadow -Wundef -Wdouble-promotion>)
target_link_options(xr_master.elf PRIVATE
    -T${CMAKE_CURRENT_SOURCE_DIR}/ld/gd32f303cg.ld
    -Wl,-Map=${CMAKE_BINARY_DIR}/xr_master.map
    -Wl,--gc-sections -Wl,--print-memory-usage -Wl,--no-warn-rwx-segments)
set_target_properties(xr_master.elf PROPERTIES LINK_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/ld/gd32f303cg.ld)

add_custom_command(TARGET xr_master.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary xr_master.elf xr_master.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex   xr_master.elf xr_master.hex
    COMMAND ${CMAKE_SIZE} xr_master.elf
    WORKING_DIRECTORY ${CMAKE_BINARY_DIR})

# ---------------------------------------------------------------------------------------------
# grblHAL на том же мосту (doc/grblhal_bridge.md): G-код-контроллер, оси — узлы XRbus.
# Ядро grblHAL (GPL-3.0) в проекте не лежит: при первой настройке его скачивает FetchContent в
# каталог сборки, ревизия закреплена. Собранная прошивка xr_grbl — под GPL-3.0.
#   -DGRBLHAL_CORE=путь — взять ядро из своего каталога, ничего не скачивая;
#   -DXR_GRBL=OFF       — не собирать xr_grbl (сеть не нужна).
option(XR_GRBL "Собирать xr_grbl (grblHAL на мосту)" ON)
set(GRBLHAL_CORE "" CACHE PATH "Свой каталог ядра grblHAL; пусто — скачать")
if(XR_GRBL)
    include(FetchContent)
    if(GRBLHAL_CORE)
        set(FETCHCONTENT_SOURCE_DIR_GRBLHAL_CORE "${GRBLHAL_CORE}")
    endif()
    FetchContent_Declare(grblhal_core
        GIT_REPOSITORY https://github.com/grblHAL/core.git
        GIT_TAG bf39ad25b71159b59b8ad602e3c36f0767b57b48)
    FetchContent_MakeAvailable(grblhal_core)
    get_target_property(GRBL_SRC grbl INTERFACE_SOURCES)
    set_source_files_properties(${GRBL_SRC} PROPERTIES COMPILE_OPTIONS "-w")

    add_executable(xr_grbl.elf
        src/startup.cpp
        src/board.cpp
        src/cdc.cpp
        src/usb_cdc2.c
        src/bus.cpp
        src/motion.cpp
        src/pass.cpp
        src/sigline.cpp
        grbl/driver.c
        grbl/xr_port.cpp
        grbl/main.c
        grbl/syscalls.c
        ${GD_SRC}
    )
    target_link_libraries(xr_grbl.elf PRIVATE grbl m)
    target_include_directories(xr_grbl.elf PRIVATE src grbl ${ROOT}/src ${grblhal_core_SOURCE_DIR})
    target_include_directories(xr_grbl.elf SYSTEM PRIVATE
        ${GD}/cmsis ${GD}/spl/inc ${GD}/usbd/inc ${ROOT}/vendor/cmsis)
    target_compile_definitions(xr_grbl.elf PRIVATE GD32F30X_XD HXTAL_VALUE=25000000U)
    target_compile_options(xr_grbl.elf PRIVATE
        $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti -fno-threadsafe-statics
            -Wall -Wextra -Wshadow -Wundef -Wdouble-promotion>)
    target_link_options(xr_grbl.elf PRIVATE
        -T${CMAKE_CURRENT_SOURCE_DIR}/ld/gd32f303cg.ld
        -Wl,-Map=${CMAKE_BINARY_DIR}/xr_grbl.map
        -Wl,--gc-sections -Wl,--print-memory-usage -Wl,--no-warn-rwx-segments)
    set_target_properties(xr_grbl.elf PROPERTIES LINK_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/ld/gd32f303cg.ld)
    add_custom_command(TARGET xr_grbl.elf POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary xr_grbl.elf xr_grbl.bin
        COMMAND ${CMAKE_OBJCOPY} -O ihex   xr_grbl.elf xr_grbl.hex
        WORKING_DIRECTORY ${CMAKE_BINARY_DIR})
endif()
