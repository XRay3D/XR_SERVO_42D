// Плата моста «GD32 RUSSIA 2022 / TDM» (GD32F303CGT6), выводы — doc/bridge_gd32f303.md.
#pragma once
#include "gd32f30x.h"
#include <cstdint>

namespace board {

// Кварц на плате — 25 МГц (на модуле не подписан; 8 МГц, как у BlackPill, оказалось неверно —
// замер по SysTick 17.12.2026). Ядро — 25 · 4 = 100 МГц: делитель USART0 для 2 Мбит/с точный
// (100 / 32 = 3,125), повышенная нагрузка стабилизатора не нужна. USB — от IRC48M с подстройкой
// CTC по кадрам SOF: 48 МГц из 25 МГц этот PLL не делает.
inline constexpr uint32_t HXTAL_HZ  = 25'000'000;
inline constexpr uint32_t CPU_HZ    = 100'000'000;
inline constexpr uint32_t APB2_HZ   = CPU_HZ; // USART0
inline constexpr uint32_t TIMER5_HZ = CPU_HZ; // APB1 = AHB / 2, у таймеров — удвоение

// RS485: USART0 TX PA9, RX PA10, DE и /RE модуля — PA15.
inline constexpr uint32_t DE_BIT = BIT(15);

// Приоритеты прерываний (4 бита, 0 — старший).
inline constexpr uint32_t PRIO_CYCLE  = 0; // начало цикла: передача кадра
inline constexpr uint32_t PRIO_UART   = 1; // байты ответов с засечкой времени, конец передачи
inline constexpr uint32_t PRIO_WORK   = 4; // PendSV: разбор ответов, траектории, следующий кадр
inline constexpr uint32_t PRIO_USB    = 6;
inline constexpr uint32_t PRIO_SYSTICK = 7;

// Тактирование, до всего остального (startup.cpp). false — кварц не запустился, ядро на IRC8M.
bool clock_init();
void init();
uint32_t millis();
inline uint32_t cycles() { return DWT->CYCCNT; }
void led(bool on);

} // namespace board
