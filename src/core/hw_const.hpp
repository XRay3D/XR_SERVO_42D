// Аппаратные константы платы MKS SERVO42D_485 V1.0, нужные и прошивке, и модели.
// Откуда числа — см. doc/research/hardware.md.
#pragma once
#include <cstdint>

namespace hw {
inline constexpr float ADC_FULL_SCALE = 4096.0f;
inline constexpr float ADC_VREF       = 3.3f;

// Шунт 0,05 Ом × усиление 6,65 = 0,3325 В/А; смещение — половина шкалы.
inline constexpr float SHUNT_V_PER_A = 0.05f * 6.65f;
inline constexpr float AMP_PER_LSB   = ADC_VREF / ADC_FULL_SCALE / SHUNT_V_PER_A;

// Знаки: выход усилителя растёт, когда ток течёт из вывода мотора в нижний ключ.
// Шунт обмотки A стоит в плече A+, обмотки B — в плече B−, отсюда разные знаки.
// НЕ ПРОВЕРЕНО НА ПЛАТЕ: первый пункт запуска на железе (doc/bringup.md).
inline constexpr float IA_SIGN = -1.0f;
inline constexpr float IB_SIGN = +1.0f;

// Делитель напряжения питания 15,4 кОм / 1 кОм.
inline constexpr float VBUS_DIVIDER = 16.4f;
inline constexpr float VBUS_PER_LSB = ADC_VREF / ADC_FULL_SCALE * VBUS_DIVIDER;
// Постоянная времени RC-цепи на входе измерения питания: (15,4 кОм ∥ 1 кОм) × 1 мкФ.
inline constexpr float VBUS_TAU_S = 0.94e-3f;

// Таймер ШИМ (TIM3) тактируется 32 МГц; режим центрированный: период = 2·AR тактов.
inline constexpr uint32_t PWM_TIM_HZ = 32'000'000u;

// Время, которое нижний ключ плеча с шунтом должен быть открыт вокруг вершины счётчика,
// чтобы усилитель установился и АЦП успел снять оба тока. Уточняется осциллографом.
inline constexpr float ADC_WINDOW_S = 4.5e-6f;

// Задержка от замера до середины действия нового напряжения, в периодах ШИМ:
// период на расчёт (новые скважности вступают в силу на следующей вершине) и полпериода
// до середины импульса.
inline constexpr float CTL_DELAY_PERIODS = 1.5f;

constexpr uint16_t pwm_ar_for_khz(unsigned khz) { return static_cast<uint16_t>(PWM_TIM_HZ / (2000u * khz)); }
} // namespace hw
