// Карта регистров Modbus. Полное описание — doc/modbus_map.md (строится tools/gen_map).
#pragma once
#include "util.hpp"
#include <string_view>

namespace regs {

// Коды исключений Modbus.
enum class Err : uint8_t { ok = 0, function = 1, address = 2, value = 3, failure = 4, busy = 6 };

// ---- регистры хранения (функции 03, 06, 10) ----
inline constexpr uint16_t H_PARAMS      = 0x0000; // параметры: адрес = номер в params_def.hpp
inline constexpr uint16_t H_CMD         = 0x0100; // запись — команда (app::Command); чтение — итог последней
inline constexpr uint16_t H_SCOPE_CTL   = 0x0110; // запись 1 — взвести, 0 — остановить; чтение — состояние
inline constexpr uint16_t H_SCOPE_TRIG  = 0x0111;
inline constexpr uint16_t H_SCOPE_DECIM = 0x0112;
inline constexpr uint16_t H_SCOPE_CH    = 0x0113; // четыре регистра: номера сигналов

// ---- входные регистры (функция 04) ----
enum Input : uint16_t {
    i_status,     // слово состояния, биты st_*
    i_state,      // ctl::State
    i_faults,     // биты аварий
    i_reserved,
    i_pos_hi,     // фактическое положение, шаги входа, int32 (старшее слово первым)
    i_pos_lo,
    i_cmd_hi,     // заданное положение, шаги входа, int32
    i_cmd_lo,
    i_pos_err,    // 0,01°, со знаком
    i_speed,      // 0,1 об/мин, со знаком
    i_iq,         // мА, со знаком
    i_id,         // мА, со знаком
    i_iq_ref,     // мА, со знаком
    i_vbus,       // 0,01 В
    i_temp,       // 0,1 °C, со знаком
    i_enc_raw,    // сырой код энкодера, 14 бит
    i_angle,      // исправленный угол, 1/65536 оборота
    i_cpu_load,   // загрузка быстрого контура, 0,1 %
    i_i2t,        // тепловая модель, % от длительного тока в квадрате
    i_cal_stage,  // app::CalStage
    i_cal_progress, // %
    i_cal_error,  // cal::Error
    i_cal_nonlin, // нелинейность энкодера до коррекции, 0,01°
    i_cal_resid,  // разброс точек калибровки, 0,01°
    i_cal_hyst,   // гистерезис «вперёд-назад», 0,01°
    i_fw_version,
    i_param_count,
    i_enc_errors, // счётчик сбоев энкодера (младшие 16 бит)
    i_uptime,     // секунды (младшие 16 бит)
    i_scope_state,
    i_scope_count, // записано отсчётов
    i_scope_nch,   // число каналов записи
    i_tune_state,  // app::Tune
    i_tune_result, // измеренное ускорение на ампер, (об/с²)/А
    i_bus_frames,  // XRbus: годных кадров мастера (младшие 16 бит)
    i_bus_bad,     // XRbus: кадров с ошибкой CRC
    i_bus_period,  // XRbus: оценка цикла мастера, 0,1 мкс; 0 — не измерен
    i_bus_missed,  // XRbus: пропущенных кадров
    i_bus_isr,     // XRbus: самый долгий обработчик шины (TIM5, USART1) с прошлого чтения, 0,1 мкс; старшие 2 бита — какой
    i_cpu_end,     // наибольший конец расчёта быстрого контура от начала периода с прошлого чтения, 0,1 %
    i_cpu_body,    // наибольшая длительность самого расчёта быстрого контура с прошлого чтения, 0,1 % периода
    i_bus_clk,     // XRbus: уход часов узла от кварца мастера в последнем окне, 0,001 % (+ — спешат), int16
    i_hsi_trim,    // тонкая подстройка HSI (AFEC TRIMR1 hsi_trim, 0…31); старший байт — отклик на шаг, 0,01 %, int8
    i_tp_count,    // XRbus: счётчик защёлок по общей линии J3.3; чтение запоминает защёлку и гасит бит TP
    i_tp_pos_hi,   // XRbus: положение в момент спада линии, 1/2²⁰ оборота, int32, старшее слово
    i_tp_pos_lo,   //        младшее слово
    i_tp_time,     // XRbus: время спада от начала последнего кадра, 0,1 мкс
    i_count
};
inline constexpr uint16_t I_SCOPE_DATA = 0x1000; // отсчёты осциллографа, int16

// Биты слова состояния.
inline constexpr uint16_t ST_ENABLED    = 1u << 0; // запрошено включение (вход EN)
inline constexpr uint16_t ST_DRIVE_ON   = 1u << 1; // мотор под управлением
inline constexpr uint16_t ST_FAULT      = 1u << 2;
inline constexpr uint16_t ST_IN_POS     = 1u << 3;
inline constexpr uint16_t ST_CALIBRATED = 1u << 4;
inline constexpr uint16_t ST_I2T_LIMIT  = 1u << 5; // ток ограничен тепловой моделью
inline constexpr uint16_t ST_DIRTY      = 1u << 6; // есть несохранённые параметры
inline constexpr uint16_t ST_REBOOT     = 1u << 7; // изменён параметр, требующий перезагрузки
inline constexpr uint16_t ST_SERVICE    = 1u << 8; // сервисный режим (SWD включён)
inline constexpr uint16_t ST_TEST       = 1u << 9; // идёт тестовый ход
inline constexpr uint16_t ST_BUSY       = 1u << 10; // выполняется команда (сохранение, калибровка…)
inline constexpr uint16_t ST_BUS        = 1u << 11; // сборка «шина»: положения в 1/4096 оборота, Steps/rev не действует

Err read_holding(uint16_t addr, uint16_t &val);
Err write_holding(uint16_t addr, uint16_t val);
Err read_input(uint16_t addr, uint16_t &val);

// Описание входного регистра для документации.
struct InputDesc {
    std::string_view name, unit, text;
};
const InputDesc &input_desc(unsigned addr);

} // namespace regs
