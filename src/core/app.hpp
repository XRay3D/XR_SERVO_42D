// Фоновая часть прошивки: загрузка настроек, пересчёт коэффициентов, логика входа EN,
// калибровка, выход аварии, команды с Modbus и экрана.
#pragma once
#include "calrun.hpp"

namespace app {

// Команды (регистр Modbus CMD и пункты меню).
enum Command : uint8_t {
    cmd_none,
    cmd_save,        // сохранить параметры во flash
    cmd_defaults,    // значения по умолчанию (без сохранения)
    cmd_calibrate,   // калибровка энкодера и замер R, L
    cmd_clear_fault,
    cmd_reboot,      // перезапуск прошивки (через загрузчик, без сброса)
    cmd_service,     // включить SWD сейчас (до выключения питания; MENU и NEXT не работают)
    cmd_jog_pos,
    cmd_jog_neg,
    cmd_test_move,
    cmd_stop,        // остановить тест или калибровку
    cmd_erase_cal,   // стереть таблицу калибровки
    cmd_tune,        // измерить инерцию нагрузки, потокосцепление и фиксирующий момент мотора
    cmd_bootloader,  // перейти в загрузчик и ждать обновления прошивки по RS485
    cmd_count
};

enum class Result : uint8_t { ok, bad, busy, fail };

// Итог последней команды, выполняемой не мгновенно (сохранение, калибровка, перезагрузка).
enum class Last : uint8_t { ok, in_progress, failed };

// Ход команды Tune.
enum class Tune : uint8_t { none, running, ok, failed };

// Этап калибровки для экрана и Modbus.
enum class CalStage : uint8_t { none, running, ok, failed };

struct Status {
    CalStage   cal_stage = CalStage::none;
    cal::Error cal_error = cal::Error::none;
    uint16_t   cal_nonlin = 0, cal_resid = 0, cal_hyst = 0; // 0,01°: из последней калибровки или из flash
    bool  params_valid  = false; // при старте параметры прочитаны из flash
    bool  dirty         = false; // есть несохранённые изменения параметров
    bool  reboot_needed = false; // изменён параметр, действующий после перезагрузки
    bool  enabled       = false; // запрос включения (вход EN или тест)
    bool  busy          = false; // выполняется отложенная команда
    Tune  tune          = Tune::none;
    float temp_c        = 25.0f;
};

extern Status g_status;

// Загрузить настройки, подготовить контур. Возвращает период таймера ШИМ (регистр AR).
uint16_t init();
// Один проход фона.
void poll();
// Выполнить команду. ok — принята (длительные команды исполняются в poll()).
Result command(unsigned cmd);
Last   last_result();

} // namespace app
