// Встроенный осциллограф: запись до четырёх сигналов быстрого контура в ОЗУ
// с прореживанием. Настраивается и читается по Modbus (tools/servoctl.py scope).
#pragma once
#include "util.hpp"
#include <array>
#include <numeric>

namespace scope {

inline constexpr unsigned MAX_CHANNELS = 4;
inline constexpr unsigned BUF_SAMPLES  = 1024; // всего отсчётов int16 на все каналы

// Сигналы. Масштаб выбран так, чтобы рабочий диапазон помещался в int16.
enum Signal : uint8_t {
    none,
    iq,      // мА
    id,      // мА
    iq_ref,  // мА
    id_ref,  // мА
    pos_err, // 0,001° (насыщение ±32,7°)
    vel,     // 0,1 об/мин
    cmd_vel, // 0,1 об/мин
    w_ref,   // 0,1 об/мин
    vq,      // мВ
    vd,      // мВ
    vbus,    // 0,01 В
    ia,      // мА
    ib,      // мА
    enc_raw, // сырой код энкодера, 14 бит
    angle,   // исправленный угол, 1/65536 оборота
    step,    // шаги за период
    p_bus,   // 0,01 Вт, мощность из моста в шину (> 0 — торможение возвращает энергию)
    signal_count
};

enum class State : uint8_t { idle, armed, run, done };

// Условие запуска.
enum Trigger : uint8_t {
    now,       // сразу
    test,      // начало тестового хода
    step_edge, // первый импульс STEP
    trigger_count
};

} // namespace scope

struct Scope {
    Shared<scope::State> state{ scope::State::idle };
    Shared<uint16_t>     pos; // записано отсчётов
    uint16_t len   = 0;       // сколько записать (кратно числу каналов)
    uint16_t decim = 1;
    uint8_t  n_ch  = 0;
    uint8_t  trig  = scope::now;
    std::array<uint8_t, scope::MAX_CHANNELS> ch{};

    // Взвести запись. Каналы none пропускаются. false — нет ни одного канала.
    bool start(std::span<const uint8_t, scope::MAX_CHANNELS> channels, unsigned decimation, unsigned trigger);
    void stop();

    // Из быстрого контура.
    bool active() const
    {
        scope::State s = state;
        return s == scope::State::armed || s == scope::State::run;
    }
    void tick();

private:
    // Откуда брать канал: адрес величины float и множитель. Таблицу заполняет start() — быстрый
    // контур не разбирает номер сигнала на каждом отсчёте. src == nullptr — сигнал целый,
    // берётся по номеру (их три, и они редки).
    struct Tap {
        const float *src;
        float        scale;
    };
    std::array<Tap, scope::MAX_CHANNELS> taps_{};
    uint16_t cnt_       = 0;
    bool     prev_test_ = false;
};

extern Scope g_scope;
extern std::array<int16_t, scope::BUF_SAMPLES> g_scope_buf;
