// Калибровочный проход, исполняемый в быстром контуре:
//   1. замер сопротивления и индуктивности обеих обмоток (напряжением, без контура тока);
//   2. ожидание, пока фон запишет R и L в параметры и пересчитает регуляторы;
//   3. проход по точкам через 90° электрических вперёд (с определением направления
//      энкодера и числа пар полюсов) и назад.
// Таблицу коррекции из собранных точек строит фон (cal::build).
#pragma once
#include "angle.hpp"
#include "calib.hpp"

namespace cal {

enum class Status : uint8_t { idle, running, wait_rl, done, failed };

enum class Error : uint8_t {
    none,
    coil_a,    // обмотка A: обрыв, неверный знак тока или перепутаны выводы
    coil_b,
    mismatch,  // сопротивления обмоток различаются больше чем на 30 %
    no_motion, // вал не вращается
    points,    // не удалось определить число пар полюсов
    encoder,   // нет данных энкодера или нет магнита
    abort,     // прервано (авария, команда)
    build,     // таблица не строится: энкодер немонотонен
    save,      // ошибка записи во flash
    count
};

struct In {
    float    ia, ib, vbus;
    uint16_t enc_raw;
    bool     enc_ok;
};

struct Out {
    bool  brake        = false; // все плечи в ноль
    bool  current_mode = false; // true: контур тока с заданием id_ref; false: напряжение vd
    Angle theta{};              // электрический угол вектора
    float id_ref = 0.0f;
    float vd     = 0.0f;
};

// Объект живёт во второй области ОЗУ: она обнуляется при старте, поэтому у полей
// не должно быть ненулевых начальных значений.
class Run {
public:
    // --- результаты, читаются фоном ---
    Shared<Status>  status;
    Shared<Error>   error;
    Shared<uint8_t> progress; // 0..100
    std::array<float, 2> r, l; // по обмоткам: Ом, Гн
    uint16_t n_points;
    std::array<uint16_t, MAX_POINTS> fwd, back;

    void start(float i_cal, float f_ctl); // фон, мотор отключён
    void rl_ack();                        // фон: R и L учтены, можно продолжать
    void abort(Error e);
    Out  step(const In &in);              // быстрый контур

private:
    enum class Phase : uint8_t {
        r_ramp1, r_meas1, r_ramp2, r_meas2, r_back, l_hold, l_pulse, r_down,
        wait_rl,
        align, pre_back, fwd_move, fwd_settle, fwd_sample,
        overshoot, back_move, back_settle, back_sample, end,
    };

    struct State {
        Phase    phase;
        uint8_t  axis;
        float    dt, f_ctl, i_cal;
        uint32_t t;            // счётчик периодов внутри фазы
        float    vd, ki;
        float    acc_v, acc_i; // накопители усреднения
        float    v1, i1, v2, i2;
        uint32_t n_acc;
        unsigned nl, rep;      // замер индуктивности
        std::array<float, 20> li;
        float    id_ref;
        int32_t  pos, target;  // электрический угол, 1/65536 оборота
        int32_t  slew;
        int32_t  k;            // номер точки
        uint32_t settle, nsamp;
        uint16_t first_raw, last16;
        int32_t  sum_raw;
        int32_t  travel;       // пройдено по энкодеру, 1/65536 оборота
        uint32_t enc_bad;
    } s_;

    void     fail(Error e);
    void     next(Phase p);
    uint32_t ticks(float seconds) const { return static_cast<uint32_t>(seconds * s_.f_ctl); }
    void     i_ctrl(float target, float i, float vbus);
    bool     slew_to();
    bool     sample_enc(uint16_t raw, uint16_t &out16);
};

} // namespace cal

extern cal::Run g_calrun;
