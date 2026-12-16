// Стенд: модель мотора + быстрый контур прошивки, шаг в шаг как на плате.
//
// Порядок событий на периоде ШИМ (вершина счётчика → следующая вершина):
//   вершина: АЦП снимает токи, читается энкодер; в регистры сравнения попадают значения,
//            рассчитанные на прошлом периоде; контур считает новые.
// Отсюда задержка в 1,5 периода между замером и серединой импульса с новым напряжением.
#pragma once
#include "core/ctl.hpp"
#include "core/xrbus.hpp"
#include "hal_host.hpp"
#include "motor_model.hpp"

struct Rig {
    Motor    m;
    unsigned pwm_ar   = 640;
    double   period   = 40e-6;
    unsigned substeps = 32;
    PwmDuty  duty_next{};
    double   vbus_meas = 23.5;   // после RC-цепи на входе АЦП (≈ 1 мс)
    bool     use_app   = false;  // раз в миллисекунду вызывать фон (app::poll)
    double   ms_acc    = 0.0;
    bool     parity_error = false; // подмешать ошибку чётности энкодера
    // Часы узла XRbus: тики xrbus::TICK_HZ, идут в bus_ratio раз быстрее модели (ошибка HSI).
    double   bus_ratio = 1.0;
    double   bus_ticks = 0.0;
    // Время узла через dt секунд модели от начала текущего периода.
    uint32_t bus_time(double dt = 0.0) const;
    // С подстройкой HSI (host::hsi_trim, отклик на шаг — host::hsi_step).
    double   clock_ratio() const { return bus_ratio * (1.0 + (host::hsi_trim - 16) * host::hsi_step); }

    // Стенд без фона: параметры — текущие g_par, конфигурация контура строится здесь.
    void init_bare();
    // Стенд с полным приложением (app::init / app::poll); flash — в памяти (host::flash).
    void init_app();

    // step_age — доля периода от последнего шага до замера (на плате её даёт TIM5).
    void tick(int32_t step_delta = 0, float step_age = 0.0f);
    void run(double seconds);
    // Крутить, пока условие не выполнится; false — не дождались за timeout секунд.
    template <typename F>
    bool run_until(F &&done, double timeout)
    {
        for (long n = static_cast<long>(timeout / period); n > 0; n--) {
            tick();
            if (done())
                return true;
        }
        return false;
    }

    // Записать в g_enc_lut идеальную таблицу для энкодера модели (вместо калибровки).
    void ideal_lut();

private:
    void       common(unsigned ar);
    ctl::Cfg   cfg_{};
};

// Генератор шагов «как ЧПУ»: трапеция скорости, целые шаги по периодам контура; шаг —
// когда положение проходит середину между целыми, время последнего — в age.
struct StepGen {
    double pos = 0.0, vel = 0.0; // шаги, шаги/с
    double target = 0.0;
    double v_max = 0.0, acc = 0.0;
    long   emitted = 0;
    float  age = 0.0f; // доля периода от последнего выданного шага до конца периода

    void    move(double steps, double v_max_, double acc_);
    int32_t tick(double dt);
    bool    done() const;
};
