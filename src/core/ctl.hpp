// Быстрый контур привода: автомат состояний, наблюдатель положения, контуры положения,
// скорости и тока, защиты, тестовый генератор движения.
//
// Вызывается из прерывания раз в период ШИМ в три приёма — между ними идут байты обмена
// с энкодером по SPI, и ждать их вхолостую не приходится:
//   fast_begin()   — сразу после замера токов: питание, токи, защиты;
//   fast_command() — задание положения на период (от угла не зависит);
//   fast_end()     — когда угол получен; возвращает регистры сравнения ШИМ.
// Фон общается с контуром через запросы (req_*) и читает состояние.
#pragma once
#include "cmd_filter.hpp"
#include "foc.hpp"

namespace ctl {

enum class State : uint8_t {
    init,  // замер смещений усилителей тока
    off,   // мотор отключён: свободен либо заторможен
    run,   // серворежим
    open,  // разомкнутый микрошаг
    cal,   // калибровка
    fault, // авария: мост в тормозе
};

// Биты аварий.
namespace flt {
inline constexpr uint32_t OVERCURRENT = 1u << 0;
inline constexpr uint32_t OVERVOLT    = 1u << 1;
inline constexpr uint32_t UNDERVOLT   = 1u << 2;
inline constexpr uint32_t ENC_MAGNET  = 1u << 3; // энкодер не видит магнит
inline constexpr uint32_t ENC_COMM    = 1u << 4; // ошибки чётности подряд
inline constexpr uint32_t FOLLOW      = 1u << 5; // ошибка слежения
inline constexpr uint32_t OVERTEMP    = 1u << 6;
inline constexpr uint32_t ADC_OFFSET  = 1u << 7; // смещение усилителя тока вне допуска
inline constexpr uint32_t OVERRUN     = 1u << 8; // быстрый контур не уложился в период
inline constexpr uint32_t WATCHDOG    = 1u << 9; // предыдущий сброс — от сторожевого таймера
inline constexpr uint32_t BUS_LOST    = 1u << 10; // XRbus: мотор вёл шину, а кадры перестали приходить
inline constexpr uint32_t LINE        = 1u << 11; // XRbus: общая линия J3.3 в «0» дольше 1 мс — авария другого узла
inline constexpr unsigned COUNT       = 12;
inline constexpr uint32_t ALL         = (1u << COUNT) - 1;
} // namespace flt

enum class Test : uint8_t { off, jog, move, ident, cog, ret };
// ret — ход на Ctl::ret_steps шагов и остановка (возврат вала после Tune); итог — в Ctl::ident.
enum class TestReq : uint8_t { none, jog_pos, jog_neg, move, stop, ident, cog, ret };

// Ход измерения, запрошенного через TestReq::ident (инерция и потокосцепление) либо
// TestReq::cog (фиксирующий момент). Команда Tune выполняет их по очереди (app.cpp).
// Ток измерения инерции (Tune), доля Imax: начальный и наибольший. Если вал при начальном
// не разгоняется, Tune повторяет замер с вдвое большим током, до наибольшего. Постоянная
// нагрузка (трение, вес) измерению не мешает: сравниваются два участка с разным током, и она
// вычитается; нужно только, чтобы ток толчка её превышал. При повторе второй участок идёт не
// без тока, а на половине тока толчка: трение оси уже известно как большое (прошлый ток её не
// сдвинул), без тока вал встал бы за миллисекунды и на прямую не хватило бы отсчётов.
inline constexpr float IDENT_I_FRAC     = 0.15f;
inline constexpr float IDENT_I_FRAC_MAX = 0.6f;

enum class Ident : uint8_t { none, running, done, failed };

// Коэффициенты, рассчитанные фоном из параметров (Ctl::build_cfg).
struct Cfg {
    float  f_ctl, dt;
    float  pwm_ar; // период таймера ШИМ, отсчёты
    float  d_max;  // наибольшая скважность плеча
    // То же в единицах модулятора (PwmMod): множитель «доля питания → единицы», половина
    // периода и наибольшая скважность.
    float   pwm_scale;
    int32_t pwm_mid, pwm_top;
    FocCfg foc;

    float pos_kp;    // 1/с
    float vel_kp;    // А/(об/с)
    float vel_ki_dt; // А/(об/с) за период
    float vel_ff;    // доля
    float acc_ff;    // А/(об/с²)
    float accel_a;   // ускорение на ампер тока q, (об/с²)/А
    float vbus_lead; // постоянная времени цепи измерения питания, в периодах

    // Компенсация фиксирующего (зубцового) момента: ток q = cog_amp·sin(4·θэл + cog_phase).
    float cog_amp;   // А; 0 — выключена
    Angle cog_phase;
    float cog_lead;  // об/с → упреждение фазы 4·θэл на задержку контура тока, обороты
    float cog_fade;  // 1/(об/с): на этой скорости компенсация плавно сходит на нет
    float cog_kw;    // измерение: (об/с)² → ток, которым мотор дал бы такой же разгон за период гармоники
    float   cog_vel, cog_acc; // ход измерения: шаги/с, шаги/с²
    int32_t cog_dist;         // шаги

    float obs_kp;    // наблюдатель: доля ошибки в угол за период
    float obs_ki_q;  // наблюдатель: ошибка Q32 → приращение скорости, об/с
    float w_max;     // предел оценки скорости, об/с
    float w_e_scale; // об/с → электрические рад/с
    float delay_turns; // об/с → упреждение электрического угла, обороты
    // Отставание оси потока от положения ротора (потери в стали): постоянная часть по ходу
    // вращения (lag_max, электрические обороты; набирается линейно до скорости LAG_W0) и часть,
    // растущая со скоростью (lag_dly, электрические обороты на об/с).
    float lag_max, lag_k, lag_dly;

    float    i_max, i_cont, i2t_alpha, i_open;
    float    d2_alpha;    // фильтр средней мощности рекуперации (нагрев D2)
    float    regen_v_inv; // 1/ширина зоны, в которой тормозящий ток снижается до нуля, 1/В
    float    oc_trip, ov_limit, uv_limit, ov_soft;
    float    err_limit; // обороты; 0 — выключено
    uint32_t err_ticks, uv_ticks, init_settle;
    float    inpos_win; // обороты

    uint32_t pole_pairs;
    uint32_t steps_rev;
    uint16_t smooth_n1, smooth_n2;
    int8_t   dir_sign;
    bool     off_brake, mode_open;

    float   test_vel, test_acc; // шаги/с, шаги/с²
    int32_t test_dist;          // шаги
    uint32_t test_pause;        // пауза между ходами «туда-обратно», периоды контура
};

// Следящий наблюдатель второго порядка: положение = rev + th, скорость w.
struct Observer {
    Angle   th{};
    int32_t rev = 0;
    float   w   = 0.0f; // об/с

    constexpr void snap(Angle meas)
    {
        th  = meas;
        rev = 0;
        w   = 0.0f;
    }

    // Прогноз на период вперёд по скорости и, если измерение годно, поправка по нему.
    // dw_ff — ожидаемое приращение скорости за период (из ускорения задания): без него
    // оценка скорости отстаёт на 2/wn секунд ускорения, и контур положения держит
    // постоянную ошибку на разгоне.
    constexpr void update(const Cfg &c, bool valid, Angle meas, float dw_ff)
    {
        w += dw_ff;
        Angle next = th + Angle::from_turns(w * c.dt);
        if (valid) {
            const auto e = static_cast<float>((meas - next).as_signed());
            next += Angle{ static_cast<uint32_t>(static_cast<int32_t>(e * c.obs_kp)) };
            w = std::clamp(w + e * c.obs_ki_q, -c.w_max, c.w_max);
        }
        // Счёт оборотов: шаг за период много меньше пол-оборота.
        const int32_t d = (next - th).as_signed();
        if (d > 0 && next.q < th.q)
            rev++;
        else if (d < 0 && next.q > th.q)
            rev--;
        th = next;
    }
};

// Тестовый генератор: выдаёт шаги за период — то же, что дал бы вход STEP/DIR.
struct TestGen {
    Shared<Test> mode{ Test::off };
    bool     stop = false;
    int8_t   dir  = 1;
    float    v = 0.0f, frac = 0.0f; // шаги/с, доля шага
    int32_t  remain = 0;
    uint32_t pause  = 0;
    float    vel_lim = 0.0f, acc_lim = 0.0f; // шаги/с, шаги/с²
    float    dec_lim = 0.0f;                 // замедление для расчёта начала торможения, шаги/с²
    int32_t  dist    = 0;                    // длина хода «туда-обратно», шаги
    uint8_t  passes  = 0;                    // сколько ходов осталось; 0 — без конца
    uint32_t pause_len = 0;                  // пауза после каждого хода, периоды контура
    int8_t   dir0 = 1;                       // направление первого хода
    int32_t  pos  = 0;                       // шаги от начала по направлению первого хода

    void off() { mode = Test::off; }
    // pause_ — пауза после каждого хода, first — перед первым (периоды контура).
    void start(Test m, int8_t dir_, float vel, float acc, float dec, int32_t dist_, uint8_t passes_,
               uint32_t pause_, uint32_t first = 0)
    {
        v = frac = 0.0f;
        stop    = false;
        dir     = dir_;
        vel_lim = vel;
        acc_lim = acc;
        dec_lim = dec > 0.0f && dec < acc ? dec : acc;
        dist = remain = dist_;
        dir0    = dir_;
        pos     = 0;
        passes  = passes_;
        pause   = first;
        pause_len = pause_;
        mode    = m;
    }
    // limited — в какую сторону ток q в прошлом периоде был в пределе (Ctl::iq_limited_);
    // w_act — скорость мотора, шаги/с; dec — замедление (Ctl::test_dec).
    // Вращение и ходы туда-обратно берут скорость, ускорение, длину и паузу из c на каждом
    // периоде: правка Test vel, Test acc, Test dist, Test pause действует сразу, без
    // перезапуска хода. Ход «туда» идёт до Test dist от начала, «обратно» — к началу.
    int32_t tick(const Cfg &c, TestReq rq, int limited, float w_act, float dec);
};

struct Position {
    int32_t actual, cmd; // шаги входа STEP/DIR со знаком входа
};

} // namespace ctl

struct Ctl {
    using State = ctl::State;

    // ---- состояние, читается фоном ----
    Shared<State>    state{ State::init };
    Shared<uint32_t> faults;
    Shared<uint32_t> ticks; // счётчик периодов
    bool calibrated = false; // таблица коррекции загружена
    bool in_pos = false, i2t_limit = false;

    Vec2     i{};              // токи обмоток, А
    float    vbus = 0.0f;      // В
    float    off_a = ADC_MID, off_b = ADC_MID; // смещения АЦП, отсчёты
    float    id_ref = 0.0f, iq_ref = 0.0f;
    float    pos_err = 0.0f;   // обороты
    float    w_ref   = 0.0f;   // об/с
    float    i2t     = 0.0f;   // отфильтрованный квадрат тока, А²
    float    p_bus     = 0.0f; // мощность из моста в шину, Вт (> 0 — возврат)
    float    regen_avg = 0.0f; // средняя мощность в защитный диод шины D2, Вт
    uint16_t enc_raw = 0;
    uint32_t enc_errors = 0;
    int32_t  step_delta = 0;

    ctl::Observer obs;
    CurrentLoop   foc;
    CmdFilter     cmdf;
    PwmMod        mod;
    ctl::TestGen  test;

    // ---- запросы от фона ----
    Shared<bool>         req_enable; // уровень: мотор должен быть включён
    Shared<bool>         req_brake;  // уровень: в состоянии off держать мост в тормозе
    Shared<bool>         req_cal;    // однократно: начать калибровку (g_calrun.start уже вызван)
    Shared<uint32_t>     req_clear;  // биты аварий к сбросу
    Shared<uint32_t>     req_fault;  // биты аварий к установке
    Shared<ctl::TestReq> req_test;
    // Замедление, с которым тестовый ход рассчитывает начало торможения, шаги/с²; 0 — как
    // Test acc. Считает request_test() перед запросом хода.
    Shared<float>        test_dec;
    // То же, если всплеск в диод шины D2 недоступен (диод нагрет), и сколько энергии уходит в
    // него за остановку с замедлением test_dec, Дж. Из них каждый ход берёт своё замедление.
    Shared<float>        test_dec_slow, test_heat;

    // Итоги измерений. Ускорение на ампер тока q, (об/с²)/А; ток компенсации
    // фиксирующего момента ident_cog.a·sin(4·θэл) + ident_cog.b·cos(4·θэл), А.
    Shared<ctl::Ident> ident{ ctl::Ident::none };
    float              ident_accel_per_amp = 0.0f;
    float              ident_flux = 0.0f; // потокосцепление, В·с на электрический рад/с
    // Ток измерения инерции, доля Imax (задаёт фон перед запросом), и признак, что вал при нём
    // не разогнался (трение или нагрузка собранной оси) — тогда Tune повторяет с большим током.
    float              ident_frac  = ctl::IDENT_I_FRAC;
    bool               ident_stuck = false;
    // Ход для TestReq::ret, шаги входа со знаком (без Dir invert: в осях мотора). Задаёт фон.
    int32_t            ret_steps = 0;
    Vec2               ident_cog{};

    // pwm_ar — действующий период таймера ШИМ (частота меняется только при перезагрузке).
    void init(uint16_t pwm_ar);
    // Рассчитать коэффициенты из параметров (фон).
    void build_cfg(ctl::Cfg &c) const;
    // Применить конфигурацию; объект должен жить, пока не применена следующая.
    // false — изменился тракт задания, а мотор включён: не применено.
    bool apply_cfg(const ctl::Cfg &c);
    const ctl::Cfg &cfg() const { return *cfg_.get(); }
    // Запросить тестовый ход (фон): перед запросом рассчитывает замедление, которое мотор
    // осилит без возврата энергии в шину, чтобы ход не проскочил цель.
    void request_test(ctl::TestReq rq);
    // Замедление со скорости Test vel, которое допускают напряжение питания и рассеивание
    // энергии в обмотках, шаги/с² (не больше Test acc).
    void plan_test_dec(const ctl::Cfg &c);

    // АЦП: сырые отсчёты токов и напряжения питания; step_delta — шаги за период.
    // XRbus: время узла (тики xrbus::TICK_HZ) на момент замера; ставит драйвер до fast_begin().
    uint32_t bus_now = 0;
    // Фактическое положение в единицах шины: 1/2²⁰ оборота, со знаком Dir invert.
    int32_t pos_bus() const;
    // step_age — доля периода от последнего фронта STEP до замера (смысл есть при step_delta ≠ 0).
    void fast_begin(uint16_t adc_ia, uint16_t adc_ib, uint16_t adc_vbus, int32_t step_delta, float step_age = 0.0f);
    // Задание на период: шаги со входа и от тестового генератора, сглаживание.
    void fast_command();
    // enc_raw — 14 бит; parity_ok — чётность сошлась; no_mag — флаг «нет магнита».
    PwmDuty fast_end(uint16_t enc_raw, bool parity_ok, bool no_mag);

    ctl::Position position() const; // фон

    bool drive_on() const
    {
        State s = state;
        return s == State::run || s == State::open || s == State::cal;
    }

    static constexpr float ADC_MID = 2048.0f;

private:
    Shared<const ctl::Cfg *> cfg_{ nullptr };
    uint16_t pwm_ar_ = 640;

    PiSat    pi_w_;         // регулятор скорости, выход — ток q, А
    float    want_f_ = 0.0f; // запрос регулятора скорости, сглаженный (WANT_TAU_S), А
    int8_t   iq_limited_ = 0;   // ток q в прошлом периоде в пределе: знак — сторона, 2 — предел по току
    float leg_dec_ = 0.0f, leg_src_ = 0.0f; // замедление идущего тестового хода и test_dec, из которого оно взято
    uint32_t err_cnt_ = 0, uv_cnt_ = 0, oc_cnt_ = 0, mag_cnt_ = 0, par_cnt_ = 0;
    uint32_t init_cnt_ = 0;
    float    init_sa_ = 0.0f, init_sb_ = 0.0f;
    float    open_i_ = 0.0f;
    bool     resync_ = false; // следующий период: задание — в текущее положение
    bool     ret_run_ = false; // идёт ход TestReq::ret
    float      step_age_ = 0.0f; // доля периода от последнего фронта STEP до замера
    int32_t    bus_rem_  = 0;    // XRbus: остаток задания мельче 1/sub шага, 1/256 шага
    StepInterp step_in_;         // шаги со входа, достроенные по времени
    int32_t    test_sub_ = 0;    // дробная часть шага тестового генератора, выданная в задание, 1/sub шага
    float    vbus_raw_ = 0.0f, vbus_slope_ = 0.0f;
    // Прямая w(t) по отсчётам: наклон — ускорение; заодно средний ток. Она же — прямая y(x).
    struct Fit {
        float    st, sw, stt, stw, si;
        uint32_t n;
        constexpr void  add(float t, float w, float i) { st += t; sw += w; stt += t * t; stw += t * w; si += i; n++; }
        constexpr float slope() const
        {
            const float nn = static_cast<float>(n), d = nn * stt - st * st;
            return d > 0.0f ? (nn * stw - st * sw) / d : 0.0f;
        }
        constexpr float mean_i() const { return n ? si / static_cast<float>(n) : 0.0f; }
        // Центрированные суммы: Σ(t − t̄)² и Σ(t − t̄)(w − w̄) — чтобы сложить наклоны двух участков.
        constexpr float sxx() const { return n ? stt - st * st / static_cast<float>(n) : 0.0f; }
        constexpr float sxy() const { return n ? stw - st * sw / static_cast<float>(n) : 0.0f; }
    };
    // Участок замера Tune: скорость по времени вместе с путём W = ∫w dt. Модель участка —
    // dw/dt = α − b·w (b — рост трения со скоростью, общий для участков), то есть
    // w = c + α·t − b·W: α и b находятся по обоим участкам сразу (ident_solve_).
    struct FitV {
        Fit   f;
        float sW, stW, sWW, sWw;
        constexpr void add(float t, float w, float i, float W)
        {
            f.add(t, w, i);
            sW += W; stW += t * W; sWW += W * W; sWw += W * w;
        }
        // Центрированные суммы и остатки W и w после вычета прямой по t.
        struct Red {
            float stt, stw, stW, rWW, rWw;
        };
        constexpr Red reduce() const
        {
            const float n = static_cast<float>(f.n);
            if (f.n == 0)
                return {};
            const float stt = f.stt - f.st * f.st / n, stw = f.stw - f.st * f.sw / n, sTW = stW - f.st * sW / n;
            if (!(stt > 0.0f))
                return {};
            return { stt, stw, sTW, sWW - sW * sW / n - sTW * sTW / stt, sWw - sW * f.sw / n - sTW * stw / stt };
        }
    };
    struct {
        uint8_t  phase;
        uint32_t t;            // периодов в текущей фазе
        uint32_t push;         // длительность толчка, периоды
        float    w0, wp;       // скорость в начале и в конце толчка
        FitV     a, b;         // толчок током и выбег (без тока либо на половинном токе)
        Fit      e, f;         // те же участки: напряжение q от скорости (наклон — потокосцепление)
        float    W;            // путь от начала толчка, обороты
        FitV::Red ra, rb;      // промежуточные итоги участков (считаются по одному за период)
    } id_{};
    struct {
        Angle   phi;       // 4·θэл на прошлом периоде
        float   travel;    // пройдено с начала хода, периоды фиксирующего момента
        float   s, c, tot; // суммы для синусной и косинусной составляющих, вес
        Vec2    res;       // итог прошлого хода
        Vec2    est;       // оценка по первой паре ходов; с ней идёт вторая пара
        uint8_t pass;
        bool    active, collect, have_est;
    } cog_{};

    void    sync_command();
    void    fault_enter(uint32_t bits);
    void    drive_stop();
    void    drive_start(State s);
    PwmDuty brake();
    PwmDuty output(const ctl::Cfg &c, Vec2 v);
    PwmDuty run_step(const ctl::Cfg &c, bool servo);
    float   ident_step(const ctl::Cfg &c);
    void    cog_step(const ctl::Cfg &c, Angle th_e);
    PwmDuty off_free(const ctl::Cfg &c);
    PwmDuty cal_step(const ctl::Cfg &c, bool enc_ok);
};

extern Ctl g_ctl;
