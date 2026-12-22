#include "app.hpp"
#include "xrbus.hpp"
#include "ctl.hpp"
#include "enc_lut.hpp"
#include "hal/hal.hpp"
#include "hw_const.hpp"
#include "modbus.hpp"
#include "params.hpp"
#include "storage.hpp"
#include "ui.hpp"

namespace app {

Status g_status;

namespace {

// Команды, для которых мост должен стоять в тормозе (запись во flash останавливает ядро,
// калибровка сама управляет мотором). Исполняются в несколько проходов фона.
enum class Job : uint8_t { none, save, defaults, calibrate, erase_cal, reboot, bootloader };

Job      s_job = Job::none;
uint8_t  s_phase;
uint32_t s_t0, s_tick0;
Last     s_last = Last::ok;
bool     s_hold; // фон держит мотор отключённым

// Перед калибровкой ток обмоток должен пробыть ниже CAL_QUIET_A столько вызовов фона подряд
// (фон вызывается раз в миллисекунду); ждём не дольше CAL_QUIET_TIMEOUT_MS.
constexpr float    CAL_QUIET_A          = 0.05f;
constexpr uint8_t  CAL_QUIET_MS         = 20;
constexpr uint32_t CAL_QUIET_TIMEOUT_MS = 3000;
uint8_t  s_quiet;

std::array<ctl::Cfg, 2> s_cfg;
unsigned s_cfg_idx;
uint32_t s_gen_cfg;   // поколение параметров, для которого построена конфигурация
uint32_t s_gen_saved; // поколение, совпадающее с содержимым flash
std::array<uint16_t, P_COUNT> s_boot_par; // значения на момент старта

bool     s_en_prev;
bool     s_bus_want; // XRbus: прошлое «вход EN и бит ENA» — по подъёму сбрасываются аварии
// Команда Tune: 0 — нет; 1 — идёт измерение инерции (4 — повтор с большим током); 2 — его итог записан, следующим проходом
// запросить измерение фиксирующего момента (уже с новыми коэффициентами контура); 3 — оно идёт;
// 5 — вал возвращается в исходную точку.
uint8_t  s_tune;
int32_t  s_tune_pos0; // положение вала перед Tune, шаги входа
bool     s_tune_ok;   // итог измерений — на время возврата вала
uint32_t s_t_slow;
storage::CalData s_cal; // 520 байт — не на стеке

bool refresh_cfg()
{
    const uint32_t gen = g_par_gen;
    ctl::Cfg      &c   = s_cfg[s_cfg_idx ^ 1];
    g_ctl.build_cfg(c);
    if (!g_ctl.apply_cfg(c))
        return false; // мотор включён, а изменился тракт задания: повторим позже
    s_cfg_idx ^= 1;
    s_gen_cfg = gen;
    // Идущий ход берёт новые скорость и ускорение сразу (TestGen::tick); тормозной путь — тоже.
    if (const ctl::Test m = g_ctl.test.mode; m == ctl::Test::move || m == ctl::Test::jog)
        g_ctl.plan_test_dec(c);
    hal::stepdir_config(g_par[P_STEP_EDGE] != 0, g_par[P_STEP_FILT]);

    g_status.reboot_needed = false;
    for (unsigned i = 0; i < P_COUNT; i++)
        if ((G_PARAM_DESC[i].flags & PF_REBOOT) && g_par[i] != s_boot_par[i])
            g_status.reboot_needed = true;
    return true;
}

void job_finish(bool ok)
{
    s_job  = Job::none;
    s_hold = false;
    g_ctl.req_brake = false;
    s_last = ok ? Last::ok : Last::failed;
}

void cal_finish(cal::Error e)
{
    g_status.cal_error = e;
    g_status.cal_stage = e == cal::Error::none ? CalStage::ok : CalStage::failed;
    job_finish(e == cal::Error::none);
}

// Прошло ли достаточно периодов быстрого контура, чтобы запрос «тормоз» точно исполнился.
bool bridge_braked()
{
    const ctl::State st = g_ctl.state;
    return (st == ctl::State::off || st == ctl::State::fault) && g_ctl.ticks - s_tick0 >= 3;
}

void run_job()
{
    const uint32_t now = hal::millis();
    switch (s_phase) {
    case 0: // отключить мотор, мост в тормоз
        s_hold          = true;
        g_ctl.req_enable = false;
        g_ctl.req_brake  = true;
        s_tick0 = g_ctl.ticks;
        s_t0    = now;
        s_quiet = 0;
        s_phase = 1;
        return;
    case 1:
        if (!bridge_braked()) {
            if (now - s_t0 > 500)
                s_job == Job::calibrate ? cal_finish(cal::Error::abort) : job_finish(false);
            return;
        }
        break;
    default:
        break;
    }

    switch (s_job) {
    case Job::save:
        if (storage::save_params()) {
            s_gen_saved = g_par_gen;
            job_finish(true);
        } else {
            job_finish(false);
        }
        break;

    case Job::defaults:
        params::set_defaults();
        job_finish(true);
        break;

    case Job::erase_cal: {
        const bool ok = storage::erase_cal();
        g_ctl.calibrated = false;
        {
            hal::IrqLock lock;
            g_enc_lut.identity();
        }
        g_status.cal_stage = CalStage::none;
        job_finish(ok);
        break;
    }

    case Job::reboot:
    case Job::bootloader:
        // Сначала уходит ответ на команду, затем — переход (на плате при успехе не возвращается).
        if (now - s_t0 < 30 || hal::uart_tx_busy())
            break;
        job_finish(hal::enter_boot(s_job == Job::bootloader, modbus::address()));
        break;

    case Job::calibrate:
        if (s_phase == 1) {
            if (g_ctl.state != ctl::State::off) { // авария: калибровать нельзя
                cal_finish(cal::Error::abort);
                break;
            }
            // Мотор мог быть включён до самой команды. В замкнутых обмотках ток спадает с
            // постоянной времени L/R (миллисекунды), а пока вал не встал, его наводит ещё и
            // ЭДС вращения. Калибровка начинается с проверки обмоток по току и остаток
            // принимает за обрыв или неверный знак — поэтому ждём, пока ток не исчезнет.
            // Не дождались — начинаем всё равно: что не так, скажет сама проверка.
            if (std::fabs(g_ctl.i.a) < CAL_QUIET_A && std::fabs(g_ctl.i.b) < CAL_QUIET_A)
                s_quiet++;
            else
                s_quiet = 0;
            if (s_quiet < CAL_QUIET_MS && now - s_t0 < CAL_QUIET_TIMEOUT_MS)
                break;
            const ctl::Cfg &c = g_ctl.cfg();
            g_calrun.start(c.i_open, c.f_ctl);
            g_ctl.req_cal = true;
            s_phase = 2;
            break;
        }
        if (s_phase == 2) {
            switch (g_calrun.status.get()) {
            case cal::Status::wait_rl: {
                // Измеренные R и L — в параметры; регулятор тока пересчитывается до прохода по точкам.
                const float r = 0.5f * (g_calrun.r[0] + g_calrun.r[1]);
                const float l = 0.5f * (g_calrun.l[0] + g_calrun.l[1]);
                const auto &dr = G_PARAM_DESC[P_R_MOHM];
                const auto &dl = G_PARAM_DESC[P_L_10UH];
                params::set(P_R_MOHM, std::clamp<int32_t>(sat_round<int32_t>(r * 1e3f), dr.min, dr.max), false);
                params::set(P_L_10UH, std::clamp<int32_t>(sat_round<int32_t>(l * 1e5f), dl.min, dl.max), false);
                refresh_cfg();
                g_calrun.rl_ack();
                break;
            }
            case cal::Status::failed:
                cal_finish(g_calrun.error);
                break;
            case cal::Status::done:
                g_ctl.req_brake = true;
                s_tick0 = g_ctl.ticks;
                s_phase = 3;
                break;
            default:
                break;
            }
            break;
        }
        // Фаза 3: мост в тормозе — строим таблицу и пишем во flash.
        if (!bridge_braked())
            break;
        if (!cal::build(std::span(g_calrun.fwd).first(g_calrun.n_points),
                        std::span(g_calrun.back).first(g_calrun.n_points), s_cal)) {
            cal_finish(cal::Error::build);
            break;
        }
        {
            hal::IrqLock lock;
            g_enc_lut.t = s_cal.lut;
        }
        params::set(P_POLE_PAIRS, s_cal.pole_pairs, false);
        refresh_cfg();
        g_ctl.calibrated     = true;
        g_status.cal_nonlin = s_cal.nonlin_cdeg;
        g_status.cal_resid  = s_cal.resid_cdeg;
        g_status.cal_hyst   = s_cal.hyst_cdeg;
        // Вместе с таблицей сохраняются параметры: число пар полюсов, R и L должны ей соответствовать.
        if (storage::save_cal(s_cal) && storage::save_params()) {
            s_gen_saved = g_par_gen;
            cal_finish(cal::Error::none);
        } else {
            cal_finish(cal::Error::save);
        }
        break;

    default:
        job_finish(false);
        break;
    }
}

Result start_job(Job j)
{
    if (s_job != Job::none)
        return Result::busy;
    // На ходу мотор не отключаем: сначала остановить ось.
    if (g_ctl.drive_on() && (g_ctl.cmdf.moving() || g_ctl.test.mode != ctl::Test::off))
        return Result::busy;
    s_job   = j;
    s_phase = 0;
    s_last  = Last::in_progress;
    if (j == Job::calibrate) {
        g_status.cal_stage = CalStage::running;
        g_status.cal_error = cal::Error::none;
    }
    return Result::ok;
}

Result start_test(ctl::TestReq rq)
{
    const ctl::State st = g_ctl.state;
    if (s_job != Job::none || s_tune || g_ctl.test.mode != ctl::Test::off)
        return Result::busy;
    if (st != ctl::State::run && !(st == ctl::State::open && rq != ctl::TestReq::ident))
        return Result::busy; // мотор не включён (вход EN, авария, нет калибровки)
    g_ctl.ident_frac = ctl::IDENT_I_FRAC;
    g_ctl.request_test(rq);
    if (rq == ctl::TestReq::ident) {
        s_tune        = 1;
        s_tune_pos0   = g_ctl.position().actual;
        g_status.tune = Tune::running;
    }
    return Result::ok;
}

void tune_finish(bool ok)
{
    s_tune        = 0;
    g_status.tune = ok ? Tune::ok : Tune::failed;
}

// Конец измерений Tune: вал — обратно туда, где стоял до команды. Толчок всегда идёт в одну
// сторону (около оборота), и без возврата повторные Tune уводили ось к концу хода
// (22.12.2026: оси с винтами упёрлись в края после десятка запусков).
void tune_end(bool ok)
{
    if (g_ctl.state != ctl::State::run) {
        tune_finish(ok);
        return;
    }
    s_tune_ok       = ok;
    g_ctl.ret_steps = (s_tune_pos0 - g_ctl.position().actual) * (g_par[P_DIR_INV] ? -1 : 1);
    g_ctl.request_test(ctl::TestReq::ret);
    s_tune = 5;
}

// Команда Tune: два измерения подряд, итоги — в параметры. Между ними проходит не меньше
// одного прохода фона: refresh_cfg() успевает применить измеренную инерцию.
void tune_task()
{
    const auto set = [](Par id, float v) {
        const auto &d = G_PARAM_DESC[id];
        params::set(id, std::clamp<int32_t>(sat_round<int32_t>(v), d.min, d.max), false);
    };
    const ctl::Ident id = g_ctl.ident;
    if (id == ctl::Ident::done || id == ctl::Ident::failed)
        g_ctl.ident = ctl::Ident::none;

    switch (s_tune) {
    case 1:
    case 3:
        if (id == ctl::Ident::running)
            break;
        if (id != ctl::Ident::done) { // ошибка либо запрос пропал (мотор отключили)
            // Вал не разогнался (собранная ось: трение, преднатяг) — ещё раз с вдвое большим током.
            if (s_tune == 1 && g_ctl.ident_stuck && g_ctl.ident_frac < ctl::IDENT_I_FRAC_MAX &&
                g_ctl.state == ctl::State::run) {
                g_ctl.ident_frac = std::min(2.0f * g_ctl.ident_frac, ctl::IDENT_I_FRAC_MAX);
                s_tune           = 4;
            } else {
                tune_end(false);
            }
        } else if (s_tune == 1) {
            set(P_ACCEL_A, g_ctl.ident_accel_per_amp);
            set(P_FLUX, g_ctl.ident_flux * 1e6f);
            s_tune = 2;
        } else {
            // Фиксирующий момент: a·sin(φ) + b·cos(φ) = A·sin(φ + α).
            const Vec2 cog = g_ctl.ident_cog;
            float      ph  = std::atan2(cog.b, cog.a) * (180.0f / std::numbers::pi_v<float>);
            set(P_COG_AMP, std::hypot(cog.a, cog.b) * 1e3f);
            set(P_COG_PH, ph < -0.5f ? ph + 360.0f : ph);
            tune_end(true);
        }
        break;
    case 2:
        g_ctl.request_test(ctl::TestReq::cog);
        s_tune         = 3;
        break;
    case 4: // повтор измерения инерции: прошлый проход фона дал контуру вернуть задание к валу
        g_ctl.request_test(ctl::TestReq::ident);
        s_tune = 1;
        break;
    case 5: // возврат вала в исходную точку
        if (id != ctl::Ident::running)
            tune_finish(s_tune_ok);
        break;
    default:
        break;
    }
}

void slow_tasks()
{
    // Температура кристалла: фильтр и защита.
    g_status.temp_c += 0.2f * (hal::mcu_temp_c() - g_status.temp_c);
    if (g_status.temp_c > static_cast<float>(g_par[P_TEMP_MAX]))
        g_ctl.req_fault.fetch_or(ctl::flt::OVERTEMP);

    tune_task();
}

void outputs()
{
    const ctl::State st = g_ctl.state;
    bool active;
    switch (g_par[P_OUT_FUNC]) {
    case 1:  active = st == ctl::State::run || st == ctl::State::open; break; // готов
    case 2:  active = g_ctl.in_pos; break;                                    // в позиции
    default: active = g_ctl.faults != 0; break;                               // авария
    }
    if (xrbus::bus_mode()) {
        // XRbus: выход — общая линия J3.3 (открытый сток). Своя авария держит её в «0» — остальные
        // узлы через 1 мс уходят в аварию LINE, мост останавливает все оси. Авария LINE линию не
        // держит: иначе узлы удерживали бы друг друга. Out func и Out pol здесь не действуют.
        hal::alarm_pin((g_ctl.faults & ~ctl::flt::LINE) == 0);
    } else {
        hal::alarm_pin(active == (g_par[P_OUT_POL] == 0));
    }

    // Светодиод: горит — мотор включён; частое мигание — авария; редкое — отключён.
    const uint32_t t = hal::millis();
    hal::led(st == ctl::State::fault ? (t & 0x80) != 0 : g_ctl.drive_on() ? true : (t & 0x3FF) < 60);
}

} // namespace

uint16_t init()
{
    g_status = {};
    s_job    = Job::none;
    s_hold   = false;
    s_last   = Last::ok;
    s_en_prev = s_bus_want = false;
    s_t_slow  = 0;

    g_status.params_valid = storage::load_params();
    s_boot_par  = g_par;
    s_gen_saved = g_par_gen;

    const bool cal_ok = storage::load_cal(s_cal);
    if (cal_ok) {
        g_enc_lut.t = s_cal.lut;
        g_status.cal_nonlin = s_cal.nonlin_cdeg;
        g_status.cal_resid  = s_cal.resid_cdeg;
        g_status.cal_hyst   = s_cal.hyst_cdeg;
    } else {
        g_enc_lut.identity();
    }

    const uint16_t ar = hw::pwm_ar_for_khz(g_par[P_PWM_KHZ]);
    g_ctl.init(ar);
    g_ctl.calibrated = cal_ok;
    s_cfg_idx = 0;
    s_tune    = 0;
    refresh_cfg();

    if (hal::reset_by_watchdog())
        g_ctl.req_fault.fetch_or(ctl::flt::WATCHDOG);
    if (xrbus::bus_mode()) // номер узла шины — адрес Modbus
        xrbus::g_xrbus.config(static_cast<uint8_t>(g_par[P_MB_ADDR]), xrbus::TICK_HZ / (params::baud() / 10));

    ui::init();
    return ar;
}

void poll()
{
    hal::watchdog_kick();

    if (g_par_gen != s_gen_cfg)
        refresh_cfg();
    g_status.dirty = g_par_gen != s_gen_saved;

    // Вход EN. Уровень вывода МК: высокий — оптрон выключен (вход не подключён или не активен).
    const unsigned mode  = g_par[P_EN_MODE];
    const bool     en_in = mode == 2 || hal::en_pin() == (mode == 1);
    bool           en    = en_in;
    if (xrbus::bus_mode()) {
        // XRbus: мотор включает мастер (бит ENA), вход EN платы — аппаратное «И». Включение — только
        // если задание мастера рядом с фактическим положением: иначе ось прыгнула бы.
        auto &bus = xrbus::g_xrbus;
        bus.tick_ms(g_ctl.bus_now);
        if (const int trim = bus.clock_tick(); trim != 0) { // HSI — по кварцу мастера
            const auto was = static_cast<int>(hal::hsi_trim(0));
            bus.clock_applied(static_cast<int>(hal::hsi_trim(trim)) - was);
        }
        const bool line_low = hal::line_low();
        bus.line_poll(g_ctl.bus_now, line_low);
        const bool want = en_in && bus.ena();
        // Подъём ENA сбрасывает аварии — и тогда, когда включиться пока нельзя: своя авария держит
        // общую линию, и без сброса её не отпустить.
        if (want && !s_bus_want)
            g_ctl.req_clear.fetch_or(ctl::flt::ALL);
        s_bus_want = want;
        en         = want;
        bool far   = false;
        if (en && !g_ctl.drive_on()) {
            const auto d = static_cast<int32_t>(static_cast<uint32_t>(bus.target()) - static_cast<uint32_t>(bus.position()));
            far          = d > xrbus::ALIGN_TOL || d < -xrbus::ALIGN_TOL;
            // Общая линия в «0» (авария на другом узле или мост держит) — не включаться.
            en = !far && !line_low;
        }
        bus.set_app_bits(static_cast<uint8_t>((en_in ? xrbus::st::EN : 0u) | (far ? xrbus::st::ALIGN : 0u)));
        bus.poll();
    } else if (en && !s_en_prev && g_par[P_EN_CLR]) {
        g_ctl.req_clear.fetch_or(ctl::flt::ALL); // включение по EN сбрасывает аварию
    }
    s_en_prev        = en;
    g_status.enabled = en_in;
    g_ctl.req_enable = en && !s_hold;

    if (s_job != Job::none)
        run_job();
    g_status.busy = s_job != Job::none;

    const uint32_t now = hal::millis();
    if (now - s_t_slow >= 100) {
        s_t_slow = now;
        slow_tasks();
    }
    outputs();

    modbus::poll();
    ui::poll();
}

Result command(unsigned cmd)
{
    switch (cmd) {
    case cmd_save:        return start_job(Job::save);
    case cmd_defaults:    return start_job(Job::defaults);
    case cmd_calibrate:   return start_job(Job::calibrate);
    case cmd_erase_cal:   return start_job(Job::erase_cal);
    case cmd_reboot:      return start_job(Job::reboot);
    case cmd_service:     hal::swd_on(); return Result::ok;
    case cmd_bootloader:  return start_job(Job::bootloader);
    case cmd_clear_fault: g_ctl.req_clear.fetch_or(ctl::flt::ALL); return Result::ok;
    case cmd_jog_pos:     return start_test(ctl::TestReq::jog_pos);
    case cmd_jog_neg:     return start_test(ctl::TestReq::jog_neg);
    case cmd_test_move:   return start_test(ctl::TestReq::move);
    case cmd_tune:        return start_test(ctl::TestReq::ident);
    case cmd_stop:
        if (s_tune)
            tune_finish(false);
        g_ctl.req_test = ctl::TestReq::stop;
        g_calrun.abort(cal::Error::abort);
        return Result::ok;
    default:
        return Result::bad;
    }
}

Last last_result()
{
    return s_last;
}

} // namespace app
