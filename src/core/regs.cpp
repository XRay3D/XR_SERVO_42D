#include "regs.hpp"
#include "app.hpp"
#include "boot_proto.hpp"
#include "ctl.hpp"
#include "hal/hal.hpp"
#include "params.hpp"
#include "scope.hpp"
#include <numeric>

static_assert(regs::i_fw_version == boot::I_FW_VERSION, "загрузчик отвечает версией по тому же номеру");

namespace regs {
namespace {

// Настройки осциллографа до команды «взвести».
struct {
    uint16_t trig = scope::now, decim = 1;
    std::array<uint8_t, scope::MAX_CHANNELS> ch{ scope::iq, scope::iq_ref, scope::pos_err, scope::vel };
} s_scope;

// 32-битные величины читаются двумя регистрами: младшее слово берётся из того же
// отсчёта, что и старшее.
ctl::Position s_pos{};

constexpr uint16_t u16f(float v) { return static_cast<uint16_t>(sat_round<int16_t>(v)); }

constexpr std::array<InputDesc, i_count> INPUT_TABLE = { {
    { "status", "", "слово состояния (биты см. ниже)" },
    { "state", "", "состояние: 0 INIT, 1 OFF, 2 RUN, 3 OPEN, 4 CAL, 5 FAULT" },
    { "faults", "", "биты аварий (см. ниже)" },
    { "reserved", "", "" },
    { "pos_hi", "шаг", "фактическое положение, int32, старшее слово" },
    { "pos_lo", "шаг", "фактическое положение, младшее слово" },
    { "cmd_hi", "шаг", "заданное положение, int32, старшее слово" },
    { "cmd_lo", "шаг", "заданное положение, младшее слово" },
    { "pos_err", "0,01°", "ошибка положения, int16" },
    { "speed", "0,1 об/мин", "скорость вала, int16" },
    { "iq", "мА", "ток по оси q (момент), int16" },
    { "id", "мА", "ток по оси d, int16" },
    { "iq_ref", "мА", "задание тока q, int16" },
    { "vbus", "0,01 В", "напряжение питания" },
    { "temp", "0,1 °C", "температура кристалла МК, int16" },
    { "enc_raw", "", "сырой код энкодера, 0…16383" },
    { "angle", "1/65536 об", "угол после коррекции" },
    { "cpu_load", "0,1 %", "доля периода ШИМ, занятая быстрым контуром" },
    { "i2t", "%", "нагрев обмоток по модели I²t, 100 % — порог ограничения тока" },
    { "cal_stage", "", "калибровка: 0 нет, 1 идёт, 2 успешно, 3 ошибка" },
    { "cal_progress", "%", "ход калибровки" },
    { "cal_error", "", "код ошибки калибровки" },
    { "cal_nonlin", "0,01°", "нелинейность энкодера до коррекции (амплитуда)" },
    { "cal_resid", "0,01°", "наибольший разброс точек вокруг сглаженной кривой" },
    { "cal_hyst", "0,01°", "средний гистерезис между проходами вперёд и назад" },
    { "fw_version", "", "версия прошивки: старший байт . младший байт" },
    { "param_count", "", "число параметров" },
    { "enc_errors", "", "счётчик сбоев чтения энкодера (младшие 16 бит)" },
    { "uptime", "с", "время работы (младшие 16 бит)" },
    { "scope_state", "", "осциллограф: 0 свободен, 1 ждёт запуска, 2 пишет, 3 готово" },
    { "scope_count", "", "записано отсчётов" },
    { "scope_nch", "", "число каналов в записи" },
    { "tune_state", "", "команда Tune: 0 не выполнялась, 1 идёт, 2 готово, 3 ошибка" },
    { "tune_result", "(об/с²)/А", "измеренное ускорение на ампер" },
} };

} // namespace

const InputDesc &input_desc(unsigned addr)
{
    return INPUT_TABLE[addr < i_count ? addr : static_cast<unsigned>(i_reserved)];
}

Err read_holding(uint16_t addr, uint16_t &val)
{
    if (addr < P_COUNT) {
        val = g_par[addr];
        return Err::ok;
    }
    switch (addr) {
    case H_CMD:         val = static_cast<uint16_t>(app::last_result()); return Err::ok;
    case H_SCOPE_CTL:   val = static_cast<uint16_t>(g_scope.state.get()); return Err::ok;
    case H_SCOPE_TRIG:  val = s_scope.trig; return Err::ok;
    case H_SCOPE_DECIM: val = s_scope.decim; return Err::ok;
    default: break;
    }
    if (addr >= H_SCOPE_CH && addr < H_SCOPE_CH + scope::MAX_CHANNELS) {
        val = s_scope.ch[addr - H_SCOPE_CH];
        return Err::ok;
    }
    return Err::address;
}

Err write_holding(uint16_t addr, uint16_t val)
{
    if (addr < P_COUNT) {
        switch (params::set(addr, val, g_ctl.drive_on())) {
        case params::SetResult::ok:    return Err::ok;
        case params::SetResult::range: return Err::value;
        case params::SetResult::busy:  return Err::busy;
        default:                       return Err::address;
        }
    }
    switch (addr) {
    case H_CMD:
        switch (app::command(val)) {
        case app::Result::ok:   return Err::ok;
        case app::Result::busy: return Err::busy;
        case app::Result::bad:  return Err::value;
        default:                return Err::failure;
        }
    case H_SCOPE_CTL:
        if (val == 0) {
            g_scope.stop();
            return Err::ok;
        }
        return g_scope.start(s_scope.ch, s_scope.decim, s_scope.trig) ? Err::ok : Err::value;
    case H_SCOPE_TRIG:
        if (val >= scope::trigger_count)
            return Err::value;
        s_scope.trig = val;
        return Err::ok;
    case H_SCOPE_DECIM:
        if (val < 1 || val > 10000)
            return Err::value;
        s_scope.decim = val;
        return Err::ok;
    default: break;
    }
    if (addr >= H_SCOPE_CH && addr < H_SCOPE_CH + scope::MAX_CHANNELS) {
        if (val >= scope::signal_count)
            return Err::value;
        s_scope.ch[addr - H_SCOPE_CH] = static_cast<uint8_t>(val);
        return Err::ok;
    }
    return Err::address;
}

Err read_input(uint16_t addr, uint16_t &val)
{
    if (addr >= I_SCOPE_DATA) {
        unsigned k = addr - I_SCOPE_DATA;
        if (k >= scope::BUF_SAMPLES)
            return Err::address;
        val = static_cast<uint16_t>(g_scope_buf[k]);
        return Err::ok;
    }
    if (addr >= i_count)
        return Err::address;

    const Ctl         &x = g_ctl;
    const app::Status &a = app::g_status;
    switch (addr) {
    case i_status: {
        uint16_t s = 0;
        if (a.enabled)            s |= ST_ENABLED;
        if (x.drive_on())         s |= ST_DRIVE_ON;
        if (x.faults)             s |= ST_FAULT;
        if (x.in_pos)             s |= ST_IN_POS;
        if (x.calibrated)         s |= ST_CALIBRATED;
        if (x.i2t_limit)          s |= ST_I2T_LIMIT;
        if (a.dirty)              s |= ST_DIRTY;
        if (a.reboot_needed)      s |= ST_REBOOT;
        if (hal::service_mode())  s |= ST_SERVICE;
        if (x.test.mode != ctl::Test::off) s |= ST_TEST;
        if (a.busy)               s |= ST_BUSY;
        val = s;
        break;
    }
    case i_state:   val = static_cast<uint16_t>(x.state.get()); break;
    case i_faults:  val = static_cast<uint16_t>(x.faults); break;
    case i_pos_hi:
        s_pos = x.position();
        val   = static_cast<uint16_t>(static_cast<uint32_t>(s_pos.actual) >> 16);
        break;
    case i_pos_lo:  val = static_cast<uint16_t>(s_pos.actual); break;
    case i_cmd_hi:
        s_pos = x.position();
        val   = static_cast<uint16_t>(static_cast<uint32_t>(s_pos.cmd) >> 16);
        break;
    case i_cmd_lo:  val = static_cast<uint16_t>(s_pos.cmd); break;
    case i_pos_err: val = u16f(x.pos_err * 36000.0f); break;
    case i_speed:   val = u16f(x.obs.w * 600.0f); break;
    case i_iq:      val = u16f(x.foc.iq * 1000.0f); break;
    case i_id:      val = u16f(x.foc.id * 1000.0f); break;
    case i_iq_ref:  val = u16f(x.iq_ref * 1000.0f); break;
    case i_vbus:    val = sat_round<uint16_t>(x.vbus * 100.0f); break;
    case i_temp:    val = u16f(a.temp_c * 10.0f); break;
    case i_enc_raw: val = x.enc_raw; break;
    case i_angle:   val = static_cast<uint16_t>(x.obs.th.q >> 16); break;
    case i_cpu_load: val = static_cast<uint16_t>(hal::cpu_load_permille()); break;
    case i_i2t: {
        const float lim = x.cfg().i_cont * x.cfg().i_cont;
        val = sat_round<uint16_t>(100.0f * x.i2t / lim);
        break;
    }
    case i_cal_stage:    val = static_cast<uint16_t>(a.cal_stage); break;
    case i_cal_progress: val = g_calrun.progress; break;
    case i_cal_error:    val = static_cast<uint16_t>(a.cal_error); break;
    case i_cal_nonlin:   val = a.cal_nonlin; break;
    case i_cal_resid:    val = a.cal_resid; break;
    case i_cal_hyst:     val = a.cal_hyst; break;
    case i_fw_version:   val = FW_VERSION; break;
    case i_param_count:  val = P_COUNT; break;
    case i_enc_errors:   val = static_cast<uint16_t>(x.enc_errors); break;
    case i_uptime:       val = static_cast<uint16_t>(hal::millis() / 1000u); break;
    case i_scope_state:  val = static_cast<uint16_t>(g_scope.state.get()); break;
    case i_scope_count:  val = g_scope.pos; break;
    case i_scope_nch:    val = g_scope.n_ch; break;
    case i_tune_state:   val = static_cast<uint16_t>(app::g_status.tune); break;
    case i_tune_result:  val = sat_round<uint16_t>(x.ident_accel_per_amp); break;
    default:             val = 0; break;
    }
    return Err::ok;
}

} // namespace regs
