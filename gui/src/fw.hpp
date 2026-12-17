// Мост к таблицам прошивки: параметры, регистры, команды, сигналы осциллографа.
// Сами таблицы берутся из заголовков ядра (src/core) — клиент не расходится с прошивкой.
// Здесь — только то, чего в прошивке нет: русские названия, описания, масштабы.
// Новые перечислители в прошивке без текста здесь дают предупреждение -Wswitch.
#pragma once
#include "core/app.hpp"
#include "core/boot_proto.hpp"
#include "core/ctl.hpp"
#include "core/params.hpp"
#include "core/regs.hpp"
#include "core/scope.hpp"
#include <QString>
#include <cmath>
#include <string_view>

namespace fw {

using namespace Qt::StringLiterals;

inline constexpr unsigned VERSION     = FW_VERSION; // под какие таблицы собран клиент
inline constexpr unsigned PARAM_COUNT = P_COUNT;

inline QString qs(std::string_view s) { return QString::fromUtf8(s.data(), static_cast<qsizetype>(s.size())); }

inline QString version_text(unsigned v)
{
    if (boot::is_boot_id(static_cast<uint16_t>(v)))
        return u"загрузчик %1"_s.arg(v & 0x0FFF);
    return u"%1.%2"_s.arg(v >> 8).arg(v & 0xFF);
}

// ---------------------------------------------------------------- параметры

inline const ParamDesc &desc(unsigned id) { return G_PARAM_DESC[id]; }

inline double scale(const ParamDesc &d) { return std::pow(10.0, -static_cast<int>(d.dec)); }
inline double to_value(const ParamDesc &d, uint16_t raw) { return raw * scale(d); }
inline uint16_t from_value(const ParamDesc &d, double v)
{
    const double r = std::round(v / scale(d));
    return static_cast<uint16_t>(std::clamp(r, static_cast<double>(d.min), static_cast<double>(d.max)));
}
inline bool is_enum(const ParamDesc &d) { return !d.opts.empty(); }

inline QString unit_text(std::string_view u)
{
    static constexpr std::pair<std::string_view, const char *> MAP[] = {
        { "mA", "мА" },        { "s", "с" },       { "mOhm", "мОм" },   { "mH", "мГн" },
        { "Hz", "Гц" },        { "uWb", "мкВб" },  { "deg", "°" },      { "rps2/A", "(об/с²)/А" },
        { "1/s", "1/с" },      { "ms", "мс" },     { "V", "В" },        { "C", "°C" },
        { "W", "Вт" },         { "kHz", "кГц" },   { "rpm", "об/мин" }, { "rps2", "об/с²" },
        { "rev", "об" },
    };
    for (const auto &[en, ru] : MAP)
        if (en == u)
            return QString::fromUtf8(ru);
    return qs(u);
}

// Значение для показа: вариант перечисления либо число с единицей.
inline QString format(const ParamDesc &d, uint16_t raw, bool with_unit = true)
{
    if (is_enum(d)) {
        const auto o = d.opt_name(raw);
        return o.empty() ? QString::number(raw) : qs(o);
    }
    QString s = QString::number(to_value(d, raw), 'f', d.dec);
    if (with_unit && !d.unit.empty())
        s += QChar(u' ') + unit_text(d.unit);
    return s;
}

inline QString group_name(Group g)
{
    switch (g) {
    case G_MOTOR:  return u"Мотор и токи"_s;
    case G_LOOP:   return u"Контуры"_s;
    case G_INPUT:  return u"Вход STEP/DIR/EN"_s;
    case G_OUTPUT: return u"Выход"_s;
    case G_PROT:   return u"Защиты"_s;
    case G_SYS:    return u"Система"_s;
    case G_TEST:   return u"Тестовый ход"_s;
    case G_COUNT:  break;
    }
    return {};
}

inline QString param_help(Par p)
{
    switch (p) {
    case P_I_MAX:      return u"Предельный ток мотора (амплитуда вектора). Для мотора на 1,7 А/фазу разумно 1600–2000 мА."_s;
    case P_I_CONT:     return u"Длительный ток: тепловая модель I²t снижает предел до него."_s;
    case P_I2T_TAU:    return u"Постоянная времени тепловой модели I²t."_s;
    case P_I_OPEN:     return u"Ток в разомкнутом режиме (микрошаг, калибровка)."_s;
    case P_POLE_PAIRS: return u"Число пар полюсов: 50 для мотора 1,8°, 100 для 0,9°. Калибровка определяет сама."_s;
    case P_R_MOHM:     return u"Сопротивление фазы. Измеряется калибровкой."_s;
    case P_L_10UH:     return u"Индуктивность фазы. Измеряется калибровкой."_s;
    case P_CUR_BW:     return u"Полоса контура тока. 1000 Гц подходит почти всегда; выше f_ШИМ/12 прошивка не даст."_s;
    case P_FW_IMAX:    return u"Предельный ток ослабления поля (по оси d) на больших оборотах."_s;
    case P_FLUX:       return u"Потокосцепление: упреждение по ЭДС вращения в контуре тока. Измеряет Tune."_s;
    case P_COG_AMP:    return u"Амплитуда тока, компенсирующего фиксирующий момент. Измеряет Tune."_s;
    case P_COG_PH:     return u"Фаза компенсации фиксирующего момента. Измеряет Tune."_s;
    case P_ACCEL_A:    return u"Ускорение на ампер: отношение момента мотора к инерции оси. От него считаются усиления контура скорости. Измеряет Tune."_s;
    case P_VEL_BW:     return u"Полоса контура скорости — главная ручка жёсткости. 100 — спокойно, 150–250 — жёстко, но громче. Не выше трети Obs BW."_s;
    case P_VEL_KI:     return u"Интегральная часть контура скорости: убирает ошибку под постоянной нагрузкой. Обычно 0,5–1 от Pos Kp."_s;
    case P_POS_KP:     return u"Усиление контура положения. Держите в 4–6 раз меньше 2π·Vel BW; при перерегулировании — уменьшить."_s;
    case P_VEL_FF:     return u"Упреждение по скорости. 100 % — ошибка на ходу около нуля."_s;
    case P_ACC_FF:     return u"Упреждение по ускорению. Если ось звенит на резких траекториях — снизить."_s;
    case P_OBS_BW:     return u"Полоса наблюдателя скорости: выше — меньше запаздывание, больше шум. Обычно 300–600."_s;
    case P_SMOOTH:     return u"Сглаживание задания STEP/DIR: тише на грубом делении шага. Вносит такую же задержку."_s;
    case P_STEPS_REV:  return u"Шагов STEP на оборот вала (электронный редуктор). В сборке «шина» не действует: положение там — в долях оборота."_s;
    case P_STEP_EDGE:  return u"Фронт импульса STEP, по которому считается шаг."_s;
    case P_DIR_INV:    return u"Обратить направление вращения."_s;
    case P_EN_MODE:    return u"Активный уровень входа EN; Always — мотор включён всегда."_s;
    case P_EN_CLR:     return u"Сбрасывать аварию повторным включением EN."_s;
    case P_STEP_FILT:  return u"Цифровой фильтр входа STEP (0 — выключен): больше — устойчивее к помехам, ниже предельная частота шагов."_s;
    case P_OFF_MODE:   return u"Мотор отключён: Free — вал свободен (нулевой ток), Brake — обмотки замкнуты нижними ключами."_s;
    case P_OUT_FUNC:   return u"Назначение выхода: авария, готовность или «вал в позиции»."_s;
    case P_OUT_POL:    return u"Активный уровень выхода."_s;
    case P_INPOS_WIN:  return u"Окно «в позиции»: при меньшей ошибке положения вал считается в позиции."_s;
    case P_ERR_LIMIT:  return u"Порог аварии по ошибке слежения."_s;
    case P_ERR_TIME:   return u"Сколько ошибка слежения должна держаться выше порога до аварии."_s;
    case P_OV_LIMIT:   return u"Порог аварии по перенапряжению. На 3 В ниже привод начинает ослаблять торможение. Обычно 35 В: при 32 В защитный диод платы (29–32 В) не успевает принять энергию, и торможение с большой скорости слабее."_s;
    case P_UV_LIMIT:   return u"Порог аварии по пониженному напряжению (при включённом моторе)."_s;
    case P_OC_TRIP:    return u"Порог аварии по току обмотки."_s;
    case P_TEMP_MAX:   return u"Предельная температура кристалла МК."_s;
    case P_REGEN_W:    return u"Мощность, которую разрешено возвращать в шину при торможении постоянно (покрывает потребление платы). Обычно 1 Вт. Короткие всплески до 12 Вт сверх неё прошивка разрешает сама: их принимает защитный диод платы."_s;
    case P_MODE:       return u"Servo — векторное управление по энкодеру; Open — разомкнутый микрошаг (диагностика)."_s;
    case P_PWM_KHZ:    return u"Частота ШИМ. Действует после перезагрузки."_s;
    case P_MB_ADDR:    return u"Адрес Modbus. Действует после перезагрузки."_s;
    case P_MB_BAUD:    return u"Скорость RS485. Действует после перезагрузки."_s;
    case P_MB_PARITY:  return u"Чётность RS485. Действует после перезагрузки."_s;
    case P_DISP_SLEEP: return u"Гашение экрана через заданное время без нажатий; 0 — не гасить."_s;
    case P_BRIGHT:     return u"Яркость экрана, десять ступеней; каждая примерно в полтора раза ярче предыдущей."_s;
    case P_ROTATE:     return u"Поворот изображения на экране."_s;
    case P_TEST_VEL:   return u"Скорость тестового вращения и ходов."_s;
    case P_TEST_ACC:   return u"Ускорение тестовых ходов."_s;
    case P_TEST_DIST:  return u"Длина тестового хода туда-обратно."_s;
    case P_TEST_PAUSE: return u"Пауза между ходами туда-обратно, до минуты; хранится в миллисекундах."_s;
    case P_FLUX_LAG:
        return u"Отставание оси потока от положения ротора на ходу, электрические градусы: постоянная часть "
               u"(потери на перемагничивание стали). Ноль — поправки нет."_s;
    case P_FLUX_DLY:
        return u"Запаздывание потока, растущее со скоростью (вихревые токи), микросекунды. Ноль — поправки нет."_s;
    case P_COUNT:      break;
    }
    return {};
}

// ---------------------------------------------------------------- состояние

inline QString STATE_NAME(unsigned s)
{
    switch (static_cast<ctl::State>(s)) {
    case ctl::State::init:  return u"INIT"_s;
    case ctl::State::off:   return u"OFF"_s;
    case ctl::State::run:   return u"RUN"_s;
    case ctl::State::open:  return u"OPEN"_s;
    case ctl::State::cal:   return u"CAL"_s;
    case ctl::State::fault: return u"FAULT"_s;
    }
    return QString::number(s);
}

inline QString state_text(unsigned s)
{
    switch (static_cast<ctl::State>(s)) {
    case ctl::State::init:  return u"запуск"_s;
    case ctl::State::off:   return u"мотор отключён"_s;
    case ctl::State::run:   return u"серворежим"_s;
    case ctl::State::open:  return u"разомкнутый микрошаг"_s;
    case ctl::State::cal:   return u"калибровка"_s;
    case ctl::State::fault: return u"авария"_s;
    }
    return {};
}

inline QString fault_text(unsigned bit)
{
    static constexpr const char *NAMES[] = {
        "ток обмотки выше OC trip",
        "перенапряжение питания",
        "пониженное напряжение питания",
        "энкодер не видит магнит",
        "ошибки чтения энкодера",
        "ошибка слежения",
        "перегрев МК",
        "смещение усилителя тока вне допуска",
        "быстрый контур не уложился в период ШИМ",
        "перезагрузка от сторожевого таймера",
        "шина XRbus: кадры мастера перестали приходить",
        "шина XRbus: авария по общей линии J3.3 (другой привод или мост)",
    };
    static_assert(std::size(NAMES) == ctl::flt::COUNT);
    return bit < std::size(NAMES) ? QString::fromUtf8(NAMES[bit]) : u"бит %1"_s.arg(bit);
}

struct StatusBit {
    uint16_t    mask;
    const char *name;
};
inline constexpr StatusBit STATUS_BITS[] = {
    { regs::ST_ENABLED, "EN" },          { regs::ST_DRIVE_ON, "мотор включён" },
    { regs::ST_FAULT, "авария" },        { regs::ST_IN_POS, "в позиции" },
    { regs::ST_CALIBRATED, "калиброван" }, { regs::ST_I2T_LIMIT, "предел I²t" },
    { regs::ST_DIRTY, "не сохранено" },  { regs::ST_REBOOT, "нужна перезагрузка" },
    { regs::ST_SERVICE, "сервисный режим" }, { regs::ST_TEST, "тестовый ход" },
    { regs::ST_BUSY, "выполняется команда" }, { regs::ST_BUS, "шина" },
};

inline QString cal_error_text(unsigned e)
{
    switch (static_cast<cal::Error>(e)) {
    case cal::Error::none:      return {};
    case cal::Error::coil_a:    return u"обмотка A: обрыв, неверный знак тока или перепутаны выводы"_s;
    case cal::Error::coil_b:    return u"обмотка B: обрыв, неверный знак тока или перепутаны выводы"_s;
    case cal::Error::mismatch:  return u"сопротивления обмоток различаются больше чем на 30 %"_s;
    case cal::Error::no_motion: return u"вал не вращается"_s;
    case cal::Error::points:    return u"не удалось определить число пар полюсов"_s;
    case cal::Error::encoder:   return u"нет данных энкодера или нет магнита"_s;
    case cal::Error::abort:     return u"прервано (авария или команда)"_s;
    case cal::Error::build:     return u"таблица не строится: энкодер немонотонен"_s;
    case cal::Error::save:      return u"ошибка записи во flash"_s;
    case cal::Error::count:     break;
    }
    return u"код %1"_s.arg(e);
}

inline QString command_name(unsigned c)
{
    switch (static_cast<app::Command>(c)) {
    case app::cmd_none:        return u"—"_s;
    case app::cmd_save:        return u"сохранить во flash"_s;
    case app::cmd_defaults:    return u"значения по умолчанию"_s;
    case app::cmd_calibrate:   return u"калибровка"_s;
    case app::cmd_clear_fault: return u"сброс аварии"_s;
    case app::cmd_reboot:      return u"перезапуск"_s;
    case app::cmd_service:     return u"включить SWD"_s;
    case app::cmd_jog_pos:     return u"вращение +"_s;
    case app::cmd_jog_neg:     return u"вращение −"_s;
    case app::cmd_test_move:   return u"ходы туда-обратно"_s;
    case app::cmd_stop:        return u"стоп"_s;
    case app::cmd_erase_cal:   return u"стереть калибровку"_s;
    case app::cmd_tune:        return u"Tune"_s;
    case app::cmd_bootloader:  return u"переход в загрузчик"_s;
    case app::cmd_count:       break;
    }
    return QString::number(c);
}

// Длительные команды: итог читается из регистра команд (0 — готово, 1 — идёт, 2 — ошибка).
inline bool command_is_job(unsigned c)
{
    return c == app::cmd_save || c == app::cmd_defaults || c == app::cmd_calibrate || c == app::cmd_erase_cal ||
           c == app::cmd_reboot || c == app::cmd_bootloader;
}

// Годится ли файл как образ прошивки для обновления через загрузчик (xr_servo_42d.bin сборки
// с загрузчиком): размер и вектора — стек в ОЗУ, вектор сброса в области прошивки.
inline QString check_image(std::span<const uint8_t> img)
{
    if (img.size() < 8)
        return u"файл слишком мал"_s;
    if (img.size() > boot::APP_MAX)
        return u"образ больше места под прошивку (%1 байт)"_s.arg(boot::APP_MAX);
    auto word = [&](size_t o) {
        return static_cast<uint32_t>(img[o]) | static_cast<uint32_t>(img[o + 1]) << 8 |
               static_cast<uint32_t>(img[o + 2]) << 16 | static_cast<uint32_t>(img[o + 3]) << 24;
    };
    if (!boot::app_vectors_ok(word(0), word(4)))
        return u"это не образ прошивки для адреса 0x%1 (нужен xr_servo_42d.bin сборки с загрузчиком)"_s.arg(
            boot::APP_BASE, 8, 16, QChar(u'0'));
    return {};
}

// ---------------------------------------------------------------- осциллограф

struct SignalInfo {
    const char *name;  // для списка и легенды
    const char *unit;  // единица после масштабирования
    double      scale; // отсчёт → единица
    bool        is_unsigned;
};

inline SignalInfo signal_info(unsigned s)
{
    switch (static_cast<scope::Signal>(s)) {
    case scope::none:    return { "—", "", 1.0, false };
    case scope::iq:      return { "Iq", "мА", 1.0, false };
    case scope::id:      return { "Id", "мА", 1.0, false };
    case scope::iq_ref:  return { "Iq задание", "мА", 1.0, false };
    case scope::id_ref:  return { "Id задание", "мА", 1.0, false };
    case scope::pos_err: return { "Ошибка положения", "°", 0.001, false };
    case scope::vel:     return { "Скорость", "об/мин", 0.1, false };
    case scope::cmd_vel: return { "Скорость задания", "об/мин", 0.1, false };
    case scope::w_ref:   return { "Задание контуру скорости", "об/мин", 0.1, false };
    case scope::vq:      return { "Uq", "В", 0.001, false };
    case scope::vd:      return { "Ud", "В", 0.001, false };
    case scope::vbus:    return { "Питание", "В", 0.01, false };
    case scope::ia:      return { "Ток обмотки A", "мА", 1.0, false };
    case scope::ib:      return { "Ток обмотки B", "мА", 1.0, false };
    case scope::enc_raw: return { "Код энкодера", "", 1.0, true };
    case scope::angle:   return { "Угол", "°", 360.0 / 65536.0, true };
    case scope::step:    return { "Шагов за период", "", 1.0, false };
    case scope::p_bus:   return { "Мощность в шину", "Вт", 0.01, false };
    case scope::signal_count: break;
    }
    return { "?", "", 1.0, false };
}

inline QString trigger_name(unsigned t)
{
    switch (static_cast<scope::Trigger>(t)) {
    case scope::now:           return u"сразу"_s;
    case scope::test:          return u"начало тестового хода"_s;
    case scope::step_edge:     return u"первый импульс STEP"_s;
    case scope::trigger_count: break;
    }
    return QString::number(t);
}

} // namespace fw
