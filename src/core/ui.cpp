#include "ui.hpp"
#include "app.hpp"
#include "ctl.hpp"
#include "hal/hal.hpp"
#include "params.hpp"
#include "ssd1306.hpp"
#include <charconv>

namespace ui {
namespace {

using ssd1306::COLS;

// ------------------------------------------------------------------ строки

// Строка экрана: 12 знакомест, текст слева и справа.
struct Line {
    std::array<char, COLS> c;

    Line() { c.fill(' '); }
    Line &left(std::string_view s, unsigned at = 0)
    {
        for (unsigned k = 0; k < s.size() && at + k < COLS; k++)
            c[at + k] = s[k];
        return *this;
    }
    Line &right(std::string_view s)
    {
        const unsigned n = static_cast<unsigned>(std::min<size_t>(s.size(), COLS));
        return left({ s.data() + (s.size() - n), n }, COLS - n); // substr тянет обработку исключений
    }
    void show(unsigned row, bool invert = false) const { ssd1306::text(row, 0, { c.data(), COLS }, invert); }
};

// Число с фиксированной точкой: value = целое, dec — знаков после точки.
struct Num {
    std::array<char, 14> buf;
    unsigned             len = 0;

    Num(int32_t value, unsigned dec = 0, bool plus = false, std::string_view suffix = {})
    {
        std::array<char, 12> digits;
        const uint32_t mag = value < 0 ? 0u - static_cast<uint32_t>(value) : static_cast<uint32_t>(value);
        auto [end, ec]     = std::to_chars(digits.data(), digits.data() + digits.size(), mag);
        unsigned n         = static_cast<unsigned>(end - digits.data());

        if (value < 0)
            put('-');
        else if (plus)
            put('+');
        // Целая часть: цифры до последних dec; если их нет — ноль.
        const unsigned whole = n > dec ? n - dec : 0;
        if (whole == 0)
            put('0');
        for (unsigned k = 0; k < whole; k++)
            put(digits[k]);
        if (dec) {
            put('.');
            for (unsigned k = n; k < dec; k++)
                put('0');
            for (unsigned k = whole; k < n; k++)
                put(digits[k]);
        }
        for (char ch : suffix)
            put(ch);
    }
    operator std::string_view() const { return { buf.data(), len }; }

private:
    void put(char ch)
    {
        if (len < buf.size())
            buf[len++] = ch;
    }
};

// -------------------------------------------------------------------- кнопки

constexpr uint32_t DEBOUNCE_MS = 20, HOLD_MS = 500, REPEAT_MS = 120, LONG_MS = 800;

struct Keys {
    unsigned stable = 0, raw = 0;
    uint32_t t_raw = 0, t_down = 0, t_rep = 0;
    unsigned reps      = 0;
    bool     long_done = false;

    unsigned pressed = 0; // нажаты в этом проходе (фронт)
    unsigned repeat  = 0; // автоповтор удержания
    unsigned clicked = 0; // отпущены в этом проходе после короткого нажатия
    bool     long_menu = false, long_enter = false; // одна кнопка удержана LONG_MS (однократно)
    bool     mute      = false; // не выдавать события, пока все кнопки не отпущены

    void scan(uint32_t now)
    {
        scan_raw(now);
        if (mute) {
            if (!stable)
                mute = false;
            pressed   = repeat = clicked = 0;
            long_menu = long_enter = false;
        }
    }

private:
    void scan_raw(uint32_t now)
    {
        pressed   = repeat = clicked = 0;
        long_menu = long_enter = false;
        const unsigned r = hal::keys();
        if (r != raw) {
            raw   = r;
            t_raw = now;
            return;
        }
        if (now - t_raw < DEBOUNCE_MS)
            return;
        if (raw != stable) {
            pressed = raw & ~stable;
            if (!long_done && now - t_down < LONG_MS)
                clicked = stable & ~raw;
            stable = raw;
            t_down = t_rep = now;
            reps      = 0;
            long_done = false;
            return;
        }
        if (!stable)
            return;
        if (now - t_down >= HOLD_MS && now - t_rep >= REPEAT_MS) {
            t_rep  = now;
            repeat = stable;
            reps++;
        }
        if (!long_done && now - t_down >= LONG_MS) {
            long_done  = true;
            long_menu  = stable == hal::KEY_MENU;
            long_enter = stable == hal::KEY_ENTER;
        }
    }
};

// ---------------------------------------------------------------------- меню

struct Item {
    enum Kind : uint8_t { none, submenu, param, action } kind = none;
    uint8_t          arg = 0;
    std::string_view label{};
    bool             confirm = false;
};

// Номера меню: главное, по одному на группу параметров, служебное.
constexpr unsigned M_MAIN = 0, M_GROUP = 1, M_TOOLS = M_GROUP + G_COUNT;
constexpr uint8_t  group_menu(Group g) { return static_cast<uint8_t>(M_GROUP + static_cast<unsigned>(g)); }

constexpr std::array MAIN_ITEMS = {
    Item{ Item::submenu, group_menu(G_MOTOR), G_GROUP_NAME[G_MOTOR] },
    Item{ Item::submenu, group_menu(G_LOOP), G_GROUP_NAME[G_LOOP] },
    Item{ Item::submenu, group_menu(G_INPUT), G_GROUP_NAME[G_INPUT] },
    Item{ Item::submenu, group_menu(G_OUTPUT), G_GROUP_NAME[G_OUTPUT] },
    Item{ Item::submenu, group_menu(G_PROT), G_GROUP_NAME[G_PROT] },
    Item{ Item::submenu, group_menu(G_SYS), G_GROUP_NAME[G_SYS] },
    Item{ Item::submenu, group_menu(G_TEST), G_GROUP_NAME[G_TEST] },
    Item{ Item::action, app::cmd_calibrate, "Calibrate", true },
    Item{ Item::action, app::cmd_save, "Save" },
    Item{ Item::submenu, M_TOOLS, "Tools" },
};

constexpr std::array TEST_ITEMS = {
    Item{ Item::action, app::cmd_test_move, "Run move" },
    Item{ Item::action, app::cmd_jog_pos, "Jog +" },
    Item{ Item::action, app::cmd_jog_neg, "Jog -" },
    Item{ Item::action, app::cmd_tune, "Tune", true },
};

constexpr std::array TOOLS_ITEMS = {
    Item{ Item::action, app::cmd_clear_fault, "Clear fault" },
    Item{ Item::action, app::cmd_defaults, "Defaults", true },
    Item{ Item::action, app::cmd_erase_cal, "Erase cal", true },
    Item{ Item::action, app::cmd_reboot, "Reboot", true },
    Item{ Item::action, app::cmd_service, "Service SWD", true },
    Item{ Item::action, app::cmd_bootloader, "Bootloader", true },
};

constexpr unsigned group_param_count(unsigned g)
{
    unsigned n = 0;
    for (const auto &d : G_PARAM_DESC)
        n += d.group == g;
    return n;
}

constexpr unsigned item_count(unsigned menu)
{
    if (menu == M_MAIN)
        return MAIN_ITEMS.size();
    if (menu == M_TOOLS)
        return TOOLS_ITEMS.size();
    const unsigned g = menu - M_GROUP;
    return group_param_count(g) + (g == G_TEST ? TEST_ITEMS.size() : 0);
}

constexpr Item item_at(unsigned menu, unsigned idx)
{
    if (menu == M_MAIN)
        return MAIN_ITEMS[idx];
    if (menu == M_TOOLS)
        return TOOLS_ITEMS[idx];
    const unsigned g = menu - M_GROUP;
    for (unsigned id = 0; id < P_COUNT; id++) {
        if (G_PARAM_DESC[id].group != g)
            continue;
        if (idx-- == 0)
            return { Item::param, static_cast<uint8_t>(id), G_PARAM_DESC[id].name };
    }
    return TEST_ITEMS[idx];
}

static_assert(item_count(group_menu(G_TEST)) == group_param_count(G_TEST) + TEST_ITEMS.size());

constexpr std::string_view menu_title(unsigned menu)
{
    return menu == M_MAIN ? "MENU" : menu == M_TOOLS ? "Tools" : G_GROUP_NAME[menu - M_GROUP];
}

// --------------------------------------------------------------- названия

constexpr std::array<std::string_view, 6> STATE_NAME = { "INIT", "OFF", "RUN", "OPEN", "CAL", "FAULT" };

constexpr std::array<std::string_view, ctl::flt::COUNT> FAULT_NAME = {
    "OVERCURRENT", "OVERVOLTAGE", "UNDERVOLTAGE", "NO MAGNET", "ENC ERROR",
    "FOLLOW ERR",  "OVERTEMP",    "ADC OFFSET",   "CPU OVERRUN", "WATCHDOG",
    "BUS LOST", "LINE ALARM",
};

constexpr std::array<std::string_view, static_cast<size_t>(cal::Error::count)> CAL_ERROR_NAME = {
    "", "COIL A", "COIL B", "R MISMATCH", "NO MOTION", "POLE COUNT", "ENCODER", "ABORTED", "BAD DATA", "FLASH ERR",
};

// ------------------------------------------------------------------ состояние

enum class Screen : uint8_t { status, list, edit, confirm, progress, message };

Keys     s_keys;
Screen   s_screen;
unsigned s_page;           // страница экрана состояния
unsigned s_menu, s_cursor, s_top;
unsigned s_main_cursor;    // куда вернуться из подменю
Item     s_item;           // выбранный пункт (редактирование, подтверждение)
int32_t  s_value;          // редактируемое значение
std::string_view s_msg1, s_msg2;
uint32_t s_msg_until;
uint32_t s_t_activity, s_t_draw;
bool     s_asleep;
uint32_t s_faults_seen;

void message(std::string_view a, std::string_view b = {})
{
    s_msg1      = a;
    s_msg2      = b;
    s_msg_until = hal::millis() + 2000;
    s_screen    = Screen::message;
}

void open_menu(unsigned menu, unsigned cursor = 0)
{
    s_menu   = menu;
    s_cursor = cursor;
    s_top    = cursor >= 4 ? cursor - 3 : 0;
    s_screen = Screen::list;
}

void run_action(const Item &it)
{
    const unsigned cmd = it.arg;
    switch (app::command(cmd)) {
    case app::Result::ok:
        if (cmd == app::cmd_test_move || cmd == app::cmd_jog_pos || cmd == app::cmd_jog_neg ||
            cmd == app::cmd_tune || cmd == app::cmd_clear_fault) {
            s_screen = Screen::status; // смотреть ход теста на главном экране
            s_page   = 0;
        } else {
            s_screen = Screen::progress;
        }
        break;
    case app::Result::busy:
        message("Not ready", g_ctl.drive_on() ? "stop motion" : "motor is off");
        break;
    default:
        message("Rejected");
        break;
    }
}

// Шаг изменения при удержании растёт: 1 → 10 → 100, а в широких диапазонах — и до 1000.
int32_t edit_step(int32_t range)
{
    const unsigned r = s_keys.reps;
    return r > 70 && range >= 10000 ? 1000 : r > 40 ? 100 : r > 15 ? 10 : 1;
}

// ------------------------------------------------------------------ клавиши

void on_keys()
{
    const unsigned p = s_keys.pressed, rep = s_keys.repeat;
    const bool     next = p & hal::KEY_NEXT, enter = p & hal::KEY_ENTER, menu = p & hal::KEY_MENU;

    switch (s_screen) {
    case Screen::status:
        if (enter) {
            if (g_ctl.test.mode != ctl::Test::off)
                app::command(app::cmd_stop);
            else if (g_ctl.faults)
                app::command(app::cmd_clear_fault);
        }
        if (next)
            s_page ^= 1;
        if (menu)
            open_menu(M_MAIN, s_main_cursor);
        break;

    case Screen::list: {
        const unsigned n = item_count(s_menu);
        if (next || (rep & hal::KEY_NEXT)) {
            s_cursor = (s_cursor + 1) % n;
            if (s_cursor == 0)
                s_top = 0;
            else if (s_cursor >= s_top + 4)
                s_top = s_cursor - 3;
        }
        if (s_keys.long_menu) {
            s_screen = Screen::status;
        } else if (menu) {
            if (s_menu == M_MAIN)
                s_screen = Screen::status;
            else
                open_menu(M_MAIN, s_main_cursor);
        }
        if (enter) {
            s_item = item_at(s_menu, s_cursor);
            switch (s_item.kind) {
            case Item::submenu:
                s_main_cursor = s_cursor;
                open_menu(s_item.arg);
                break;
            case Item::param:
                s_value     = g_par[s_item.arg];
                s_screen    = Screen::edit;
                s_keys.mute = true; // отпускание этого же нажатия — не «клик» в редакторе
                break;
            case Item::action:
                if (s_item.confirm)
                    s_screen = Screen::confirm;
                else
                    run_action(s_item);
                break;
            default:
                break;
            }
        }
        break;
    }

    case Screen::edit: {
        const ParamDesc &d = G_PARAM_DESC[s_item.arg];
        // MENU — больше, NEXT — меньше, удержание любой из них повторяет и ускоряет.
        // ENTER: удержание — принять значение, короткое нажатие — выйти без изменений.
        if (s_keys.long_enter) {
            s_keys.mute = true; // до отпускания кнопки больше ничего не делать
            switch (params::set(s_item.arg, s_value, g_ctl.drive_on())) {
            case params::SetResult::ok:
                s_screen = Screen::list;
                break;
            case params::SetResult::busy:
                message("Motor is on", "disable first");
                break;
            default:
                message("Rejected");
                break;
            }
            break;
        }
        if (s_keys.clicked & hal::KEY_ENTER) {
            s_screen = Screen::list;
            break;
        }
        const int32_t step = edit_step(static_cast<int32_t>(d.max) - d.min);
        if (menu || (rep & hal::KEY_MENU))
            s_value = std::min<int32_t>(s_value + step, d.max);
        if (next || (rep & hal::KEY_NEXT))
            s_value = std::max<int32_t>(s_value - step, d.min);
        break;
    }

    case Screen::confirm:
        if (enter)
            run_action(s_item);
        else if (menu || next)
            s_screen = Screen::list;
        break;

    case Screen::progress:
        if (app::last_result() == app::Last::in_progress) {
            if (menu) // прервать калибровку
                app::command(app::cmd_stop);
        } else if (p) {
            s_screen = Screen::list;
        }
        break;

    case Screen::message:
        if (p)
            s_screen = Screen::list;
        break;
    }
}

// ----------------------------------------------------------------- рисование

std::string_view status_hint()
{
    const Ctl &x = g_ctl;
    if (const uint32_t f = x.faults) {
        for (unsigned k = 0; k < ctl::flt::COUNT; k++)
            if (f & (1u << k))
                return FAULT_NAME[k];
    }
    if (x.test.mode != ctl::Test::off)
        return "TEST ENT=stp";
    if (!x.calibrated && !x.cfg().mode_open)
        return "NO CALIBR.";
    if (x.state == ctl::State::off && !app::g_status.enabled)
        return "EN off";
    if (x.state == ctl::State::off && x.vbus < x.cfg().uv_limit)
        return "LOW VOLTAGE";
    if (x.i2t_limit)
        return "I2t LIMIT";
    if (hal::service_mode())
        return "SERVICE SWD";
    if (app::g_status.reboot_needed)
        return "NEED REBOOT";
    if (app::g_status.dirty)
        return "* not saved";
    return {};
}

void draw_status()
{
    const Ctl &x = g_ctl;
    if (s_page == 0) {
        Line().left(STATE_NAME[static_cast<unsigned>(x.state.get())])
            .right(Num(sat_round<int32_t>(x.vbus * 10.0f), 1, false, "V"))
            .show(0, x.faults != 0);
        Line().left("Err").right(Num(sat_round<int32_t>(std::clamp(x.pos_err, -2.0f, 2.0f) * 360000.0f), 3, true)).show(1);
        Line().left("RPM").right(Num(sat_round<int32_t>(x.obs.w * 600.0f), 1)).show(2);
        Line().left("Iq").right(Num(sat_round<int32_t>(x.foc.iq * 100.0f), 2, true, "A")).show(3);
        Line().left(status_hint()).show(4);
    } else {
        const ctl::Position pos = x.position();
        const float         lim = x.cfg().i_cont * x.cfg().i_cont;
        Line().left("P").right(Num(pos.actual)).show(0);
        Line().left("C").right(Num(pos.cmd)).show(1);
        Line().left("Temp").right(Num(sat_round<int32_t>(app::g_status.temp_c), 0, false, "C")).show(2);
        Line().left("I2t").right(Num(sat_round<int32_t>(100.0f * x.i2t / lim), 0, false, "%")).show(3);
        Line().left("CPU").right(Num(static_cast<int32_t>(hal::cpu_load_permille()), 1, false, "%")).show(4);
    }
}

void draw_value(unsigned row, unsigned id, int32_t v)
{
    const ParamDesc &d = G_PARAM_DESC[id];
    if (!d.opts.empty())
        Line().right(d.opt_name(static_cast<unsigned>(v))).show(row);
    else
        Line().right(Num(v, d.dec)).show(row);
}

void draw()
{
    ssd1306::clear();
    switch (s_screen) {
    case Screen::status:
        draw_status();
        break;

    case Screen::list: {
        Line().left(menu_title(s_menu)).show(0, true);
        const unsigned n = item_count(s_menu);
        for (unsigned r = 0; r < 4 && s_top + r < n; r++) {
            const unsigned idx = s_top + r;
            Line().left(idx == s_cursor ? ">" : " ").left(item_at(s_menu, idx).label, 1).show(1 + r);
        }
        break;
    }

    case Screen::edit: {
        const ParamDesc &d = G_PARAM_DESC[s_item.arg];
        Line().left(d.name).show(0, true);
        draw_value(1, s_item.arg, s_value);
        Line().right(d.unit).show(2);
        if (d.opts.empty()) { // пределы одной строкой: «1..2000»
            const Num lo(d.min, d.dec);
            Line().left(lo).left("..", lo.len).right(Num(d.max, d.dec)).show(3);
        } else if (d.flags & PF_REBOOT) {
            Line().left("after reboot").show(3);
        }
        Line().left("hold ENT=set").show(4);
        break;
    }

    case Screen::confirm:
        Line().left(s_item.label).show(0, true);
        Line().left("Are you sure").show(1);
        Line().left("ENTER = yes").show(3);
        Line().left("MENU  = no").show(4);
        break;

    case Screen::progress: {
        const app::Status &a = app::g_status;
        Line().left(s_item.label).show(0, true);
        if (app::last_result() == app::Last::in_progress) {
            Line().left("working...").show(1);
            if (s_item.arg == app::cmd_calibrate) {
                Line().right(Num(g_calrun.progress, 0, false, "%")).show(2);
                Line().left("MENU = stop").show(4);
            }
        } else if (app::last_result() == app::Last::ok) {
            Line().left("Done").show(1);
            if (s_item.arg == app::cmd_calibrate) {
                Line().left("lin").right(Num(a.cal_nonlin, 2)).show(2);
                Line().left("hys").right(Num(a.cal_hyst, 2)).show(3);
                Line().left("pp").right(Num(g_par[P_POLE_PAIRS])).show(4);
            }
        } else {
            Line().left("FAILED").show(1);
            if (s_item.arg == app::cmd_calibrate)
                Line().left(CAL_ERROR_NAME[static_cast<unsigned>(a.cal_error)]).show(2);
        }
        break;
    }

    case Screen::message:
        Line().left(s_msg1).show(1);
        Line().left(s_msg2).show(2);
        break;
    }
    ssd1306::commit();
}

} // namespace

void init()
{
    s_keys   = {};
    s_screen = Screen::status;
    s_page   = 0;
    s_menu = s_cursor = s_top = s_main_cursor = 0;
    s_asleep      = false;
    s_faults_seen = 0;
    s_t_activity = s_t_draw = hal::millis();
    ssd1306::init();
}

void poll()
{
    const uint32_t now = hal::millis();
    ssd1306::poll();
    ssd1306::set_brightness(g_par[P_BRIGHT]);
    ssd1306::set_rotation(g_par[P_ROTATE] != 0);

    s_keys.scan(now);
    const bool any   = s_keys.pressed || s_keys.repeat;
    const bool other = s_keys.clicked || s_keys.long_menu || s_keys.long_enter;

    // Новая авария будит экран и показывает главный экран.
    const uint32_t f = g_ctl.faults;
    if (f & ~s_faults_seen) {
        s_t_activity = now;
        if (s_screen != Screen::progress)
            s_screen = Screen::status;
        s_page = 0;
    }
    s_faults_seen = f;

    if (any) {
        const bool was_asleep = s_asleep;
        s_t_activity = now;
        if (!was_asleep) // первое нажатие только зажигает экран
            on_keys();
        else
            s_keys.mute = true; // и до отпускания ничего не делает
    } else if (other && !s_asleep) {
        on_keys();
    }

    // Гашение экрана от выгорания. Во время калибровки и теста экран не гаснет.
    const uint32_t sleep_s = g_par[P_DISP_SLEEP];
    const bool     keep    = app::g_status.busy || g_ctl.test.mode != ctl::Test::off;
    if (keep)
        s_t_activity = now;
    s_asleep = sleep_s != 0 && now - s_t_activity >= sleep_s * 1000u;
    ssd1306::set_power(!s_asleep);

    if (s_screen == Screen::message && static_cast<int32_t>(now - s_msg_until) >= 0)
        s_screen = Screen::list;

    if (!s_asleep && now - s_t_draw >= 100 && ssd1306::idle()) {
        s_t_draw = now;
        draw();
    }
}

} // namespace ui
