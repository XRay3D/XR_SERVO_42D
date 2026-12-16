// Меню: экран состояния, гашение и пробуждение, навигация, изменение параметра,
// сохранение. Экран читается из модели контроллера SSD1306.
#include "check.hpp"
#include "core/app.hpp"
#include "core/ctl.hpp"
#include "core/params.hpp"
#include "core/storage.hpp"
#include "hal_host.hpp"
#include "screen.hpp"
#include "sim_rig.hpp"

static Rig rig;

static void press(unsigned key, double hold = 0.06)
{
    host::keys = key;
    rig.run(hold);
    host::keys = 0;
    rig.run(0.25);
}

static bool row_is(unsigned row, const char *text)
{
    std::string got = screen_row(row);
    if (got == text)
        return true;
    std::printf("  строка %u: ожидалось \"%s\", на экране:\n%s", row, text, screen_text().c_str());
    return false;
}

int main()
{
    host::reset();
    rig.init_app();
    rig.substeps = 8; // мотор здесь не важен
    rig.run(0.4);

    section("экран состояния");
    CHECK(host::oled_on);
    CHECK(host::oled_contrast == ssd1306::brightness_cmd(g_par[P_BRIGHT])[1]);

    section("шкала яркости");
    {
        // Десять ступеней без скачков: опорный ток, предзаряд и VCOMH одни на всю шкалу, контраст
        // растёт в геометрической прогрессии — каждая ступень в 1,3…1,8 раза ярче предыдущей.
        CHECK(G_PARAM_DESC[P_BRIGHT].max + 1u == ssd1306::BRIGHTNESS_LEVELS);
        CHECK(G_PARAM_DESC[P_BRIGHT].opt_name(0) == "10%" && G_PARAM_DESC[P_BRIGHT].opt_name(9) == "100%");
        bool same = true, geometric = true;
        const auto first = ssd1306::brightness_cmd(0);
        for (unsigned k = 0; k < ssd1306::BRIGHTNESS_LEVELS; k++) {
            const auto c = ssd1306::brightness_cmd(k);
            same = same && c[0] == 0x81 && c[2] == 0xAD && c[3] == 0x30 && c[4] == 0xD9 && c[5] == first[5] &&
                   c[6] == 0xDB && c[7] == first[7];
            if (k) {
                const double r = double(c[1]) / ssd1306::brightness_cmd(k - 1)[1];
                geometric = geometric && r >= 1.3 && r <= 1.8;
            }
        }
        CHECK(same);
        CHECK(geometric);
        CHECK(ssd1306::brightness_cmd(9)[1] <= 96); // выше экран не светлеет
        CHECK(ssd1306::brightness_cmd(50) == ssd1306::brightness_cmd(9));
    }

    section("экран состояния: страницы");
    CHECK(screen_row(0).starts_with("OFF") && screen_row(0).ends_with("V"));
    CHECK(screen_row(1).starts_with("Err") && screen_row(2).starts_with("RPM") && screen_row(3).starts_with("Iq"));
    CHECK(row_is(4, "NO CALIBR."));
    press(hal::KEY_NEXT);
    CHECK(screen_row(0).starts_with("P") && screen_row(2).starts_with("Temp") && screen_row(2).ends_with("C") && screen_row(4).starts_with("CPU"));
    press(hal::KEY_NEXT);

    section("гашение экрана");
    params::set(P_DISP_SLEEP, 2, false);
    rig.run(2.3);
    CHECK(!host::oled_on);
    press(hal::KEY_MENU);                // первое нажатие только зажигает
    CHECK(host::oled_on);
    CHECK(screen_row(0).starts_with("OFF"));
    press(hal::KEY_MENU);                // второе — открывает меню
    CHECK(row_is(0, "MENU") && screen_row_inverted(0));
    CHECK(row_is(1, ">Motor") && row_is(2, " Loops"));
    params::set(P_DISP_SLEEP, 0, false); // дальше не гасить

    section("навигация и изменение параметра");
    press(hal::KEY_NEXT);
    CHECK(row_is(2, ">Loops"));
    press(hal::KEY_ENTER);
    CHECK(row_is(0, "Loops") && row_is(1, ">Accel/Amp"));
    for (int k = 0; k < 3; k++)
        press(hal::KEY_NEXT);
    CHECK(row_is(4, ">Pos Kp"));
    press(hal::KEY_ENTER);
    CHECK(row_is(0, "Pos Kp") && row_is(1, "         150") && row_is(2, "         1/s"));
    CHECK(row_is(3, "1..     2000") && row_is(4, "hold ENT=set"));
    press(hal::KEY_MENU);                // в редакторе MENU — больше, NEXT — меньше
    press(hal::KEY_MENU);
    press(hal::KEY_NEXT);
    CHECK(row_is(1, "         151"));
    CHECK(g_par[P_POS_KP] == 150);       // до подтверждения параметр не меняется
    press(hal::KEY_ENTER, 1.0);          // удержание ENTER — принять
    CHECK(g_par[P_POS_KP] == 151);
    CHECK(row_is(0, "Loops") && row_is(4, ">Pos Kp"));

    // Короткий ENTER в редакторе — выход без изменений.
    press(hal::KEY_ENTER);
    CHECK(row_is(0, "Pos Kp") && row_is(1, "         151"));
    press(hal::KEY_MENU);
    CHECK(row_is(1, "         152"));
    press(hal::KEY_ENTER);
    CHECK(row_is(0, "Loops") && g_par[P_POS_KP] == 151);

    // Вход в редактор и удержание той же кнопки дальше ничего не принимает и не закрывает.
    press(hal::KEY_ENTER, 2.0);
    CHECK(row_is(0, "Pos Kp") && row_is(1, "         151"));
    press(hal::KEY_ENTER);
    CHECK(row_is(0, "Loops"));

    // Удержание любой из кнопок изменения повторяет и ускоряет его и из редактора не выводит
    // (раньше долгое MENU выходило — удержание «меньше» выбрасывало из редактора).
    press(hal::KEY_ENTER);
    press(hal::KEY_MENU, 3.0);
    const int up = std::stoi(screen_row(1));
    CHECK(row_is(0, "Pos Kp") && up > 151 + 15);
    press(hal::KEY_NEXT, 3.0);
    const int down = std::stoi(screen_row(1));
    CHECK(row_is(0, "Pos Kp") && down < up - 15);
    press(hal::KEY_ENTER);               // выход без изменений
    CHECK(row_is(0, "Loops") && row_is(4, ">Pos Kp"));
    CHECK(g_par[P_POS_KP] == 151);

    // Параметр с вариантами.
    press(hal::KEY_MENU);                // назад в главное меню
    CHECK(row_is(0, "MENU") && row_is(2, ">Loops"));
    press(hal::KEY_NEXT);
    press(hal::KEY_ENTER);               // Input
    CHECK(row_is(0, "Input"));
    for (int k = 0; k < 3; k++)
        press(hal::KEY_NEXT);
    CHECK(row_is(4, ">En mode"));
    press(hal::KEY_ENTER);
    CHECK(row_is(1, "        High"));
    press(hal::KEY_MENU);
    CHECK(row_is(1, "      Always"));
    press(hal::KEY_MENU);                // дальше некуда
    CHECK(row_is(1, "      Always"));
    press(hal::KEY_NEXT);
    CHECK(row_is(1, "        High") && row_is(4, "hold ENT=set"));
    press(hal::KEY_MENU);
    press(hal::KEY_ENTER, 1.0);
    CHECK(g_par[P_EN_MODE] == 2);

    section("сохранение из меню");
    press(hal::KEY_MENU);
    for (int k = 0; k < 6; k++)
        press(hal::KEY_NEXT);
    CHECK(screen_row(4) == ">Save" || screen_row(3) == ">Save" || screen_row(2) == ">Save" || screen_row(1) == ">Save");
    press(hal::KEY_ENTER);
    rig.run(0.2);
    CHECK(row_is(0, "Save") && row_is(1, "Done"));
    CHECK(!app::g_status.dirty);
    press(hal::KEY_ENTER);
    params::set_defaults();
    CHECK(storage::load_params() && g_par[P_POS_KP] == 151 && g_par[P_EN_MODE] == 2);

    section("подтверждение опасных действий");
    press(hal::KEY_MENU, 1.0);           // долгое MENU — на главный экран
    CHECK(screen_row(0).starts_with("OFF"));
    press(hal::KEY_MENU);
    for (int k = 0; k < 7; k++)          // от Input до Tools
        press(hal::KEY_NEXT);
    press(hal::KEY_ENTER);
    CHECK(row_is(0, "Tools") && row_is(1, ">Clear fault") && row_is(2, " Defaults"));
    press(hal::KEY_NEXT);
    press(hal::KEY_ENTER);
    CHECK(row_is(0, "Defaults") && row_is(3, "ENTER = yes"));
    press(hal::KEY_MENU);                // отказ
    CHECK(row_is(0, "Tools") && g_par[P_POS_KP] == 151);
    press(hal::KEY_ENTER);
    press(hal::KEY_ENTER);               // согласие
    rig.run(0.2);
    CHECK(g_par[P_POS_KP] == G_PARAM_DESC[P_POS_KP].def);

    section("авария будит экран");
    press(hal::KEY_MENU, 1.0);
    params::set(P_DISP_SLEEP, 1, false);
    rig.run(1.3);
    CHECK(!host::oled_on);
    host::temp_c = 130.0f;
    rig.run(0.9);
    CHECK(g_ctl.faults == ctl::flt::OVERTEMP);
    CHECK(host::oled_on);
    CHECK(screen_row(0).starts_with("FAULT") && screen_row_inverted(0) && row_is(4, "OVERTEMP"));
    host::temp_c = 30.0f;
    rig.run(1.5);
    CHECK(!host::oled_on);
    press(hal::KEY_ENTER);               // зажечь
    press(hal::KEY_ENTER);               // сбросить аварию
    CHECK(g_ctl.faults == 0 && screen_row(0).starts_with("OFF"));

    return finish();
}
