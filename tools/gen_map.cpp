// Печатает doc/modbus_map.md из таблиц прошивки: документация не расходится с кодом.
// С ключом --json — tools/regmap.json для tools/servoctl.py.
#include "core/app.hpp"
#include "core/boot_proto.hpp"
#include "core/ctl.hpp"
#include "core/params.hpp"
#include "core/regs.hpp"
#include "core/scope.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

static std::string sv(std::string_view s) { return std::string(s); }

static std::string fixed(unsigned v, unsigned dec)
{
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.*f", static_cast<int>(dec), v / std::pow(10.0, dec));
    return buf;
}

// Таблицы для клиента на ПК. Имена сигналов и команд — идентификаторы из прошивки.
static void print_json()
{
    static const char *const cmd_name[app::cmd_count] = { "none", "save", "defaults", "calibrate", "clear_fault",
                                                          "reboot", "service", "jog_pos", "jog_neg", "test_move",
                                                          "stop", "erase_cal", "tune", "bootloader" };
    static const char *const sig_name[scope::signal_count] = { "none", "iq", "id", "iq_ref", "id_ref", "pos_err",
                                                               "vel", "cmd_vel", "w_ref", "vq", "vd", "vbus",
                                                               "ia", "ib", "enc_raw", "angle", "step", "p_bus" };
    std::printf("{\n  \"fw_version\": %u,\n  \"params\": [\n", static_cast<unsigned>(FW_VERSION));
    for (unsigned i = 0; i < P_COUNT; i++) {
        const ParamDesc &d = G_PARAM_DESC[i];
        std::printf("    {\"addr\": %u, \"name\": \"%s\", \"group\": \"%s\", \"min\": %u, \"max\": %u, \"def\": %u, "
                    "\"dec\": %u, \"unit\": \"%s\", \"opts\": [",
                    i, sv(d.name).c_str(), sv(G_GROUP_NAME[d.group]).c_str(), static_cast<unsigned>(d.min),
                    static_cast<unsigned>(d.max), static_cast<unsigned>(d.def), static_cast<unsigned>(d.dec),
                    sv(d.unit).c_str());
        for (unsigned k = 0; !d.opt_name(k).empty(); k++)
            std::printf("%s\"%s\"", k ? ", " : "", sv(d.opt_name(k)).c_str());
        std::printf("]}%s\n", i + 1 < P_COUNT ? "," : "");
    }
    std::printf("  ],\n  \"inputs\": [\n");
    for (unsigned i = 0; i < regs::i_count; i++)
        std::printf("    {\"addr\": %u, \"name\": \"%s\", \"unit\": \"%s\"}%s\n", i, sv(regs::input_desc(i).name).c_str(),
                    sv(regs::input_desc(i).unit).c_str(), i + 1 < regs::i_count ? "," : "");
    std::printf("  ],\n  \"commands\": {");
    for (unsigned c = 1; c < app::cmd_count; c++)
        std::printf("%s\"%s\": %u", c > 1 ? ", " : "", cmd_name[c], c);
    std::printf("},\n  \"signals\": {");
    for (unsigned c = 0; c < scope::signal_count; c++)
        std::printf("%s\"%s\": %u", c ? ", " : "", sig_name[c], c);
    std::printf("},\n  \"holding\": {\"cmd\": %u, \"scope_ctl\": %u, \"scope_trig\": %u, \"scope_decim\": %u, \"scope_ch\": %u},\n",
                regs::H_CMD, regs::H_SCOPE_CTL, regs::H_SCOPE_TRIG, regs::H_SCOPE_DECIM, regs::H_SCOPE_CH);
    std::printf("  \"scope_data\": %u, \"scope_samples\": %u, \"scope_channels\": %u,\n", regs::I_SCOPE_DATA,
                static_cast<unsigned>(scope::BUF_SAMPLES), static_cast<unsigned>(scope::MAX_CHANNELS));
    std::printf("  \"boot\": {\"reg\": %u, \"id\": %u, \"app_base\": %u, \"app_max\": %u, \"write_max\": %u, "
                "\"erase\": %u, \"write\": %u, \"finish\": %u, \"run\": %u, \"hold\": %u, \"hold_ms\": %u}\n}\n",
                boot::H_BOOT, boot::BOOT_ID, boot::APP_BASE, boot::APP_MAX, boot::WRITE_MAX, boot::CMD_ERASE,
                boot::CMD_WRITE, boot::CMD_FINISH, boot::CMD_RUN, boot::CMD_HOLD, boot::HOLD_WINDOW_MS);
}

int main(int argc, char **argv)
{
    if (argc > 1 && !std::strcmp(argv[1], "--json")) {
        print_json();
        return 0;
    }
    std::puts("# Карта регистров Modbus RTU\n");
    std::puts("Файл построен программой `tools/gen_map` из таблиц прошивки — вручную не править.\n");
    std::puts("Адрес устройства, скорость и чётность — параметры `MB addr`, `MB baud`, `MB parity`");
    std::puts("(по умолчанию 1, 115200, без чётности, 8 бит данных, 1 стоп-бит). Изменения вступают в силу после перезагрузки.\n");
    std::puts("Функции: `03` — чтение регистров хранения, `04` — чтение входных, `06` — запись одного,");
    std::puts("`10h` — запись нескольких. Широковещательный адрес 0 — запись без ответа на все приводы "
              "шины; так нельзя записать `MB addr`, а из команд принимаются только Stop, Clear fault и Save.\n");
    std::puts("Исключения: 1 — нет такой функции, 2 — нет такого адреса, 3 — значение вне диапазона,");
    std::puts("4 — ошибка исполнения, 6 — занято (мотор включён, идёт другая команда).\n");

    std::puts("## Регистры хранения: параметры\n");
    std::puts("Значение на шине — целое; столбец «Шаг» показывает цену единицы. Флаги: **O** — менять можно");
    std::puts("только при отключённом моторе, **R** — действует после перезагрузки.\n");
    std::puts("| Адрес | Имя на экране | Группа | Мин | Макс | Умолч. | Шаг | Ед. | Флаги | Варианты |");
    std::puts("|---|---|---|---|---|---|---|---|---|---|");
    for (unsigned i = 0; i < P_COUNT; i++) {
        const ParamDesc &d = G_PARAM_DESC[i];
        std::string opts;
        for (unsigned k = 0; !d.opt_name(k).empty(); k++)
            opts += (k ? ", " : "") + std::to_string(k) + " = " + sv(d.opt_name(k));
        std::string flags = std::string(d.flags & PF_OFF ? "O" : "") + (d.flags & PF_REBOOT ? "R" : "");
        std::printf("| %u (0x%04X) | %s | %s | %s | %s | %s | %s | %s | %s | %s |\n", i, i, sv(d.name).c_str(),
                    sv(G_GROUP_NAME[d.group]).c_str(), fixed(d.min, d.dec).c_str(), fixed(d.max, d.dec).c_str(),
                    fixed(d.def, d.dec).c_str(), fixed(1, d.dec).c_str(), sv(d.unit).c_str(), flags.c_str(),
                    opts.c_str());
    }

    std::puts("\n## Регистры хранения: команды и осциллограф\n");
    std::puts("| Адрес | Назначение |");
    std::puts("|---|---|");
    std::printf("| 0x%04X | запись — команда (см. ниже); чтение — итог последней длительной команды: 0 — выполнена, 1 — выполняется, 2 — ошибка |\n", regs::H_CMD);
    std::printf("| 0x%04X | осциллограф: запись 1 — взвести, 0 — остановить; чтение — состояние |\n", regs::H_SCOPE_CTL);
    std::printf("| 0x%04X | условие запуска: 0 — сразу, 1 — начало тестового хода, 2 — первый импульс STEP |\n", regs::H_SCOPE_TRIG);
    std::printf("| 0x%04X | прореживание: писать каждый N-й период ШИМ (1…10000) |\n", regs::H_SCOPE_DECIM);
    std::printf("| 0x%04X…0x%04X | сигналы каналов 1…4 (0 — канал выключен) |\n", regs::H_SCOPE_CH, regs::H_SCOPE_CH + scope::MAX_CHANNELS - 1);

    std::puts("\n### Команды\n");
    static const char *const cmd_text[app::cmd_count] = {
        "—", "сохранить параметры во flash", "значения по умолчанию (без сохранения)",
        "калибровка: замер R и L, таблица энкодера; итог сохраняется", "сбросить аварию",
        "перезапуск прошивки (через загрузчик, без сброса чипа)",
        "включить SWD сейчас, до выключения питания (кнопки MENU и NEXT отключаются)",
        "тест: вращение в плюс до команды «стоп»", "тест: вращение в минус", "тест: ходы туда-обратно на `Test dist`",
        "остановить тест или калибровку", "стереть таблицу калибровки",
        "Tune: измерить инерцию нагрузки (`Accel/Amp`), потокосцепление (`Flux`) и фиксирующий момент "
        "(`Cog Amp`, `Cog Phase`); вал сделает рывок до 1 оборота и два медленных хода по 0,2 оборота",
        "перейти в загрузчик и ждать обновления прошивки (см. «Загрузчик»)",
    };
    std::puts("| Код | Действие |");
    std::puts("|---|---|");
    for (unsigned c = 1; c < app::cmd_count; c++)
        std::printf("| %u | %s |\n", c, cmd_text[c]);

    std::puts("\n### Сигналы осциллографа\n");
    static const char *const sig_text[scope::signal_count] = {
        "канал выключен", "ток q, мА", "ток d, мА", "задание тока q, мА", "задание тока d, мА",
        "ошибка положения, 0,001°", "скорость, 0,1 об/мин", "скорость задания, 0,1 об/мин",
        "задание контуру скорости, 0,1 об/мин", "напряжение q, мВ", "напряжение d, мВ",
        "напряжение питания, 0,01 В", "ток обмотки A, мА", "ток обмотки B, мА", "сырой код энкодера",
        "исправленный угол, 1/65536 оборота", "шагов за период",
        "мощность из моста в шину, 0,01 Вт (> 0 — возврат при торможении)",
    };
    std::puts("| Код | Сигнал |");
    std::puts("|---|---|");
    for (unsigned c = 0; c < scope::signal_count; c++)
        std::printf("| %u | %s |\n", c, sig_text[c]);
    std::printf("\nБуфер — %u отсчётов `int16` на все каналы; отсчёты каналов чередуются.\n", scope::BUF_SAMPLES);
    std::printf("Читается функцией 04 с адреса 0x%04X.\n", regs::I_SCOPE_DATA);

    std::puts("\n## Входные регистры\n");
    std::puts("| Адрес | Имя | Ед. | Описание |");
    std::puts("|---|---|---|---|");
    for (unsigned i = 0; i < regs::i_count; i++) {
        const regs::InputDesc &d = regs::input_desc(i);
        std::printf("| %u (0x%04X) | %s | %s | %s |\n", i, i, sv(d.name).c_str(), sv(d.unit).c_str(), sv(d.text).c_str());
    }

    std::puts("\n### Биты слова состояния (`status`)\n");
    static const char *const st_text[] = {
        "вход EN разрешает работу", "мотор под управлением (RUN, OPEN или CAL)", "есть авария", "вал в позиции",
        "таблица калибровки загружена", "ток ограничен тепловой моделью I²t", "есть несохранённые параметры",
        "изменён параметр, требующий перезагрузки", "сервисный режим (SWD включён)", "идёт тестовый ход",
        "выполняется длительная команда",
        "сборка «шина» (XRbus): положения в 1/4096 оборота, `Steps/rev` не действует",
    };
    std::puts("| Бит | Значение |");
    std::puts("|---|---|");
    for (unsigned b = 0; b < std::size(st_text); b++)
        std::printf("| %u | %s |\n", b, st_text[b]);

    std::puts("\n### Биты аварий (`faults`)\n");
    static const char *const flt_text[ctl::flt::COUNT] = {
        "ток обмотки выше `OC trip`", "напряжение питания выше `OV limit`", "напряжение питания ниже `UV limit` при включённом моторе",
        "энкодер не видит магнит", "ошибки чётности при чтении энкодера", "ошибка слежения больше `Err limit` дольше `Err time`",
        "температура кристалла выше `Temp max`", "смещение усилителя тока вне допуска (неисправность измерительной цепи)",
        "быстрый контур не уложился в период ШИМ", "предыдущая перезагрузка вызвана сторожевым таймером",
        "XRbus: мотор вёл мастер шины, а кадры перестали приходить (`doc/xrbus.md`)",
        "XRbus: общая линия J3.3 в «0» дольше 1 мс — авария другого привода или аварийный стоп моста",
    };
    std::puts("| Бит | Значение |");
    std::puts("|---|---|");
    for (unsigned b = 0; b < ctl::flt::COUNT; b++)
        std::printf("| %u | %s |\n", b, flt_text[b]);

    std::puts("\n## Загрузчик\n");
    std::printf("Загрузчик занимает первые 8 КБ flash, прошивка начинается с 0x%08X (до %u байт).\n"
                "Он отвечает с теми же адресом, скоростью и чётностью, что и прошивка. Функции 03 и 04\n"
                "по любым адресам возвращают нули, кроме входного регистра %u (`fw_version`): в нём\n"
                "0x%04X — признак загрузчика. Команды — функцией 10h по адресу 0x%04X: первый регистр —\n"
                "код, дальше аргументы; 32-битные числа — двумя регистрами, старшим первым.\n\n",
                boot::APP_BASE, boot::APP_MAX, boot::I_FW_VERSION, boot::BOOT_ID, boot::H_BOOT);
    std::puts("| Код | Регистры за кодом | Действие |");
    std::puts("|---|---|---|");
    std::printf("| %u | размер образа | стереть первую страницу прошивки (с этого момента она недействительна) |\n", boot::CMD_ERASE);
    std::printf("| %u | смещение, данные до %u байт | записать кусок; смещение и длина кратны 4; первый байт — старший байт регистра |\n",
                boot::CMD_WRITE, boot::WRITE_MAX);
    std::printf("| %u | размер, CRC32 | проверить CRC32 образа (как у zlib) и записать первую страницу |\n", boot::CMD_FINISH);
    std::printf("| %u | — | запустить прошивку |\n", boot::CMD_RUN);
    std::printf("| %u | — | остаться в загрузчике (окно после включения питания) |\n", boot::CMD_HOLD);
    std::printf("\nВход в загрузчик — команда %u (`bootloader`) либо команда загрузчику (обычно HOLD) с адресом\n"
                "устройства в первые %u мс после включения питания; другие кадры в этом окне остаются без\n"
                "ответа и прошивку не задерживают. Недописанная прошивка (не было FINISH) не запускается:\n"
                "загрузчик остаётся в себе. Исключения: 02 — смещение за образом, 03 — негодные аргументы\n"
                "или образ не для этого адреса, 04 — ошибка flash или CRC не сошлась.\n",
                app::cmd_bootloader, boot::HOLD_WINDOW_MS);
    return 0;
}
