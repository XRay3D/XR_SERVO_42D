// Проверка обмена клиента с прошивкой без железа: запускает виртуальную плату (sim_pty —
// модель мотора с полной прошивкой) и проводит через Device весь путь настройщика:
// параметры, калибровка, тестовый ход с осциллографом, Tune, сохранение во flash, обновление
// прошивки через загрузчик, подбор отставания потока (FluxFit) на модели с известным отставанием.
//
//   device_check ПУТЬ_К_sim_pty
#include "device.hpp"
#include "flux_fit.hpp"
#include <QCoreApplication>
#include <QFile>
#include <QElapsedTimer>
#include <QProcess>
#include <QTemporaryDir>
#include <QThread>
#include <cstdio>
#include <cstring>
#include <functional>

using namespace Qt::StringLiterals;

namespace {

int s_failed = 0;

void check(bool ok, const char *what)
{
    std::printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok)
        s_failed++;
}

// Крутить цикл событий, пока условие не выполнится.
bool wait(const std::function<bool()> &done, int ms)
{
    QElapsedTimer t;
    t.start();
    while (!done()) {
        if (t.elapsed() > ms)
            return false;
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
        QThread::msleep(2);
    }
    return true;
}

} // namespace

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    if (argc < 2) {
        std::fprintf(stderr, "запуск: device_check ПУТЬ_К_sim_pty\n");
        return 2;
    }
    QTemporaryDir tmp;
    const QString link = tmp.filePath(u"vb"_s);
    QProcess sim;
    sim.setProcessChannelMode(QProcess::ForwardedErrorChannel);
    const QString dump = tmp.filePath(u"dump.bin"_s);
    sim.start(QString::fromLocal8Bit(argv[1]), { u"--link"_s, link, u"--boot-dump"_s, dump });
    if (!sim.waitForStarted() || !wait([&] { return QFile::exists(link); }, 5000)) {
        std::fprintf(stderr, "виртуальная плата не запустилась\n");
        return 2;
    }

    Device dev;
    QObject::connect(&dev, &Device::message, [](Device::Level l, const QString &t) {
        std::printf("      [%s] %s\n", l == Device::Level::error ? "ошибка" : l == Device::Level::warn ? "внимание" : "журнал",
                    qPrintable(t));
    });
    std::vector<std::pair<app::Command, bool>> finished;
    QObject::connect(&dev, &Device::command_finished, [&](app::Command c, bool ok) { finished.emplace_back(c, ok); });
    auto finished_ok = [&](app::Command c, int ms) {
        finished.clear();
        if (!wait([&] { return std::ranges::any_of(finished, [c](auto &f) { return f.first == c; }); }, ms))
            return false;
        return std::ranges::find_if(finished, [c](auto &f) { return f.first == c; })->second;
    };
    auto state_is = [&](ctl::State s) { return dev.telemetry().state == static_cast<uint16_t>(s); };

    ModbusRtu::Settings set;
    set.port = link;
    check(dev.open(set).has_value(), "порт открыт");
    check(wait([&] { return dev.link() == Device::Link::online && dev.params_valid(); }, 5000), "на связи, параметры прочитаны");
    check(dev.telemetry().param_count == P_COUNT && dev.telemetry().fw_version == FW_VERSION, "версия и число параметров совпадают");

    // ---- параметры
    dev.write_param(P_VEL_BW, 150);
    check(wait([&] { return !dev.write_pending(P_VEL_BW); }, 2000) && dev.param(P_VEL_BW) == 150, "запись параметра");
    dev.write_params({ { P_VEL_BW, 100 }, { P_POS_KP, 160 } });
    check(wait([&] { return dev.param(P_POS_KP) == 160 && dev.param(P_VEL_BW) == 100; }, 4000), "запись набора параметров");
    dev.write_param(P_POS_KP, G_PARAM_DESC[P_POS_KP].def);
    wait([&] { return !dev.write_pending(P_POS_KP); }, 2000);

    // ---- калибровка: модель без таблицы, вход EN активен
    check(wait([&] { return state_is(ctl::State::off); }, 3000), "мотор отключён, ждёт калибровки");
    dev.command(app::cmd_calibrate);
    check(finished_ok(app::cmd_calibrate, 180000), "калибровка выполнена");
    check(wait([&] { return dev.telemetry().has(regs::ST_CALIBRATED) && state_is(ctl::State::run); }, 5000),
          "калиброван, серворежим");
    std::printf("      R %u мОм, L %.2f мГн, пар полюсов %u; нелинейность %.2f°\n", *dev.param(P_R_MOHM),
                *dev.param(P_L_10UH) * 0.01, *dev.param(P_POLE_PAIRS), dev.telemetry().cal_nonlin);

    // ---- тестовый ход с осциллографом
    std::optional<ScopeCapture> cap;
    QObject::connect(&dev, &Device::scope_captured, [&](const ScopeCapture &c) { cap = c; });
    ScopeSetup ss;
    ss.ch    = { scope::vel, scope::cmd_vel, scope::none, scope::pos_err };
    ss.trig  = scope::test;
    ss.decim = 20;
    dev.scope_arm(ss, false);
    check(wait([&] { return dev.scope_active(); }, 2000), "осциллограф взведён");
    dev.write_param(P_TEST_DIST, 50); // 0,5 оборота
    wait([&] { return !dev.write_pending(P_TEST_DIST); }, 2000);
    dev.command(app::cmd_test_move);
    check(wait([&] { return cap.has_value(); }, 15000), "запись осциллографа прочитана");
    if (cap) {
        check(cap->signal == std::vector<uint8_t>{ scope::vel, scope::cmd_vel, scope::pos_err } &&
                  cap->slot == std::vector<uint8_t>{ 0, 1, 3 },
              "каналы записи");
        check(cap->data.size() == 3 && cap->data[0].size() == scope::BUF_SAMPLES / 3, "длина записи");
        check(std::abs(cap->dt - 20 / 25000.0) < 1e-9, "шаг по времени");
        const double vmax = std::ranges::max(cap->data[1]);
        std::printf("      наибольшая скорость задания %.1f об/мин\n", vmax);
        check(vmax > 10, "в записи есть ход");
    }
    check(wait([&] { return dev.telemetry().has(regs::ST_TEST); }, 2000), "тестовый ход идёт");
    dev.command(app::cmd_stop);
    check(wait([&] { return !dev.telemetry().has(regs::ST_TEST); }, 5000), "стоп");

    // ---- вращение и защита от команды не в том состоянии
    dev.command(app::cmd_jog_pos);
    check(wait([&] { return dev.telemetry().speed_rpm > 30; }, 5000), "вращение +");
    dev.command(app::cmd_jog_neg); // занято: тест уже идёт
    check(!finished_ok(app::cmd_jog_neg, 2000), "второй тест поверх первого отклонён");
    dev.command(app::cmd_stop);
    check(wait([&] { return std::abs(dev.telemetry().speed_rpm) < 2 && !dev.telemetry().has(regs::ST_TEST); }, 5000),
          "остановился");

    // ---- Tune
    dev.command(app::cmd_tune);
    check(finished_ok(app::cmd_tune, 30000), "Tune выполнен");
    std::printf("      Accel/Amp %u, Flux %u мкВб, Cog %u мА / %u°\n", *dev.param(P_ACCEL_A), *dev.param(P_FLUX),
                *dev.param(P_COG_AMP), *dev.param(P_COG_PH));

    // ---- сохранение
    check(wait([&] { return dev.telemetry().has(regs::ST_DIRTY); }, 2000), "есть несохранённое");
    dev.command(app::cmd_save);
    check(finished_ok(app::cmd_save, 5000), "сохранено во flash");
    check(wait([&] { return !dev.telemetry().has(regs::ST_DIRTY); }, 2000), "несохранённого нет");

    // ---- обновление прошивки: образ с векторами на APP_BASE и случайным телом
    {
        QByteArray img(20000, Qt::Uninitialized);
        uint32_t   x = 12345;
        for (auto &c : img) {
            x = x * 1103515245u + 12345u;
            c = static_cast<char>(x >> 16);
        }
        const uint32_t vec[2] = { 0x20004000u, boot::APP_BASE + 0x1C9u };
        std::memcpy(img.data(), vec, sizeof vec);
        check(fw::check_image(std::span(reinterpret_cast<const uint8_t *>(img.constData()), 20000u)).isEmpty(),
              "образ годится");
        const uint32_t bad[2] = { 0x20004000u, boot::BOOT_BASE + 0x1C9u };
        QByteArray old = img;
        std::memcpy(old.data(), bad, sizeof bad);
        check(!fw::check_image(std::span(reinterpret_cast<const uint8_t *>(old.constData()), 20000u)).isEmpty(),
              "образ без загрузчика отклонён");

        std::optional<bool> upd_ok;
        int                 last_pct = -1;
        auto c1 = QObject::connect(&dev, &Device::update_finished, [&](bool ok, const QString &) { upd_ok = ok; });
        auto c2 = QObject::connect(&dev, &Device::update_progress, [&](int pct, const QString &) { last_pct = pct; });
        QElapsedTimer t;
        t.start();
        dev.update_firmware(img);
        check(wait([&] { return upd_ok.has_value(); }, 30000) && *upd_ok, "прошивка обновлена");
        std::printf("      за %.1f с\n", t.elapsed() / 1000.0);
        check(last_pct == 100, "ход дошёл до 100 %");
        QFile f(dump);
        check(f.open(QIODevice::ReadOnly) && f.readAll() == img, "образ в загрузчике совпадает с файлом");
        check(dev.link() == Device::Link::online && !dev.in_bootloader() && dev.telemetry().fw_version == FW_VERSION,
              "прошивка снова на связи");
        check(wait([&] { return dev.params_valid(); }, 3000), "параметры перечитаны");
        QObject::disconnect(c1);
        QObject::disconnect(c2);
    }

    // ---- перезапуск и SWD
    dev.command(app::cmd_service);
    check(wait([&] { return dev.telemetry().has(regs::ST_SERVICE); }, 2000), "SWD включён командой");
    dev.command(app::cmd_reboot);
    check(wait([&] { return finished.size() && finished.back().first == app::cmd_reboot; }, 3000), "перезапуск принят");

    // ---- потеря связи
    sim.terminate();
    sim.waitForFinished(3000);
    check(wait([&] { return dev.link() != Device::Link::online; }, 5000), "пропажа платы замечена");
    dev.close();

    // ---- восстановление: прошивка не отвечает, загрузчик ловится в окне после включения
    {
        const QString link2 = tmp.filePath(u"vb2"_s), dump2 = tmp.filePath(u"dump2.bin"_s);
        QProcess sim2;
        sim2.setProcessChannelMode(QProcess::ForwardedErrorChannel);
        sim2.start(QString::fromLocal8Bit(argv[1]), { u"--link"_s, link2, u"--boot-dump"_s, dump2, u"--power-on"_s, u"4000"_s });
        check(sim2.waitForStarted() && wait([&] { return QFile::exists(link2); }, 5000), "вторая плата: окно загрузчика");
        Device d2;
        ModbusRtu::Settings s2;
        s2.port = link2;
        check(d2.open(s2).has_value() && wait([&] { return d2.link() == Device::Link::lost; }, 3000),
              "в окне на опрос не отвечает");
        QByteArray img(3000, '\x5A');
        const uint32_t vec[2] = { 0x20004000u, boot::APP_BASE + 0x101u };
        std::memcpy(img.data(), vec, sizeof vec);
        std::optional<bool> ok2;
        QObject::connect(&d2, &Device::update_finished, [&](bool ok, const QString &) { ok2 = ok; });
        d2.update_firmware(img);
        check(wait([&] { return ok2.has_value(); }, 20000) && *ok2, "обновление через HOLD");
        QFile f(dump2);
        check(f.open(QIODevice::ReadOnly) && f.readAll() == img, "образ совпадает");
        d2.close();
        sim2.terminate();
        sim2.waitForFinished(3000);
    }

    // ---- подбор отставания потока: у мотора модели поток отстаёт на 8° и 4 мкс, таблица
    // энкодера идеальная, параметры мотора — как у модели (вместо калибровки и Tune)
    {
        const QString link3 = tmp.filePath(u"vb3"_s);
        QProcess sim3;
        sim3.setProcessChannelMode(QProcess::ForwardedErrorChannel);
        sim3.start(QString::fromLocal8Bit(argv[1]), { u"--link"_s, link3, u"--calibrated"_s, u"--lag"_s, u"8,4"_s });
        check(sim3.waitForStarted() && wait([&] { return QFile::exists(link3); }, 5000), "третья плата: поток отстаёт");
        Device d3;
        QObject::connect(&d3, &Device::message, [](Device::Level l, const QString &t) {
            if (l != Device::Level::info)
                std::printf("      [%s] %s\n", l == Device::Level::error ? "ошибка" : "внимание", qPrintable(t));
        });
        ModbusRtu::Settings s3;
        s3.port = link3;
        check(d3.open(s3).has_value() && wait([&] { return d3.link() == Device::Link::online && d3.params_valid(); }, 5000),
              "на связи");
        d3.write_params({ { P_R_MOHM, 1800 }, { P_L_10UH, 300 }, { P_FLUX, 3340 }, { P_ACCEL_A, 4922 } });
        check(wait([&] { return d3.param(P_FLUX) == 3340 && d3.param(P_ACCEL_A) == 4922; }, 5000) &&
                  wait([&] { return d3.telemetry().state == static_cast<uint16_t>(ctl::State::run); }, 3000),
              "параметры мотора записаны, серворежим");

        FluxFit ff(&d3);
        std::optional<bool> done;
        int rows = 0;
        QObject::connect(&ff, &FluxFit::finished, [&](bool ok, const QString &t) {
            done = ok;
            std::printf("      итог подбора: %s\n", qPrintable(t));
        });
        QObject::connect(&ff, &FluxFit::row_added, [&](const FluxFit::Row &r) {
            rows++;
            std::printf("      проход %d, %5.0f об/мин: id %5.0f мА, отставание %5.1f°, Ld %.2f мГн %s\n", r.pass, r.rpm,
                        r.id_ma, r.angle_deg, r.ld_mh, qPrintable(r.note));
        });
        check(ff.can_start().isEmpty(), "подбор можно начинать");
        std::printf("      план: %s\n", qPrintable(ff.plan_text(true)));
        QElapsedTimer t;
        t.start();
        ff.start(true);
        check(wait([&] { return done.has_value(); }, 120000) && *done, "подбор выполнен");
        std::printf("      за %.1f с, точек %d\n", t.elapsed() / 1000.0, rows);
        const FluxFit::Result &r = ff.result();
        std::printf("      Flux lag %.1f°, Flux delay %.0f мкс, смещение %.1f°, Ld %.2f мГн, питание %.1f В\n", r.lag, r.delay,
                    r.offset_deg, r.ld_mh, r.vbus);
        check(std::isfinite(r.offset_deg) && std::abs(r.offset_deg) < 1.0, "смещения осей у модели нет");
        // Отставание у модели: 8° + 4 мкс → на 500 и 900 об/мин 9,2° и 10,2°.
        auto comp = [&](double rpm) { return fit::comp_deg(r.lag, r.delay, rpm, 50); };
        check(std::abs(comp(500) - fit::comp_deg(8, 4, 500, 50)) < 1.5 && std::abs(comp(900) - fit::comp_deg(8, 4, 900, 50)) < 1.5,
              "поправка совпадает с отставанием модели до 1,5°");
        check(std::isfinite(r.ld_mh) && std::abs(r.ld_mh - 3.0) < 0.45, "индуктивность на ходу — около 3 мГн модели");
        check(wait([&] { return d3.param(P_FLUX_LAG) == 0 && d3.param(P_FLUX_DLY) == 0 && d3.param(P_TEST_VEL) == G_PARAM_DESC[P_TEST_VEL].def &&
                                d3.param(P_REGEN_W) == G_PARAM_DESC[P_REGEN_W].def; }, 4000),
              "параметры хода возвращены");
        check(d3.telemetry().faults == 0 && !d3.telemetry().has(regs::ST_TEST), "без аварий, мотор стоит");

        // Прерывание посреди подбора.
        done.reset();
        ff.start(false);
        wait([&] { return d3.telemetry().has(regs::ST_TEST); }, 5000);
        ff.abort();
        check(wait([&] { return done.has_value(); }, 8000) && !*done, "подбор прерывается");
        check(wait([&] { return !d3.telemetry().has(regs::ST_TEST) && std::abs(d3.telemetry().speed_rpm) < 5; }, 5000),
              "после прерывания мотор остановлен");
        check(d3.param(P_TEST_ACC) == G_PARAM_DESC[P_TEST_ACC].def, "после прерывания параметры возвращены");
        d3.close();
        sim3.terminate();
        sim3.waitForFinished(3000);
    }

    std::printf("\n%s: ошибок %d\n", s_failed ? "ПРОВАЛ" : "УСПЕХ", s_failed);
    return s_failed ? 1 : 0;
}
