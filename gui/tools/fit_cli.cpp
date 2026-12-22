// Подбор отставания потока (вкладка «Подбор» настройщика) из командной строки: тот же класс
// FluxFit, без окна. Вал крутится десятки оборотов в обе стороны — он должен быть свободен.
//
//   fit_cli ПОРТ АДРЕС [--baud N] [--no-ld] [--apply] [--save]
//
// --no-ld — не мерить индуктивность на ходу (без точек выше скорости, где ЭДС равна питанию);
// --apply — записать найденные Flux lag и Flux delay в привод (в ОЗУ); --save — и во flash.
#include "device.hpp"
#include "flux_fit.hpp"
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QThread>
#include <cmath>
#include <cstdio>
#include <functional>
#include <optional>

using namespace Qt::StringLiterals;

namespace {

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

int fail(const char *why)
{
    std::printf("ОШИБКА: %s\n", why);
    return 1;
}

} // namespace

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    const QStringList args = app.arguments();
    if (args.size() < 3) {
        std::printf("fit_cli ПОРТ АДРЕС [--baud N] [--no-ld] [--apply] [--save]\n");
        return 2;
    }
    ModbusRtu::Settings set;
    set.port = args[1];
    set.addr = static_cast<uint8_t>(args[2].toUInt());
    bool with_ld = true, apply = false, save = false;
    for (int k = 3; k < args.size(); k++) {
        if (args[k] == u"--baud"_s && k + 1 < args.size())
            set.baud = args[++k].toInt();
        else if (args[k] == u"--no-ld"_s)
            with_ld = false;
        else if (args[k] == u"--apply"_s)
            apply = true;
        else if (args[k] == u"--save"_s)
            apply = save = true;
        else
            return fail("неизвестный ключ");
    }

    Device dev;
    QObject::connect(&dev, &Device::message, [](Device::Level l, const QString &t) {
        if (l != Device::Level::info)
            std::printf("  [%s] %s\n", l == Device::Level::error ? "ошибка" : "внимание", qPrintable(t));
    });
    if (const auto r = dev.open(set); !r) {
        std::printf("ОШИБКА: %s\n", qPrintable(r.error()));
        return 1;
    }
    if (!wait([&] { return dev.link() == Device::Link::online && dev.params_valid() && dev.has_telemetry(); }, 8000))
        return fail("нет связи с приводом");

    // Авария с прошлого раза (вал трогали рукой) — сбросить.
    if (dev.telemetry().state == static_cast<uint16_t>(ctl::State::fault)) {
        std::printf("авария %#x — сбрасываю\n", dev.telemetry().faults);
        dev.command(app::cmd_clear_fault);
        wait([&] { return dev.telemetry().state != static_cast<uint16_t>(ctl::State::fault); }, 3000);
    }

    FluxFit ff(&dev);
    if (const QString why = ff.can_start(); !why.isEmpty()) {
        std::printf("ОШИБКА: %s\n", qPrintable(why));
        return 1;
    }
    std::printf("план: %s\n", qPrintable(ff.plan_text(with_ld)));
    std::fflush(stdout);

    std::optional<bool> done;
    QObject::connect(&ff, &FluxFit::finished, [&](bool ok, const QString &t) {
        done = ok;
        std::printf("итог: %s\n", qPrintable(t));
    });
    QObject::connect(&ff, &FluxFit::row_added, [&](const FluxFit::Row &r) {
        std::printf("  проход %d, %6.0f об/мин: iq %5.0f мА, id %5.0f мА, отставание %5.1f°, Ld %.2f мГн %s\n", r.pass, r.rpm,
                    r.iq_ma, r.id_ma, r.angle_deg, r.ld_mh, qPrintable(r.note));
        std::fflush(stdout);
    });
    QElapsedTimer t;
    t.start();
    ff.start(with_ld);
    if (!wait([&] { return done.has_value(); }, 240'000)) {
        ff.abort();
        wait([&] { return !ff.running(); }, 10'000);
        return fail("подбор не кончился за 240 с — прерван");
    }
    wait([&] { return !ff.running(); }, 10'000);
    const FluxFit::Result &r = ff.result();
    std::printf("за %.0f с: Flux lag %.1f° (было %.1f), Flux delay %.0f мкс (было %.0f), смещение осей %.1f°, Ld %.2f мГн "
                "(L phase %.2f), питание %.1f В\n",
                t.elapsed() / 1000.0, r.lag, r.lag_was, r.delay, r.delay_was, r.offset_deg, r.ld_mh, r.l_was_mh, r.vbus);
    std::printf("состояние: state %u, аварии %#x\n", dev.telemetry().state, dev.telemetry().faults);
    if (!*done || !std::isfinite(r.lag) || !std::isfinite(r.delay))
        return 1;

    if (apply) {
        const auto lag = static_cast<uint16_t>(std::lround(r.lag * 10)), dly = static_cast<uint16_t>(std::lround(r.delay));
        // Ждём именно конца записи: param() сразу отдаёт новое значение из локальной копии.
        std::optional<int> bad;
        const auto conn = QObject::connect(&dev, &Device::batch_written, [&](int, int failed) { bad = failed; });
        dev.write_params({ { P_FLUX_LAG, lag }, { P_FLUX_DLY, dly } });
        const bool written = wait([&] { return bad.has_value(); }, 5000) && *bad == 0;
        QObject::disconnect(conn);
        if (!written || !wait([&] { return dev.param(P_FLUX_LAG) == lag && dev.param(P_FLUX_DLY) == dly; }, 5000))
            return fail("Flux lag и Flux delay не записались");
        std::printf("записано в привод: Flux lag %.1f°, Flux delay %u мкс\n", lag / 10.0, dly);
    }
    if (save) {
        std::optional<bool> saved;
        QObject::connect(&dev, &Device::command_finished, [&](app::Command c, bool ok) {
            if (c == app::cmd_save)
                saved = ok;
        });
        dev.command(app::cmd_save);
        if (!wait([&] { return saved.has_value(); }, 8000) || !*saved)
            return fail("сохранение во flash не прошло");
        std::printf("сохранено во flash\n");
    }
    return 0;
}
