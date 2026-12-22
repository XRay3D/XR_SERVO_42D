// Виртуальная плата: модель мотора с полной прошивкой (app, Modbus) за псевдотерминалом.
// Нужна, чтобы проверять клиенты (gui/, tools/servoctl.py) без железа.
//
//   sim_pty [--link ПУТЬ] [--calibrated] [--en 0|1] [--speed K] [--boot-dump ФАЙЛ] [--power-on МС]
//           [--lag ГРАД,МКС]
//
//   --link ПУТЬ    сделать символьную ссылку на псевдотерминал (например, /tmp/xr_servo_42d)
//   --calibrated   сразу загрузить идеальную таблицу энкодера (без калибровки)
//   --en 0|1       уровень входа EN (по умолчанию 1: при настройке по умолчанию мотор разрешён)
//   --speed K      темп модели относительно реального времени (по умолчанию 1)
//   --boot-dump ФАЙЛ  куда сохранить образ, записанный через загрузчик (по команде RUN)
//   --power-on МС     начать с окна загрузчика после включения длиной МС (на плате — 400 мс):
//                     в нём отвечает только на команду HOLD, без неё запускается прошивка
//   --lag ГРАД,МКС    у мотора модели поток отстаёт от ротора: постоянная часть (электрические
//                     градусы) и запаздывание (мкс) — для проверки подбора Flux lag / Flux delay
//
// Команды Reboot и Bootloader переводят плату в загрузчик (src/boot/loader.cpp) с flash в
// памяти; после RUN (или сразу при Reboot) прошивка продолжает работу с прежним состоянием —
// честный перезапуск со статическими переменными app.cpp возможен только новым процессом.
//
// Скорость обмена у псевдотерминала не имеет значения: клиент может выбрать любую.
// Адрес устройства — параметр MB addr (по умолчанию 1).
#include "boot/loader.hpp"
#include "core/app.hpp"
#include "core/ctl.hpp"
#include "core/modbus.hpp"
#include "core/params.hpp"
#include "hal_host.hpp"
#include "sim_rig.hpp"
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <optional>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

volatile std::sig_atomic_t s_stop = 0;

// Flash загрузчика: вся область прошивки. Сначала в ней «старая прошивка» — только вектора.
std::vector<uint8_t> s_flash(boot::APP_END - boot::BOOT_BASE, 0xFF);

uint8_t *at(uint32_t addr) { return &s_flash[addr - boot::BOOT_BASE]; }

const boot::Flash SIM_FLASH{
    [](uint32_t addr) {
        if (addr < boot::APP_BASE || addr >= boot::APP_END || addr % boot::PAGE)
            return false;
        std::memset(at(addr), 0xFF, boot::PAGE);
        return true;
    },
    [](uint32_t addr, uint32_t w) {
        if (addr < boot::APP_BASE || addr >= boot::APP_END || addr % 4)
            return false;
        uint32_t old;
        std::memcpy(&old, at(addr), 4);
        w &= old; // запись только сбрасывает биты
        std::memcpy(at(addr), &w, 4);
        return true;
    },
    [](uint32_t addr) {
        uint32_t w;
        std::memcpy(&w, at(addr), 4);
        return w;
    },    [] {},
};

void put32(uint32_t addr, uint32_t w) { std::memcpy(at(addr), &w, 4); }

// Длина запроса по коду функции; 0 — пока неизвестна.
size_t expected_len(const std::vector<uint8_t> &b)
{
    if (b.size() < 2)
        return 0;
    switch (b[1]) {
    case 0x03:
    case 0x04:
    case 0x06: return 8;
    case 0x10: return b.size() >= 7 ? 9u + b[6] : 0;
    default:   return 0;
    }
}

} // namespace

int main(int argc, char **argv)
{
    const char *link = nullptr;
    bool        calibrated = false;
    bool        en = true;
    double      speed = 1.0;
    const char *boot_dump = nullptr;
    double      power_on  = 0.0; // окно загрузчика при старте, с
    double      lag_deg = 0.0, lag_us = 0.0;
    double      coulomb = -1.0; // сухое трение оси, Н·м (меньше нуля — как у модели)
    for (int i = 1; i < argc; i++) {
        std::string k = argv[i];
        if (k == "--calibrated")
            calibrated = true;
        else if (k == "--link" && i + 1 < argc)
            link = argv[++i];
        else if (k == "--en" && i + 1 < argc)
            en = std::atoi(argv[++i]) != 0;
        else if (k == "--speed" && i + 1 < argc)
            speed = std::atof(argv[++i]);
        else if (k == "--boot-dump" && i + 1 < argc)
            boot_dump = argv[++i];
        else if (k == "--power-on" && i + 1 < argc)
            power_on = std::atof(argv[++i]) * 1e-3;
        else if (k == "--lag" && i + 1 < argc && std::sscanf(argv[i + 1], "%lf,%lf", &lag_deg, &lag_us) == 2)
            i++;
        else if (k == "--coulomb" && i + 1 < argc)
            coulomb = std::atof(argv[++i]);
        else {
            std::fprintf(stderr, "ключи: [--link ПУТЬ] [--calibrated] [--en 0|1] [--speed K] [--boot-dump ФАЙЛ] [--power-on МС] [--lag ГРАД,МКС] [--coulomb Н·м]\n");
            return 2;
        }
    }
    if (!(speed > 0.0))
        speed = 1.0;

    const int master = posix_openpt(O_RDWR | O_NOCTTY);
    if (master < 0 || grantpt(master) != 0 || unlockpt(master) != 0) {
        std::perror("posix_openpt");
        return 1;
    }
    const std::string slave_name = ptsname(master);
    // Держим вторую сторону открытой: иначе, пока клиент не подключён, чтение даёт EIO.
    const int slave_keep = open(slave_name.c_str(), O_RDWR | O_NOCTTY);
    if (slave_keep >= 0) {
        termios t{};
        tcgetattr(slave_keep, &t);
        cfmakeraw(&t);
        tcsetattr(slave_keep, TCSANOW, &t);
    }
    fcntl(master, F_SETFL, fcntl(master, F_GETFL) | O_NONBLOCK);
    if (link) {
        unlink(link);
        if (symlink(slave_name.c_str(), link) != 0)
            std::perror("symlink");
    }

    std::signal(SIGINT, [](int) { s_stop = 1; });
    std::signal(SIGTERM, [](int) { s_stop = 1; });

    put32(boot::APP_BASE, 0x20004000u);
    put32(boot::APP_BASE + 4, boot::APP_BASE + 0x101u);
    std::optional<boot::Loader> loader; // есть — плата в загрузчике

    host::reset();
    host::en_pin = en;
    Rig rig;
    rig.init_app();
    rig.m.flux_lag   = lag_deg * M_PI / 180.0;
    rig.m.flux_delay = lag_us * 1e-6;
    if (coulomb >= 0.0)
        rig.m.m_coulomb = coulomb;
    if (calibrated) {
        rig.ideal_lut();
        g_ctl.calibrated = true;
    }

    if (power_on > 0.0) {
        loader.emplace(SIM_FLASH);
        loader->set_quiet(true);
        host::boot_addr = static_cast<uint8_t>(g_par[P_MB_ADDR]);
    }
    std::printf("виртуальная плата: %s%s%s\n", slave_name.c_str(), link ? " → " : "", link ? link : "");
    std::fflush(stdout);

    using clock = std::chrono::steady_clock;
    const auto t0       = clock::now();
    double     sim_t    = 0.0;
    auto       last_rx  = clock::now();
    auto       last_rep = clock::now();
    std::vector<uint8_t> rx;

    while (!s_stop) {
        // Миллисекунда модели: фон (app::poll, modbus::poll) отрабатывает внутри. В загрузчике
        // модель стоит (мост в тормозе), кадры разбирает он.
        if (!loader)
            for (int k = 0; k < 25; k++)
                rig.tick();
        sim_t += 1e-3;

        auto tx = host::uart_take_tx();
        if (!tx.empty() && write(master, tx.data(), tx.size()) < 0)
            std::perror("write");

        uint8_t buf[256];
        ssize_t n;
        while ((n = read(master, buf, sizeof buf)) > 0) {
            rx.insert(rx.end(), buf, buf + n);
            last_rx = clock::now();
        }
        // Кадр готов, когда пришла вся длина по коду функции либо после паузы 5 мс.
        const size_t need = expected_len(rx);
        if (!rx.empty() && ((need && rx.size() >= need) || clock::now() - last_rx > std::chrono::milliseconds(5))) {
            const size_t len = need && rx.size() >= need ? need : rx.size();
            if (loader) {
                std::array<uint8_t, 260> resp{};
                const unsigned m = loader->handle(std::span(rx).first(len), resp, host::boot_addr);
                if (m && write(master, resp.data(), m) < 0)
                    std::perror("write");
                if (loader->run_requested()) {
                    std::fprintf(stderr, "загрузчик: RUN, прошивка продолжает работу\n");
                    if (boot_dump) {
                        // Образ — до последнего не стёртого слова.
                        size_t end = boot::APP_END - boot::APP_BASE;
                        while (end > 0 && *at(boot::APP_BASE + static_cast<uint32_t>(end) - 1) == 0xFF)
                            end--;
                        end = (end + 3) & ~size_t{ 3 };
                        if (FILE *f = std::fopen(boot_dump, "wb")) {
                            std::fwrite(at(boot::APP_BASE), 1, end, f);
                            std::fclose(f);
                        }
                    }
                    loader.reset();
                }
            } else {
                host::uart_inject(std::span(rx).first(len));
            }
            rx.erase(rx.begin(), rx.begin() + static_cast<long>(len));
        }

        // Темп: модель не убегает вперёд реального времени.
        const auto wall   = std::chrono::duration<double>(clock::now() - t0).count() * speed;
        if (sim_t > wall)
            std::this_thread::sleep_for(std::chrono::duration<double>((sim_t - wall) / speed));
        if (clock::now() - last_rep > std::chrono::seconds(10)) {
            last_rep = clock::now();
            const double real = std::chrono::duration<double>(last_rep - t0).count();
            if (sim_t < real * speed * 0.9)
                std::fprintf(stderr, "модель отстаёт: %.1f с модели за %.1f с\n", sim_t, real);
        }
        if (loader && power_on > 0.0) { // окно после включения
            if (loader->held()) {
                std::fprintf(stderr, "загрузчик: HOLD в окне после включения\n");
                loader->set_quiet(false);
                power_on = 0.0;
            } else if (sim_t >= power_on) {
                loader.reset();
                power_on = 0.0;
            }
        }
        if (host::reboot == 2 && !loader) {
            std::fprintf(stderr, "переход в загрузчик (адрес %u)\n", host::boot_addr);
            loader.emplace(SIM_FLASH);
        } else if (host::reboot == 1) {
            std::fprintf(stderr, "перезапуск: прошивка продолжает работу с прежним состоянием\n");
        }
        host::reboot = 0;
    }
    if (link)
        unlink(link);
    if (slave_keep >= 0)
        close(slave_keep);
    close(master);
    return 0;
}
