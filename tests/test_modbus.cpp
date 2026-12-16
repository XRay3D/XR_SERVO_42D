// Modbus RTU: разбор кадров, исключения, карта регистров.
#include "check.hpp"
#include "core/app.hpp"
#include "core/crc.hpp"
#include "core/ctl.hpp"
#include "core/modbus.hpp"
#include "core/params.hpp"
#include "core/regs.hpp"
#include "core/scope.hpp"
#include "hal_host.hpp"
#include "sim_rig.hpp"
#include <vector>

using Frame = std::vector<uint8_t>;

static Frame with_crc(Frame f)
{
    uint16_t c = crc16_modbus(f);
    f.push_back(static_cast<uint8_t>(c));
    f.push_back(static_cast<uint8_t>(c >> 8));
    return f;
}

static Frame ask(const Frame &body, uint8_t addr = 1)
{
    std::array<uint8_t, modbus::MAX_FRAME> resp;
    Frame    req = with_crc(body);
    unsigned n   = modbus::handle(req, resp, addr);
    Frame    out(resp.begin(), resp.begin() + n);
    if (n >= 2) { // CRC ответа обязан сходиться
        CHECK(crc16_modbus(std::span(out).first(n - 2)) == (out[n - 2] | out[n - 1] << 8));
        out.resize(n - 2);
    }
    return out;
}

static uint16_t rd(const Frame &f, unsigned k) { return static_cast<uint16_t>(f[3 + 2 * k] << 8 | f[4 + 2 * k]); }

int main()
{
    host::reset();
    Rig rig;
    rig.init_app();
    rig.run(0.25); // INIT → OFF

    section("чтение и запись параметров");
    Frame r = ask({ 1, 0x03, 0, P_POS_KP, 0, 2 });
    CHECK(r.size() == 7 && r[1] == 0x03 && r[2] == 4);
    CHECK(rd(r, 0) == G_PARAM_DESC[P_POS_KP].def && rd(r, 1) == G_PARAM_DESC[P_POS_KP + 1].def);

    r = ask({ 1, 0x06, 0, P_POS_KP, 0x01, 0x2C }); // 300
    CHECK((r == Frame{ 1, 0x06, 0, P_POS_KP, 0x01, 0x2C }));
    CHECK(g_par[P_POS_KP] == 300);

    r = ask({ 1, 0x10, 0, P_VEL_BW, 0, 2, 4, 0, 80, 0, 200 }); // Vel BW = 80, Vel Ki = 200
    CHECK((r == Frame{ 1, 0x10, 0, P_VEL_BW, 0, 2 }));
    CHECK(g_par[P_VEL_BW] == 80 && g_par[P_VEL_KI] == 200);

    section("исключения");
    r = ask({ 1, 0x06, 0, P_POS_KP, 0xFF, 0xFF }); // вне диапазона
    CHECK((r == Frame{ 1, 0x86, 3 }));
    r = ask({ 1, 0x03, 0x05, 0x00, 0, 1 }); // нет такого адреса
    CHECK((r == Frame{ 1, 0x83, 2 }));
    r = ask({ 1, 0x03, 0, 0, 0, 126 }); // слишком много регистров
    CHECK((r == Frame{ 1, 0x83, 3 }));
    r = ask({ 1, 0x2B, 0, 0 }); // неизвестная функция
    CHECK((r == Frame{ 1, 0xAB, 1 }));
    r = ask({ 1, 0x10, 0, P_VEL_BW, 0, 2, 3, 0, 80, 0 }); // длина не сходится
    CHECK((r == Frame{ 1, 0x90, 3 }));

    section("адресация");
    CHECK(ask({ 2, 0x03, 0, 0, 0, 1 }).empty());           // чужой адрес
    CHECK(ask({ 0, 0x06, 0, P_POS_KP, 0, 250 }).empty());  // широковещательная запись: без ответа…
    CHECK(g_par[P_POS_KP] == 250);                         // …но исполнена
    // Адрес широковещательно не меняется: иначе все приводы шины получили бы один адрес.
    CHECK(ask({ 0, 0x06, 0, P_MB_ADDR, 0, 7 }).empty());
    CHECK(g_par[P_MB_ADDR] == G_PARAM_DESC[P_MB_ADDR].def);
    CHECK(ask({ 0, 0x10, 0, P_MB_ADDR, 0, 1, 2, 0, 7 }).empty());
    CHECK(g_par[P_MB_ADDR] == G_PARAM_DESC[P_MB_ADDR].def);
    // Из команд широковещательно — только стоп, сброс аварии, сохранение.
    CHECK(ask({ 0, 0x06, regs::H_CMD >> 8, regs::H_CMD & 0xFF, 0, app::cmd_calibrate }).empty());
    rig.run(0.01);
    CHECK(app::g_status.cal_stage != app::CalStage::running);
    CHECK(ask({ 1, 0x06, 0, P_MB_ADDR, 0, 7 }).size() == 6); // по своему адресу — можно
    CHECK(g_par[P_MB_ADDR] == 7);
    params::set(P_MB_ADDR, G_PARAM_DESC[P_MB_ADDR].def, false);
    {
        std::array<uint8_t, modbus::MAX_FRAME> resp;
        Frame bad = with_crc({ 1, 0x03, 0, 0, 0, 1 });
        bad.back() ^= 0x55;
        CHECK(modbus::handle(bad, resp, 1) == 0); // ошибка CRC
        CHECK(modbus::handle(std::span(bad).first(3), resp, 1) == 0);
    }

    section("входные регистры");
    rig.run(0.005); // фон замечает изменение параметров
    r = ask({ 1, 0x04, 0, 0, 0, regs::i_count });
    CHECK(r.size() == 3u + 2 * regs::i_count);
    CHECK(rd(r, regs::i_state) == static_cast<uint16_t>(ctl::State::off));
    CHECK(rd(r, regs::i_faults) == 0);
    CHECK((rd(r, regs::i_status) & regs::ST_CALIBRATED) == 0);
    CHECK((rd(r, regs::i_status) & regs::ST_DIRTY) != 0); // параметры меняли, не сохраняли
    CHECK_NEAR(rd(r, regs::i_vbus), 2350, 30);
    CHECK(rd(r, regs::i_fw_version) == FW_VERSION && rd(r, regs::i_param_count) == P_COUNT);
    r = ask({ 1, 0x04, 0, regs::i_count, 0, 1 });
    CHECK((r == Frame{ 1, 0x84, 2 }));

    section("команды");
    r = ask({ 1, 0x06, 0x01, 0x00, 0, 99 }); // нет такой команды
    CHECK((r == Frame{ 1, 0x86, 3 }));
    r = ask({ 1, 0x06, 0x01, 0x00, 0, app::cmd_jog_pos }); // мотор отключён: занято
    CHECK((r == Frame{ 1, 0x86, 6 }));
    r = ask({ 1, 0x06, 0x01, 0x00, 0, app::cmd_save });
    CHECK(r.size() == 6);
    r = ask({ 1, 0x03, 0x01, 0x00, 0, 1 });
    CHECK(rd(r, 0) == static_cast<uint16_t>(app::Last::in_progress));
    rig.run(0.05);
    r = ask({ 1, 0x03, 0x01, 0x00, 0, 1 });
    CHECK(rd(r, 0) == static_cast<uint16_t>(app::Last::ok));
    r = ask({ 1, 0x04, 0, 0, 0, 1 });
    CHECK((rd(r, 0) & regs::ST_DIRTY) == 0);
    params::set_defaults();
    CHECK(storage::load_params() && g_par[P_POS_KP] == 250); // сохранённое пережило сброс

    section("осциллограф");
    r = ask({ 1, 0x10, 0x01, 0x11, 0, 6, 12, 0, scope::now, 0, 2, 0, scope::ia, 0, scope::ib, 0, 0, 0, scope::vbus });
    CHECK(r.size() == 6);
    r = ask({ 1, 0x06, 0x01, 0x13, 0, 200 }); // нет такого сигнала
    CHECK((r == Frame{ 1, 0x86, 3 }));
    r = ask({ 1, 0x06, 0x01, 0x10, 0, 1 }); // взвести
    CHECK(r.size() == 6);
    rig.run(0.1);
    r = ask({ 1, 0x04, 0, regs::i_scope_state, 0, 3 });
    CHECK(rd(r, 0) == static_cast<uint16_t>(scope::State::done));
    CHECK(rd(r, 1) == 1023 && rd(r, 2) == 3); // 341 отсчёт × 3 канала
    r = ask({ 1, 0x04, 0x10, 0x00, 0, 6 });
    CHECK(r.size() == 15);
    CHECK_NEAR(static_cast<int16_t>(rd(r, 2)), 2350, 40); // третий канал — напряжение питания
    CHECK_NEAR(static_cast<int16_t>(rd(r, 5)), 2350, 40);
    CHECK_ABS_LE(static_cast<int16_t>(rd(r, 0)), 30);     // токи около нуля
    r = ask({ 1, 0x04, 0x14, 0x00, 0, 1 });               // за концом буфера
    CHECK((r == Frame{ 1, 0x84, 2 }));

    section("обмен через UART");
    host::uart_inject(with_crc({ 1, 0x03, 0, P_MB_ADDR, 0, 1 }));
    rig.run(0.005);
    Frame tx = host::uart_take_tx();
    CHECK(tx.size() == 7 && tx[0] == 1 && tx[4] == 1);

    return finish();
}
