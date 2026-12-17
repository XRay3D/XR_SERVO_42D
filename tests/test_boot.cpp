// Загрузчик: разбор кадров и запись образа (src/boot/loader.cpp) на flash в памяти.
#include "boot/loader.hpp"
#include "check.hpp"
#include "core/crc.hpp"
#include <algorithm>
#include <cstring>
#include <random>
#include <vector>

namespace {

std::vector<uint8_t> g_flash(boot::APP_END - boot::BOOT_BASE, 0xFF);
unsigned g_erases;

uint8_t *at(uint32_t a) { return &g_flash[a - boot::BOOT_BASE]; }

const boot::Flash FLASH{
    [](uint32_t a) {
        if (a < boot::APP_BASE || a >= boot::APP_END || a % boot::PAGE)
            return false;
        std::memset(at(a), 0xFF, boot::PAGE);
        g_erases++;
        return true;
    },
    [](uint32_t a, uint32_t w) {
        if (a < boot::APP_BASE || a >= boot::APP_END || a % 4)
            return false;
        uint32_t old;
        std::memcpy(&old, at(a), 4);
        w &= old;
        std::memcpy(at(a), &w, 4);
        return true;
    },
    [](uint32_t a) {
        uint32_t w;
        std::memcpy(&w, at(a), 4);
        return w;
    },
    [] {},
};

constexpr uint8_t ADDR = 7;

std::vector<uint8_t> frame(std::vector<uint8_t> f)
{
    const uint16_t c = crc16_modbus(f);
    f.push_back(static_cast<uint8_t>(c));
    f.push_back(static_cast<uint8_t>(c >> 8));
    return f;
}

// Запись нескольких регистров по H_BOOT: команда и её регистры.
std::vector<uint8_t> cmd(const std::vector<uint16_t> &regs, uint8_t addr = ADDR)
{
    std::vector<uint8_t> f = { addr, 0x10, boot::H_BOOT >> 8, boot::H_BOOT & 0xFF, 0,
                               static_cast<uint8_t>(regs.size()), static_cast<uint8_t>(regs.size() * 2) };
    for (uint16_t r : regs) {
        f.push_back(static_cast<uint8_t>(r >> 8));
        f.push_back(static_cast<uint8_t>(r));
    }
    return frame(f);
}

// Ответ: 0 — успех, иначе код исключения; -1 — ответа нет.
int send(boot::Loader &ld, const std::vector<uint8_t> &req, std::vector<uint8_t> *out = nullptr)
{
    std::array<uint8_t, 260> resp{};
    const unsigned n = ld.handle(req, resp, ADDR);
    if (!n)
        return -1;
    CHECK(crc16_modbus(std::span<const uint8_t>(resp).first(n)) == 0); // CRC ответа вместе с собой даёт 0
    if (out)
        out->assign(resp.begin(), resp.begin() + n);
    return resp[1] & 0x80 ? resp[2] : 0;
}

std::vector<uint16_t> hi_lo(uint32_t v) { return { static_cast<uint16_t>(v >> 16), static_cast<uint16_t>(v) }; }

int erase(boot::Loader &ld, uint32_t size)
{
    auto r = hi_lo(size);
    return send(ld, cmd({ boot::CMD_ERASE, r[0], r[1] }));
}

int write(boot::Loader &ld, uint32_t off, std::span<const uint8_t> data)
{
    std::vector<uint16_t> regs = { boot::CMD_WRITE };
    for (uint16_t r : hi_lo(off))
        regs.push_back(r);
    for (size_t i = 0; i < data.size(); i += 2)
        regs.push_back(static_cast<uint16_t>(data[i] << 8 | data[i + 1]));
    return send(ld, cmd(regs));
}

int finish(boot::Loader &ld, uint32_t size, uint32_t crc)
{
    auto s = hi_lo(size), c = hi_lo(crc);
    return send(ld, cmd({ boot::CMD_FINISH, s[0], s[1], c[0], c[1] }));
}

std::vector<uint8_t> make_image(uint32_t size, uint32_t seed)
{
    std::mt19937         rng(seed);
    std::vector<uint8_t> img(size);
    for (auto &b : img)
        b = static_cast<uint8_t>(rng());
    const uint32_t sp = 0x20004000, pc = boot::APP_BASE + 0x1C9;
    std::memcpy(img.data(), &sp, 4);
    std::memcpy(img.data() + 4, &pc, 4);
    return img;
}

// Весь образ: куски в случайном порядке, часть — дважды (ответ потерялся, повтор).
bool upload(boot::Loader &ld, const std::vector<uint8_t> &img, uint32_t seed)
{
    if (erase(ld, static_cast<uint32_t>(img.size())) != 0)
        return false;
    std::vector<uint32_t> offs;
    for (uint32_t o = 0; o < img.size(); o += boot::WRITE_MAX)
        offs.push_back(o);
    std::mt19937 rng(seed);
    std::shuffle(offs.begin(), offs.end(), rng);
    for (size_t i = 0; i < offs.size(); i++) {
        const uint32_t o = offs[i];
        const auto     n = std::min<size_t>(boot::WRITE_MAX, img.size() - o);
        const auto     d = std::span<const uint8_t>(img).subspan(o, n);
        if (write(ld, o, d) != 0)
            return false;
        if (i % 7 == 0 && write(ld, o, d) != 0)
            return false;
    }
    return finish(ld, static_cast<uint32_t>(img.size()), crc32_ieee(img)) == 0;
}

bool flash_has(const std::vector<uint8_t> &img)
{
    return std::equal(img.begin(), img.end(), at(boot::APP_BASE));
}

} // namespace

int main()
{
    // Исходно — «старая прошивка» с действительными векторами.
    const auto old_img = make_image(4096, 1);
    std::copy(old_img.begin(), old_img.end(), at(boot::APP_BASE));

    section("чтение регистров");
    {
        boot::Loader ld(FLASH);
        CHECK(ld.app_valid() && !ld.held());
        std::vector<uint8_t> r;
        CHECK(send(ld, frame({ ADDR, 0x04, 0, 0, 0, 30 }), &r) == 0);
        CHECK(r[2] == 60 && (r[3 + 2 * boot::I_FW_VERSION] << 8 | r[4 + 2 * boot::I_FW_VERSION]) == boot::BOOT_ID);
        CHECK(boot::is_boot_id(boot::BOOT_ID) && !boot::is_boot_id(0x0001));
        CHECK(r[3] == 0 && r[4] == 0 && !ld.held());
        CHECK(send(ld, frame({ ADDR, 0x03, 0, 0, 0, 2 }), &r) == 0 && r[2] == 4);
        CHECK(send(ld, frame({ ADDR, 0x04, 0, 0, 0, 126 })) == 3);
        CHECK(send(ld, frame({ ADDR, 0x06, 0, 0, 0, 1 })) == 1);
        // Чужой адрес, широковещательный и испорченный кадры — без ответа.
        boot::Loader other(FLASH);
        CHECK(send(other, frame({ ADDR + 1, 0x04, 0, 0, 0, 1 })) == -1 && !other.held());
        CHECK(send(other, frame({ 0, 0x04, 0, 0, 0, 1 })) == -1);
        auto bad = frame({ ADDR, 0x04, 0, 0, 0, 1 });
        bad[3] ^= 1;
        CHECK(send(other, bad) == -1 && !other.held());
        // Запись не по H_BOOT.
        CHECK(send(ld, frame({ ADDR, 0x10, 0x01, 0x00, 0, 1, 2, 0, 1 })) == 2);
    }

    section("окно после включения");
    {
        boot::Loader ld(FLASH);
        ld.set_quiet(true);
        // Опрос ведущего ЧПУ — без ответа и не держит загрузчик.
        CHECK(send(ld, frame({ ADDR, 0x04, 0, 0, 0, 30 })) == -1);
        CHECK(send(ld, frame({ ADDR, 0x03, 0, 0, 0, 2 })) == -1);
        CHECK(send(ld, frame({ ADDR, 0x06, 1, 0, 0, 13 })) == -1);
        CHECK(send(ld, frame({ ADDR, 0x10, 0x01, 0x00, 0, 1, 2, 0, 1 })) == -1);
        CHECK(!ld.held());
        CHECK(send(ld, cmd({ boot::CMD_HOLD }, ADDR + 1)) == -1 && !ld.held());
        CHECK(send(ld, cmd({ boot::CMD_HOLD })) == 0 && ld.held());
        ld.set_quiet(false);
        CHECK(send(ld, frame({ ADDR, 0x04, 0, 0, 0, 30 })) == 0);
    }

    section("обновление");
    {
        boot::Loader ld(FLASH);
        const auto   img = make_image(54264, 2);
        g_erases         = 0;
        CHECK(upload(ld, img, 3));
        CHECK(flash_has(img) && ld.app_valid());
        CHECK(g_erases == (img.size() + boot::PAGE - 1) / boot::PAGE); // каждая страница — один раз
        // Повтор FINISH (ответ потерялся) подтверждается, RUN запускает.
        CHECK(finish(ld, static_cast<uint32_t>(img.size()), crc32_ieee(img)) == 0);
        CHECK(finish(ld, static_cast<uint32_t>(img.size()), crc32_ieee(img) ^ 1) == 3);
        CHECK(!ld.run_requested());
        CHECK(send(ld, cmd({ boot::CMD_RUN })) == 0 && ld.run_requested());
    }

    section("прерванное обновление");
    {
        boot::Loader ld(FLASH);
        const auto   img = make_image(20000, 4);
        CHECK(erase(ld, static_cast<uint32_t>(img.size())) == 0);
        CHECK(!ld.app_valid()); // первая страница стёрта сразу
        CHECK(write(ld, 0, std::span<const uint8_t>(img).first(240)) == 0);
        CHECK(write(ld, 4096, std::span<const uint8_t>(img).subspan(4096, 240)) == 0);
        CHECK(!ld.app_valid()); // первая страница — только в ОЗУ
        CHECK(send(ld, cmd({ boot::CMD_RUN })) == 4 && !ld.run_requested());
        // Не всё дошло: FINISH не сходится по CRC, прошивка остаётся недействительной.
        CHECK(finish(ld, static_cast<uint32_t>(img.size()), crc32_ieee(img)) == 4);
        CHECK(!ld.app_valid());
        // Новый загрузчик (питание выключали) — с начала.
        boot::Loader ld2(FLASH);
        CHECK(!ld2.app_valid());
        CHECK(upload(ld2, img, 5) && flash_has(img) && ld2.app_valid());
    }

    section("негодные команды");
    {
        boot::Loader   ld(FLASH);
        const uint8_t  d[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
        CHECK(write(ld, 0, d) == 3);                     // без ERASE
        CHECK(erase(ld, boot::APP_MAX + 4) == 3);        // не помещается
        CHECK(erase(ld, 1001) == 3);                     // не кратно 4
        CHECK(erase(ld, 3000) == 0);
        CHECK(write(ld, 2, d) == 3);                     // смещение не кратно 4
        CHECK(write(ld, 0, std::span(d).first(6)) == 3); // длина не кратна 4
        CHECK(write(ld, 2996, d) == 2);                  // за концом образа
        CHECK(write(ld, 2048, d) == 0);
        const uint8_t other[4] = { 9, 9, 9, 9 };
        CHECK(write(ld, 2048, other) == 4); // слово уже записано другим: только с ERASE
        CHECK(send(ld, cmd({ 99 })) == 3);
        // Образ, собранный без загрузчика (вектор сброса ниже APP_BASE), не принимается.
        auto img = make_image(4000, 6);
        const uint32_t pc = boot::BOOT_BASE + 0x1C9;
        std::memcpy(img.data() + 4, &pc, 4);
        boot::Loader ld2(FLASH);
        CHECK(erase(ld2, 4000) == 0);
        for (uint32_t o = 0; o < img.size(); o += boot::WRITE_MAX)
            write(ld2, o, std::span<const uint8_t>(img).subspan(o, std::min<size_t>(boot::WRITE_MAX, img.size() - o)));
        CHECK(finish(ld2, 4000, crc32_ieee(img)) == 3 && !ld2.app_valid());
    }

    section("передача из прошивки");
    {
        boot::Handoff h{ boot::HANDOFF_MAGIC, 115200, 1, 0, boot::MODE_STAY, 0, 0 };
        h.check = boot::handoff_check(h);
        boot::Handoff g = h;
        g.mode          = boot::MODE_RUN;
        CHECK(boot::handoff_check(g) != h.check);
        CHECK(boot::app_vectors_ok(0x20004000, boot::APP_BASE + 0x101));
        CHECK(!boot::app_vectors_ok(0xFFFFFFFF, 0xFFFFFFFF));
        CHECK(!boot::app_vectors_ok(0x20004000, boot::BOOT_BASE + 0x101));
        CHECK(!boot::app_vectors_ok(0x20004000, boot::APP_BASE + 0x100)); // не Thumb
    }
    return finish();
}
