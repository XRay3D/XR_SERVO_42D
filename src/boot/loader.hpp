// Загрузчик: разбор кадров Modbus и запись образа прошивки. Без обращения к железу —
// flash доступна через Flash, поэтому эта часть проверяется на ПК (tests/test_boot.cpp).
// Протокол — src/core/boot_proto.hpp.
#pragma once
#include "core/boot_proto.hpp"
#include <array>
#include <cstdint>
#include <span>

namespace boot {

// Доступ к flash по абсолютным адресам. erase — страница, program — слово (только в стёртое).
// kick — сброс сторожевого таймера в долгих расчётах (проверка CRC образа — сотни миллисекунд).
struct Flash {
    bool (*erase)(uint32_t addr);
    bool (*program)(uint32_t addr, uint32_t word);
    uint32_t (*read)(uint32_t addr);
    void (*kick)();
};

class Loader {
public:
    explicit Loader(const Flash &f) : f_(f) {}

    // Кадр запроса → ответ в resp (не меньше 256 байт); 0 — не отвечать (чужой адрес,
    // негодная CRC).
    unsigned handle(std::span<const uint8_t> req, std::span<uint8_t> resp, uint8_t addr);

    // Окно после включения: отвечать только на команды загрузчику (запись по H_BOOT).
    void set_quiet(bool q) { quiet_ = q; }
    bool held() const { return held_; }          // была команда загрузчику
    bool run_requested() const { return run_; }  // принята команда RUN
    bool app_valid() const;                      // вектора прошивки на месте

private:
    enum class St : uint8_t { idle, loading, done };
    // Код исключения Modbus; 0 — успех.
    uint8_t command(std::span<const uint8_t> regs, unsigned count);
    uint8_t cmd_write(uint32_t off, std::span<const uint8_t> data);
    uint8_t cmd_finish(uint32_t size, uint32_t crc);
    bool    put_word(uint32_t off, uint32_t w);
    uint32_t image_crc() const;       // первая страница — из ОЗУ
    uint32_t image_crc_flash() const; // всё — из flash

    const Flash &f_;
    St       st_   = St::idle;
    uint32_t size_ = 0;
    uint64_t erased_ = 0; // стёртые страницы области прошивки (бит — номер страницы от APP_BASE)
    bool     held_  = false;
    bool     quiet_ = false;
    bool     run_  = false;
    // Первая страница копится в ОЗУ и пишется последней (FINISH): пока её нет во flash,
    // прошивка недействительна и загрузчик при включении не запускает недописанный образ.
    std::array<uint32_t, PAGE / 4> first_{};
};

static_assert(APP_MAX / PAGE <= 64, "битовая карта стёртых страниц — 64 бита");

} // namespace boot
