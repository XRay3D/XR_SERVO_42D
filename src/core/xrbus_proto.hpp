// XRbus — кадры цикличной шины приводов поверх RS485 (doc/xrbus.md).
// Общий код для привода и мастера: без зависимостей от прошивки, только разбор и сборка
// кадров и расчёт окон времени.
#pragma once
#include "crc.hpp"
#include <array>
#include <cstdint>
#include <span>

namespace xrbus {

inline constexpr uint32_t BAUD       = 2'000'000;
inline constexpr uint32_t BYTE_NS    = 5'000; // 10 бит при 2 Мбит/с
// Формат «положение + скорость» в оборотах вала, окно узла 12 байт (0xA7 — окно 10 байт,
// 0xA6 — положение в 1/256 шага Steps/rev, 0xA5 — без скорости): узел и мост разных форматов
// друг друга не узнают.
inline constexpr uint8_t  SYNC       = 0xA8;
inline constexpr unsigned MAX_AXES   = 8;
inline constexpr unsigned HDR_LEN    = 8;  // SYNC, HDR, ENA, MBX, MBX_ADDR, MBX_VAL
inline constexpr unsigned AXIS_LEN   = 6;  // на ось: TARGET int32 + VEL int16
// Положение в шине — обороты вала в формате 12.20: TARGET, POS — 1/2²⁰ оборота в int32 (по
// модулю 2³², через 2048 оборотов значение заворачивается — важна разность соседних). Это не
// грубее прежнего задания в долях шага (1/256 шага при 3200 шагах — 1/819 200 оборота) и в 64 раза
// тоньше энкодера. VEL — наклон задания на конце цикла, VEL_SCALE единиц положения за цикл:
// int16 — до ½ оборота за цикл.
inline constexpr int32_t  UNITS_PER_REV = 1 << 20;
inline constexpr int32_t  VEL_SCALE     = 16;
inline constexpr unsigned REPLY_LEN  = 9;  // STATUS, POS, MBX_VAL, CRC
// Тишина между концом кадра мастера и первым ответом: узел за это время проверяет CRC кадра
// (≈ 6 мкс на 64 МГц для 8 осей) и ставит окно ответа.
inline constexpr unsigned GAP_BYTES  = 3;
// Окно узла: ответ и 3 байта тишины. Отпуская линию, передатчик узла даёт провал ~3 мкс — мосту
// это ложный старт-бит, и приёмник 5 мкс занят мусорным байтом. При одном байте тишины он съедал
// первый байт ответа следующего узла (17.12.2026, два привода на 2 Мбит/с: 43 % пропусков узла 2).
inline constexpr unsigned SLOT_BYTES = 12;

constexpr unsigned frame_len(unsigned n) { return HDR_LEN + AXIS_LEN * n + 2; }
inline constexpr unsigned MAX_FRAME = frame_len(MAX_AXES);

// Начало окна узла node (1…n) от начала кадра мастера, в байтах линии.
constexpr unsigned reply_offset_bytes(unsigned n, unsigned node)
{
    return frame_len(n) + GAP_BYTES + (node - 1) * SLOT_BYTES;
}
// Занятость линии за цикл, в байтах.
constexpr unsigned cycle_bytes(unsigned n) { return frame_len(n) + GAP_BYTES + n * SLOT_BYTES; }

// Почтовый ящик.
enum MbxOp : uint8_t { mbx_read_holding = 0, mbx_write_holding = 1, mbx_read_input = 2 };

struct Mailbox {
    uint8_t  node = 0; // 0 — запроса нет
    uint8_t  op   = mbx_read_holding;
    bool     flag = false;
    uint16_t addr = 0, val = 0;
};

struct Cycle {
    uint8_t                       n   = 0; // осей в кадре
    uint8_t                       seq = 0; // номер кадра, 4 бита
    uint8_t                       ena = 0; // бит k — включить узел k + 1
    Mailbox                       mbx;
    std::array<int32_t, MAX_AXES> target{}; // положение на конце цикла, 1/2²⁰ оборота
    std::array<int16_t, MAX_AXES> vel{};    // наклон на конце цикла, VEL_SCALE/2²⁰ оборота за цикл
};

// Биты STATUS ответа.
namespace st {
inline constexpr uint8_t OP      = 1u << 0;
inline constexpr uint8_t FAULT   = 1u << 1;
inline constexpr uint8_t IN_POS  = 1u << 2;
inline constexpr uint8_t MBX     = 1u << 3;
inline constexpr uint8_t MBX_ERR = 1u << 4;
inline constexpr uint8_t ALIGN   = 1u << 5;
inline constexpr uint8_t EN      = 1u << 6;
inline constexpr uint8_t TP      = 1u << 7; // новая защёлка положения по линии J3.3 (снимает чтение tp_count)
} // namespace st

struct Reply {
    uint8_t  status  = 0;
    int32_t  pos     = 0; // 1/2²⁰ оборота
    uint16_t mbx_val = 0;
};

namespace detail {
constexpr void put16(std::span<uint8_t> p, unsigned o, uint16_t v)
{
    p[o]     = static_cast<uint8_t>(v);
    p[o + 1] = static_cast<uint8_t>(v >> 8);
}
constexpr void put32(std::span<uint8_t> p, unsigned o, uint32_t v)
{
    for (unsigned k = 0; k < 4; k++)
        p[o + k] = static_cast<uint8_t>(v >> (8 * k));
}
constexpr uint16_t get16(std::span<const uint8_t> p, unsigned o)
{
    return static_cast<uint16_t>(p[o] | p[o + 1] << 8);
}
constexpr uint32_t get32(std::span<const uint8_t> p, unsigned o)
{
    return static_cast<uint32_t>(p[o]) | static_cast<uint32_t>(p[o + 1]) << 8 | static_cast<uint32_t>(p[o + 2]) << 16 |
           static_cast<uint32_t>(p[o + 3]) << 24;
}
// CRC ответа: номер узла, затем байты ответа.
constexpr uint16_t reply_crc(uint8_t node, std::span<const uint8_t> body)
{
    uint16_t       crc = 0xFFFF;
    const uint8_t  one[1]{ node };
    const auto step = [&crc](std::span<const uint8_t> d) {
        constexpr std::array<uint16_t, 16> TAB = {
            0x0000, 0xCC01, 0xD801, 0x1400, 0xF001, 0x3C00, 0x2800, 0xE401,
            0xA001, 0x6C00, 0x7800, 0xB401, 0x5000, 0x9C01, 0x8801, 0x4400,
        };
        for (uint8_t b : d) {
            crc ^= b;
            crc = static_cast<uint16_t>((crc >> 4) ^ TAB[crc & 0x0F]);
            crc = static_cast<uint16_t>((crc >> 4) ^ TAB[crc & 0x0F]);
        }
    };
    step(one);
    step(body);
    return crc;
}
} // namespace detail

// Длина кадра мастера по первым двум байтам; 0 — это не кадр XRbus.
constexpr unsigned expected_len(std::span<const uint8_t> head)
{
    if (head.size() < 2 || head[0] != SYNC)
        return 0;
    const unsigned n = head[1] & 0x0Fu;
    return n >= 1 && n <= MAX_AXES ? frame_len(n) : 0;
}

// Кадр мастера → буфер; возвращает длину.
constexpr unsigned encode_cycle(const Cycle &c, std::span<uint8_t, MAX_FRAME> out)
{
    using namespace detail;
    const unsigned n = c.n;
    out[0] = SYNC;
    out[1] = static_cast<uint8_t>((n & 0x0Fu) | (c.seq & 0x0Fu) << 4);
    out[2] = c.ena;
    out[3] = static_cast<uint8_t>((c.mbx.node & 0x0Fu) | (c.mbx.op & 3u) << 4 | (c.mbx.flag ? 0x40u : 0u));
    put16(out, 4, c.mbx.addr);
    put16(out, 6, c.mbx.val);
    for (unsigned k = 0; k < n; k++) {
        put32(out, HDR_LEN + AXIS_LEN * k, static_cast<uint32_t>(c.target[k]));
        put16(out, HDR_LEN + AXIS_LEN * k + 4, static_cast<uint16_t>(c.vel[k]));
    }
    const unsigned body = HDR_LEN + AXIS_LEN * n;
    put16(out, body, crc16_modbus(std::span<const uint8_t>(out).first(body)));
    return body + 2;
}

// Буфер → кадр мастера; false — не кадр, не та длина или ошибка CRC.
constexpr bool decode_cycle(std::span<const uint8_t> in, Cycle &c)
{
    using namespace detail;
    const unsigned len = expected_len(in);
    if (len == 0 || in.size() != len || crc16_modbus(in.first(len - 2)) != get16(in, len - 2))
        return false;
    c.n          = in[1] & 0x0Fu;
    c.seq        = in[1] >> 4;
    c.ena        = in[2];
    c.mbx.node   = in[3] & 0x0Fu;
    c.mbx.op     = (in[3] >> 4) & 3u;
    c.mbx.flag   = (in[3] & 0x40u) != 0;
    c.mbx.addr   = get16(in, 4);
    c.mbx.val    = get16(in, 6);
    for (unsigned k = 0; k < c.n; k++) {
        c.target[k] = static_cast<int32_t>(get32(in, HDR_LEN + AXIS_LEN * k));
        c.vel[k]    = static_cast<int16_t>(get16(in, HDR_LEN + AXIS_LEN * k + 4));
    }
    return true;
}

constexpr void encode_reply(uint8_t node, const Reply &r, std::span<uint8_t, REPLY_LEN> out)
{
    using namespace detail;
    out[0] = r.status;
    put32(out, 1, static_cast<uint32_t>(r.pos));
    put16(out, 5, r.mbx_val);
    put16(out, 7, reply_crc(node, std::span<const uint8_t>(out).first(7)));
}

constexpr bool decode_reply(uint8_t node, std::span<const uint8_t> in, Reply &r)
{
    using namespace detail;
    if (in.size() != REPLY_LEN || reply_crc(node, in.first(7)) != get16(in, 7))
        return false;
    r.status  = in[0];
    r.pos     = static_cast<int32_t>(get32(in, 1));
    r.mbx_val = get16(in, 5);
    return true;
}

// Проверки на этапе компиляции: кадр собирается и разбирается обратно.
namespace selftest {
constexpr bool round_trip()
{
    Cycle c;
    c.n         = 3;
    c.seq       = 9;
    c.ena       = 0b101;
    c.mbx       = { 2, mbx_write_holding, true, 0x0100, 1234 };
    c.target[0] = -1;
    c.target[1] = 0x12345678;
    c.target[2] = -2'000'000'000;
    c.vel[0]    = -32768;
    c.vel[2]    = 1234;
    std::array<uint8_t, MAX_FRAME> buf{};
    const unsigned len = encode_cycle(c, buf);
    Cycle d;
    if (len != frame_len(3) || !decode_cycle(std::span<const uint8_t>(buf).first(len), d))
        return false;
    buf[5] ^= 1; // испорченный байт — кадр отвергается
    Cycle e;
    if (decode_cycle(std::span<const uint8_t>(buf).first(len), e))
        return false;
    std::array<uint8_t, REPLY_LEN> rb{};
    encode_reply(2, { st::OP | st::MBX, -123456, 77 }, rb);
    Reply r;
    Reply wrong;
    return d.n == 3 && d.seq == 9 && d.ena == 0b101 && d.mbx.node == 2 && d.mbx.op == mbx_write_holding &&
           d.mbx.flag && d.mbx.addr == 0x0100 && d.mbx.val == 1234 && d.target[0] == -1 &&
           d.target[1] == 0x12345678 && d.target[2] == -2'000'000'000 && d.vel[0] == -32768 && d.vel[1] == 0 &&
           d.vel[2] == 1234 && decode_reply(2, rb, r) &&
           r.status == (st::OP | st::MBX) && r.pos == -123456 && r.mbx_val == 77 &&
           !decode_reply(3, rb, wrong); // ответ из чужого окна не сходится
}
static_assert(round_trip());
static_assert(cycle_bytes(4) * BYTE_NS == 425'000, "doc/xrbus.md: 4 оси — 425 мкс");
static_assert(cycle_bytes(8) * BYTE_NS == 785'000, "doc/xrbus.md: 8 осей — 785 мкс");
} // namespace selftest

} // namespace xrbus
