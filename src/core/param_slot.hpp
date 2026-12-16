// Раскладка блока параметров во flash: заголовок, значения по номеру параметра, CRC32 в
// последнем слове. Общая для прошивки (storage.cpp) и загрузчика (src/boot), который берёт
// отсюда адрес и скорость RS485. Без обращения к железу: страницы передаются готовыми.
#pragma once
#include "crc.hpp"
#include <cstdint>
#include <cstring>
#include <span>

namespace storage {

// Увеличить, если порядок параметров в params_def.hpp изменён (не при добавлении в конец).
inline constexpr uint16_t PARAMS_LAYOUT_VERSION = 1;
inline constexpr uint32_t PARAM_MAGIC           = 0x50523432u; // "PR42"
inline constexpr unsigned PARAM_MAX_COUNT       = 400;

struct ParamHdr {
    uint32_t magic;
    uint16_t version;
    uint16_t count;
    uint32_t seq;
};

constexpr unsigned param_words(unsigned n)
{
    return (sizeof(ParamHdr) + n * 2u + 3u) / 4u + 1u;
}

template <typename T>
T read_as(std::span<const uint8_t> p, unsigned offset)
{
    T v;
    std::memcpy(&v, p.data() + offset, sizeof v);
    return v;
}

// Проверить слот; вернуть порядковый номер записи или 0, если слот негоден.
inline uint32_t slot_seq(std::span<const uint8_t> p)
{
    auto h = read_as<ParamHdr>(p, 0);
    if (h.magic != PARAM_MAGIC || h.version != PARAMS_LAYOUT_VERSION || h.count == 0 ||
        h.count > PARAM_MAX_COUNT || h.seq == 0 || h.seq == 0xFFFFFFFFu)
        return 0;
    unsigned body = (param_words(h.count) - 1) * 4u;
    if (body + 4u > p.size() || read_as<uint32_t>(p, body) != crc32_ieee(p.first(body)))
        return 0;
    return h.seq;
}

// Сохранённое значение параметра id из лучшего из двух слотов; def — если его там нет.
inline uint16_t saved_param(std::span<const uint8_t> a, std::span<const uint8_t> b, unsigned id, uint16_t def)
{
    const uint32_t sa = slot_seq(a), sb = slot_seq(b);
    if (!sa && !sb)
        return def;
    auto p = sa >= sb ? a : b;
    if (id >= read_as<ParamHdr>(p, 0).count)
        return def;
    return read_as<uint16_t>(p, sizeof(ParamHdr) + id * 2u);
}

} // namespace storage
