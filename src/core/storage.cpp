#include "storage.hpp"
#include "crc.hpp"
#include "hal/hal.hpp"
#include "params.hpp"
#include <cstring>

EncLut g_enc_lut;

namespace storage {
namespace {

constexpr uint32_t CAL_MAGIC   = 0x434C3432u; // "CL42"
constexpr uint32_t CAL_VERSION = 1;

static_assert(param_words(PARAM_MAX_COUNT) * 4u <= hal::FLASH_PAGE_SIZE);

constexpr unsigned CAL_WORDS = 2u + sizeof(CalData) / 4u + 1u;
static_assert(CAL_WORDS * 4u <= hal::FLASH_PAGE_SIZE);

uint32_t slot_seq(unsigned page)
{
    return storage::slot_seq(hal::flash_page(page));
}

} // namespace

bool load_params()
{
    params::set_defaults();
    uint32_t sa = slot_seq(PAGE_PARAM_A);
    uint32_t sb = slot_seq(PAGE_PARAM_B);
    if (!sa && !sb)
        return false;
    auto p = hal::flash_page(sa >= sb ? PAGE_PARAM_A : PAGE_PARAM_B);
    auto h = read_as<ParamHdr>(p, 0);
    // Параметры добавляются только в конец: старый блок короче — остальные по умолчанию.
    unsigned n = std::min<unsigned>(h.count, P_COUNT);
    for (unsigned i = 0; i < n; i++) {
        auto v = read_as<uint16_t>(p, sizeof(ParamHdr) + i * 2u);
        if (v >= G_PARAM_DESC[i].min && v <= G_PARAM_DESC[i].max)
            g_par[i] = v;
    }
    g_par_gen.fetch_add(1, std::memory_order_relaxed);
    return true;
}

bool save_params()
{
    constexpr unsigned WORDS = param_words(P_COUNT);
    std::array<uint32_t, WORDS> buf{};

    uint32_t sa = slot_seq(PAGE_PARAM_A);
    uint32_t sb = slot_seq(PAGE_PARAM_B);
    // Пишем в слот с меньшим номером: действительная копия остаётся нетронутой.
    unsigned page = sa <= sb ? PAGE_PARAM_A : PAGE_PARAM_B;

    ParamHdr h{ PARAM_MAGIC, PARAMS_LAYOUT_VERSION, P_COUNT, std::max(sa, sb) + 1u };
    auto    *bytes = reinterpret_cast<uint8_t *>(buf.data());
    std::memcpy(bytes, &h, sizeof h);
    std::memcpy(bytes + sizeof h, g_par.data(), P_COUNT * 2u);
    buf[WORDS - 1] = crc32_ieee({ bytes, (WORDS - 1) * 4u });

    if (!hal::flash_erase(page))
        return false;
    if (!hal::flash_write(page, 0, buf))
        return false;
    return slot_seq(page) == h.seq;
}

bool load_cal(CalData &out)
{
    auto p = hal::flash_page(PAGE_CAL);
    if (read_as<uint32_t>(p, 0) != CAL_MAGIC || read_as<uint32_t>(p, 4) != CAL_VERSION)
        return false;
    constexpr unsigned BODY = (CAL_WORDS - 1) * 4u;
    if (read_as<uint32_t>(p, BODY) != crc32_ieee(p.first(BODY)))
        return false;
    std::memcpy(&out, p.data() + 8, sizeof out);
    return out.pole_pairs >= 1 && out.pole_pairs <= 100;
}

bool save_cal(const CalData &cal)
{
    static std::array<uint32_t, CAL_WORDS> buf; // 540 байт — не на стеке
    buf[0] = CAL_MAGIC;
    buf[1] = CAL_VERSION;
    std::memcpy(&buf[2], &cal, sizeof cal);
    buf[CAL_WORDS - 1] = crc32_ieee({ reinterpret_cast<const uint8_t *>(buf.data()), (CAL_WORDS - 1) * 4u });
    if (!hal::flash_erase(PAGE_CAL))
        return false;
    if (!hal::flash_write(PAGE_CAL, 0, buf))
        return false;
    static CalData chk;
    return load_cal(chk);
}

bool erase_cal()
{
    return hal::flash_erase(PAGE_CAL);
}

} // namespace storage
