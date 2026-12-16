#include "params.hpp"

std::array<uint16_t, P_COUNT> g_par;
std::atomic<uint32_t>         g_par_gen;

namespace params {

void set_defaults()
{
    for (unsigned i = 0; i < P_COUNT; i++)
        g_par[i] = G_PARAM_DESC[i].def;
    g_par_gen.fetch_add(1, std::memory_order_relaxed);
}

SetResult set(unsigned id, int32_t value, bool drive_on)
{
    if (id >= P_COUNT)
        return SetResult::bad_id;
    const ParamDesc &d = G_PARAM_DESC[id];
    if (value < d.min || value > d.max)
        return SetResult::range;
    if (g_par[id] == value)
        return SetResult::ok;
    if ((d.flags & PF_OFF) && drive_on)
        return SetResult::busy;
    g_par[id] = static_cast<uint16_t>(value);
    g_par_gen.fetch_add(1, std::memory_order_relaxed);
    return SetResult::ok;
}

uint32_t baud()
{
    unsigned i = g_par[P_MB_BAUD];
    return BAUD_TABLE[i < BAUD_TABLE.size() ? i : 4];
}

} // namespace params
