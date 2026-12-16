#include "calib.hpp"

namespace cal {
namespace {

// Отклонение энкодера от идеала по точкам и оно же сглаженное, ед. 1/65536 оборота.
RAM2 std::array<float, MAX_POINTS> s_dev;
RAM2 std::array<float, MAX_POINTS> s_sm;
unsigned                           s_steps; // шагов поиска в последнем build()

// x по модулю 65536, для |x| < 2^24. Без fmod: он в newlib медленный, а зовётся на каждом шаге.
float wrap16(float x)
{
    x -= 65536.0f * static_cast<float>(static_cast<int32_t>(x * (1.0f / 65536.0f)));
    return x < 0.0f ? x + 65536.0f : x;
}

// Разность 16-битных углов со знаком (кратчайшая).
constexpr int16_t diff16(uint16_t a, uint16_t b)
{
    return static_cast<int16_t>(static_cast<uint16_t>(a - b));
}

// Сглаживание по окну в один электрический период (4 точки), веса [0,5 1 1 1 0,5]/4.
// Обнуляет гармоники с периодом 4 и 2 точки — это погрешности самого мотора
// (неравенство фаз, зубцовый момент); гладкую нелинейность энкодера почти не трогает.
float smooth(unsigned k, unsigned n)
{
    unsigned m2 = (k + n - 2) % n, m1 = (k + n - 1) % n, p1 = (k + 1) % n, p2 = (k + 2) % n;
    return (0.5f * s_dev[m2] + s_dev[m1] + s_dev[k] + s_dev[p1] + 0.5f * s_dev[p2]) * 0.25f;
}

} // namespace

unsigned build_steps() { return s_steps; }

bool build(std::span<const uint16_t> fwd, std::span<const uint16_t> back, storage::CalData &out)
{
    const unsigned n = static_cast<unsigned>(fwd.size());
    if (n < 16 || n > MAX_POINTS || (n & 3u) || back.size() != n)
        return false;

    const float step = 65536.0f / static_cast<float>(n);

    // Среднее двух направлений убирает трение; попутно — развёртка по обороту (в s_dev,
    // числа до ±65536 во float точны).
    int32_t  unwrapped = 0;
    uint16_t prev = 0, mid0 = 0;
    float    hyst = 0.0f;
    for (unsigned k = 0; k < n; k++) {
        int16_t h   = diff16(fwd[k], back[k]);
        auto    mid = static_cast<uint16_t>(back[k] + h / 2);
        hyst += std::fabs(static_cast<float>(h));
        if (k == 0)
            mid0 = mid;
        else
            unwrapped += diff16(mid, prev);
        prev     = mid;
        s_dev[k] = static_cast<float>(unwrapped);
    }
    hyst /= static_cast<float>(n);

    // Полный проход должен дать почти оборот в одну сторону.
    const float travel = static_cast<float>(unwrapped);
    const float expect = 65536.0f - step;
    if (std::fabs(std::fabs(travel) - expect) > 2.0f * step)
        return false;
    const float dir = travel > 0.0f ? 1.0f : -1.0f;

    for (unsigned k = 0; k < n; k++)
        s_dev[k] = dir * s_dev[k] - static_cast<float>(k) * step;

    float lo = 1e9f, hi = -1e9f, resid = 0.0f;
    for (unsigned k = 0; k < n; k++) {
        const float s = smooth(k, n);
        s_sm[k]       = s;
        lo            = std::min(lo, s);
        hi            = std::max(hi, s);
        resid         = std::max(resid, std::fabs(s_dev[k] - s));
    }

    // Обращение: для каждого узла таблицы (сырой код) ищем отрезок между соседними
    // сглаженными точками и линейно интерполируем истинный угол. Узлы обходятся в ту
    // сторону, куда растёт показание энкодера при проходе точек, — тогда отрезок для
    // следующего узла лежит не раньше текущего, и поиск идёт только вперёд: n + 256 шагов.
    // Обход в другую сторону стоил бы до 256·n шагов — у энкодера, считающего навстречу полю,
    // это 0,3 с фона, и сторожевой таймер перезапускал плату в конце калибровки (15.12.2026).
    unsigned k = 0;
    s_steps    = 0;
    for (unsigned j = 0; j < enc::LUT_SIZE; j++) {
        const unsigned i     = dir > 0.0f ? j : enc::LUT_SIZE - 1u - j;
        const float    r     = static_cast<float>(i << 8);
        bool           found = false;
        for (unsigned tries = 0; tries < n; tries++) {
            s_steps++;
            const unsigned k1 = (k + 1) % n;
            const float    a  = static_cast<float>(mid0) + dir * (static_cast<float>(k) * step + s_sm[k]);
            const float    b  = static_cast<float>(mid0) +
                                dir * (static_cast<float>(k1) * step + s_sm[k1] + (k1 == 0 ? 65536.0f : 0.0f));
            const float seg = dir * (b - a);
            if (seg < 0.2f * step || seg > 3.0f * step)
                return false; // энкодер немонотонен: магнит, зазор или сбой прохода
            const float t = wrap16(dir * (r - a));
            if (t < seg) {
                out.lut[i] = static_cast<uint16_t>(
                    static_cast<uint32_t>(wrap16(static_cast<float>(k) * step + t / seg * step)));
                found = true;
                break;
            }
            k = k1;
        }
        if (!found)
            return false;
    }

    constexpr float TO_CDEG = 36000.0f / 65536.0f;
    out.pole_pairs  = static_cast<uint16_t>(n / 4u);
    out.nonlin_cdeg = sat_cast<uint16_t>((hi - lo) * 0.5f * TO_CDEG);
    out.resid_cdeg  = sat_cast<uint16_t>(resid * TO_CDEG);
    out.hyst_cdeg   = sat_cast<uint16_t>(hyst * TO_CDEG);
    return true;
}

} // namespace cal
