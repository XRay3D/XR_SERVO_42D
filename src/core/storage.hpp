// Хранение настроек и калибровки во flash.
#pragma once
#include "enc_lut.hpp"
#include "param_slot.hpp"

namespace storage {

// Страницы области данных (см. hal.hpp).
inline constexpr unsigned PAGE_CAL     = 0;
inline constexpr unsigned PAGE_PARAM_A = 2;
inline constexpr unsigned PAGE_PARAM_B = 3;

// Результат калибровки энкодера.
struct CalData {
    std::array<uint16_t, enc::LUT_SIZE> lut;
    uint16_t pole_pairs;
    uint16_t nonlin_cdeg; // нелинейность энкодера до коррекции, 0,01°
    uint16_t resid_cdeg;  // разброс точек вокруг сглаженной кривой, 0,01°
    uint16_t hyst_cdeg;   // средний гистерезис «вперёд-назад», 0,01°
};
static_assert(sizeof(CalData) % 4 == 0, "CalData пишется во flash словами по 4 байта");

// Загрузить параметры из лучшего слота. false — действительного слота нет, взяты умолчания.
bool load_params();
// Сохранить параметры в более старый слот. Только при отключённом моторе.
bool save_params();

bool load_cal(CalData &out);
bool save_cal(const CalData &cal);
bool erase_cal();

} // namespace storage
