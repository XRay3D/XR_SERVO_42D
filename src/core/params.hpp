// Параметры привода: описатели и текущие значения.
#pragma once
#include "params_def.hpp"
#include "util.hpp"
#include <array>
#include <atomic>
#include <string_view>

// Флаги параметра.
inline constexpr uint8_t PF_OFF    = 0x01; // менять можно только при отключённом моторе
inline constexpr uint8_t PF_REBOOT = 0x02; // вступает в силу после перезагрузки

// Группы меню.
enum Group : uint8_t { G_MOTOR, G_LOOP, G_INPUT, G_OUTPUT, G_PROT, G_SYS, G_TEST, G_COUNT };

// Идентификатор параметра = адрес регистра хранения Modbus.
enum Par : uint8_t {
#define X(id, name, min, max, def, unit, dec, flags, group, opts) id,
    PARAM_LIST(X)
#undef X
    P_COUNT
};

struct ParamDesc {
    std::string_view name; // имя для экрана и документации
    std::string_view unit; // единица измерения
    std::string_view opts; // варианты перечисления через '|' либо пусто
    uint16_t         min, max, def;
    uint8_t          dec;  // сколько десятичных знаков показывать
    uint8_t          flags;
    Group            group;

    // Имя варианта перечисления; пусто — такого нет.
    // Разбор — по индексам, без string_view::find: g++ 16.2 при свёртке такого вызова
    // с постоянными аргументами вне constexpr-контекста выдаёт неверный результат
    // (сворачивает memchr по указателю внутрь литерала). Проверяется в tests/test_units.
    constexpr std::string_view opt_name(unsigned idx) const
    {
        size_t pos = 0;
        for (;;) {
            size_t end = pos;
            while (end < opts.size() && opts[end] != '|')
                end++;
            if (idx == 0)
                return { opts.data() + pos, end - pos }; // substr тянет обработку исключений
            if (end >= opts.size())
                return {};
            pos = end + 1;
            idx--;
        }
    }
};

inline constexpr std::array<ParamDesc, P_COUNT> G_PARAM_DESC = { {
#define X(id, name, min, max, def, unit, dec, flags, group, opts) \
    { name, unit, opts, min, max, def, dec, flags, group },
    PARAM_LIST(X)
#undef X
} };

inline constexpr std::array<std::string_view, G_COUNT> G_GROUP_NAME = {
    "Motor", "Loops", "Input", "Output", "Protect", "System", "Test",
};

// Таблица проверяется компилятором: умолчания в диапазоне, имена помещаются в строку экрана.
static_assert([] {
    for (const auto &d : G_PARAM_DESC) {
        if (d.min > d.max || d.def < d.min || d.def > d.max)
            return false;
        if (d.name.empty() || d.name.size() > 11 || d.unit.size() > 7)
            return false;
        if (!d.opts.empty() && d.opt_name(d.max).empty())
            return false; // вариантов меньше, чем допускает диапазон
        if (d.group >= G_COUNT)
            return false;
    }
    return true;
}(), "ошибка в таблице параметров (params_def.hpp)");

// Текущие значения. Читать можно откуда угодно, кроме быстрого контура (он работает
// с готовыми коэффициентами); менять — только через params::set().
extern std::array<uint16_t, P_COUNT> g_par;
// Счётчик изменений: увеличивается при каждом изменении значения.
extern std::atomic<uint32_t> g_par_gen;

namespace params {

enum class SetResult : uint8_t { ok, bad_id, range, busy };

void set_defaults();
// Записать значение с проверкой диапазона. drive_on — мотор сейчас включён.
SetResult set(unsigned id, int32_t value, bool drive_on);
// Скорости RS485 по номеру параметра MB baud.
// 2 000 000 — скорость XRbus (doc/xrbus.md); сборка «шина» работает только на ней.
inline constexpr std::array<uint32_t, 9> BAUD_TABLE = { 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600, 2000000 };
// Скорость обмена по значению P_MB_BAUD.
uint32_t baud();

} // namespace params
