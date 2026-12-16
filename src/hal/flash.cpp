// Хранение настроек: четыре страницы по 2 КБ в конце flash. Запись — словами по 32 бита.
// На время стирания и записи ядро останавливается (до 20 мс на страницу), прерывания
// не обслуживаются: вызывать только при мосте в тормозе.
#include "board.hpp"
#include "hal.hpp"

namespace board {

volatile bool g_flash_busy;

namespace {

constexpr uint32_t DATA_BASE = 0x0801E000;
constexpr uint32_t ERR_FLAGS = FLASH_STS_PGERR | FLASH_STS_PVERR | FLASH_STS_WRPERR | FLASH_STS_EVERR;

// Быстрый контур во время операции пропускает периоды; признак снимается, когда он
// снова идёт в такт с таймером.
struct BusyMark {
    BusyMark() { g_flash_busy = true; }
    ~BusyMark()
    {
        const uint32_t c = g_fast.count;
        for (uint32_t n = 20000; n && g_fast.count - c < 3; n--) { // до запуска контура — ≈ 1 мс
        }
        g_flash_busy = false;
    }
};

void unlock()
{
    if (FLASH->CTRL & FLASH_CTRL_LOCK) {
        FLASH->KEYR = 0x45670123;
        FLASH->KEYR = 0xCDEF89AB;
    }
}

void lock() { FLASH->CTRL |= FLASH_CTRL_LOCK; }

bool wait_done()
{
    __NOP(); __NOP(); __NOP(); __NOP(); // флаг занятости появляется не сразу
    for (uint32_t n = 4'000'000; (FLASH->STS & FLASH_STS_BUSY) && n; n--) {
    }
    const uint32_t s = FLASH->STS;
    FLASH->STS = s | ERR_FLAGS | FLASH_STS_EOP; // флаги сбрасываются записью единицы
    return !(s & (FLASH_STS_BUSY | ERR_FLAGS));
}

inline const uint32_t *page_addr(unsigned page)
{
    return reinterpret_cast<const uint32_t *>(DATA_BASE + page * hal::FLASH_PAGE_SIZE);
}

} // namespace
} // namespace board

namespace hal {

std::span<const uint8_t> flash_page(unsigned page)
{
    if (page >= FLASH_PAGES)
        return {};
    return { reinterpret_cast<const uint8_t *>(board::page_addr(page)), FLASH_PAGE_SIZE };
}

bool flash_erase(unsigned page)
{
    using namespace board;
    if (page >= FLASH_PAGES)
        return false;
    const uint32_t *p = page_addr(page);

    BusyMark mark;
    unlock();
    FLASH->STS |= ERR_FLAGS | FLASH_STS_EOP;
    FLASH->CTRL |= FLASH_CTRL_PER;
    FLASH->ADD = reinterpret_cast<uint32_t>(p);
    FLASH->CTRL |= FLASH_CTRL_START;
    bool ok = wait_done();
    FLASH->CTRL &= ~static_cast<uint32_t>(FLASH_CTRL_PER);
    lock();

    for (unsigned i = 0; ok && i < FLASH_PAGE_SIZE / 4; i++)
        ok = p[i] == 0xFFFFFFFFu;
    return ok;
}

bool flash_write(unsigned page, unsigned offset, std::span<const uint32_t> words)
{
    using namespace board;
    if (page >= FLASH_PAGES || (offset & 3u) || offset + words.size() * 4 > FLASH_PAGE_SIZE)
        return false;
    const uint32_t *p = page_addr(page) + offset / 4;

    BusyMark mark;
    unlock();
    FLASH->STS |= ERR_FLAGS | FLASH_STS_EOP;
    FLASH->CTRL |= FLASH_CTRL_PG;
    bool ok = true;
    for (unsigned i = 0; ok && i < words.size(); i++) {
        *const_cast<volatile uint32_t *>(p + i) = words[i];
        ok = wait_done();
    }
    FLASH->CTRL &= ~static_cast<uint32_t>(FLASH_CTRL_PG);
    lock();

    for (unsigned i = 0; ok && i < words.size(); i++)
        ok = p[i] == words[i];
    return ok;
}

} // namespace hal
