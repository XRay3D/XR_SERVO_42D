// Операции быстрого контура с железом: энкодер по SPI и счётчик шагов. Встраиваются
// в прерывание (fast_isr.cpp); настройка — в enc_mt6816.cpp и stepdir.cpp.
#pragma once
#include "board.hpp"
#include <bit>

namespace board {

// ---------------------------------------------------------------- MT6816 по SPI
// Пакетное чтение: команда «читать с регистра 0x03», затем два байта данных (0x03, 0x04).
// 24 такта на 8 МГц — 3 мкс.

struct EncSample {
    uint16_t raw;       // 14 бит
    bool     parity_ok; // чётность сошлась и обмен состоялся
    bool     no_mag;    // энкодер не видит магнит
};

inline bool spi_wait_rx()
{
    for (unsigned n = 64; n; n--) // байт идёт 1 мкс, оборот цикла — десяток тактов: запас впятеро
        if (SPI1->STS & SPI_STS_RNE)
            return true;
    return false;
}

// Обмен разбит на четыре части, между которыми идёт расчёт. Байт передаётся 1 мкс (64 такта
// ядра): если расчёт между частями не короче, приём уже готов и ждать не приходится. Каждый
// лишний оборот ожидания — обращение к шине периферии, а оно стоит несколько тактов.
inline void enc_begin()
{
    pin_clr(GPIOB, PB_ENC_CS);
    // От спада CSN до первого такта — не меньше 100 нс.
    __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    SPI1->DAT = 0x83;
}

// Команда ушла — запустить первый байт данных. false — обмен не состоялся.
inline bool enc_next()
{
    const bool ok = spi_wait_rx();
    (void)SPI1->DAT;
    SPI1->DAT = 0;
    return ok;
}

// Первый байт данных (регистр 0x03) принят — запустить второй.
inline uint32_t enc_high(bool &ok)
{
    ok &= spi_wait_rx();
    const uint32_t hi = SPI1->DAT;
    SPI1->DAT = 0;
    return hi;
}

inline EncSample enc_finish(bool ok, uint32_t hi)
{
    ok &= spi_wait_rx();
    const uint32_t lo = SPI1->DAT;
    __NOP(); __NOP(); __NOP(); __NOP(); // до подъёма CSN — не меньше полупериода такта
    pin_set(GPIOB, PB_ENC_CS);

    // Регистр 0x03 — угол[13:6]; 0x04 — угол[5:0], «нет магнита», бит чётности.
    // Чётность — чётная по всем 16 битам.
    const auto word = static_cast<uint16_t>((hi << 8) | (lo & 0xFFu));
    // Свёртка вместо std::popcount: у ядра нет такой команды, компилятор зовёт библиотеку.
    uint32_t par = word ^ (word >> 8);
    par ^= par >> 4;
    const bool odd = ((0x6996u >> (par & 15u)) & 1u) != 0;
    return { static_cast<uint16_t>(word >> 2), ok && !odd, (word & 2u) != 0 };
}

// ------------------------------------------------------------- счётчик шагов
// TIM2 считает фронты STEP, направление счёта задаёт вход DIR (прерывание в stepdir.cpp);
// TIM5 — время от последнего фронта (сбрасывается каждым).
struct StepSample {
    int32_t n;   // шагов за период со знаком
    float   age; // от последнего шага до замера, доля периода ШИМ
};
inline StepSample step_sample(Fast &f)
{
    auto cnt = static_cast<uint16_t>(TIM2->CNT);
    if (cnt == f.step_last) // шагов не было — время не нужно (чтение таймера на шине APB1 не даром)
        return { 0, 0.0f };
    auto       t    = static_cast<uint16_t>(TIM5->CNT);
    const auto cnt2 = static_cast<uint16_t>(TIM2->CNT);
    if (cnt2 != cnt) { // фронт пришёл между чтениями: он и последний, время — заново
        cnt = cnt2;
        t   = static_cast<uint16_t>(TIM5->CNT);
    }
    const auto d = static_cast<int16_t>(cnt - f.step_last);
    f.step_last  = cnt;
    return { d, static_cast<float>(t) * f.step_k };
}

} // namespace board
