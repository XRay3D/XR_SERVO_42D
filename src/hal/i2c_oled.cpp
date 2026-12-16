// I2C1 (PA4 — SCL, PA5 — SDA) для экрана SSD1306: ведущий, только передача, из прерываний.
// Кадр: START, адрес, управляющий байт (команды или данные), содержимое, STOP.
#include "board.hpp"
#include "hal.hpp"

namespace board {

namespace {

constexpr uint8_t  OLED_ADDR  = 0x3C << 1;
constexpr uint32_t TIMEOUT_MS = 50; // страница экрана передаётся 2 мс

const uint8_t    *s_buf;
volatile uint16_t s_left;
uint8_t           s_ctrl;
volatile bool     s_busy;
uint32_t          s_t0;

constexpr uint16_t IRQ_BITS = I2C_CTRL2_EVTINTEN | I2C_CTRL2_BUFINTEN | I2C_CTRL2_ERRINTEN;
// Флаги событий, для которых в обработчике нет ветки: 10-битный адрес, STOP ведомого, приём.
constexpr uint32_t STRAY_EVENTS = I2C_STS1_ADDR10F | I2C_STS1_STOPF | I2C_STS1_RXDATNE;

void delay_5us()
{
    for (volatile unsigned n = 60; n; n = n - 1) {
    }
}

void periph_setup()
{
    RCC->APB1PRST |= RCC_APB1PRST_I2C1RST;
    RCC->APB1PRST &= ~RCC_APB1PRST_I2C1RST;
    I2C1->CTRL2   = PCLK1_HZ / 1'000'000;
    // Быстрый режим, низкий уровень вдвое длиннее высокого: 16 МГц / (3 × 14) = 381 кГц.
    I2C1->CLKCTRL = 0x8000 | 14;
    I2C1->TMRISE  = 5; // фронт до 300 нс
    I2C1->CTRL1   = I2C_CTRL1_EN;
}

// Экран мог остаться посреди байта и держать SDA: девять тактов SCL и STOP вручную.
void bus_release()
{
    pin_set(GPIOA, PA_SCL);
    pin_set(GPIOA, PA_SDA);
    pin_mode(GPIOA, PA_SCL, Pin::output, AF_NONE, Pull::up, true);
    pin_mode(GPIOA, PA_SDA, Pin::output, AF_NONE, Pull::up, true);
    for (int i = 0; i < 9; i++) {
        pin_clr(GPIOA, PA_SCL);
        delay_5us();
        pin_set(GPIOA, PA_SCL);
        delay_5us();
    }
    pin_clr(GPIOA, PA_SDA);
    delay_5us();
    pin_set(GPIOA, PA_SDA);
    delay_5us();
    pin_mode(GPIOA, PA_SCL, Pin::alt, 7, Pull::up, true);
    pin_mode(GPIOA, PA_SDA, Pin::alt, 7, Pull::up, true);
}

void recover()
{
    NVIC_DisableIRQ(I2C1_EV_IRQn);
    NVIC_DisableIRQ(I2C1_ER_IRQn);
    I2C1->CTRL1 = 0;
    bus_release();
    periph_setup();
    s_busy = false;
    NVIC_EnableIRQ(I2C1_EV_IRQn);
    NVIC_EnableIRQ(I2C1_ER_IRQn);
}

inline void finish()
{
    I2C1->CTRL2 &= static_cast<uint16_t>(~IRQ_BITS);
    I2C1->CTRL1 |= I2C_CTRL1_STOPGEN;
    s_busy = false;
}

} // namespace

void i2c_init()
{
    RCC->APB1PCLKEN |= RCC_APB1PCLKEN_I2C1EN;
    bus_release();
    periph_setup();
    NVIC_SetPriority(I2C1_EV_IRQn, PRIO_I2C);
    NVIC_SetPriority(I2C1_ER_IRQn, PRIO_I2C);
    NVIC_EnableIRQ(I2C1_EV_IRQn);
    NVIC_EnableIRQ(I2C1_ER_IRQn);
}

} // namespace board

extern "C" void I2C1_EV_IRQHandler()
{
    using namespace board;
    const uint32_t s1 = I2C1->STS1;
    if (s1 & I2C_STS1_STARTBF) {
        I2C1->DAT = OLED_ADDR;
    } else if (s1 & I2C_STS1_ADDRF) {
        (void)I2C1->STS2; // чтение обоих регистров состояния сбрасывает флаг адреса
        I2C1->DAT = s_ctrl;
    } else if (s1 & (I2C_STS1_TXDATE | I2C_STS1_BSF)) {
        // Проверено на плате: флаг «байт передан» (BSF) бывает выставлен и без флага «регистр
        // данных пуст» — когда байт закончился между чтением состояния и записью данных в
        // прошлом вызове. Шина при этом ждёт следующий байт, и ждать TXDATE нельзя.
        if (s_left) {
            I2C1->DAT = *s_buf++;
            s_left    = s_left - 1;
        } else if (s1 & I2C_STS1_BSF) {
            finish(); // последний байт ушёл целиком
        } else {
            I2C1->CTRL2 &= static_cast<uint16_t>(~I2C_CTRL2_BUFINTEN); // ждём конца байта
        }
    } else if (s1 & STRAY_EVENTS) {
        // Событие, которого у ведущего передатчика быть не должно. Оставить его — значит
        // зациклить прерывание и остановить фон, поэтому кадр бросается.
        finish();
    }
    // Без флагов события — повторный вход: запрос прерывания снимается позже, чем обработчик
    // успевает выйти. Трогать кадр нельзя: 12.12.2026 он здесь бросался сразу после START
    // (на плате: флаг адреса выставлен, прерывания уже выключены, ни один байт не ушёл),
    // и экран не получал ни одного кадра.
}

// Нет подтверждения (экран не подключён), ошибка шины: кадр брошен, следующий начнётся заново.
extern "C" void I2C1_ER_IRQHandler()
{
    using namespace board;
    I2C1->STS1 = 0; // флаги ошибок сбрасываются записью нуля
    finish();
}

namespace hal {

bool oled_busy()
{
    using namespace board;
    // После конца кадра STOP ещё идёт: новый START до его окончания ставить нельзя.
    const bool busy = s_busy || (I2C1->CTRL1 & I2C_CTRL1_STOPGEN);
    if (!busy)
        return false;
    if (millis() - s_t0 > TIMEOUT_MS) {
        recover();
        return false;
    }
    return true;
}

void oled_send(bool is_data, std::span<const uint8_t> buf)
{
    using namespace board;
    if (s_busy || buf.empty())
        return;
    s_buf  = buf.data();
    s_left = static_cast<uint16_t>(buf.size());
    s_ctrl = is_data ? 0x40 : 0x00;
    s_t0   = millis();
    s_busy = true;
    I2C1->CTRL2 |= IRQ_BITS;
    I2C1->CTRL1 |= I2C_CTRL1_STARTGEN;
}

} // namespace hal
