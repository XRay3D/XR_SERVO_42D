// SPI1 для энкодера MT6816: режим 3, 8 МГц, выбор кристалла — программно (PB6).
#include "board.hpp"

namespace board {

void enc_init()
{
    RCC->APB2PCLKEN |= RCC_APB2PCLKEN_SPI1EN;

    // Ошибка кристалла: при CPOL = 1 подтяжка на SCK должна стоять до включения SPI.
    pin_mode(GPIOB, PB_SCK, Pin::alt, 1, Pull::up);
    pin_mode(GPIOB, PB_MISO, Pin::alt, 1, Pull::up); // без энкодера читаются единицы: «нет магнита»
    pin_mode(GPIOB, PB_MOSI, Pin::alt, 0);

    SPI1->I2SCFG &= static_cast<uint16_t>(~SPI_I2SCFG_MODSEL);
    SPI1->CTRL2 = 0;
    // Ведущий, 32 МГц / 4 = 8 МГц, кадр 8 бит, старший бит первым.
    SPI1->CTRL1 = SPI_CTRL1_CLKPHA | SPI_CTRL1_CLKPOL | SPI_CTRL1_MSEL | SPI_CTRL1_BR0 | SPI_CTRL1_SSMEN |
                  SPI_CTRL1_SSEL;
    SPI1->CTRL1 |= SPI_CTRL1_SPIEN;
}

} // namespace board
