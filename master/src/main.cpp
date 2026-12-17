// Испытательный мастер XRbus на мосту GD32F303CGT6.
#include "board.hpp"
#include "bus.hpp"
#include "cdc.hpp"
#include "pass.hpp"
#include "shell.hpp"
#include "sigline.hpp"

int main()
{
    board::init();
    bus::init();
    sig::init();
    cdc::init();
    for (;;) {
        cdc::poll();
        shell::poll();
        pass::poll(); // второй порт USB — адаптер RS485, пока цикл стоит
        sig::poll();
        // Светодиод: мигает раз в секунду — цикл стоит, 4 раза — цикл идёт, горит — узлы включены.
        const uint32_t ms = board::millis();
        if (bus::ena() != 0)
            board::led(true);
        else
            board::led(bus::running() ? (ms & 128u) != 0 : (ms & 512u) != 0);
    }
}
