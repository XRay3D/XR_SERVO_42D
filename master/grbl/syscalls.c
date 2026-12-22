// Куча для ядра grblHAL (malloc из newlib): от конца .bss до стека, стеку оставлено STACK_RESERVE.
#include <errno.h>
#include <stddef.h>
#include <stdint.h>

extern uint32_t _ebss, _estack;

#define STACK_RESERVE 0x2000u

void *_sbrk (ptrdiff_t incr)
{
    static uint8_t *brk;

    if(brk == NULL)
        brk = (uint8_t *)&_ebss;

    uint8_t *prev = brk;
    if(prev + incr > (uint8_t *)&_estack - STACK_RESERVE) {
        errno = ENOMEM;
        return (void *)-1;
    }
    brk = prev + incr;

    return prev;
}


// Заглушки newlib: файлов и консоли у прошивки нет (ядро тянет stdio ради разбора чисел).
struct stat;
int _close (int fd) { (void)fd; return -1; }
int _fstat (int fd, struct stat *st) { (void)fd; (void)st; return -1; }
int _isatty (int fd) { (void)fd; return 1; }
int _lseek (int fd, int ptr, int dir) { (void)fd; (void)ptr; (void)dir; return 0; }
int _read (int fd, char *ptr, int len) { (void)fd; (void)ptr; (void)len; return 0; }
int _write (int fd, const char *ptr, int len) { (void)fd; (void)ptr; return len; }
