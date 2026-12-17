#include "loader.hpp"
#include "core/crc.hpp"
#include <algorithm>

namespace boot {
namespace {

enum Exc : uint8_t { OK = 0, ILL_FN = 1, ILL_ADDR = 2, ILL_VALUE = 3, FAILURE = 4 };

uint16_t be16(const uint8_t *p) { return static_cast<uint16_t>(p[0] << 8 | p[1]); }
uint32_t be32(const uint8_t *p) { return static_cast<uint32_t>(be16(p)) << 16 | be16(p + 2); }

} // namespace

bool Loader::app_valid() const
{
    return app_vectors_ok(f_.read(APP_BASE), f_.read(APP_BASE + 4));
}

unsigned Loader::handle(std::span<const uint8_t> req, std::span<uint8_t> resp, uint8_t addr)
{
    const unsigned n = static_cast<unsigned>(req.size());
    if (n < 4 || n > 256 || req[0] != addr)
        return 0;
    const uint16_t crc = crc16_modbus(req.first(n - 2));
    if (req[n - 2] != static_cast<uint8_t>(crc) || req[n - 1] != static_cast<uint8_t>(crc >> 8))
        return 0;
    const uint8_t fn = req[1];
    if (quiet_ && !(fn == 0x10 && n >= 11 && be16(&req[2]) == H_BOOT))
        return 0;

    resp[0]          = addr;
    resp[1]          = fn;
    unsigned len     = 0;
    uint8_t  exc     = OK;
    if ((fn == 3 || fn == 4) && n == 8) {
        const unsigned start = be16(&req[2]), count = be16(&req[4]);
        if (count == 0 || count > 125) {
            exc = ILL_VALUE;
        } else if (start + count > 0x10000u) {
            exc = ILL_ADDR;
        } else {
            resp[2] = static_cast<uint8_t>(count * 2);
            for (unsigned i = 0; i < count; i++) {
                const uint16_t v = fn == 4 && start + i == I_FW_VERSION ? BOOT_ID : 0;
                resp[3 + i * 2] = static_cast<uint8_t>(v >> 8);
                resp[4 + i * 2] = static_cast<uint8_t>(v);
            }
            len = 3 + count * 2;
        }
    } else if (fn == 0x10 && n >= 11) {
        const unsigned start = be16(&req[2]), count = be16(&req[4]), bytes = req[6];
        if (count == 0 || count > 123 || bytes != count * 2 || n != 9 + bytes) {
            exc = ILL_VALUE;
        } else if (start != H_BOOT) {
            exc = ILL_ADDR;
        } else {
            held_ = true;
            exc   = command(req.subspan(7, bytes), count);
            std::copy_n(&req[2], 4, &resp[2]);
            len = 6;
        }
    } else {
        exc = fn == 3 || fn == 4 || fn == 0x10 ? ILL_VALUE : ILL_FN;
    }
    if (exc != OK) {
        resp[1] = fn | 0x80;
        resp[2] = exc;
        len     = 3;
    }
    const uint16_t c = crc16_modbus(resp.first(len));
    resp[len]        = static_cast<uint8_t>(c);
    resp[len + 1]    = static_cast<uint8_t>(c >> 8);
    return len + 2;
}

uint8_t Loader::command(std::span<const uint8_t> regs, unsigned count)
{
    const uint16_t cmd = be16(&regs[0]);
    switch (cmd) {
    case CMD_ERASE: {
        if (count != 3)
            return ILL_VALUE;
        const uint32_t size = be32(&regs[2]);
        if (size < 8 || size > APP_MAX || (size & 3u))
            return ILL_VALUE;
        // Первая страница стирается сразу: с этого момента прошивка недействительна. Остальные —
        // при первой записи в них, чтобы ни один ответ не ждал стирания всей области.
        if (!f_.erase(APP_BASE))
            return FAILURE;
        erased_ = 1;
        first_.fill(0xFFFFFFFFu);
        size_ = size;
        st_   = St::loading;
        run_  = false;
        return OK;
    }
    case CMD_WRITE: {
        if (count < 5 || st_ != St::loading)
            return ILL_VALUE;
        return cmd_write(be32(&regs[2]), regs.subspan(6));
    }
    case CMD_FINISH:
        if (count != 5 || st_ == St::idle)
            return ILL_VALUE;
        if (st_ == St::done) // повтор (ответ потерялся): подтвердить записанное
            return be32(&regs[2]) == size_ && image_crc_flash() == be32(&regs[6]) ? OK : ILL_VALUE;
        return cmd_finish(be32(&regs[2]), be32(&regs[6]));
    case CMD_HOLD:
        return count == 1 ? OK : ILL_VALUE;
    case CMD_RUN:
        if (count != 1 || st_ == St::loading || !app_valid())
            return FAILURE;
        run_ = true;
        return OK;
    default:
        return ILL_VALUE;
    }
}

bool Loader::put_word(uint32_t off, uint32_t w)
{
    if (off < PAGE) {
        first_[off / 4] = w;
        return true;
    }
    const unsigned page = off / PAGE;
    if (!(erased_ >> page & 1u)) {
        if (!f_.erase(APP_BASE + page * PAGE))
            return false;
        erased_ |= uint64_t{ 1 } << page;
    }
    // Повтор той же записи (ответ потерялся) проходит: слово уже такое.
    const uint32_t addr = APP_BASE + off, old = f_.read(addr);
    if (old == w)
        return true;
    return old == 0xFFFFFFFFu && f_.program(addr, w) && f_.read(addr) == w;
}

uint8_t Loader::cmd_write(uint32_t off, std::span<const uint8_t> data)
{
    const auto len = static_cast<uint32_t>(data.size());
    if (len == 0 || len > WRITE_MAX || (len & 3u) || (off & 3u))
        return ILL_VALUE;
    if (off >= size_ || len > size_ - off)
        return ILL_ADDR;
    for (uint32_t i = 0; i < len; i += 4) {
        const uint32_t w = static_cast<uint32_t>(data[i]) | static_cast<uint32_t>(data[i + 1]) << 8 |
                           static_cast<uint32_t>(data[i + 2]) << 16 | static_cast<uint32_t>(data[i + 3]) << 24;
        if (!put_word(off + i, w))
            return FAILURE;
    }
    return OK;
}

uint32_t Loader::image_crc() const
{
    // CRC32 (как crc32_ieee) по первой странице из ОЗУ и остальному образу из flash.
    uint32_t c = 0xFFFFFFFFu;
    for (uint32_t off = 0; off < size_; off += 4) {
        if (off % PAGE == 0)
            f_.kick(); // страница — ≈ 2,5 мс на 64 МГц, весь образ — ≈ 0,1 с на проход
        const uint32_t w = off < PAGE ? first_[off / 4] : f_.read(APP_BASE + off);
        for (unsigned b = 0; b < 4; b++)
            c = crc32_update(c, static_cast<uint8_t>(w >> (b * 8)));
    }
    return ~c;
}

uint32_t Loader::image_crc_flash() const
{
    uint32_t c = 0xFFFFFFFFu;
    for (uint32_t off = 0; off < size_; off += 4) {
        if (off % PAGE == 0)
            f_.kick();
        const uint32_t w = f_.read(APP_BASE + off);
        for (unsigned b = 0; b < 4; b++)
            c = crc32_update(c, static_cast<uint8_t>(w >> (b * 8)));
    }
    return ~c;
}

uint8_t Loader::cmd_finish(uint32_t size, uint32_t crc)
{
    if (size != size_)
        return ILL_VALUE;
    if (!app_vectors_ok(first_[0], first_[1]))
        return ILL_VALUE; // образ не для этого адреса (собран без загрузчика) или не прошивка
    if (image_crc() != crc)
        return FAILURE; // какой-то кусок не дошёл: перезапись с ERASE
    const uint32_t first = std::min(size_, PAGE);
    for (uint32_t off = 0; off < first; off += 4) {
        const uint32_t w = first_[off / 4];
        if (w != 0xFFFFFFFFu && !(f_.program(APP_BASE + off, w) && f_.read(APP_BASE + off) == w))
            return FAILURE;
    }
    if (image_crc_flash() != crc)
        return FAILURE;
    st_ = St::done;
    return OK;
}

} // namespace boot
