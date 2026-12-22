#include "shell.hpp"
#include "board.hpp"
#include "bus.hpp"
#include "cdc.hpp"
#include "pass.hpp"
#include "sigline.hpp"
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace shell {

namespace {

constexpr const char *HELP =
    "XRbus test master\r\n"
    "  cfg <n> <period_us> [baud]   axes in frame, cycle, line speed (stopped only)\r\n"
    "  run | stop                   start/stop the cycle (stop disables nodes first)\r\n"
    "  ena <mask>                   enable nodes: bit k = node k+1\r\n"
    "  move <node> <rev> <v> <a>    relative move: revolutions, rev/s, rev/s^2\r\n"
    "  jog <node> <v> <a>           constant speed (v = 0: stop)\r\n"
    "  halt [node]                  decelerate (all nodes without argument)\r\n"
    "  circle <x> <y> <r> <v> <a> [turns]        contour on nodes x, y around the current point:\r\n"
    "  poly <x> <y> <r> <sides> <v> <a> [turns]  in to radius r, turns (<0: clockwise), back to centre;\r\n"
    "                               v rev/s and a rev/s^2 along the path, stop at corners\r\n"
    "  rd|ri <node> <addr>          mailbox: read holding / input register\r\n"
    "  wr <node> <addr> <val>       mailbox: write holding register\r\n"
    "  stat                         statistics since last stat\r\n"
    "  pos                          node state\r\n"
    "  mon <div>                    sample every div cycles (0: off)\r\n"
    "  hold 0|1                     drive the line (idle 1) outside reply windows\r\n"
    "  skip <k>                     do not send the next k frames\r\n"
    "  dump [miss]                  raw bytes of the next cycle with a miss or junk (miss: misses only)\r\n"
    "  sig                          shared line J3.3: level and counters\r\n"
    "  sig pulse                    15 us pulse now (event: every node latches its position)\r\n"
    "  sig at <us> [every]          pulse <us> after cycle start, next cycle, then every N cycles\r\n"
    "  sig hold <ms>                hold the line low (0: until sig off): alarm for all nodes\r\n"
    "  sig off | sig probe 0|1      release hold and stop repeats | pulse on probe edges (PB1)\r\n"
    "  info | echo 0|1 | help\r\n"
    "Second USB port (XRbus RS485): transparent RS485 while the cycle is stopped,\r\n"
    "line speed and parity follow the port setting of the PC program.\r\n";

std::array<char, 128> s_line{};
unsigned s_len  = 0;
bool     s_echo = false;
bool     s_mbx_wait = false;
uint8_t  s_mbx_node = 0;
uint16_t s_mbx_addr = 0;

// Число в 1/2²⁰ оборота → «-12.34567» (обороты).
const char *revs(int32_t v, char *buf)
{
    const bool     neg  = v < 0;
    const uint32_t a    = neg ? 0u - static_cast<uint32_t>(v) : static_cast<uint32_t>(v);
    const uint32_t frac = static_cast<uint32_t>(((a & 0xFFFFFull) * 100'000u + (1u << 19)) >> 20);
    const uint32_t ip   = (a >> 20) + (frac >= 100'000 ? 1 : 0);
    cdc::format(buf, 20, "%s%lu.%05lu", neg ? "-" : "", static_cast<unsigned long>(ip),
                  static_cast<unsigned long>(frac % 100'000));
    return buf;
}

// Наносекунды → «+1.234» мкс.
const char *us(int32_t ns, char *buf)
{
    const bool     neg = ns < 0;
    const uint32_t a   = neg ? 0u - static_cast<uint32_t>(ns) : static_cast<uint32_t>(ns);
    cdc::format(buf, 20, "%c%lu.%03lu", neg ? '-' : '+', static_cast<unsigned long>(a / 1000),
                  static_cast<unsigned long>(a % 1000));
    return buf;
}

bool num(const char *s, long &v)
{
    if (s == nullptr)
        return false;
    char *end = nullptr;
    v         = std::strtol(s, &end, 0);
    return end != s && *end == '\0';
}

// Дробное число без порядка («-12.5»). strtod из newlib берёт память из кучи — её нет.
bool real(const char *s, double &v)
{
    if (s == nullptr)
        return false;
    const bool neg = *s == '-';
    if (*s == '-' || *s == '+')
        s++;
    double   r = 0.0, scale = 1.0;
    bool     frac = false;
    unsigned digits = 0;
    for (; *s != '\0'; s++) {
        if (*s == '.' && !frac) {
            frac = true;
        } else if (*s >= '0' && *s <= '9') {
            r = r * 10.0 + (*s - '0');
            if (frac)
                scale *= 10.0;
            digits++;
        } else {
            return false;
        }
    }
    v = (neg ? -r : r) / scale;
    return digits > 0;
}

void ok() { cdc::write("OK\r\n"); }
void err(const char *why) { cdc::printf("ERR %s\r\n", why); }

void cmd_stat()
{
    const bus::Stat s = bus::stat(true);
    char a[20], b[20], c[20];
    cdc::printf("STAT cycles=%lu late=%lu skip=%lu junk=%lu ovr=%lu ferr=%lu brk=%lu line_alarm=%lu work=%luus start=%s..%sus\r\n",
                static_cast<unsigned long>(s.cycles), static_cast<unsigned long>(s.late),
                static_cast<unsigned long>(s.skipped),
                static_cast<unsigned long>(s.junk), static_cast<unsigned long>(s.overrun),
                static_cast<unsigned long>(s.ferr), static_cast<unsigned long>(s.brk),
                static_cast<unsigned long>(s.line_alarm),
                static_cast<unsigned long>(s.work_max / (board::CPU_HZ / 1'000'000)), us(s.start_min, a),
                us(s.start_max, b));
    for (unsigned k = 1; k <= bus::n(); k++) {
        const bus::NodeStat &ns = s.node[k - 1];
        const int32_t avg = ns.ok ? static_cast<int32_t>(ns.off_sum / static_cast<int64_t>(ns.ok)) : 0;
        cdc::printf("N%u ok=%lu miss=%lu off=%s..", k, static_cast<unsigned long>(ns.ok),
                    static_cast<unsigned long>(ns.missed), us(ns.off_min, a));
        cdc::printf("%s avg=%sus ferr=%s\r\n", us(ns.off_max, b), us(avg, c), revs(ns.ferr_max, a));
    }
}

void cmd_sig()
{
    const sig::Stat s = sig::stat();
    cdc::printf("SIG line=%u own=%u hold=%u probe=%u pulses=%lu probe_pulses=%lu at=%lu every=%lu\r\n",
                sig::line_low() ? 0u : 1u, sig::own() ? 1u : 0u, s.holding ? 1u : 0u, s.probe_on ? 1u : 0u,
                static_cast<unsigned long>(s.pulses), static_cast<unsigned long>(s.probe),
                static_cast<unsigned long>(s.at_us), static_cast<unsigned long>(s.every));
}

void cmd_pos()
{
    char a[20], b[20], c[20];
    const uint8_t ena = bus::ena();
    for (unsigned k = 1; k <= bus::n(); k++) {
        const bus::Node nd = bus::node(k);
        const motion::Axis *ax = bus::axis(k);
        const auto v = static_cast<int32_t>(std::llround(ax->vel() * xrbus::UNITS_PER_REV));
        cdc::printf("N%u %s st=0x%02X ena=%u tgt=%s pos=%s v=%s\r\n", k, nd.seen ? "up" : "--", nd.status,
                    (ena >> (k - 1)) & 1u, revs(nd.target, a), revs(nd.pos, b), revs(v, c));
    }
}

// Контур «circle» и «poly» вокруг текущей точки узлов: заход по радиусу на угол 0, обход,
// возврат в центр. sides = 0 — окружность.
void cmd_contour(long nx, long ny, double r, long sides, double v, double a, double turns)
{
    const unsigned n = bus::n();
    if (nx < 1 || ny < 1 || nx > static_cast<long>(n) || ny > static_cast<long>(n) || nx == ny || r <= 0 ||
        v <= 0 || a <= 0 || turns == 0 || (sides != 0 && (sides < 3 || sides > 64)))
        return err("range");
    const unsigned ix = static_cast<unsigned>(nx - 1), iy = static_cast<unsigned>(ny - 1);
    if (!(bus::ena() & (1u << ix)) || !(bus::ena() & (1u << iy)))
        return err("disabled");
    motion::Axis *ax = bus::axis(static_cast<unsigned>(nx)), *ay = bus::axis(static_cast<unsigned>(ny));
    bus::Lock     l;
    motion::Path &p = bus::path();
    if (p.active() || ax->busy() || ay->busy())
        return err("busy");
    const double cx = ax->pos(), cy = ay->pos();
    constexpr double TWO_PI = 6.283185307179586;
    p.begin(ix, iy, cx, cy, v, a);
    bool fit = p.line_to(cx + r, cy);
    if (sides == 0) {
        fit = fit && p.arc(cx, cy, TWO_PI * turns);
    } else {
        const long   edges = std::lround(std::fabs(turns) * static_cast<double>(sides));
        const double step  = (turns < 0 ? -TWO_PI : TWO_PI) / static_cast<double>(sides);
        for (long k = 1; fit && k <= edges; k++)
            fit = p.line_to(cx + r * std::cos(step * static_cast<double>(k)),
                            cy + r * std::sin(step * static_cast<double>(k)));
    }
    fit = fit && p.line_to(cx, cy);
    if (!fit) {
        p.cancel();
        return err("long");
    }
    p.start();
    ok();
}

void exec(char *line)
{
    std::array<char *, 8> arg{};
    unsigned argc = 0;
    // Слова через пробелы (strtok из newlib берёт память из кучи).
    for (char *p = line; *p != '\0' && argc < arg.size();) {
        while (*p == ' ' || *p == '\t')
            *p++ = '\0';
        if (*p == '\0')
            break;
        arg[argc++] = p;
        while (*p != '\0' && *p != ' ' && *p != '\t')
            p++;
    }
    if (argc == 0)
        return;
    const char *c = arg[0];
    long a1 = 0, a2 = 0, a3 = 0;
    double d1 = 0, d2 = 0, d3 = 0;

    if (!std::strcmp(c, "help")) {
        cdc::write(HELP);
    } else if (!std::strcmp(c, "info")) {
        const pass::Stat ps = pass::stat();
        cdc::printf("INFO n=%u period=%luus baud=%lu run=%u ena=0x%02X hold=%u rs485=%lu/%lu/%lu/%lu\r\n", bus::n(),
                    static_cast<unsigned long>(bus::period_us()), static_cast<unsigned long>(bus::baud()),
                    bus::running() ? 1u : 0u, bus::ena(), bus::hold() ? 1u : 0u,
                    static_cast<unsigned long>(ps.frames), static_cast<unsigned long>(ps.rx),
                    static_cast<unsigned long>(ps.dropped), static_cast<unsigned long>(ps.junk));
    } else if (!std::strcmp(c, "echo") && num(arg[1], a1)) {
        s_echo = a1 != 0;
        ok();
    } else if (!std::strcmp(c, "cfg") && num(arg[1], a1) && num(arg[2], a2)) {
        if (argc > 3 && !num(arg[3], a3))
            return err("args");
        const auto baud = argc > 3 ? static_cast<uint32_t>(a3) : bus::baud();
        if (bus::running())
            return err("running");
        if (a1 < 1 || a2 < 1 || !bus::config(static_cast<unsigned>(a1), static_cast<uint32_t>(a2), baud))
            return err("range");
        ok();
    } else if (!std::strcmp(c, "run")) {
        bus::start();
        ok();
    } else if (!std::strcmp(c, "stop")) {
        bus::stop();
        ok();
    } else if (!std::strcmp(c, "ena") && num(arg[1], a1)) {
        if (!bus::running())
            return err("stopped");
        bus::set_ena(static_cast<uint8_t>(a1));
        ok();
    } else if (!std::strcmp(c, "move") && num(arg[1], a1) && real(arg[2], d1) && real(arg[3], d2) &&
               real(arg[4], d3)) {
        motion::Axis *ax = bus::axis(static_cast<unsigned>(a1));
        if (ax == nullptr || a1 > static_cast<long>(bus::n()) || d2 <= 0 || d3 <= 0)
            return err("range");
        {
            bus::Lock l;
            ax->move(d1, d2, d3);
        }
        ok();
    } else if (!std::strcmp(c, "jog") && num(arg[1], a1) && real(arg[2], d1) && real(arg[3], d2)) {
        motion::Axis *ax = bus::axis(static_cast<unsigned>(a1));
        if (ax == nullptr || a1 > static_cast<long>(bus::n()) || d2 <= 0)
            return err("range");
        {
            bus::Lock l;
            ax->jog(d1, d2);
        }
        ok();
    } else if (!std::strcmp(c, "circle") && num(arg[1], a1) && num(arg[2], a2) && real(arg[3], d1) &&
               real(arg[4], d2) && real(arg[5], d3)) {
        double t = 1.0;
        if (argc > 6 && !real(arg[6], t))
            return err("args");
        cmd_contour(a1, a2, d1, 0, d2, d3, t);
    } else if (!std::strcmp(c, "poly") && num(arg[1], a1) && num(arg[2], a2) && real(arg[3], d1) &&
               num(arg[4], a3) && real(arg[5], d2) && real(arg[6], d3)) {
        double t = 1.0;
        if (argc > 7 && !real(arg[7], t))
            return err("args");
        if (a3 < 3)
            return err("range");
        cmd_contour(a1, a2, d1, a3, d2, d3, t);
    } else if (!std::strcmp(c, "halt")) {
        bus::Lock l;
        if (argc < 2)
            bus::path().halt();
        for (unsigned k = 1; k <= bus::n(); k++)
            if (argc < 2 || (num(arg[1], a1) && a1 == static_cast<long>(k)))
                bus::axis(k)->halt();
        ok();
    } else if ((!std::strcmp(c, "rd") || !std::strcmp(c, "ri")) && num(arg[1], a1) && num(arg[2], a2)) {
        const uint8_t op = c[1] == 'd' ? xrbus::mbx_read_holding : xrbus::mbx_read_input;
        if (!bus::mbx_request(static_cast<uint8_t>(a1), op, static_cast<uint16_t>(a2), 0))
            return err("mbx");
        s_mbx_wait = true;
        s_mbx_node = static_cast<uint8_t>(a1);
        s_mbx_addr = static_cast<uint16_t>(a2);
    } else if (!std::strcmp(c, "wr") && num(arg[1], a1) && num(arg[2], a2) && num(arg[3], a3)) {
        if (!bus::mbx_request(static_cast<uint8_t>(a1), xrbus::mbx_write_holding, static_cast<uint16_t>(a2),
                              static_cast<uint16_t>(a3)))
            return err("mbx");
        s_mbx_wait = true;
        s_mbx_node = static_cast<uint8_t>(a1);
        s_mbx_addr = static_cast<uint16_t>(a2);
    } else if (!std::strcmp(c, "stat")) {
        cmd_stat();
    } else if (!std::strcmp(c, "pos")) {
        cmd_pos();
    } else if (!std::strcmp(c, "hold") && num(arg[1], a1)) {
        bus::set_hold(a1 != 0);
        ok();
    } else if (!std::strcmp(c, "skip") && num(arg[1], a1) && a1 >= 0 && a1 <= 100) {
        bus::skip(static_cast<unsigned>(a1));
        ok();
    } else if (!std::strcmp(c, "dump")) {
        bus::dump_arm(arg[1] && !std::strcmp(arg[1], "miss"));
        ok();
    } else if (!std::strcmp(c, "sig")) {
        const char *w = arg[1];
        if (w == nullptr) {
            cmd_sig();
        } else if (!std::strcmp(w, "pulse")) {
            if (!sig::pulse())
                return err("busy");
            ok();
        } else if (!std::strcmp(w, "at") && num(arg[2], a1) && a1 >= 0) {
            if (argc > 3 && !(num(arg[3], a2) && a2 >= 0))
                return err("args");
            if (!sig::pulse_at(static_cast<uint32_t>(a1), static_cast<uint32_t>(a2)))
                return err("range");
            ok();
        } else if (!std::strcmp(w, "hold") && num(arg[2], a1) && a1 >= 0) {
            sig::hold(static_cast<uint32_t>(a1));
            ok();
        } else if (!std::strcmp(w, "off")) {
            sig::off();
            ok();
        } else if (!std::strcmp(w, "probe") && num(arg[2], a1)) {
            sig::probe(a1 != 0);
            ok();
        } else {
            err("args");
        }
    } else if (!std::strcmp(c, "mon") && num(arg[1], a1)) {
        bus::set_monitor(a1 > 0 ? static_cast<uint32_t>(a1) : 0u);
        ok();
    } else {
        err("command");
    }
}

void poll_mbx()
{
    if (!s_mbx_wait)
        return;
    const bus::MbxState st = bus::mbx_state();
    if (st == bus::MbxState::busy)
        return;
    switch (st) {
    case bus::MbxState::done:
        cdc::printf("MBX %u %u = %u\r\n", s_mbx_node, s_mbx_addr, bus::mbx_result());
        break;
    case bus::MbxState::error:
        cdc::printf("MBX %u %u ERR %u\r\n", s_mbx_node, s_mbx_addr, bus::mbx_result());
        break;
    default:
        cdc::printf("MBX %u %u TIMEOUT\r\n", s_mbx_node, s_mbx_addr);
        break;
    }
    bus::mbx_ack();
    s_mbx_wait = false;
}

void poll_dump()
{
    bus::Dump d;
    if (!bus::dump_take(d))
        return;
    char a[20];
    cdc::printf("DUMP cycle=%lu bytes=%u\r\n", static_cast<unsigned long>(d.cycle), d.cnt);
    for (unsigned k = 0; k < d.cnt; k++)
        cdc::printf("  %2u %02X %sus\r\n", k, d.b[k], us(d.t_ns[k], a));
    cdc::write("DUMP end\r\n");
}

void poll_monitor()
{
    bus::Sample s;
    while (cdc::tx_free() > 200 && bus::pop_sample(s)) {
        char buf[200];
        int  n = cdc::format(buf, sizeof buf, "M %lu", static_cast<unsigned long>(s.cycle));
        for (unsigned i = 0; i < s.n && n < static_cast<int>(sizeof buf) - 32; i++)
            n += cdc::format(buf + n, sizeof buf - static_cast<size_t>(n), " %ld %ld %02X",
                               static_cast<long>(s.target[i]), static_cast<long>(s.pos[i]), s.status[i]);
        cdc::printf("%s\r\n", buf);
    }
}

} // namespace

void poll()
{
    for (int ch; (ch = cdc::getc()) >= 0;) {
        if (s_echo) {
            const char e = static_cast<char>(ch);
            cdc::write({ &e, 1 });
        }
        if (ch == '\r' || ch == '\n') {
            if (s_echo && ch == '\r')
                cdc::write("\n");
            s_line[s_len] = '\0';
            if (s_len > 0)
                exec(s_line.data());
            s_len = 0;
        } else if (s_len + 1 < s_line.size()) {
            s_line[s_len++] = static_cast<char>(ch);
        }
    }
    poll_mbx();
    poll_dump();
    poll_monitor();
    {
        static bool path_was = false;
        const bool  now      = bus::path().active();
        if (path_was && !now)
            cdc::write("PATH end\r\n");
        path_was = now;
    }
    if (const uint8_t e = bus::take_line_alarm(); e != 0)
        cdc::printf("LINE ALARM %s: all nodes off\r\n", e == 2 ? "hold" : "node");
    if (const uint8_t d = bus::take_dropped(); d != 0)
        for (unsigned k = 1; k <= bus::n(); k++)
            if (d & (1u << (k - 1)))
                cdc::printf("DROP %u st=0x%02X\r\n", k, bus::node(k).status);
}

} // namespace shell
