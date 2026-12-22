#include "modbus_rtu.hpp"
#include "core/crc.hpp"
#include <algorithm>
#include <memory>

using namespace Qt::StringLiterals;

namespace {

QString exception_text(uint8_t code)
{
    switch (code) {
    case 1: return u"нет такой функции"_s;
    case 2: return u"нет такого адреса"_s;
    case 3: return u"значение вне диапазона"_s;
    case 4: return u"ошибка исполнения"_s;
    case 6: return u"занято (мотор включён или идёт другая команда)"_s;
    default: return u"код %1"_s.arg(code);
    }
}

uint16_t crc_of(const QByteArray &b, qsizetype len)
{
    return crc16_modbus(std::span(reinterpret_cast<const uint8_t *>(b.constData()), static_cast<size_t>(len)));
}

void put16(QByteArray &b, uint16_t v)
{
    b.append(static_cast<char>(v >> 8));
    b.append(static_cast<char>(v & 0xFF));
}

} // namespace

ModbusRtu::ModbusRtu(QObject *parent) : QObject(parent)
{
    timer_.setSingleShot(true);
    connect(&timer_, &QTimer::timeout, this, &ModbusRtu::on_timeout);
    connect(&port_, &QSerialPort::readyRead, this, &ModbusRtu::on_ready_read);
    connect(&port_, &QSerialPort::errorOccurred, this, [this](QSerialPort::SerialPortError e) {
        // Пропажа адаптера: дальше обмен невозможен.
        if (e == QSerialPort::ResourceError || e == QSerialPort::PermissionError) {
            const QString text = port_.errorString();
            close();
            Q_EMIT port_error(text);
        }
    });
}

std::expected<void, QString> ModbusRtu::open(const Settings &s)
{
    close();
    set_ = s;
    port_.setPortName(s.port);
    port_.setBaudRate(s.baud);
    port_.setDataBits(QSerialPort::Data8);
    port_.setParity(s.parity);
    // Modbus RTU: без чётности — два стоп-бита по стандарту, но прошивка ждёт 8N1, как и большинство устройств.
    port_.setStopBits(QSerialPort::OneStop);
    port_.setFlowControl(QSerialPort::NoFlowControl);
    if (!port_.open(QIODevice::ReadWrite))
        return std::unexpected(port_.errorString());
    port_.clear();
    return {};
}

void ModbusRtu::close()
{
    timer_.stop();
    cancel_all();
    if (busy_) {
        busy_ = false;
        auto h = std::move(cur_.handler);
        cur_ = {};
        if (h)
            h(std::unexpected(u"порт закрыт"_s));
    }
    if (port_.isOpen())
        port_.close();
    rx_.clear();
}

void ModbusRtu::cancel_all()
{
    auto q = std::move(queue_);
    queue_.clear();
    for (auto &t : q)
        if (t.handler)
            t.handler(std::unexpected(u"отменено"_s));
}

int ModbusRtu::gap_ms() const
{
    // Пауза между кадрами — 3,5 символа (по 11 бит), но не меньше 2 мс: таймеры ОС грубые.
    const int bits_ms = static_cast<int>(38500 / std::max(set_.baud, 1200)) + 1;
    return std::max(2, bits_ms);
}

void ModbusRtu::read(uint8_t fn, uint16_t addr, uint16_t count, Handler h)
{
    auto c = std::make_shared<Chain>(Chain{ fn, addr, count, {}, std::move(h) });
    c->acc.reserve(count);
    read_chain(std::move(c));
}

void ModbusRtu::read_chain(std::shared_ptr<Chain> c)
{
    constexpr uint16_t CHUNK = 120;
    const uint16_t n = std::min(c->left, CHUNK);
    QByteArray pdu;
    pdu.append(static_cast<char>(c->fn));
    put16(pdu, c->addr);
    put16(pdu, n);
    enqueue(std::move(pdu), 5 + 2 * n, 1, [this, c, n](const Result &r) {
        if (!r) {
            if (c->h)
                c->h(r);
            return;
        }
        c->acc.insert(c->acc.end(), r->begin(), r->end());
        c->addr = static_cast<uint16_t>(c->addr + n);
        c->left = static_cast<uint16_t>(c->left - n);
        if (c->left)
            read_chain(c);
        else if (c->h)
            c->h(c->acc);
    });
}

void ModbusRtu::write_single(uint16_t addr, uint16_t value, Handler h, int retries)
{
    QByteArray pdu;
    pdu.append(static_cast<char>(0x06));
    put16(pdu, addr);
    put16(pdu, value);
    // Команду не повторяем: она могла исполниться, а потеряться только ответ. Запись параметра
    // повторять можно — вызывающий задаёт retries.
    enqueue(std::move(pdu), 8, retries, std::move(h));
}

void ModbusRtu::write_multiple(uint16_t addr, std::span<const uint16_t> values, Handler h, int retries, int timeout_ms)
{
    QByteArray pdu;
    pdu.append(static_cast<char>(0x10));
    put16(pdu, addr);
    put16(pdu, static_cast<uint16_t>(values.size()));
    pdu.append(static_cast<char>(2 * values.size()));
    for (uint16_t v : values)
        put16(pdu, v);
    enqueue(std::move(pdu), 8, retries, std::move(h), timeout_ms);
}

void ModbusRtu::enqueue(QByteArray pdu, int expect, int retries, Handler h, int timeout_ms)
{
    if (!port_.isOpen()) {
        if (h)
            h(std::unexpected(u"порт не открыт"_s));
        return;
    }
    QByteArray frame;
    frame.append(static_cast<char>(set_.addr));
    frame.append(pdu);
    const uint16_t c = crc_of(frame, frame.size());
    frame.append(static_cast<char>(c & 0xFF));
    frame.append(static_cast<char>(c >> 8));
    queue_.push_back({ std::move(frame), expect, retries, std::move(h), timeout_ms });
    start_next();
}

void ModbusRtu::start_next()
{
    if (busy_ || gap_pending_ || queue_.empty() || !port_.isOpen())
        return;
    cur_ = std::move(queue_.front());
    queue_.pop_front();
    busy_ = true;
    send_current();
}

void ModbusRtu::send_current()
{
    port_.readAll(); // хвосты прошлых ответов
    rx_.clear();
    port_.write(cur_.frame);
    // Время передачи запроса и ответа плюс запас на обработку в устройстве.
    const int line_ms = static_cast<int>((cur_.frame.size() + cur_.expect) * 11000LL / std::max(set_.baud, 1200));
    timer_.start((cur_.timeout_ms > 0 ? cur_.timeout_ms : set_.timeout_ms) + line_ms);
}

void ModbusRtu::on_ready_read()
{
    rx_ += port_.readAll();
    if (!busy_) {
        rx_.clear();
        return;
    }
    // Перед ответом бывает мусор: линия RS485, пока её никто не держит, у порога приёмника
    // читается как «0», и до включения передатчика устройства приходит лишний байт (0x80, 0xC0,
    // 0x00…). Ответ начинается с нашего адреса и кода запроса (при исключении — со старшим битом).
    const auto fn = static_cast<uint8_t>(cur_.frame[1]);
    for (;;) {
        const auto *p = reinterpret_cast<const uint8_t *>(rx_.constData());
        if (rx_.isEmpty() || (p[0] == set_.addr && (rx_.size() < 2 || (p[1] & 0x7F) == fn)))
            break;
        rx_.remove(0, 1);
    }
    if (rx_.size() < 2)
        return;
    const auto *b = reinterpret_cast<const uint8_t *>(rx_.constData());
    const bool exc  = b[1] & 0x80;
    const int  need = exc ? 5 : cur_.expect;
    if (rx_.size() < need)
        return;
    timer_.stop();
    const uint16_t got = static_cast<uint16_t>(b[need - 2] | b[need - 1] << 8);
    if (crc_of(rx_, need - 2) != got) {
        if (cur_.retries-- > 0) {
            send_current();
            return;
        }
        finish(std::unexpected(u"искажённый ответ (CRC)"_s));
        return;
    }
    if (exc) {
        finish(std::unexpected(u"исключение: "_s + exception_text(b[2])));
        return;
    }
    Regs regs;
    if (fn == 0x03 || fn == 0x04) {
        const int n = b[2] / 2;
        regs.reserve(n);
        for (int k = 0; k < n; k++)
            regs.push_back(static_cast<uint16_t>(b[3 + 2 * k] << 8 | b[4 + 2 * k]));
    }
    finish(std::move(regs));
}

void ModbusRtu::on_timeout()
{
    if (!busy_)
        return;
    if (cur_.retries-- > 0) {
        send_current();
        return;
    }
    finish(std::unexpected(rx_.isEmpty() ? u"нет ответа"_s
                                         : u"неполный ответ: "_s + QString::fromLatin1(rx_.toHex(' '))));
}

void ModbusRtu::finish(const Result &r)
{
    busy_ = false;
    auto h = std::move(cur_.handler);
    cur_ = {};
    // Пауза перед следующим кадром; запросы, добавленные обработчиком, дождутся её.
    gap_pending_ = true;
    QTimer::singleShot(gap_ms(), this, [this] {
        gap_pending_ = false;
        start_next();
    });
    Q_EMIT exchanged(r.has_value());
    if (h)
        h(r);
}
