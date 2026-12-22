// Ведущий Modbus RTU поверх QSerialPort: очередь запросов, ожидание ответа, повтор чтения.
// Обмен асинхронный: итог приходит в обработчик, переданный вместе с запросом.
#pragma once
#include <QObject>
#include <QSerialPort>
#include <QTimer>
#include <cstdint>
#include <deque>
#include <expected>
#include <functional>
#include <memory>
#include <span>
#include <vector>

class ModbusRtu : public QObject {
    Q_OBJECT
public:
    using Regs    = std::vector<uint16_t>;
    using Result  = std::expected<Regs, QString>; // ошибка — текст для журнала
    using Handler = std::function<void(const Result &)>;

    struct Settings {
        QString             port;
        qint32              baud   = 115200;
        QSerialPort::Parity parity = QSerialPort::NoParity;
        uint8_t             addr   = 1;
        int                 timeout_ms = 250;
    };

    explicit ModbusRtu(QObject *parent = nullptr);

    std::expected<void, QString> open(const Settings &s);
    void close();
    bool is_open() const { return port_.isOpen(); }
    const Settings &settings() const { return set_; }

    // Чтение любой длины: длинные блоки делятся на запросы по 120 регистров.
    void read_holding(uint16_t addr, uint16_t count, Handler h) { read(0x03, addr, count, std::move(h)); }
    void read_input(uint16_t addr, uint16_t count, Handler h) { read(0x04, addr, count, std::move(h)); }
    // retries — как у write_multiple: для записей, которые можно повторить (параметры).
    void write_single(uint16_t addr, uint16_t value, Handler h, int retries = 0);
    // retries — повторы при неответе: только для повторяемых записей (команды загрузчика);
    // timeout_ms > 0 — свой срок ответа вместо общего.
    void write_multiple(uint16_t addr, std::span<const uint16_t> values, Handler h, int retries = 0,
                        int timeout_ms = 0);

    // Сколько запросов ждёт своей очереди (вместе с текущим).
    size_t pending() const { return queue_.size() + (busy_ ? 1 : 0); }
    // Отбросить всё, что ещё не отправлено; обработчики получат ошибку «отменено».
    void cancel_all();

Q_SIGNALS:
    // Итог каждого обмена — для счётчиков в строке состояния.
    void exchanged(bool ok);
    void port_error(const QString &text);

private:
    struct Txn {
        QByteArray frame;
        int        expect = 0; // длина нормального ответа с CRC
        int        retries = 0;
        Handler    handler;
        int        timeout_ms = 0; // 0 — общий из настроек
    };

    struct Chain { // длинное чтение, разбитое на запросы
        uint8_t  fn;
        uint16_t addr, left;
        Regs     acc;
        Handler  h;
    };

    void read(uint8_t fn, uint16_t addr, uint16_t count, Handler h);
    void read_chain(std::shared_ptr<Chain> c);
    void enqueue(QByteArray pdu, int expect, int retries, Handler h, int timeout_ms = 0);
    void start_next();
    void send_current();
    void on_ready_read();
    void on_timeout();
    void finish(const Result &r);
    int  gap_ms() const;

    QSerialPort     port_;
    QTimer          timer_;
    Settings        set_;
    std::deque<Txn> queue_;
    Txn             cur_;
    bool            busy_ = false;
    bool            gap_pending_ = false;
    QByteArray      rx_;
};
