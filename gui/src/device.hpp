// Привод на шине: опрос телеметрии, параметры, команды, осциллограф.
// Всё общение с платой — здесь; окна только показывают и просят.
#pragma once
#include "fw.hpp"
#include "modbus_rtu.hpp"
#include <QByteArray>
#include <QDateTime>
#include <QElapsedTimer>
#include <QObject>
#include <QTimer>
#include <array>
#include <map>
#include <optional>

// Входные регистры 0…i_count−1 в физических единицах.
struct Telemetry {
    uint16_t status = 0, state = 0, faults = 0;
    int32_t  pos = 0, cmd = 0;         // шаги входа
    double   pos_err_deg = 0, speed_rpm = 0;
    int      iq = 0, id = 0, iq_ref = 0; // мА
    double   vbus = 0, temp_c = 0;
    uint16_t enc_raw = 0;
    double   angle_deg = 0, cpu_load = 0;
    int      i2t = 0;
    uint16_t cal_stage = 0, cal_progress = 0, cal_error = 0;
    double   cal_nonlin = 0, cal_resid = 0, cal_hyst = 0; // °
    uint16_t fw_version = 0, param_count = 0, enc_errors = 0, uptime = 0;
    uint16_t scope_state = 0, scope_count = 0, scope_nch = 0;
    uint16_t tune_state = 0, tune_result = 0;

    bool has(uint16_t bit) const { return status & bit; }
    static Telemetry decode(std::span<const uint16_t> r);
};

struct ScopeSetup {
    std::array<uint8_t, scope::MAX_CHANNELS> ch{ scope::iq, scope::iq_ref, scope::pos_err, scope::vel };
    uint8_t  trig  = scope::now;
    uint16_t decim = 1;
};

struct ScopeCapture {
    std::vector<uint8_t>             signal; // сигнал каждого записанного канала
    std::vector<uint8_t>             slot;   // номер канала настройки (0…3), из которого он записан
    std::vector<std::vector<double>> data;   // по каналам, в единицах fw::signal_info
    double                           dt = 0; // с между отсчётами
    QDateTime                        when;
};

class Device : public QObject {
    Q_OBJECT
public:
    enum class Link { closed, connecting, online, lost };
    enum class Level { info, warn, error };

    explicit Device(QObject *parent = nullptr);

    std::expected<void, QString> open(const ModbusRtu::Settings &s);
    void close();
    Link link() const { return link_; }
    const ModbusRtu::Settings &settings() const { return bus_.settings(); }

    void set_poll_interval(int ms);

    const Telemetry &telemetry() const { return tm_; }
    bool             has_telemetry() const { return tm_valid_; }
    bool             drive_on() const { return tm_valid_ && tm_.has(regs::ST_DRIVE_ON); }

    std::optional<uint16_t> param(unsigned id) const;
    bool                    params_valid() const { return params_valid_; }
    bool                    write_pending(unsigned id) const { return pending_writes_.contains(id); }

    // Записать параметр (в ОЗУ привода) и прочитать обратно.
    void write_param(unsigned id, uint16_t raw);
    // Записать набор параметров по одному; итог — в журнал и сигнал batch_written.
    void write_params(const std::map<unsigned, uint16_t> &values);
    void reload_params();

    void command(app::Command c);
    bool job_running() const { return job_ != app::cmd_none; }

    // Осциллограф: взвести с настройкой; continuous — перевзводить после каждой записи.
    void scope_arm(const ScopeSetup &s, bool continuous);
    void scope_stop();
    bool scope_active() const { return scope_wait_; }

    // Загрузчик: привод отвечает им, а не прошивкой (параметров и телеметрии нет).
    bool in_bootloader() const { return tm_valid_ && boot::is_boot_id(tm_.fw_version); }
    // Обновить прошивку образом xr_servo_42d.bin (проверен fw::check_image). Работающую прошивку
    // переводит в загрузчик командой; если привод не отвечает — ждёт загрузчик после включения
    // питания (до 60 с). Ход — update_progress, итог — update_finished.
    void update_firmware(const QByteArray &image);
    void update_cancel();
    bool updating() const { return upd_.stage != Upd::none; }

Q_SIGNALS:
    void link_changed(Device::Link link);
    void telemetry_updated(const Telemetry &t);
    void param_changed(unsigned id);
    void params_reloaded();
    void batch_written(int ok, int failed);
    void command_finished(app::Command c, bool ok);
    void scope_captured(const ScopeCapture &cap);
    void scope_state_changed(bool active);
    void update_progress(int percent, const QString &stage);
    void update_finished(bool ok, const QString &text);
    void stats(unsigned ok, unsigned failed);
    void message(Device::Level level, const QString &text);

private:
    void set_link(Link l);
    void poll();
    void on_telemetry(const Telemetry &t, unsigned epoch);
    void read_scope();
    void upd_step();
    void upd_cmd(std::vector<uint16_t> regs, int timeout_ms, std::function<void()> next);
    void upd_fail(const QString &why);
    void log(Level l, const QString &t) { Q_EMIT message(l, t); }

    ModbusRtu bus_;
    QTimer    poll_timer_;
    Link      link_ = Link::closed;

    Telemetry tm_;
    bool      tm_valid_ = false;
    bool      poll_in_flight_ = false;
    int       fails_ = 0;
    unsigned  n_ok_ = 0, n_fail_ = 0;
    qint64    last_param_read_ = 0;

    std::array<uint16_t, P_COUNT> par_{};
    bool                          params_valid_ = false;
    bool                          params_in_flight_ = false;
    std::map<unsigned, int>       pending_writes_; // id → сколько записей в пути

    app::Command job_ = app::cmd_none;   // длительная команда, итог которой ждём
    bool         job_check_in_flight_ = false;

    ScopeSetup scope_setup_;
    bool       scope_wait_ = false;
    bool       scope_continuous_ = false;
    bool       scope_reading_ = false;
    // Растёт при каждом взводе: ответ на опрос, отправленный раньше, может показать прошлую запись.
    unsigned   scope_epoch_ = 0;

    struct Upd {
        enum Stage { none, enter, wait_power, erase, write, finish, run, wait_app } stage = none;
        QByteArray    img;
        uint32_t      off = 0;
        QElapsedTimer t;      // с начала текущего этапа
        bool          busy = false; // запрос этапа в пути
    } upd_;
    QTimer upd_timer_;
};
