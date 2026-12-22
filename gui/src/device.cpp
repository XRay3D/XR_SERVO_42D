#include "device.hpp"
#include "core/crc.hpp"
#include <QDateTime>
#include <memory>

using namespace Qt::StringLiterals;

namespace {

int16_t s16(uint16_t v) { return static_cast<int16_t>(v); }

// Сколько неответов подряд считать потерей связи.
constexpr int LOST_AFTER = 3;
// Запись параметра можно повторить (тот же результат): на шумной линии часть ответов теряется.
constexpr int PARAM_RETRIES = 2;
// Как часто перечитывать параметры: их могут менять с кнопок на плате.
constexpr qint64 PARAM_REFRESH_MS = 2000;

} // namespace

Telemetry Telemetry::decode(std::span<const uint16_t> r)
{
    using namespace regs;
    Telemetry t;
    t.status = r[i_status];
    t.state  = r[i_state];
    t.faults = r[i_faults];
    t.pos    = static_cast<int32_t>(static_cast<uint32_t>(r[i_pos_hi]) << 16 | r[i_pos_lo]);
    t.cmd    = static_cast<int32_t>(static_cast<uint32_t>(r[i_cmd_hi]) << 16 | r[i_cmd_lo]);
    t.pos_err_deg  = s16(r[i_pos_err]) * 0.01;
    t.speed_rpm    = s16(r[i_speed]) * 0.1;
    t.iq           = s16(r[i_iq]);
    t.id           = s16(r[i_id]);
    t.iq_ref       = s16(r[i_iq_ref]);
    t.vbus         = r[i_vbus] * 0.01;
    t.temp_c       = s16(r[i_temp]) * 0.1;
    t.enc_raw      = r[i_enc_raw];
    t.angle_deg    = r[i_angle] * (360.0 / 65536.0);
    t.cpu_load     = r[i_cpu_load] * 0.1;
    t.i2t          = r[i_i2t];
    t.cal_stage    = r[i_cal_stage];
    t.cal_progress = r[i_cal_progress];
    t.cal_error    = r[i_cal_error];
    t.cal_nonlin   = r[i_cal_nonlin] * 0.01;
    t.cal_resid    = r[i_cal_resid] * 0.01;
    t.cal_hyst     = r[i_cal_hyst] * 0.01;
    t.fw_version   = r[i_fw_version];
    t.param_count  = r[i_param_count];
    t.enc_errors   = r[i_enc_errors];
    t.uptime       = r[i_uptime];
    t.scope_state  = r[i_scope_state];
    t.scope_count  = r[i_scope_count];
    t.scope_nch    = r[i_scope_nch];
    t.tune_state   = r[i_tune_state];
    t.tune_result  = r[i_tune_result];
    return t;
}

Device::Device(QObject *parent) : QObject(parent)
{
    poll_timer_.setInterval(100);
    connect(&poll_timer_, &QTimer::timeout, this, &Device::poll);
    upd_timer_.setInterval(50);
    connect(&upd_timer_, &QTimer::timeout, this, &Device::upd_step);
    connect(&bus_, &ModbusRtu::exchanged, this, [this](bool ok) {
        (ok ? n_ok_ : n_fail_)++;
        Q_EMIT stats(n_ok_, n_fail_);
    });
    connect(&bus_, &ModbusRtu::port_error, this, [this](const QString &text) {
        log(Level::error, tr("Порт: %1").arg(text));
        poll_timer_.stop();
        set_link(Link::closed);
    });
}

std::expected<void, QString> Device::open(const ModbusRtu::Settings &s)
{
    close();
    if (auto r = bus_.open(s); !r)
        return r;
    n_ok_ = n_fail_ = 0;
    fails_ = 0;
    set_link(Link::connecting);
    log(Level::info, tr("Порт %1 открыт: %2 бод, адрес %3").arg(s.port).arg(s.baud).arg(s.addr));
    poll();
    reload_params();
    poll_timer_.start();
    return {};
}

void Device::close()
{
    if (updating())
        upd_fail(tr("порт закрыт"));
    poll_timer_.stop();
    const bool was_open = bus_.is_open();
    bus_.close();
    tm_valid_ = false;
    params_valid_ = false;
    params_in_flight_ = false;
    poll_in_flight_ = false;
    pending_writes_.clear();
    job_ = app::cmd_none;
    job_check_in_flight_ = false;
    scope_reading_ = false;
    if (scope_wait_) {
        scope_wait_ = false;
        Q_EMIT scope_state_changed(false);
    }
    if (was_open)
        log(Level::info, tr("Порт закрыт"));
    set_link(Link::closed);
}

void Device::set_link(Link l)
{
    if (l == link_)
        return;
    link_ = l;
    Q_EMIT link_changed(l);
}

void Device::set_poll_interval(int ms) { poll_timer_.setInterval(std::max(20, ms)); }

std::optional<uint16_t> Device::param(unsigned id) const
{
    if (!params_valid_ || id >= P_COUNT)
        return std::nullopt;
    return par_[id];
}

// ---------------------------------------------------------------- опрос

void Device::poll()
{
    if (!bus_.is_open())
        return;
    // Во время записи образа шина — только загрузчику; телеметрия нужна, лишь пока ждём смены
    // прошивки на загрузчик и обратно.
    if (updating() && upd_.stage != Upd::enter && upd_.stage != Upd::wait_app)
        return;

    // Итог длительной команды.
    if (job_ != app::cmd_none && !job_check_in_flight_) {
        job_check_in_flight_ = true;
        bus_.read_holding(regs::H_CMD, 1, [this](const ModbusRtu::Result &r) {
            job_check_in_flight_ = false;
            if (!r || job_ == app::cmd_none)
                return;
            const auto last = static_cast<app::Last>((*r)[0]);
            if (last == app::Last::in_progress)
                return;
            const app::Command c = job_;
            const bool ok = last == app::Last::ok;
            job_ = app::cmd_none;
            if (ok) {
                log(Level::info, tr("Готово: %1").arg(fw::command_name(c)));
            } else {
                QString why;
                if (c == app::cmd_calibrate && tm_valid_ && tm_.cal_error)
                    why = u": "_s + fw::cal_error_text(tm_.cal_error);
                log(Level::error, tr("Не выполнено: %1%2").arg(fw::command_name(c), why));
            }
            if (c != app::cmd_save)
                reload_params();
            Q_EMIT command_finished(c, ok);
        });
    }

    // Телеметрия. Если очередь забита (идёт чтение осциллографа), пропускаем такт.
    if (!poll_in_flight_ && bus_.pending() < 3) {
        poll_in_flight_ = true;
        const unsigned epoch = scope_epoch_;
        bus_.read_input(0, regs::i_count, [this, epoch](const ModbusRtu::Result &r) {
            poll_in_flight_ = false;
            if (!r) {
                if (++fails_ == LOST_AFTER && link_ != Link::lost) {
                    log(Level::warn, tr("Привод не отвечает: %1").arg(r.error()));
                    set_link(Link::lost);
                }
                return;
            }
            const bool recovered = link_ == Link::lost;
            fails_ = 0;
            if (link_ != Link::online) {
                if (recovered)
                    log(Level::info, tr("Связь восстановлена"));
                set_link(Link::online);
            }
            on_telemetry(Telemetry::decode(*r), epoch);
            if (recovered)
                reload_params();
        });
    }

    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    if (link_ == Link::online && !scope_reading_ && now - last_param_read_ > PARAM_REFRESH_MS)
        reload_params();
}

void Device::on_telemetry(const Telemetry &t, unsigned epoch)
{
    const bool first = !tm_valid_;
    const Telemetry prev = tm_;
    tm_ = t;
    tm_valid_ = true;

    const bool boot_now = boot::is_boot_id(t.fw_version);
    if (first ? boot_now : boot_now != boot::is_boot_id(prev.fw_version)) {
        if (boot_now)
            log(updating() ? Level::info : Level::warn,
                updating() ? tr("Привод в загрузчике") : tr("Привод в загрузчике: прошивка не запущена. Привод → Обновить прошивку…"));
        else
            log(Level::info, tr("Запущена прошивка %1").arg(fw::version_text(t.fw_version)));
    }
    if (first && !boot_now) {
        log(Level::info, tr("Прошивка %1, параметров %2").arg(fw::version_text(t.fw_version)).arg(t.param_count));
        if (t.fw_version != fw::VERSION || t.param_count != fw::PARAM_COUNT)
            log(Level::warn, tr("Программа собрана для прошивки %1 с %2 параметрами — имена и пределы могут не совпасть")
                                 .arg(fw::version_text(fw::VERSION))
                                 .arg(fw::PARAM_COUNT));
    }

    // Новые аварии — в журнал.
    const uint16_t new_faults = t.faults & ~(first ? 0 : prev.faults);
    for (unsigned b = 0; b < 16; b++)
        if (new_faults >> b & 1)
            log(Level::error, tr("Авария: %1").arg(fw::fault_text(b)));

    // Tune идёт без регистра итога: следим за его состоянием.
    const auto tune_running = static_cast<uint16_t>(app::Tune::running);
    if (!first && prev.tune_state == tune_running && t.tune_state != tune_running) {
        const bool ok = t.tune_state == static_cast<uint16_t>(app::Tune::ok);
        log(ok ? Level::info : Level::error,
            ok ? tr("Tune готово: ускорение на ампер %1 (об/с²)/А").arg(t.tune_result) : tr("Tune: ошибка"));
        reload_params();
        Q_EMIT command_finished(app::cmd_tune, ok);
    }

    // Осциллограф дописал. Ответы на запросы, отправленные до перевзвода, не считаются.
    if (scope_wait_ && !scope_reading_ && epoch == scope_epoch_ &&
        t.scope_state == static_cast<uint16_t>(scope::State::done))
        read_scope();

    Q_EMIT telemetry_updated(tm_);
}

// ---------------------------------------------------------------- параметры

void Device::reload_params()
{
    // В загрузчике регистры читаются нулями: параметров там нет.
    if (!bus_.is_open() || params_in_flight_ || in_bootloader() || updating())
        return;
    params_in_flight_ = true;
    last_param_read_  = QDateTime::currentMSecsSinceEpoch();
    bus_.read_holding(regs::H_PARAMS, P_COUNT, [this](const ModbusRtu::Result &r) {
        params_in_flight_ = false;
        last_param_read_  = QDateTime::currentMSecsSinceEpoch();
        if (!r || r->size() != P_COUNT) {
            if (!r && link_ == Link::online)
                log(Level::warn, tr("Чтение параметров: %1").arg(r.error()));
            return;
        }
        const bool first = !params_valid_;
        for (unsigned i = 0; i < P_COUNT; i++) {
            if (pending_writes_.contains(i))
                continue; // своё значение придёт с обратным чтением
            const bool changed = par_[i] != (*r)[i];
            par_[i] = (*r)[i];
            if (changed && !first)
                Q_EMIT param_changed(i);
        }
        params_valid_ = true;
        if (first)
            Q_EMIT params_reloaded();
    });
}

void Device::write_param(unsigned id, uint16_t raw)
{
    if (id >= P_COUNT || !bus_.is_open())
        return;
    const ParamDesc &d = fw::desc(id);
    pending_writes_[id]++;
    Q_EMIT param_changed(id);
    bus_.write_single(static_cast<uint16_t>(regs::H_PARAMS + id), raw, [this, id, raw, &d](const ModbusRtu::Result &r) {
        if (r)
            log(Level::info, tr("%1 = %2").arg(fw::qs(d.name), fw::format(d, raw)));
        else
            log(Level::error, tr("%1 = %2: %3").arg(fw::qs(d.name), fw::format(d, raw), r.error()));
    }, PARAM_RETRIES);
    bus_.read_holding(static_cast<uint16_t>(regs::H_PARAMS + id), 1, [this, id](const ModbusRtu::Result &r) {
        if (auto it = pending_writes_.find(id); it != pending_writes_.end() && --it->second == 0)
            pending_writes_.erase(it);
        if (r && !r->empty())
            par_[id] = (*r)[0];
        Q_EMIT param_changed(id);
    });
}

void Device::write_params(const std::map<unsigned, uint16_t> &values)
{
    struct Batch {
        int left, ok = 0, failed = 0;
    };
    if (values.empty() || !bus_.is_open()) {
        Q_EMIT batch_written(0, 0);
        return;
    }
    auto b = std::make_shared<Batch>(Batch{ static_cast<int>(values.size()) });
    for (const auto &[id, raw] : values) {
        if (id >= P_COUNT) {
            b->failed++;
            b->left--;
            continue;
        }
        const ParamDesc &d = fw::desc(id);
        bus_.write_single(static_cast<uint16_t>(regs::H_PARAMS + id), raw, [this, b, raw, &d](const ModbusRtu::Result &r) {
            if (r) {
                b->ok++;
            } else {
                b->failed++;
                log(Level::error, tr("%1 = %2: %3").arg(fw::qs(d.name), fw::format(d, raw), r.error()));
            }
            if (--b->left == 0) {
                log(b->failed ? Level::warn : Level::info,
                    tr("Записано параметров: %1, с ошибкой: %2").arg(b->ok).arg(b->failed));
                reload_params();
                Q_EMIT batch_written(b->ok, b->failed);
            }
        }, PARAM_RETRIES);
    }
}

// ---------------------------------------------------------------- команды

void Device::command(app::Command c)
{
    if (!bus_.is_open())
        return;
    log(Level::info, tr("Команда: %1").arg(fw::command_name(c)));
    bus_.write_single(regs::H_CMD, c, [this, c](const ModbusRtu::Result &r) {
        if (!r) {
            log(Level::error, tr("%1: %2").arg(fw::command_name(c), r.error()));
            Q_EMIT command_finished(c, false);
            return;
        }
        // Перезапуск и переход в загрузчик не отслеживаем: итог показывает телеметрия.
        if (fw::command_is_job(c) && c != app::cmd_reboot && c != app::cmd_bootloader) {
            job_ = c;
            return;
        }
        if (c != app::cmd_tune) // итог Tune придёт из телеметрии
            Q_EMIT command_finished(c, true);
    });
}

// ---------------------------------------------------------------- осциллограф

void Device::scope_arm(const ScopeSetup &s, bool continuous)
{
    if (!bus_.is_open())
        return;
    scope_setup_      = s;
    scope_continuous_ = continuous;
    // Регистры 0x111…0x116 идут подряд: запуск, прореживание, четыре канала.
    static_assert(regs::H_SCOPE_DECIM == regs::H_SCOPE_TRIG + 1 && regs::H_SCOPE_CH == regs::H_SCOPE_TRIG + 2);
    std::array<uint16_t, 2 + scope::MAX_CHANNELS> cfg{ s.trig, s.decim };
    for (unsigned k = 0; k < scope::MAX_CHANNELS; k++)
        cfg[2 + k] = s.ch[k];
    scope_epoch_++;
    bus_.write_single(regs::H_SCOPE_CTL, 0, nullptr);
    bus_.write_multiple(regs::H_SCOPE_TRIG, cfg, [this](const ModbusRtu::Result &r) {
        if (!r)
            log(Level::error, tr("Настройка осциллографа: %1").arg(r.error()));
    });
    bus_.write_single(regs::H_SCOPE_CTL, 1, [this](const ModbusRtu::Result &r) {
        if (!r) {
            log(Level::error, tr("Осциллограф не взведён: %1").arg(r.error()));
            scope_wait_ = false;
            Q_EMIT scope_state_changed(false);
            return;
        }
        scope_epoch_++;
        scope_wait_ = true;
        Q_EMIT scope_state_changed(true);
    });
}

void Device::scope_stop()
{
    scope_continuous_ = false;
    if (bus_.is_open())
        bus_.write_single(regs::H_SCOPE_CTL, 0, nullptr);
    if (scope_wait_) {
        scope_wait_ = false;
        Q_EMIT scope_state_changed(false);
    }
}

void Device::read_scope()
{
    scope_reading_ = true;
    const unsigned count = tm_.scope_count, nch = tm_.scope_nch;
    // Прореживание и каналы — как записано в приборе, а не как просили.
    bus_.read_holding(regs::H_SCOPE_DECIM, 1 + scope::MAX_CHANNELS, [this, count, nch](const ModbusRtu::Result &cfg) {
        if (!cfg) {
            scope_reading_ = false;
            log(Level::error, tr("Осциллограф: %1").arg(cfg.error()));
            return;
        }
        bus_.read_input(regs::I_SCOPE_DATA, static_cast<uint16_t>(count), [this, count, nch, cfg = *cfg](const ModbusRtu::Result &r) {
            scope_reading_ = false;
            if (!r) {
                log(Level::error, tr("Чтение записи осциллографа: %1").arg(r.error()));
                return;
            }
            ScopeCapture cap;
            for (unsigned k = 0; k < scope::MAX_CHANNELS && cap.signal.size() < nch; k++)
                if (cfg[1 + k] != scope::none) {
                    cap.signal.push_back(static_cast<uint8_t>(cfg[1 + k]));
                    cap.slot.push_back(static_cast<uint8_t>(k));
                }
            const unsigned n_ch = static_cast<unsigned>(cap.signal.size());
            if (n_ch) {
                const unsigned rows = count / n_ch;
                cap.data.assign(n_ch, {});
                for (unsigned k = 0; k < n_ch; k++) {
                    const fw::SignalInfo si = fw::signal_info(cap.signal[k]);
                    cap.data[k].reserve(rows);
                    for (unsigned n = 0; n < rows; n++) {
                        const uint16_t v = (*r)[n * n_ch + k];
                        cap.data[k].push_back((si.is_unsigned ? v : static_cast<int16_t>(v)) * si.scale);
                    }
                }
            }
            const double f_pwm = params_valid_ ? par_[P_PWM_KHZ] * 1000.0 : 25000.0;
            cap.dt   = std::max<uint16_t>(cfg[0], 1) / f_pwm;
            cap.when = QDateTime::currentDateTime();
            Q_EMIT scope_captured(cap);

            if (scope_continuous_ && scope_wait_) {
                scope_epoch_++;
                bus_.write_single(regs::H_SCOPE_CTL, 1, [this](const ModbusRtu::Result &w) {
                    if (w) {
                        scope_epoch_++;
                        return;
                    }
                    log(Level::error, tr("Осциллограф не перевзведён: %1").arg(w.error()));
                    scope_wait_ = false;
                    Q_EMIT scope_state_changed(false);
                });
            } else if (scope_wait_) {
                scope_wait_ = false;
                Q_EMIT scope_state_changed(false);
            }
        });
    });
}

// ---------------------------------------------------------------- обновление прошивки

void Device::update_firmware(const QByteArray &image)
{
    if (!bus_.is_open() || updating())
        return;
    scope_stop();
    job_ = app::cmd_none;
    upd_     = {};
    upd_.img = image;
    upd_.img.append(QByteArray((4 - image.size() % 4) % 4, '\xFF'));
    upd_.t.start();
    log(Level::info, tr("Обновление прошивки: образ %1 байт").arg(upd_.img.size()));
    if (in_bootloader()) {
        upd_.stage = Upd::erase;
    } else if (link_ == Link::online) {
        upd_.stage = Upd::enter;
        Q_EMIT update_progress(0, tr("Переход в загрузчик…"));
        bus_.write_single(regs::H_CMD, app::cmd_bootloader, [this](const ModbusRtu::Result &r) {
            if (!r && upd_.stage == Upd::enter)
                upd_fail(tr("прошивка не приняла команду (вал вращается? идёт калибровка?): %1").arg(r.error()));
        });
    } else {
        upd_.stage = Upd::wait_power;
        Q_EMIT update_progress(0, tr("Привод не отвечает. Выключите и включите его питание…"));
    }
    upd_timer_.start();
    upd_step();
}

void Device::update_cancel()
{
    if (updating())
        upd_fail(tr("отменено"));
}

void Device::upd_fail(const QString &why)
{
    upd_.stage = Upd::none;
    upd_timer_.stop();
    log(Level::error, tr("Обновление прошивки: %1").arg(why));
    Q_EMIT update_finished(false, why);
}

void Device::upd_cmd(std::vector<uint16_t> regs, int timeout_ms, std::function<void()> next)
{
    upd_.busy = true;
    // Команды загрузчика повторяемы: повтор после потерянного ответа ничего не портит.
    bus_.write_multiple(boot::H_BOOT, regs, [this, next = std::move(next)](const ModbusRtu::Result &r) {
        upd_.busy = false;
        if (upd_.stage == Upd::none)
            return;
        if (!r) {
            upd_fail(r.error());
            return;
        }
        next();
        upd_step();
    }, 2, timeout_ms);
}

void Device::upd_step()
{
    if (upd_.busy || upd_.stage == Upd::none)
        return;
    const auto size = static_cast<uint32_t>(upd_.img.size());
    auto hi = [](uint32_t v) { return static_cast<uint16_t>(v >> 16); };
    auto lo = [](uint32_t v) { return static_cast<uint16_t>(v); };

    switch (upd_.stage) {
    case Upd::none:
        break;
    case Upd::enter:
        if (in_bootloader()) {
            upd_.stage = Upd::erase;
            upd_step();
        } else if (upd_.t.elapsed() > 5000) {
            upd_fail(tr("привод не перешёл в загрузчик"));
        }
        break;
    case Upd::wait_power:
        // Загрузчик после включения ждёт команду HOLD несколько сотен миллисекунд.
        if (upd_.t.elapsed() > 60000) {
            upd_fail(tr("загрузчик не ответил за 60 с"));
            break;
        }
        upd_.busy = true;
        bus_.write_multiple(boot::H_BOOT, std::vector<uint16_t>{ boot::CMD_HOLD }, [this](const ModbusRtu::Result &r) {
            upd_.busy = false;
            if (r && upd_.stage == Upd::wait_power) {
                log(Level::info, tr("Загрузчик ответил"));
                upd_.stage = Upd::erase;
                upd_step();
            }
        }, 0, 40);
        break;
    case Upd::erase:
        Q_EMIT update_progress(0, tr("Стирание…"));
        upd_cmd({ boot::CMD_ERASE, hi(size), lo(size) }, 1000, [this] {
            upd_.stage = Upd::write;
            upd_.off   = 0;
        });
        break;
    case Upd::write: {
        const uint32_t n = std::min<uint32_t>(boot::WRITE_MAX, size - upd_.off);
        std::vector<uint16_t> regs{ boot::CMD_WRITE, hi(upd_.off), lo(upd_.off) };
        const auto *b = reinterpret_cast<const uint8_t *>(upd_.img.constData()) + upd_.off;
        for (uint32_t i = 0; i < n; i += 2)
            regs.push_back(static_cast<uint16_t>(b[i] << 8 | b[i + 1]));
        upd_cmd(std::move(regs), 0, [this, n, size] {
            upd_.off += n;
            Q_EMIT update_progress(static_cast<int>(upd_.off * 100ull / size), tr("Запись…"));
            if (upd_.off >= size)
                upd_.stage = Upd::finish;
        });
        break;
    }
    case Upd::finish: {
        Q_EMIT update_progress(100, tr("Проверка…"));
        const uint32_t crc = crc32_ieee(std::span(reinterpret_cast<const uint8_t *>(upd_.img.constData()), size));
        // Загрузчик считает CRC всего образа дважды — дольше обычного ответа.
        upd_cmd({ boot::CMD_FINISH, hi(size), lo(size), hi(crc), lo(crc) }, 3000, [this] { upd_.stage = Upd::run; });
        break;
    }
    case Upd::run:
        upd_cmd({ boot::CMD_RUN }, 0, [this] {
            upd_.stage = Upd::wait_app;
            upd_.t.restart();
            Q_EMIT update_progress(100, tr("Запуск…"));
        });
        break;
    case Upd::wait_app:
        if (tm_valid_ && !in_bootloader() && upd_.t.elapsed() > 100) {
            upd_.stage = Upd::none;
            upd_timer_.stop();
            log(Level::info, tr("Прошивка обновлена: работает %1").arg(fw::version_text(tm_.fw_version)));
            params_valid_ = false;
            reload_params();
            Q_EMIT update_finished(true, fw::version_text(tm_.fw_version));
        } else if (upd_.t.elapsed() > 5000) {
            upd_fail(tr("образ записан, но прошивка не ответила"));
        }
        break;
    }
}
