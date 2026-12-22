#include "flux_fit.hpp"
#include <algorithm>
#include <numeric>

using namespace Qt::StringLiterals;

// ---------------------------------------------------------------- расчёт

namespace fit {

std::optional<Cruise> cruise(const ScopeCapture &cap, double t0, double t1)
{
    auto index = [&](uint8_t s) -> int {
        const auto it = std::ranges::find(cap.signal, s);
        return it == cap.signal.end() ? -1 : static_cast<int>(it - cap.signal.begin());
    };
    const int kd = index(scope::vd), kq = index(scope::vq), kiq = index(scope::iq), kid = index(scope::id);
    if (kd < 0 || kq < 0 || kiq < 0 || kid < 0 || !(cap.dt > 0))
        return std::nullopt;
    const size_t rows = cap.data[kq].size();
    const auto   n0   = static_cast<size_t>(std::max(0.0, std::ceil(t0 / cap.dt)));
    const auto   n1   = std::min(rows, static_cast<size_t>(std::max(0.0, std::floor(t1 / cap.dt))));
    if (n1 < n0 + 20)
        return std::nullopt;

    auto mean = [&](int k, size_t a, size_t b) {
        return std::accumulate(cap.data[k].begin() + a, cap.data[k].begin() + b, 0.0) / static_cast<double>(b - a);
    };
    Cruise c;
    c.vd = mean(kd, n0, n1);
    c.vq = mean(kq, n0, n1);
    c.iq = mean(kiq, n0, n1) * 1e-3;
    c.id = mean(kid, n0, n1) * 1e-3;
    c.n  = static_cast<int>(n1 - n0);
    const size_t mid = (n0 + n1) / 2;
    c.steady = std::fabs(mean(kq, n0, mid) - mean(kq, mid, n1)) / std::max(std::fabs(c.vq), 1.0);
    return c;
}

double extra_angle_deg(const Cruise &c, const Motor &m, double rpm)
{
    const double we   = omega_e(rpm, m.pp);
    const double vd_e = m.r * c.id - we * m.l * c.iq;
    const double vq_e = m.r * c.iq + we * (m.l * c.id + m.psi);
    double d = (std::atan2(c.vd, c.vq) - std::atan2(vd_e, vq_e)) * 180.0 / std::numbers::pi;
    d = std::remainder(d, 360.0);
    return rpm < 0 ? -d : d;
}

double ld(const Cruise &c, const Motor &m, double rpm)
{
    const double we = omega_e(rpm, m.pp);
    return (c.vq - m.r * c.iq - we * m.psi) / (we * c.id);
}

Line fit_line(const std::vector<std::pair<double, double>> &pts)
{
    Line l;
    if (pts.empty())
        return l;
    const double n = static_cast<double>(pts.size());
    double sx = 0, sy = 0;
    for (auto [x, y] : pts) {
        sx += x;
        sy += y;
    }
    const double mx = sx / n, my = sy / n;
    double sxx = 0, sxy = 0, sx2 = 0, sxy0 = 0;
    for (auto [x, y] : pts) {
        sxx += (x - mx) * (x - mx);
        sxy += (x - mx) * (y - my);
        sx2 += x * x;
        sxy0 += x * y;
    }
    l.b = sxx > 0 ? sxy / sxx : 0.0;
    l.a = my - l.b * mx;
    if (l.b < 0) { // поворот не растёт со скоростью: только постоянная часть
        l.b = 0;
        l.a = my;
    }
    if (l.a < 0) { // постоянной части нет: прямая через ноль
        l.a = 0;
        l.b = sx2 > 0 ? std::max(sxy0 / sx2, 0.0) : 0.0;
    }
    l.a = std::max(l.a, 0.0);
    return l;
}

} // namespace fit

// ---------------------------------------------------------------- ход подбора

namespace {

constexpr double LOW_SHARE[]  = { 0.35, 0.6, 0.85 }; // доли скорости, где ЭДС подходит к питанию
constexpr double HIGH_SHARE[] = { 1.5, 1.9, 2.3 };
constexpr double RPM_MIN      = 150;  // ниже — постоянная часть поправки ещё не набрана (LAG_W0 в ctl.cpp)
constexpr double RPM_MAX      = 2800;
constexpr double ID_LOW_MAX   = 0.10; // А: больше — уже ослабление поля, угол по такой точке неточен
constexpr double ID_FW_MIN    = 0.15; // А: меньше — индуктивность по такой точке не видна
constexpr double SETTLE_S     = 0.25;  // после расчётного конца разгона до начала записи
constexpr double WINDOW_MIN_S = 0.11;  // окно не короче этого (из целого числа пар оборотов)
constexpr int    STOP_MARGIN_MS = 30;  // «стоп» — через столько после расчётного конца записи
constexpr uint16_t REGEN_MAX  = 10;   // Regen max на время подбора, 0,1 Вт
constexpr unsigned ROWS       = scope::BUF_SAMPLES / 4;

} // namespace

FluxFit::FluxFit(Device *dev, QObject *parent) : QObject(parent), dev_(dev)
{
    timeout_.setSingleShot(true);
    connect(&timeout_, &QTimer::timeout, this, [this] {
        if (stage_ == Stage::restore) {
            stage_ = Stage::idle;
            Q_EMIT finished(false, end_text_ + tr(" Параметры хода не удалось вернуть — проверьте Test vel, Test acc, "
                                                  "Regen max, Flux lag, Flux delay."));
            return;
        }
        static const char *const NAMES[] = { "", "запись параметров", "разгон", "взвод осциллографа", "запись",
                                             "остановка", "пауза", "" };
        fail(tr("Привод не ответил вовремя: %1").arg(QString::fromUtf8(NAMES[static_cast<int>(stage_)])));
    });

    connect(dev_, &Device::batch_written, this, [this](int, int failed) {
        if (stage_ != Stage::params && stage_ != Stage::restore)
            return;
        if (stage_ == Stage::params && failed) {
            fail(tr("Параметры не записались"));
            return;
        }
        if (auto f = std::exchange(after_write_, nullptr))
            f();
    });
    connect(dev_, &Device::scope_state_changed, this, [this](bool active) {
        if (stage_ != Stage::arm || !active)
            return;
        const double rpm = runs_[cur_].rpm;
        const int cap_ms = static_cast<int>(decim_for(rpm) * ROWS / (dev_->param(P_PWM_KHZ).value_or(25) * 1e3) * 1000);
        set_stage(Stage::moving, cap_ms + 6000);
        // Стоп — по расчётному концу записи, не дожидаясь опроса: каждая лишняя доля секунды —
        // обороты вала, а у оси с винтом ход ограничен.
        QTimer::singleShot(cap_ms + STOP_MARGIN_MS, this, [this, idx = cur_] {
            if (stage_ == Stage::moving && cur_ == idx && !stop_sent_) {
                dev_->command(app::cmd_stop);
                stop_sent_ = true;
            }
        });
    });
    connect(dev_, &Device::scope_captured, this, [this](const ScopeCapture &cap) {
        if (stage_ != Stage::moving)
            return;
        if (!stop_sent_) {
            dev_->command(app::cmd_stop);
            stop_sent_ = true;
        }
        on_capture(cap);
    });
    connect(dev_, &Device::telemetry_updated, this, &FluxFit::on_telemetry);
    connect(dev_, &Device::link_changed, this, [this](Device::Link l) {
        if (running() && stage_ != Stage::restore && l != Device::Link::online)
            fail(tr("Связь с приводом потеряна"));
    });
}

fit::Motor FluxFit::motor() const
{
    fit::Motor m;
    m.r   = dev_->param(P_R_MOHM).value_or(0) * 1e-3;
    m.l   = dev_->param(P_L_10UH).value_or(0) * 1e-5;
    m.psi = dev_->param(P_FLUX).value_or(0) * 1e-6;
    m.pp  = dev_->param(P_POLE_PAIRS).value_or(50);
    return m;
}

QString FluxFit::can_start() const
{
    if (dev_->link() != Device::Link::online || !dev_->has_telemetry() || !dev_->params_valid())
        return tr("Нет связи с приводом.");
    const Telemetry &t = dev_->telemetry();
    if (!t.has(regs::ST_CALIBRATED))
        return tr("Нужна калибровка энкодера.");
    if (dev_->param(P_MODE).value_or(0) != 0)
        return tr("Нужен серворежим (Mode = Servo).");
    if (dev_->param(P_FLUX).value_or(0) == 0)
        return tr("Поток мотора неизвестен (Flux = 0): сначала Tune.");
    if (t.state != static_cast<uint16_t>(ctl::State::run))
        return tr("Мотор должен быть включён (состояние RUN): вход EN, нет аварий.");
    if (t.has(regs::ST_TEST) || t.has(regs::ST_BUSY))
        return tr("Привод занят: идёт ход или команда.");
    return {};
}

FluxFit::Plan FluxFit::make_plan(bool with_ld) const
{
    Plan p;
    const fit::Motor m = motor();
    const double f     = dev_->param(P_PWM_KHZ).value_or(25) * 1e3;
    const double u_max = 1.0 - 4.5e-6 * f - 0.01; // как в прошивке: окно АЦП и запас
    const double ke    = m.psi * m.pp * 2.0 * std::numbers::pi / 60.0; // В на об/мин
    const double vb    = dev_->telemetry().vbus;
    p.base = ke > 0 ? 0.8 * u_max * vb / ke : 0.0;
    auto round10 = [](double x) { return std::round(x / 10.0) * 10.0; };
    for (double k : LOW_SHARE)
        p.low.push_back(std::clamp(round10(k * p.base), RPM_MIN, RPM_MAX));
    if (with_ld)
        for (double k : HIGH_SHARE) {
            const double r = std::min(round10(k * p.base), RPM_MAX);
            if (r >= 1.3 * p.base && (p.high.empty() || r > p.high.back() + 50))
                p.high.push_back(r);
        }
    const double top = p.high.empty() ? p.low.back() : p.high.back();
    const double v   = top / 60.0;
    p.t_cap    = decim_for(top) * ROWS / f;
    // Вращение идёт до конца записи и ещё около 0,15 с (взвод осциллографа и команда «стоп» по
    // Modbus); затем остановка.
    p.revs_max = v * (spinup_s(top) - t_accel(top) / 2 + p.t_cap + 0.15) + v * v / (2 * accel());
    return p;
}

double FluxFit::accel() const
{
    const double a_max = dev_->param(P_ACCEL_A).value_or(0) * dev_->param(P_I_MAX).value_or(0) * 1e-3;
    return std::clamp(std::round(a_max / 3.0 / 10.0) * 10.0, 50.0, 1000.0);
}

double FluxFit::window_s(double rpm) const
{
    const double rps = std::max(std::fabs(rpm) / 60.0, 1.0);
    const double n   = std::max(1.0, std::ceil(WINDOW_MIN_S * rps / 2.0));
    return 2.0 * n / rps;
}

double FluxFit::spinup_s(double rpm) const { return 1.3 * t_accel(rpm) + SETTLE_S; }

uint16_t FluxFit::decim_for(double rpm) const
{
    const double f = dev_->param(P_PWM_KHZ).value_or(25) * 1e3;
    return static_cast<uint16_t>(std::clamp(std::ceil((window_s(rpm) + 0.003) * f / ROWS), 1.0, 1000.0));
}

QString FluxFit::plan_text(bool with_ld) const
{
    if (!dev_->params_valid() || !dev_->has_telemetry() || dev_->param(P_FLUX).value_or(0) == 0)
        return {};
    const Plan p = make_plan(with_ld);
    auto list = [](const std::vector<double> &v) {
        QStringList s;
        for (double x : v)
            s << QString::number(x, 'f', 0);
        return s.join(u", "_s);
    };
    QString t = tr("Отставание потока: %1 об/мин, каждая в обе стороны, два прохода").arg(list(p.low));
    if (!p.high.empty())
        t += tr("; индуктивность: %1 об/мин").arg(list(p.high));
    else if (with_ld)
        t += tr("; для индуктивности скоростей нет (питание слишком высокое для этого мотора)");
    t += tr(". Разгон %1 об/с²; за одну точку вал делает до <b>%2 оборотов</b>, направление каждый раз меняется.")
             .arg(accel(), 0, 'f', 0)
             .arg(p.revs_max, 0, 'f', 0);
    return t;
}

void FluxFit::start(bool with_ld)
{
    if (running() || !can_start().isEmpty())
        return;
    res_ = {};
    runs_.clear();
    vbus_.clear();
    cur_       = 0;
    done_pass_ = -1;
    const Plan p = make_plan(with_ld);
    // Каждая скорость — туда и обратно; первым — направление, противоположное последнему ходу.
    int dir = 1;
    for (int pass = 0; pass < 2; pass++)
        for (double r : p.low) {
            runs_.push_back({ pass, r * dir });
            runs_.push_back({ pass, -r * dir });
            dir = -dir;
        }
    for (double r : p.high) {
        runs_.push_back({ 2, r * dir });
        dir = -dir;
    }

    saved_.clear();
    for (unsigned id : { P_TEST_VEL, P_TEST_ACC, P_REGEN_W, P_FLUX_LAG, P_FLUX_DLY })
        saved_[id] = *dev_->param(id);
    lag_            = saved_[P_FLUX_LAG] * 0.1;
    delay_          = saved_[P_FLUX_DLY];
    res_.lag_was    = lag_;
    res_.delay_was  = delay_;
    res_.l_was_mh   = dev_->param(P_L_10UH).value_or(0) * 0.01;
    Q_EMIT progress(0, tr("Подготовка"));
    write({ { P_TEST_ACC, static_cast<uint16_t>(accel()) },
            { P_REGEN_W, std::min<uint16_t>(saved_[P_REGEN_W], REGEN_MAX) } },
          [this] { next_run(); });
}

void FluxFit::abort()
{
    if (running() && stage_ != Stage::restore)
        restore(false, tr("Подбор прерван."));
}

void FluxFit::write(const std::map<unsigned, uint16_t> &values, std::function<void()> then)
{
    after_write_ = std::move(then);
    set_stage(Stage::params, 5000);
    dev_->write_params(values);
}

void FluxFit::set_stage(Stage s, int timeout_ms)
{
    stage_ = s;
    if (timeout_ms > 0)
        timeout_.start(timeout_ms);
    else
        timeout_.stop();
}

void FluxFit::next_run()
{
    const int prev = cur_ ? runs_[cur_ - 1].pass : -1;
    if ((cur_ == runs_.size() || runs_[cur_].pass != prev) && prev > done_pass_) {
        done_pass_ = prev;
        finish_pass(prev);
        return;
    }
    if (cur_ == runs_.size()) {
        res_.vbus = vbus_.empty() ? 0.0 : std::accumulate(vbus_.begin(), vbus_.end(), 0.0) / static_cast<double>(vbus_.size());
        restore(true, tr("Готово."));
        return;
    }
    start_run();
}

void FluxFit::start_run()
{
    const Run &r = runs_[cur_];
    static const char *const WHAT[] = { "отставание потока, проход 1", "отставание потока, проход 2", "индуктивность" };
    Q_EMIT progress(static_cast<int>(cur_ * 100 / runs_.size()),
                    tr("%1: %2 об/мин").arg(QString::fromUtf8(WHAT[r.pass])).arg(r.rpm, 0, 'f', 0));
    write({ { P_TEST_VEL, static_cast<uint16_t>(std::fabs(r.rpm)) } }, [this] {
        const double rpm = runs_[cur_].rpm;
        stop_sent_ = false;
        dev_->command(rpm > 0 ? app::cmd_jog_pos : app::cmd_jog_neg);
        const int ms = static_cast<int>(spinup_s(rpm) * 1000);
        set_stage(Stage::spinup, ms + 5000);
        QTimer::singleShot(ms, this, [this, idx = cur_] {
            if (stage_ == Stage::spinup && cur_ == idx)
                arm();
        });
    });
}

void FluxFit::arm()
{
    ScopeSetup s;
    s.ch    = { scope::vd, scope::vq, scope::iq, scope::id };
    s.trig  = scope::now;
    s.decim = decim_for(runs_[cur_].rpm);
    set_stage(Stage::arm, 3000);
    dev_->scope_arm(s, false);
}

void FluxFit::on_capture(const ScopeCapture &cap)
{
    const Run &r = runs_[cur_];
    Row row;
    row.rpm  = r.rpm;
    row.pass = r.pass;
    const auto c = fit::cruise(cap, 0.0, window_s(r.rpm));
    if (!c) {
        row.note = tr("запись короче окна ровного хода");
    } else {
        row.id_ma = c->id * 1e3;
        row.iq_ma = c->iq * 1e3;
        if (r.pass < 2) {
            if (std::fabs(c->id) > ID_LOW_MAX)
                row.note = tr("уже ослабление поля");
            else if (c->steady > 0.04)
                row.note = tr("скорость не установилась");
            else
                row.angle_deg = fit::extra_angle_deg(*c, motor(), r.rpm);
        } else {
            if (std::fabs(c->id) < ID_FW_MIN)
                row.note = tr("ослабление поля не включилось");
            else if (c->steady > 0.06)
                row.note = tr("скорость не установилась");
            else
                row.ld_mh = fit::ld(*c, motor(), r.rpm) * 1e3;
        }
    }
    res_.rows.push_back(row);
    Q_EMIT row_added(row);
    set_stage(Stage::stopping, 8000);
}

void FluxFit::on_telemetry(const Telemetry &t)
{
    if (!running() || stage_ == Stage::restore)
        return;
    if (t.faults) {
        QStringList f;
        for (unsigned b = 0; b < 16; b++)
            if (t.faults >> b & 1)
                f << fw::fault_text(b);
        fail(tr("Авария: %1").arg(f.join(u", "_s)));
        return;
    }
    if (t.state != static_cast<uint16_t>(ctl::State::run)) {
        fail(tr("Мотор вышел из серворежима"));
        return;
    }
    if (stage_ == Stage::spinup || stage_ == Stage::moving || stage_ == Stage::stopping)
        vbus_.push_back(t.vbus);
    // Запись кончилась — останавливаем вращение, не дожидаясь, пока её прочитают.
    if (stage_ == Stage::moving && !stop_sent_ && t.scope_state == static_cast<uint16_t>(scope::State::done)) {
        dev_->command(app::cmd_stop);
        stop_sent_ = true;
    }
    if (stage_ == Stage::stopping && !t.has(regs::ST_TEST) && std::fabs(t.speed_rpm) < 15) {
        cur_++;
        set_stage(Stage::pause, 2000);
        QTimer::singleShot(250, this, [this] {
            if (stage_ == Stage::pause)
                next_run();
        });
    }
}

void FluxFit::finish_pass(int pass)
{
    const fit::Motor m = motor();
    if (pass < 2) {
        // Отставание в абсолютной мере: замеренный остаток плюс поправка, действовавшая в проходе.
        // По скорости — полусумма вперёд и назад (постоянное смещение осей уходит), полуразность —
        // само смещение; если годно только одно направление — берём его как есть.
        std::map<double, std::pair<std::vector<double>, std::vector<double>>> by_rpm; // вперёд, назад
        for (const Row &r : res_.rows)
            if (r.pass == pass && std::isfinite(r.angle_deg)) {
                const double y = r.angle_deg + fit::comp_deg(lag_, delay_, r.rpm, m.pp);
                (r.rpm > 0 ? by_rpm[std::fabs(r.rpm)].first : by_rpm[std::fabs(r.rpm)].second).push_back(y);
            }
        auto avg = [](const std::vector<double> &v) {
            return std::accumulate(v.begin(), v.end(), 0.0) / static_cast<double>(v.size());
        };
        std::vector<std::pair<double, double>> pts;
        std::vector<double> offs;
        for (const auto &[rpm, fb] : by_rpm) {
            const auto &[f, b] = fb;
            if (!f.empty() && !b.empty()) {
                pts.emplace_back(rpm, (avg(f) + avg(b)) / 2);
                offs.push_back((avg(f) - avg(b)) / 2);
            } else {
                pts.emplace_back(rpm, avg(f.empty() ? b : f));
            }
        }
        if (pts.empty()) {
            fail(tr("Ни одной годной точки для отставания потока (см. таблицу)."));
            return;
        }
        if (!offs.empty())
            res_.offset_deg = avg(offs);
        const fit::Line l = fit::fit_line(pts);
        lag_   = std::clamp(std::round(l.a * 10.0) / 10.0, 0.0, G_PARAM_DESC[P_FLUX_LAG].max * 0.1);
        delay_ = std::clamp(std::round(l.b * 1e6 / (6.0 * m.pp)), 0.0, static_cast<double>(G_PARAM_DESC[P_FLUX_DLY].max));
        res_.lag   = lag_;
        res_.delay = delay_;
        write({ { P_FLUX_LAG, static_cast<uint16_t>(std::lround(lag_ * 10)) },
                { P_FLUX_DLY, static_cast<uint16_t>(std::lround(delay_)) } },
              [this] { next_run(); });
        return;
    }
    std::vector<double> l;
    for (const Row &r : res_.rows)
        if (r.pass == 2 && std::isfinite(r.ld_mh))
            l.push_back(r.ld_mh);
    if (!l.empty())
        res_.ld_mh = std::accumulate(l.begin(), l.end(), 0.0) / static_cast<double>(l.size());
    next_run();
}

void FluxFit::fail(const QString &why) { restore(false, why); }

void FluxFit::restore(bool ok, const QString &text)
{
    if (stage_ == Stage::spinup || stage_ == Stage::arm || stage_ == Stage::moving || stage_ == Stage::stopping ||
        stage_ == Stage::pause)
        dev_->command(app::cmd_stop);
    dev_->scope_stop();
    ok_end_   = ok;
    end_text_ = text;
    after_write_ = [this] {
        stage_ = Stage::idle;
        timeout_.stop();
        Q_EMIT progress(ok_end_ ? 100 : 0, end_text_);
        Q_EMIT finished(ok_end_, end_text_);
    };
    set_stage(Stage::restore, 6000);
    dev_->write_params(saved_);
}
