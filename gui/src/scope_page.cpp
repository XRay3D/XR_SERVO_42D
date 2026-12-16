#include "scope_page.hpp"
#include "plot_widget.hpp"
#include <QCheckBox>
#include <QComboBox>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QSplitter>
#include <QTextStream>
#include <QVBoxLayout>

using namespace Qt::StringLiterals;

namespace {

const QColor channel_color[scope::MAX_CHANNELS] = { QColor(0x2f6fbf), QColor(0xc0392b), QColor(0x2e9d4f),
                                                    QColor(0xc78a00) };

QString signal_title(unsigned s)
{
    const auto si = fw::signal_info(s);
    return QString::fromUtf8(si.name) + (si.unit[0] ? u", "_s + QString::fromUtf8(si.unit) : QString());
}

} // namespace

ScopePage::ScopePage(Device *dev, QWidget *parent) : QWidget(parent), dev_(dev)
{
    auto *lay = new QHBoxLayout(this);
    auto *left = new QVBoxLayout;
    lay->addLayout(left);

    auto *cfg  = new QGroupBox(tr("Запись"), this);
    auto *form = new QFormLayout(cfg);
    const ScopeSetup def;
    for (unsigned k = 0; k < scope::MAX_CHANNELS; k++) {
        auto *cb = new QComboBox(cfg);
        for (unsigned s = 0; s < scope::signal_count; s++)
            cb->addItem(signal_title(s), s);
        cb->setCurrentIndex(def.ch[k]);
        ch_[k] = cb;
        auto *swatch = new QLabel(cfg);
        swatch->setFixedSize(12, 12);
        swatch->setStyleSheet(u"background: %1;"_s.arg(channel_color[k].name()));
        auto *row = new QHBoxLayout;
        row->addWidget(swatch);
        row->addWidget(cb, 1);
        form->addRow(tr("Канал %1").arg(k + 1), row);
        connect(cb, &QComboBox::currentIndexChanged, this, &ScopePage::update_info);
    }
    trig_ = new QComboBox(cfg);
    for (unsigned t = 0; t < scope::trigger_count; t++)
        trig_->addItem(fw::trigger_name(t), t);
    form->addRow(tr("Запуск"), trig_);
    decim_ = new QSpinBox(cfg);
    decim_->setRange(1, 10000);
    decim_->setToolTip(tr("Писать каждый N-й период ШИМ"));
    form->addRow(tr("Прореживание"), decim_);
    info_ = new QLabel(cfg);
    info_->setWordWrap(true);
    form->addRow(info_);
    left->addWidget(cfg);

    arm_ = new QPushButton(tr("Записать"), this);
    arm_->setMinimumHeight(34);
    continuous_ = new QCheckBox(tr("Повторять"), this);
    continuous_->setToolTip(tr("После каждой записи взводить снова"));
    stop_ = new QPushButton(tr("Остановить"), this);
    csv_  = new QPushButton(tr("В CSV…"), this);
    state_ = new QLabel(this);
    state_->setWordWrap(true);
    left->addWidget(arm_);
    left->addWidget(continuous_);
    left->addWidget(stop_);
    left->addWidget(csv_);
    left->addWidget(state_);
    left->addStretch();

    plots_ = new QSplitter(Qt::Vertical, this);
    auto *hint = new QLabel(tr("Выберите сигналы и нажмите «Записать».\n\n"
                               "На графике: колесо — масштаб по времени, перетаскивание — сдвиг, двойной щелчок — "
                               "показать всё, щелчок по легенде — спрятать линию."),
                            plots_);
    hint->setAlignment(Qt::AlignCenter);
    hint->setWordWrap(true);
    lay->addWidget(plots_, 1);

    QSettings st;
    for (unsigned k = 0; k < scope::MAX_CHANNELS; k++)
        ch_[k]->setCurrentIndex(st.value(u"scope/ch%1"_s.arg(k), def.ch[k]).toInt());
    trig_->setCurrentIndex(st.value(u"scope/trig"_s, 0).toInt());
    decim_->setValue(st.value(u"scope/decim"_s, 1).toInt());

    connect(decim_, &QSpinBox::valueChanged, this, &ScopePage::update_info);
    connect(arm_, &QPushButton::clicked, this, [this] {
        QSettings s;
        for (unsigned k = 0; k < scope::MAX_CHANNELS; k++)
            s.setValue(u"scope/ch%1"_s.arg(k), ch_[k]->currentIndex());
        s.setValue(u"scope/trig"_s, trig_->currentIndex());
        s.setValue(u"scope/decim"_s, decim_->value());
        dev_->scope_arm(setup(), continuous_->isChecked());
    });
    connect(stop_, &QPushButton::clicked, dev_, &Device::scope_stop);
    connect(csv_, &QPushButton::clicked, this, &ScopePage::export_csv);
    connect(dev_, &Device::scope_captured, this, &ScopePage::show_capture);
    connect(dev_, &Device::scope_state_changed, this, &ScopePage::update_enabled);
    connect(dev_, &Device::link_changed, this, &ScopePage::update_enabled);
    connect(dev_, &Device::params_reloaded, this, &ScopePage::update_info);
    connect(dev_, &Device::telemetry_updated, this, [this](const Telemetry &t) {
        if (!dev_->scope_active())
            return;
        switch (static_cast<scope::State>(t.scope_state)) {
        case scope::State::armed: state_->setText(tr("Ждёт запуска: %1").arg(trig_->currentText())); break;
        case scope::State::run:   state_->setText(tr("Пишет…")); break;
        case scope::State::done:  state_->setText(tr("Читаю запись…")); break;
        case scope::State::idle:  break;
        }
    });
    update_info();
    update_enabled();
}

ScopeSetup ScopePage::setup() const
{
    ScopeSetup s;
    for (unsigned k = 0; k < scope::MAX_CHANNELS; k++)
        s.ch[k] = static_cast<uint8_t>(ch_[k]->currentData().toUInt());
    s.trig  = static_cast<uint8_t>(trig_->currentData().toUInt());
    s.decim = static_cast<uint16_t>(decim_->value());
    return s;
}

void ScopePage::update_info()
{
    const ScopeSetup s = setup();
    const auto n = static_cast<unsigned>(std::ranges::count_if(s.ch, [](uint8_t c) { return c != scope::none; }));
    const double f = dev_->param(P_PWM_KHZ).value_or(25) * 1000.0;
    if (n == 0) {
        info_->setText(tr("Нет ни одного канала."));
        return;
    }
    const unsigned rows = scope::BUF_SAMPLES / n;
    info_->setText(tr("%1 отсчётов на канал, шаг %2 мкс, длительность %3 мс")
                       .arg(rows)
                       .arg(s.decim / f * 1e6, 0, 'f', 0)
                       .arg(rows * s.decim / f * 1e3, 0, 'f', 1));
    update_enabled();
}

void ScopePage::update_enabled()
{
    const bool on = dev_->link() == Device::Link::online;
    const bool active = dev_->scope_active();
    const bool any = std::ranges::any_of(ch_, [](QComboBox *c) { return c->currentData().toUInt() != scope::none; });
    arm_->setEnabled(on && !active && any);
    stop_->setEnabled(on && active);
    csv_->setEnabled(last_.has_value());
    if (!active && last_)
        state_->setText(tr("Запись от %1").arg(last_->when.toString(u"HH:mm:ss"_s)));
    else if (!active)
        state_->clear();
}

void ScopePage::show_capture(const ScopeCapture &cap)
{
    // Сохраняем видимый диапазон, если раскладка не изменится (повторная запись).
    std::optional<std::pair<double, double>> keep;
    if (last_ && last_->signal == cap.signal && std::abs(last_->dt - cap.dt) < 1e-12 && !plot_list_.empty())
        keep = plot_list_.front()->x_range();
    last_ = cap;

    while (plots_->count()) // вместе с виджетом уходит и его ручка
        delete plots_->widget(0);
    plot_list_.clear();

    // Группы по единице измерения в порядке первого появления.
    std::vector<QString> units;
    for (uint8_t s : cap.signal) {
        const QString u = QString::fromUtf8(fw::signal_info(s).unit);
        if (std::ranges::find(units, u) == units.end())
            units.push_back(u);
    }
    for (const QString &u : units) {
        auto *p = new PlotWidget(plots_);
        p->set_y_unit(u);
        p->set_x_unit(u"мс"_s);
        for (size_t k = 0; k < cap.signal.size(); k++) {
            if (QString::fromUtf8(fw::signal_info(cap.signal[k]).unit) != u)
                continue;
            // Цвет — по номеру канала в настройке, как у образца слева.
            const int sid = p->add_series(QString::fromUtf8(fw::signal_info(cap.signal[k]).name),
                                          channel_color[cap.slot[k] % scope::MAX_CHANNELS]);
            std::vector<double> x(cap.data[k].size());
            for (size_t n = 0; n < x.size(); n++)
                x[n] = n * cap.dt * 1e3;
            p->set_data(sid, std::move(x), cap.data[k]);
        }
        if (keep)
            p->set_x_range(keep->first, keep->second);
        connect(p, &PlotWidget::x_range_changed, this, [this, p](double lo, double hi) {
            for (auto *o : plot_list_)
                if (o != p)
                    o->set_x_range(lo, hi);
        });
        plot_list_.push_back(p);
    }
    update_enabled();
}

void ScopePage::export_csv()
{
    if (!last_)
        return;
    QSettings st;
    const QString path = QFileDialog::getSaveFileName(this, tr("Сохранить запись"),
                                                      st.value(u"paths/scope"_s).toString(), tr("CSV (*.csv)"));
    if (path.isEmpty())
        return;
    st.setValue(u"paths/scope"_s, path);
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        QMessageBox::warning(this, tr("Сохранение"), tr("Не удалось записать %1: %2").arg(path, f.errorString()));
        return;
    }
    QTextStream out(&f);
    out << "t_ms";
    for (uint8_t s : last_->signal) {
        const auto si = fw::signal_info(s);
        out << ',' << QString::fromUtf8(si.name);
        if (si.unit[0])
            out << " (" << QString::fromUtf8(si.unit) << ')';
    }
    out << '\n';
    const size_t rows = last_->data.empty() ? 0 : last_->data.front().size();
    for (size_t n = 0; n < rows; n++) {
        out << QString::number(n * last_->dt * 1e3, 'f', 4);
        for (const auto &col : last_->data)
            out << ',' << QString::number(col[n], 'g', 7);
        out << '\n';
    }
}
