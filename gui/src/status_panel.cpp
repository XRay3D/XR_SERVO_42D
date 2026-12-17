#include "status_panel.hpp"
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>

using namespace Qt::StringLiterals;

namespace {

// Цвет плашки режима.
QString state_color(unsigned s)
{
    switch (static_cast<ctl::State>(s)) {
    case ctl::State::run:   return u"#2e9d4f"_s;
    case ctl::State::open:  return u"#c78a00"_s;
    case ctl::State::cal:   return u"#2f6fbf"_s;
    case ctl::State::fault: return u"#c0392b"_s;
    default:                return u"#7f8790"_s;
    }
}

} // namespace

StatusPanel::StatusPanel(Device *dev, QWidget *parent) : QWidget(parent), dev_(dev)
{
    auto *lay = new QVBoxLayout(this);

    state_ = new QLabel(this);
    state_->setAlignment(Qt::AlignCenter);
    state_->setMinimumHeight(44);
    QFont f = state_->font();
    f.setPointSizeF(f.pointSizeF() * 1.5);
    f.setBold(true);
    state_->setFont(f);
    lay->addWidget(state_);

    faults_ = new QLabel(this);
    faults_->setWordWrap(true);
    faults_->setStyleSheet(u"color: #c0392b; font-weight: bold;"_s);
    lay->addWidget(faults_);

    flags_ = new QLabel(this);
    flags_->setWordWrap(true);
    flags_->setTextFormat(Qt::RichText);
    lay->addWidget(flags_);

    auto *box  = new QGroupBox(tr("Показания"), this);
    auto *form = new QFormLayout(box);
    form->setLabelAlignment(Qt::AlignRight);
    const std::pair<const char *, QString> rows[] = {
        { "pos", tr("Положение") },   { "cmd", tr("Задание") },     { "err", tr("Ошибка") },
        { "speed", tr("Скорость") },  { "iq", tr("Iq / задание") }, { "id", tr("Id") },
        { "vbus", tr("Питание") },    { "temp", tr("Кристалл") },   { "i2t", tr("I²t") },
        { "load", tr("Контур") },     { "enc", tr("Энкодер") },     { "fw", tr("Прошивка") },
        { "uptime", tr("Работает") },
    };
    for (const auto &[key, title] : rows) {
        auto *v = new QLabel(u"—"_s, box);
        v->setTextInteractionFlags(Qt::TextSelectableByMouse);
        form->addRow(title, v);
        values_[QString::fromLatin1(key)] = v;
    }
    lay->addWidget(box);

    stop_ = new QPushButton(tr("СТОП  (Esc)"), this);
    stop_->setToolTip(tr("Остановить тестовый ход, Tune или калибровку. Мотор остаётся под управлением — "
                         "отключает его только вход EN."));
    stop_->setMinimumHeight(40);
    stop_->setStyleSheet(u"QPushButton { background: #c0392b; color: white; font-weight: bold; }"
                         "QPushButton:disabled { background: #d9a19b; }"_s);
    connect(stop_, &QPushButton::clicked, this, [this] { dev_->command(app::cmd_stop); });
    lay->addWidget(stop_);

    clear_ = new QPushButton(tr("Сбросить аварию"), this);
    connect(clear_, &QPushButton::clicked, this, [this] { dev_->command(app::cmd_clear_fault); });
    lay->addWidget(clear_);
    lay->addStretch();

    connect(dev_, &Device::telemetry_updated, this, &StatusPanel::update_from);
    connect(dev_, &Device::link_changed, this, [this](Device::Link l) {
        if (l != Device::Link::online)
            set_offline();
    });
    set_offline();
}

void StatusPanel::set_offline()
{
    const bool lost = dev_->link() == Device::Link::lost;
    state_->setText(dev_->link() == Device::Link::closed ? tr("нет связи") : lost ? tr("нет ответа") : tr("подключение…"));
    state_->setStyleSheet(u"background: #7f8790; color: white; border-radius: 4px;"_s);
    faults_->clear();
    flags_->clear();
    stop_->setEnabled(dev_->link() == Device::Link::online);
    clear_->setEnabled(false);
    if (!lost) // при пропаже связи последние показания полезнее прочерков
        for (auto &[k, v] : values_)
            v->setText(u"—"_s);
}

void StatusPanel::update_from(const Telemetry &t)
{
    state_->setText(u"%1 — %2"_s.arg(fw::STATE_NAME(t.state), fw::state_text(t.state)));
    state_->setStyleSheet(u"background: %1; color: white; border-radius: 4px;"_s.arg(state_color(t.state)));

    QStringList f;
    for (unsigned b = 0; b < 16; b++)
        if (t.faults >> b & 1)
            f << u"• "_s + fw::fault_text(b);
    faults_->setText(f.join(u'\n'));
    faults_->setVisible(!f.isEmpty());

    QStringList chips;
    for (const auto &bit : fw::STATUS_BITS) {
        if (!t.has(bit.mask) || bit.mask == regs::ST_FAULT)
            continue;
        const bool warn = bit.mask == regs::ST_DIRTY || bit.mask == regs::ST_REBOOT || bit.mask == regs::ST_I2T_LIMIT;
        chips << u"<span style='background:%1; color:white; padding:2px;'>&nbsp;%2&nbsp;</span>"_s.arg(
            warn ? u"#c78a00"_s : u"#5b6b7a"_s, QString::fromUtf8(bit.name).replace(u' ', u"&nbsp;"_s));
    }
    flags_->setText(chips.join(u' '));

    // Положение в регистрах — в шагах Steps/rev, в сборке «шина» — в 1/4096 оборота.
    const int spr = t.has(regs::ST_BUS) ? 4096 : static_cast<int>(dev_->param(P_STEPS_REV).value_or(0));
    auto revs = [spr](int32_t steps) {
        return spr ? u"%1 (%2 об)"_s.arg(steps).arg(static_cast<double>(steps) / spr, 0, 'f', 3) : QString::number(steps);
    };
    values_[u"pos"_s]->setText(revs(t.pos));
    values_[u"cmd"_s]->setText(revs(t.cmd));
    values_[u"err"_s]->setText(u"%1°"_s.arg(t.pos_err_deg, 0, 'f', 2));
    values_[u"speed"_s]->setText(u"%1 об/мин"_s.arg(t.speed_rpm, 0, 'f', 1));
    values_[u"iq"_s]->setText(u"%1 / %2 мА"_s.arg(t.iq).arg(t.iq_ref));
    values_[u"id"_s]->setText(u"%1 мА"_s.arg(t.id));
    values_[u"vbus"_s]->setText(u"%1 В"_s.arg(t.vbus, 0, 'f', 2));
    values_[u"temp"_s]->setText(u"%1 °C"_s.arg(t.temp_c, 0, 'f', 1));
    values_[u"i2t"_s]->setText(u"%1 %"_s.arg(t.i2t));
    values_[u"load"_s]->setText(u"%1 % периода"_s.arg(t.cpu_load, 0, 'f', 1));
    values_[u"enc"_s]->setText(u"%1, %2°, сбоев %3"_s.arg(t.enc_raw).arg(t.angle_deg, 0, 'f', 2).arg(t.enc_errors));
    values_[u"fw"_s]->setText(fw::version_text(t.fw_version));
    values_[u"uptime"_s]->setText(u"%1 с"_s.arg(t.uptime));

    stop_->setEnabled(true);
    clear_->setEnabled(t.faults != 0);
}
