#include "motion_page.hpp"
#include "plot_widget.hpp"
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSplitter>
#include <QVBoxLayout>

using namespace Qt::StringLiterals;

MotionPage::MotionPage(Device *dev, QWidget *parent) : QWidget(parent), dev_(dev)
{
    auto *lay = new QHBoxLayout(this);

    // ---- слева: управление
    auto *left = new QVBoxLayout;
    lay->addLayout(left);

    auto *test = new QGroupBox(tr("Тестовый ход"), this);
    auto *tl   = new QVBoxLayout(test);
    auto *note = new QLabel(tr("Вал начнёт вращаться. Убедитесь, что ось свободна и упоры не мешают."), test);
    note->setWordWrap(true);
    tl->addWidget(note);

    auto *jogs = new QHBoxLayout;
    jog_neg_ = new QPushButton(tr("◀  Вращать −"), test);
    jog_pos_ = new QPushButton(tr("Вращать +  ▶"), test);
    for (auto *b : { jog_neg_, jog_pos_ })
        b->setMinimumHeight(36);
    jogs->addWidget(jog_neg_);
    jogs->addWidget(jog_pos_);
    tl->addLayout(jogs);
    hold_ = new QCheckBox(tr("Только пока кнопка нажата"), test);
    hold_->setChecked(true);
    hold_->setToolTip(tr("Отпустили кнопку — вращение остановится. Без галочки вращение идёт до «Стоп»."));
    tl->addWidget(hold_);
    move_ = new QPushButton(tr("Ходы туда-обратно на Test dist"), test);
    tl->addWidget(move_);
    stop_ = new QPushButton(tr("Стоп"), test);
    stop_->setStyleSheet(u"QPushButton { font-weight: bold; color: #c0392b; }"_s);
    tl->addWidget(stop_);

    auto *form = new QFormLayout;
    for (unsigned id : { P_TEST_VEL, P_TEST_ACC, P_TEST_DIST, P_TEST_PAUSE }) {
        auto *sb = new QDoubleSpinBox(test);
        bind(sb, id);
        form->addRow(fw::qs(fw::desc(id).name), sb);
    }
    tl->addLayout(form);
    left->addWidget(test);

    auto *now = new QGroupBox(tr("Сейчас"), this);
    auto *nf  = new QFormLayout(now);
    pos_   = new QLabel(u"—"_s, now);
    speed_ = new QLabel(u"—"_s, now);
    err_   = new QLabel(u"—"_s, now);
    for (auto *l : { pos_, speed_, err_ }) {
        QFont f = l->font();
        f.setPointSizeF(f.pointSizeF() * 1.3);
        f.setBold(true);
        l->setFont(f);
    }
    nf->addRow(tr("Положение"), pos_);
    nf->addRow(tr("Скорость"), speed_);
    nf->addRow(tr("Ошибка"), err_);
    left->addWidget(now);

    auto *view = new QGroupBox(tr("Тренды"), this);
    auto *vf   = new QFormLayout(view);
    window_ = new QComboBox(view);
    for (int s : { 5, 10, 30, 60, 300 })
        window_->addItem(tr("%1 с").arg(s), s);
    window_->setCurrentIndex(1);
    vf->addRow(tr("Окно"), window_);
    pause_ = new QCheckBox(tr("Пауза"), view);
    vf->addRow(pause_);
    auto *clear = new QPushButton(tr("Очистить"), view);
    vf->addRow(clear);
    left->addWidget(view);
    left->addStretch();

    // ---- справа: графики
    auto *split = new QSplitter(Qt::Vertical, this);
    p_speed_ = new PlotWidget(split);
    p_speed_->set_title(tr("Скорость"));
    p_speed_->set_y_unit(u"об/мин"_s);
    s_speed_    = p_speed_->add_series(tr("вал"), QColor(0x2f6fbf));
    s_cmdspeed_ = p_speed_->add_series(tr("задание (по шагам)"), QColor(0xc78a00));
    p_err_ = new PlotWidget(split);
    p_err_->set_title(tr("Ошибка положения"));
    p_err_->set_y_unit(u"°"_s);
    p_err_->set_y_include_zero(true);
    s_err_ = p_err_->add_series(tr("ошибка"), QColor(0xc0392b));
    p_cur_ = new PlotWidget(split);
    p_cur_->set_title(tr("Ток"));
    p_cur_->set_y_unit(u"мА"_s);
    p_cur_->set_y_include_zero(true);
    s_iq_    = p_cur_->add_series(u"Iq"_s, QColor(0x2e9d4f));
    s_iqref_ = p_cur_->add_series(tr("Iq задание"), QColor(0x8e44ad));
    s_id_    = p_cur_->add_series(u"Id"_s, QColor(0x7f8790));
    for (auto *p : { p_speed_, p_err_, p_cur_ }) {
        p->set_x_unit(u"с"_s);
        p->set_follow(10);
        // Сдвиг или масштаб на одном графике — на всех.
        connect(p, &PlotWidget::x_range_changed, this, [this, p](double lo, double hi) {
            for (auto *o : { p_speed_, p_err_, p_cur_ })
                if (o != p)
                    o->set_x_range(lo, hi);
        });
    }
    lay->addWidget(split, 1);

    // ---- поведение
    auto press = [this](app::Command c) { dev_->command(c); };
    connect(jog_pos_, &QPushButton::pressed, this, [=, this] { press(app::cmd_jog_pos); });
    connect(jog_neg_, &QPushButton::pressed, this, [=, this] { press(app::cmd_jog_neg); });
    for (auto *b : { jog_pos_, jog_neg_ })
        connect(b, &QPushButton::released, this, [this] {
            if (hold_->isChecked())
                dev_->command(app::cmd_stop);
        });
    connect(move_, &QPushButton::clicked, this, [this] { dev_->command(app::cmd_test_move); });
    connect(stop_, &QPushButton::clicked, this, [this] { dev_->command(app::cmd_stop); });
    connect(window_, &QComboBox::currentIndexChanged, this, [this] {
        for (auto *p : { p_speed_, p_err_, p_cur_ })
            p->set_follow(window_->currentData().toInt());
    });
    connect(clear, &QPushButton::clicked, this, [this] {
        for (auto *p : { p_speed_, p_err_, p_cur_ })
            p->clear_data();
        prev_t_ = -1;
    });
    connect(dev_, &Device::telemetry_updated, this, &MotionPage::on_telemetry);
    connect(dev_, &Device::link_changed, this, &MotionPage::update_enabled);
    connect(dev_, &Device::params_reloaded, this, &MotionPage::update_enabled);
    clock_.start();
    update_enabled();
}

void MotionPage::bind(QDoubleSpinBox *sb, unsigned id)
{
    const ParamDesc &d = fw::desc(id);
    sb->setDecimals(d.dec);
    sb->setRange(fw::to_value(d, d.min), fw::to_value(d, d.max));
    sb->setSingleStep(fw::scale(d) * (d.dec ? 10 : 1));
    sb->setSuffix(u" "_s + fw::unit_text(d.unit));
    sb->setKeyboardTracking(false);
    sb->setToolTip(fw::param_help(static_cast<Par>(id)));
    spins_.push_back(sb);
    auto show = [this, sb, id, &d] {
        if (auto v = dev_->param(id); v && !sb->hasFocus()) {
            const QSignalBlocker block(sb);
            sb->setValue(fw::to_value(d, *v));
        }
    };
    connect(dev_, &Device::param_changed, sb, [show, id](unsigned changed) {
        if (changed == id)
            show();
    });
    connect(dev_, &Device::params_reloaded, sb, show);
    connect(sb, &QDoubleSpinBox::valueChanged, this, [this, id, &d](double v) {
        const uint16_t raw = fw::from_value(d, v);
        if (dev_->param(id) != raw)
            dev_->write_param(id, raw);
    });
}

void MotionPage::update_enabled()
{
    const bool on = dev_->link() == Device::Link::online;
    // Прошивка принимает тест только в RUN или OPEN (app.cpp, start_test): мотор включают вход EN
    // и калибровка, сам тест его не включает.
    const auto st = static_cast<ctl::State>(dev_->telemetry().state);
    const bool can = on && dev_->has_telemetry() && (st == ctl::State::run || st == ctl::State::open) &&
                     !dev_->telemetry().has(regs::ST_BUSY);
    const QString why = can ? QString() : tr("Мотор не включён: вход EN, авария или нет калибровки");
    for (auto *w : std::initializer_list<QWidget *>{ jog_neg_, jog_pos_, move_ }) {
        // Нажатую кнопку не гасим: иначе не придёт «отпущена» и вращение не остановится.
        if (!static_cast<QPushButton *>(w)->isDown())
            w->setEnabled(can);
        w->setToolTip(why);
    }
    stop_->setEnabled(on);
    for (auto *sb : spins_)
        sb->setEnabled(on && dev_->params_valid());
}

void MotionPage::on_telemetry(const Telemetry &t)
{
    update_enabled();
    // Положение в регистрах — в шагах Steps/rev, в сборке «шина» — в 1/4096 оборота.
    const int spr = t.has(regs::ST_BUS) ? 4096 : static_cast<int>(dev_->param(P_STEPS_REV).value_or(0));
    pos_->setText(spr ? tr("%1 об").arg(static_cast<double>(t.pos) / spr, 0, 'f', 3) : QString::number(t.pos));
    speed_->setText(tr("%1 об/мин").arg(t.speed_rpm, 0, 'f', 1));
    err_->setText(u"%1°"_s.arg(t.pos_err_deg, 0, 'f', 2));

    if (pause_->isChecked())
        return;
    const double x = clock_.elapsed() / 1000.0;
    // Скорость задания — по приращению заданного положения между опросами.
    if (prev_t_ >= 0 && spr && x > prev_t_)
        p_speed_->append(s_cmdspeed_, x, (t.cmd - prev_cmd_) / static_cast<double>(spr) / (x - prev_t_) * 60.0);
    prev_cmd_ = t.cmd;
    prev_t_   = x;
    p_speed_->append(s_speed_, x, t.speed_rpm);
    p_err_->append(s_err_, x, t.pos_err_deg);
    p_cur_->append(s_iq_, x, t.iq);
    p_cur_->append(s_iqref_, x, t.iq_ref);
    p_cur_->append(s_id_, x, t.id);
    for (auto *p : { p_speed_, p_err_, p_cur_ })
        p->trim_before(x - 310); // больше самого широкого окна
}
