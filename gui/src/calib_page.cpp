#include "calib_page.hpp"
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QVBoxLayout>

using namespace Qt::StringLiterals;

namespace {

QString param_line(const Device *dev, std::initializer_list<unsigned> ids)
{
    QStringList parts;
    for (unsigned id : ids) {
        const ParamDesc &d = fw::desc(id);
        const auto v = dev->param(id);
        parts << u"%1: <b>%2</b>"_s.arg(fw::qs(d.name).toHtmlEscaped(), v ? fw::format(d, *v) : u"—"_s);
    }
    return parts.join(u"&nbsp;&nbsp;&nbsp;"_s);
}

QLabel *text_label(const QString &t, QWidget *parent)
{
    auto *l = new QLabel(t, parent);
    l->setWordWrap(true);
    l->setTextFormat(Qt::RichText);
    return l;
}

} // namespace

CalibPage::CalibPage(Device *dev, QWidget *parent) : QWidget(parent), dev_(dev)
{
    auto *lay = new QVBoxLayout(this);

    // ---- калибровка
    auto *cal = new QGroupBox(tr("Калибровка энкодера"), this);
    auto *cl  = new QVBoxLayout(cal);
    cl->addWidget(text_label(
        tr("Привод замерит сопротивление и индуктивность обмоток, определит число пар полюсов и направление "
           "энкодера, провернёт вал на оборот в обе стороны и построит таблицу коррекции. Итог сохраняется во "
           "flash сам.<br><b>Вал должен свободно вращаться</b>: муфту можно не снимать, но ось не должна упираться."),
        cal));
    auto *cb = new QHBoxLayout;
    cal_   = new QPushButton(tr("Калибровать…"), cal);
    erase_ = new QPushButton(tr("Стереть калибровку…"), cal);
    cb->addWidget(cal_);
    cb->addWidget(erase_);
    cb->addStretch();
    cl->addLayout(cb);
    progress_ = new QProgressBar(cal);
    progress_->setRange(0, 100);
    cl->addWidget(progress_);
    cal_state_  = text_label({}, cal);
    cal_result_ = text_label({}, cal);
    motor_      = text_label({}, cal);
    cl->addWidget(cal_state_);
    cl->addWidget(cal_result_);
    cl->addWidget(motor_);
    lay->addWidget(cal);

    // ---- Tune
    auto *tune = new QGroupBox(tr("Tune: инерция, потокосцепление, фиксирующий момент"), this);
    auto *tl   = new QVBoxLayout(tune);
    tl->addWidget(text_label(
        tr("Делается на собранной оси, с рабочей нагрузкой. Вал сделает рывок (до оборота) и два медленных хода "
           "по 0,2 оборота туда-обратно, всего 5–6 с. Привод измерит и запишет <i>Accel/Amp</i>, <i>Flux</i>, "
           "<i>Cog Amp</i>, <i>Cog Phase</i>. Результат живёт в ОЗУ — затем «Сохранить во flash». "
           "Повторяйте после заметной смены нагрузки."),
        tune));
    auto *tb = new QHBoxLayout;
    tune_ = new QPushButton(tr("Tune…"), tune);
    tb->addWidget(tune_);
    tb->addStretch();
    tl->addLayout(tb);
    tune_state_  = text_label({}, tune);
    tune_result_ = text_label({}, tune);
    tl->addWidget(tune_state_);
    tl->addWidget(tune_result_);
    lay->addWidget(tune);

    stop_ = new QPushButton(tr("Прервать"), this);
    stop_->setStyleSheet(u"QPushButton { font-weight: bold; color: #c0392b; }"_s);
    auto *sb = new QHBoxLayout;
    sb->addWidget(stop_);
    sb->addStretch();
    lay->addLayout(sb);
    lay->addStretch();

    connect(cal_, &QPushButton::clicked, this, [this] {
        if (QMessageBox::warning(this, tr("Калибровка"),
                                 tr("Вал провернётся на оборот в обе стороны. Ось свободна, упоры не мешают?"),
                                 QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel) == QMessageBox::Yes)
            dev_->command(app::cmd_calibrate);
    });
    connect(erase_, &QPushButton::clicked, this, [this] {
        if (QMessageBox::question(this, tr("Стереть калибровку"),
                                  tr("Стереть таблицу коррекции энкодера во flash? Без неё серворежим не включится "
                                     "до новой калибровки.")) == QMessageBox::Yes)
            dev_->command(app::cmd_erase_cal);
    });
    connect(tune_, &QPushButton::clicked, this, [this] {
        if (QMessageBox::warning(this, tr("Tune"),
                                 tr("Вал сделает рывок до оборота и два хода по 0,2 оборота. Ось собрана, "
                                    "ход свободен?"),
                                 QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel) == QMessageBox::Yes)
            dev_->command(app::cmd_tune);
    });
    connect(stop_, &QPushButton::clicked, this, [this] { dev_->command(app::cmd_stop); });
    connect(dev_, &Device::telemetry_updated, this, &CalibPage::refresh);
    connect(dev_, &Device::link_changed, this, &CalibPage::refresh);
    connect(dev_, &Device::params_reloaded, this, &CalibPage::refresh);
    connect(dev_, &Device::param_changed, this, &CalibPage::refresh);
    refresh();
}

void CalibPage::refresh()
{
    const bool on = dev_->link() == Device::Link::online && dev_->has_telemetry();
    const Telemetry &t = dev_->telemetry();
    const bool cal_running  = on && t.cal_stage == static_cast<uint16_t>(app::CalStage::running);
    const bool tune_running = on && t.tune_state == static_cast<uint16_t>(app::Tune::running);
    const bool busy = on && (t.has(regs::ST_BUSY) || t.has(regs::ST_TEST) || cal_running || tune_running);

    cal_->setEnabled(on && !busy);
    erase_->setEnabled(on && !busy && t.has(regs::ST_CALIBRATED));
    // Tune — только в серворежиме (app.cpp, start_test).
    const bool servo = on && t.state == static_cast<uint16_t>(ctl::State::run);
    tune_->setEnabled(servo && !busy);
    tune_->setToolTip(servo ? QString() : tr("Нужен серворежим (RUN): калибровка выполнена, мотор включён входом EN"));
    stop_->setEnabled(on && (cal_running || tune_running));

    motor_->setText(tr("Мотор: ") + param_line(dev_, { P_R_MOHM, P_L_10UH, P_POLE_PAIRS }));
    tune_result_->setText(tr("Итоги: ") + param_line(dev_, { P_ACCEL_A, P_FLUX, P_COG_AMP, P_COG_PH }));
    if (!on) {
        progress_->setValue(0);
        cal_state_->clear();
        cal_result_->clear();
        tune_state_->clear();
        return;
    }

    progress_->setValue(cal_running ? t.cal_progress : t.cal_stage == static_cast<uint16_t>(app::CalStage::ok) ? 100 : 0);
    QString s;
    switch (static_cast<app::CalStage>(t.cal_stage)) {
    case app::CalStage::none:    s = t.has(regs::ST_CALIBRATED) ? tr("Таблица калибровки загружена из flash.")
                                                                : tr("<b>Калибровки нет</b> — серворежим недоступен."); break;
    case app::CalStage::running: s = tr("Идёт калибровка: %1 %").arg(t.cal_progress); break;
    case app::CalStage::ok:      s = tr("<span style='color:#2e9d4f'><b>Калибровка выполнена.</b></span>"); break;
    case app::CalStage::failed:  s = tr("<span style='color:#c0392b'><b>Ошибка калибровки:</b> %1</span>")
                                         .arg(fw::cal_error_text(t.cal_error)); break;
    }
    cal_state_->setText(s);
    if (t.cal_nonlin > 0 || t.cal_resid > 0)
        cal_result_->setText(tr("Нелинейность энкодера до коррекции <b>%1°</b> (обычно 0,3–1,5°), разброс точек "
                                "<b>%2°</b>, гистерезис <b>%3°</b>.")
                                 .arg(t.cal_nonlin, 0, 'f', 2)
                                 .arg(t.cal_resid, 0, 'f', 2)
                                 .arg(t.cal_hyst, 0, 'f', 2));
    else
        cal_result_->clear();

    switch (static_cast<app::Tune>(t.tune_state)) {
    case app::Tune::none:    tune_state_->setText(tr("С момента включения не выполнялась.")); break;
    case app::Tune::running: tune_state_->setText(tr("<b>Идёт измерение…</b>")); break;
    case app::Tune::ok:      tune_state_->setText(tr("<span style='color:#2e9d4f'><b>Готово</b></span>: ускорение на "
                                                     "ампер %1 (об/с²)/А.").arg(t.tune_result)); break;
    case app::Tune::failed:  tune_state_->setText(tr("<span style='color:#c0392b'><b>Ошибка Tune</b></span>")); break;
    }
}
