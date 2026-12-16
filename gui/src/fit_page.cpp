#include "fit_page.hpp"
#include <QCheckBox>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>

using namespace Qt::StringLiterals;

namespace {

QLabel *text_label(const QString &t, QWidget *parent)
{
    auto *l = new QLabel(t, parent);
    l->setWordWrap(true);
    l->setTextFormat(Qt::RichText);
    return l;
}

QString num(double v, int prec) { return std::isfinite(v) ? QString::number(v, 'f', prec) : u"—"_s; }

} // namespace

FitPage::FitPage(Device *dev, QWidget *parent) : QWidget(parent), dev_(dev), fit_(new FluxFit(dev, this))
{
    auto *lay = new QVBoxLayout(this);

    auto *box = new QGroupBox(tr("Отставание потока и индуктивность на ходу"), this);
    auto *bl  = new QVBoxLayout(box);
    bl->addWidget(text_label(
        tr("На ходу поток мотора отстаёт от положения ротора (потери в стали), а индуктивность по оси d бывает "
           "больше той, что мерит калибровка на стоящем моторе. Без поправки ток, которым привод сжигает энергию "
           "торможения, сам тормозит мотор: торможение идёт рывками, напряжение питания скачет, на большой скорости "
           "возможны аварии по перенапряжению и ошибке слежения.<br>"
           "Привод несколько раз раскрутит вал до разных скоростей поочерёдно в обе стороны, запишет напряжения и "
           "токи и подберёт <i>Flux lag</i> и <i>Flux delay</i>; по желанию — оценит индуктивность в области "
           "ослабления поля. Нужны калибровка и Tune. На время подбора <i>Regen max</i> не больше 1 Вт, потом "
           "параметры хода возвращаются. Найденное записывается кнопкой «Применить» (в ОЗУ), затем — «Сохранить во "
           "flash».<br><b>Вал должен свободно вращаться много оборотов</b>: на собранной оси с винтом — снять муфту."),
        box));
    with_ld_ = new QCheckBox(tr("Мерить и индуктивность на ходу (точки выше скорости, где ЭДС равна питанию)"), box);
    with_ld_->setChecked(true);
    bl->addWidget(with_ld_);
    plan_ = text_label({}, box);
    bl->addWidget(plan_);

    auto *bb = new QHBoxLayout;
    start_ = new QPushButton(tr("Подобрать…"), box);
    start_->setMinimumHeight(32);
    stop_ = new QPushButton(tr("Прервать"), box);
    stop_->setStyleSheet(u"QPushButton { font-weight: bold; color: #c0392b; }"_s);
    bb->addWidget(start_);
    bb->addWidget(stop_);
    bb->addStretch();
    bl->addLayout(bb);
    progress_ = new QProgressBar(box);
    progress_->setRange(0, 100);
    bl->addWidget(progress_);
    state_ = text_label({}, box);
    bl->addWidget(state_);
    lay->addWidget(box);

    table_ = new QTableWidget(0, 6, this);
    table_->setHorizontalHeaderLabels({ tr("Проход"), tr("Скорость, об/мин"), tr("Id, мА"), tr("Iq, мА"),
                                        tr("Отставание, ° эл."), tr("Ld, мГн / примечание") });
    table_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    table_->horizontalHeader()->setStretchLastSection(true);
    table_->verticalHeader()->hide();
    table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table_->setToolTip(tr("Отставание — сколько ещё не учтено при поправке, действовавшей в этом проходе. "
                          "Во втором проходе оно должно быть близко к нулю."));
    lay->addWidget(table_, 1);

    auto *res = new QGroupBox(tr("Итог"), this);
    auto *rl  = new QVBoxLayout(res);
    current_ = text_label({}, res);
    result_  = text_label({}, res);
    rl->addWidget(current_);
    rl->addWidget(result_);
    auto *ab = new QHBoxLayout;
    apply_l_ = new QCheckBox(tr("и L phase = Ld"), res);
    apply_l_->setToolTip(tr("L phase задаёт и коэффициенты контура тока. Записывать, если на большой скорости "
                            "остаются аварии; калибровка энкодера его перезапишет."));
    apply_ = new QPushButton(tr("Применить"), res);
    ab->addWidget(apply_);
    ab->addWidget(apply_l_);
    ab->addStretch();
    rl->addLayout(ab);
    lay->addWidget(res);

    connect(start_, &QPushButton::clicked, this, [this] {
        const QString why = fit_->can_start();
        if (!why.isEmpty()) {
            QMessageBox::warning(this, tr("Подбор"), why);
            return;
        }
        if (QMessageBox::warning(this, tr("Подбор"),
                                 tr("Вал будет вращаться в обе стороны с большой скоростью.<br>%1<br><br>"
                                    "Ось свободна, вал можно вращать много оборотов?")
                                     .arg(fit_->plan_text(with_ld_->isChecked())),
                                 QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel) != QMessageBox::Yes)
            return;
        table_->setRowCount(0);
        have_result_ = false;
        result_->clear();
        fit_->start(with_ld_->isChecked());
        refresh();
    });
    connect(stop_, &QPushButton::clicked, fit_, &FluxFit::abort);
    connect(apply_, &QPushButton::clicked, this, &FitPage::apply);
    connect(with_ld_, &QCheckBox::toggled, this, &FitPage::refresh);
    connect(fit_, &FluxFit::progress, this, [this](int pct, const QString &t) {
        progress_->setValue(pct);
        state_->setText(t.toHtmlEscaped());
    });
    connect(fit_, &FluxFit::row_added, this, &FitPage::add_row);
    connect(fit_, &FluxFit::finished, this, &FitPage::show_result);
    connect(dev_, &Device::link_changed, this, &FitPage::refresh);
    connect(dev_, &Device::params_reloaded, this, &FitPage::refresh);
    connect(dev_, &Device::param_changed, this, &FitPage::refresh);
    connect(dev_, &Device::telemetry_updated, this, &FitPage::refresh);
    refresh();
}

void FitPage::refresh()
{
    const bool run = fit_->running();
    const QString why = fit_->can_start();
    start_->setEnabled(!run && why.isEmpty());
    start_->setToolTip(why);
    stop_->setEnabled(run);
    with_ld_->setEnabled(!run);
    const bool on = dev_->link() == Device::Link::online && dev_->params_valid();
    const FluxFit::Result &r = fit_->result();
    apply_->setEnabled(on && !run && have_result_ && std::isfinite(r.lag));
    apply_l_->setEnabled(on && !run && have_result_ && std::isfinite(r.ld_mh));

    if (!run)
        plan_->setText(why.isEmpty() ? fit_->plan_text(with_ld_->isChecked()) : u"<i>%1</i>"_s.arg(why.toHtmlEscaped()));
    QStringList parts;
    for (unsigned id : { P_FLUX_LAG, P_FLUX_DLY, P_L_10UH, P_FLUX, P_REGEN_W }) {
        const auto v = dev_->param(id);
        parts << u"%1: <b>%2</b>"_s.arg(fw::qs(fw::desc(id).name).toHtmlEscaped(), v ? fw::format(fw::desc(id), *v) : u"—"_s);
    }
    current_->setText(tr("Сейчас в приводе: ") + parts.join(u"&nbsp;&nbsp;&nbsp;"_s));
}

void FitPage::add_row(const FluxFit::Row &r)
{
    const int n = table_->rowCount();
    table_->insertRow(n);
    static const char *const PASS[] = { "поток 1", "поток 2", "Ld" };
    const QStringList cells{ QString::fromUtf8(PASS[r.pass]), QString::number(r.rpm, 'f', 0), num(r.id_ma, 0),
                             num(r.iq_ma, 0), num(r.angle_deg, 1),
                             r.note.isEmpty() ? num(r.ld_mh, 2) : r.note };
    for (int c = 0; c < cells.size(); c++) {
        auto *it = new QTableWidgetItem(cells[c]);
        it->setTextAlignment(c == 5 && !r.note.isEmpty() ? Qt::AlignLeft | Qt::AlignVCenter : Qt::AlignRight | Qt::AlignVCenter);
        if (!r.note.isEmpty())
            it->setForeground(QColor(0x9a6700));
        table_->setItem(n, c, it);
    }
    table_->scrollToBottom();
}

void FitPage::show_result(bool ok, const QString &text)
{
    const FluxFit::Result &r = fit_->result();
    have_result_ = std::isfinite(r.lag);
    QString t;
    if (!ok)
        t = u"<span style='color:#c0392b'><b>%1</b></span><br>"_s.arg(text.toHtmlEscaped());
    if (have_result_) {
        t += tr("Найдено: <b>Flux lag %1°</b> (было %2), <b>Flux delay %3 мкс</b> (было %4).")
                 .arg(r.lag, 0, 'f', 1)
                 .arg(r.lag_was, 0, 'f', 1)
                 .arg(r.delay, 0, 'f', 0)
                 .arg(r.delay_was, 0, 'f', 0);
        if (std::isfinite(r.offset_deg))
            t += tr(" Постоянное смещение осей между направлениями %1° эл.%2")
                     .arg(r.offset_deg, 0, 'f', 1)
                     .arg(std::fabs(r.offset_deg) > 4 ? tr(" — велико: стоит повторить калибровку энкодера.")
                                                      : tr(" (поправкой отставания не убирается)."));
        if (std::isfinite(r.ld_mh))
            t += tr(" Индуктивность по оси d на ходу <b>%1 мГн</b> (L phase %2 мГн).")
                     .arg(r.ld_mh, 0, 'f', 2)
                     .arg(r.l_was_mh, 0, 'f', 2);
        if (r.vbus > 0)
            t += tr(" Питание во время подбора %1 В.").arg(r.vbus, 0, 'f', 1);
        if (!ok)
            t += tr("<br>Подбор не закончен: значения по неполным данным.");
    }
    result_->setText(t);
    refresh();
}

void FitPage::apply()
{
    const FluxFit::Result &r = fit_->result();
    if (!std::isfinite(r.lag))
        return;
    std::map<unsigned, uint16_t> v{ { P_FLUX_LAG, static_cast<uint16_t>(std::lround(r.lag * 10)) },
                                    { P_FLUX_DLY, static_cast<uint16_t>(std::lround(r.delay)) } };
    if (apply_l_->isChecked() && std::isfinite(r.ld_mh)) {
        const ParamDesc &d = fw::desc(P_L_10UH);
        v[P_L_10UH] = static_cast<uint16_t>(std::clamp<long>(std::lround(r.ld_mh * 100), d.min, d.max));
    }
    dev_->write_params(v);
}
