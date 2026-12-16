#include "params_page.hpp"
#include "param_model.hpp"
#include <QFile>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QSortFilterProxyModel>
#include <QTreeView>
#include <QVBoxLayout>

using namespace Qt::StringLiterals;

ParamsPage::ParamsPage(Device *dev, QWidget *parent) : QWidget(parent), dev_(dev)
{
    auto *lay = new QVBoxLayout(this);

    auto *bar    = new QHBoxLayout;
    auto *filter = new QLineEdit(this);
    filter->setPlaceholderText(tr("Фильтр по имени…"));
    filter->setClearButtonEnabled(true);
    bar->addWidget(filter, 1);
    reload_   = new QPushButton(tr("Перечитать"), this);
    save_     = new QPushButton(tr("Сохранить во flash"), this);
    defaults_ = new QPushButton(tr("По умолчанию…"), this);
    export_   = new QPushButton(tr("В файл…"), this);
    import_   = new QPushButton(tr("Из файла…"), this);
    save_->setToolTip(tr("Изменения действуют сразу, но живут в ОЗУ привода. Чтобы они пережили выключение, "
                         "их нужно сохранить."));
    for (auto *b : { reload_, save_, defaults_, export_, import_ })
        bar->addWidget(b);
    lay->addLayout(bar);

    model_ = new ParamModel(dev_, this);
    proxy_ = new QSortFilterProxyModel(this);
    proxy_->setSourceModel(model_);
    proxy_->setRecursiveFilteringEnabled(true);
    proxy_->setFilterCaseSensitivity(Qt::CaseInsensitive);
    proxy_->setFilterKeyColumn(ParamModel::c_name);

    view_ = new QTreeView(this);
    view_->setModel(proxy_);
    view_->setItemDelegate(new ParamDelegate(view_));
    view_->setAlternatingRowColors(true);
    view_->setUniformRowHeights(true);
    view_->setEditTriggers(QAbstractItemView::DoubleClicked | QAbstractItemView::SelectedClicked |
                           QAbstractItemView::EditKeyPressed | QAbstractItemView::AnyKeyPressed);
    view_->expandAll();
    view_->header()->setSectionResizeMode(QHeaderView::ResizeToContents);
    view_->header()->setStretchLastSection(false);
    view_->header()->setSectionResizeMode(ParamModel::c_range, QHeaderView::Stretch);
    lay->addWidget(view_, 1);

    help_ = new QLabel(this);
    help_->setWordWrap(true);
    help_->setMinimumHeight(help_->fontMetrics().height() * 3);
    help_->setAlignment(Qt::AlignTop | Qt::AlignLeft);
    help_->setText(tr("Двойной щелчок или ввод с клавиатуры — изменить значение; оно сразу уходит в привод. "
                      "Жирным — отличается от умолчания."));
    lay->addWidget(help_);

    connect(filter, &QLineEdit::textChanged, this, [this](const QString &t) {
        proxy_->setFilterFixedString(t);
        view_->expandAll();
    });
    connect(view_->selectionModel(), &QItemSelectionModel::currentChanged, this, [this](const QModelIndex &cur) {
        const int id = ParamModel::param_id(cur);
        if (id < 0)
            return;
        const ParamDesc &d = fw::desc(static_cast<unsigned>(id));
        QString t = u"<b>%1</b> — %2"_s.arg(fw::qs(d.name).toHtmlEscaped(), fw::param_help(static_cast<Par>(id)));
        if (d.flags & PF_OFF)
            t += tr(" <i>Меняется только при отключённом моторе.</i>");
        if (d.flags & PF_REBOOT)
            t += tr(" <i>Действует после перезагрузки.</i>");
        help_->setText(t);
    });
    connect(reload_, &QPushButton::clicked, dev_, &Device::reload_params);
    connect(save_, &QPushButton::clicked, this, &ParamsPage::save_flash);
    connect(defaults_, &QPushButton::clicked, this, &ParamsPage::load_defaults);
    connect(export_, &QPushButton::clicked, this, &ParamsPage::export_file);
    connect(import_, &QPushButton::clicked, this, &ParamsPage::import_file);
    connect(dev_, &Device::link_changed, this, &ParamsPage::update_buttons);
    connect(dev_, &Device::params_reloaded, this, &ParamsPage::update_buttons);
    connect(dev_, &Device::telemetry_updated, this, &ParamsPage::update_buttons);
    update_buttons();
}

void ParamsPage::update_buttons()
{
    const bool on = dev_->link() == Device::Link::online;
    const bool dirty = dev_->has_telemetry() && dev_->telemetry().has(regs::ST_DIRTY);
    for (auto *b : { reload_, save_, defaults_, import_ })
        b->setEnabled(on);
    export_->setEnabled(on && dev_->params_valid());
    save_->setText(dirty ? tr("Сохранить во flash  ●") : tr("Сохранить во flash"));
    save_->setStyleSheet(dirty ? u"font-weight: bold; color: #c78a00;"_s : QString());
}

void ParamsPage::save_flash()
{
    // Стирание flash останавливает ядро: на время записи прошивка сама отключает мотор
    // и замыкает обмотки (app.cpp, run_job). Ось при этом сервоконтуром не держится.
    if (dev_->drive_on() &&
        QMessageBox::question(this, tr("Сохранение"),
                              tr("Мотор включён. На время записи во flash привод отключит его и замкнёт обмотки — "
                                 "ось не будет удерживаться сервоконтуром (вертикальная ось может просесть).\n\n"
                                 "Сохранить?")) != QMessageBox::Yes)
        return;
    dev_->command(app::cmd_save);
}

void ParamsPage::load_defaults()
{
    if (QMessageBox::question(this, tr("Значения по умолчанию"),
                              tr("Вернуть все параметры к значениям по умолчанию?\n\n"
                                 "Во flash это не записывается, пока не нажать «Сохранить». "
                                 "Результаты калибровки и Tune (R, L, пары полюсов, Accel/Amp, Flux, Cog) "
                                 "тоже вернутся к умолчаниям.\n\n"
                                 "На время команды привод отключает мотор и замыкает обмотки.")) == QMessageBox::Yes)
        dev_->command(app::cmd_defaults);
}

void ParamsPage::export_file()
{
    QSettings st;
    const QString path = QFileDialog::getSaveFileName(this, tr("Сохранить параметры"),
                                                      st.value(u"paths/params"_s).toString(),
                                                      tr("Параметры привода (*.json)"));
    if (path.isEmpty())
        return;
    st.setValue(u"paths/params"_s, path);

    QJsonObject params;
    for (unsigned id = 0; id < P_COUNT; id++) {
        const auto v = dev_->param(id);
        if (!v)
            continue;
        const ParamDesc &d = fw::desc(id);
        params[fw::qs(d.name)] = fw::is_enum(d) ? QJsonValue(fw::format(d, *v)) : QJsonValue(fw::to_value(d, *v));
    }
    QJsonObject root{
        { u"device"_s, u"XR_SERVO_42D"_s },
        { u"fw_version"_s, static_cast<int>(dev_->telemetry().fw_version) },
        { u"saved"_s, QDateTime::currentDateTime().toString(Qt::ISODate) },
        { u"params"_s, params },
    };
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate) || f.write(QJsonDocument(root).toJson()) < 0)
        QMessageBox::warning(this, tr("Сохранение"), tr("Не удалось записать %1: %2").arg(path, f.errorString()));
}

void ParamsPage::import_file()
{
    QSettings st;
    const QString path = QFileDialog::getOpenFileName(this, tr("Загрузить параметры"),
                                                      st.value(u"paths/params"_s).toString(),
                                                      tr("Параметры привода (*.json)"));
    if (path.isEmpty())
        return;
    st.setValue(u"paths/params"_s, path);

    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) {
        QMessageBox::warning(this, tr("Загрузка"), tr("Не удалось открыть %1: %2").arg(path, f.errorString()));
        return;
    }
    QJsonParseError err;
    const QJsonDocument doc = QJsonDocument::fromJson(f.readAll(), &err);
    if (doc.isNull() || !doc.object().value(u"params"_s).isObject()) {
        QMessageBox::warning(this, tr("Загрузка"), tr("Файл не похож на параметры привода: %1").arg(err.errorString()));
        return;
    }
    const QJsonObject params = doc.object().value(u"params"_s).toObject();

    std::map<unsigned, uint16_t> changes;
    QStringList unknown, bad, locked;
    for (auto it = params.begin(); it != params.end(); ++it) {
        unsigned id = 0;
        while (id < P_COUNT && fw::qs(fw::desc(id).name) != it.key())
            id++;
        if (id == P_COUNT) {
            unknown << it.key();
            continue;
        }
        const ParamDesc &d = fw::desc(id);
        std::optional<uint16_t> raw;
        if (fw::is_enum(d)) {
            for (unsigned k = 0; k <= d.max && !d.opt_name(k).empty(); k++)
                if (fw::qs(d.opt_name(k)) == it.value().toString())
                    raw = static_cast<uint16_t>(k);
        } else if (it.value().isDouble()) {
            const double v = it.value().toDouble();
            if (v >= fw::to_value(d, d.min) - 1e-9 && v <= fw::to_value(d, d.max) + 1e-9)
                raw = fw::from_value(d, v);
        }
        if (!raw) {
            bad << it.key();
            continue;
        }
        if (dev_->param(id) == raw)
            continue;
        if ((d.flags & PF_OFF) && dev_->drive_on()) {
            locked << it.key();
            continue;
        }
        changes[id] = *raw;
    }

    QString text = tr("Изменится параметров: %1.").arg(changes.size());
    if (!unknown.isEmpty())
        text += tr("\nНеизвестные (пропущены): %1").arg(unknown.join(u", "_s));
    if (!bad.isEmpty())
        text += tr("\nНедопустимые значения (пропущены): %1").arg(bad.join(u", "_s));
    if (!locked.isEmpty())
        text += tr("\nМеняются только при отключённом моторе (пропущены): %1").arg(locked.join(u", "_s));
    if (changes.empty()) {
        QMessageBox::information(this, tr("Загрузка"), text);
        return;
    }
    text += tr("\n\nЗаписать в привод? Во flash они попадут после «Сохранить».");
    if (QMessageBox::question(this, tr("Загрузка"), text) == QMessageBox::Yes)
        dev_->write_params(changes);
}
