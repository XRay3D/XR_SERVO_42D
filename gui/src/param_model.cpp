#include "param_model.hpp"
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFont>
#include <QPalette>

using namespace Qt::StringLiterals;

namespace {
constexpr quintptr GROUP_TAG = 0; // internalId строки группы; у параметра — номер группы + 1
}

ParamModel::ParamModel(Device *dev, QObject *parent) : QAbstractItemModel(parent), dev_(dev)
{
    for (unsigned id = 0; id < P_COUNT; id++)
        members_[fw::desc(id).group].push_back(id);
    for (unsigned g = 0; g < G_COUNT; g++)
        if (!members_[g].empty())
            groups_.push_back(static_cast<Group>(g));

    connect(dev_, &Device::param_changed, this, &ParamModel::refresh_param);
    connect(dev_, &Device::params_reloaded, this, &ParamModel::refresh_all);
    connect(dev_, &Device::link_changed, this, &ParamModel::refresh_all);
    connect(dev_, &Device::telemetry_updated, this, [this](const Telemetry &t) {
        const bool on = t.has(regs::ST_DRIVE_ON);
        if (on != drive_on_) {
            drive_on_ = on;
            refresh_all(); // меняется, что можно править
        }
    });
}

QModelIndex ParamModel::index(int row, int col, const QModelIndex &parent) const
{
    if (row < 0 || col < 0 || col >= c_count)
        return {};
    if (!parent.isValid())
        return row < static_cast<int>(groups_.size()) ? createIndex(row, col, GROUP_TAG) : QModelIndex();
    if (parent.internalId() != GROUP_TAG)
        return {};
    const Group g = groups_[parent.row()];
    return row < static_cast<int>(members_[g].size()) ? createIndex(row, col, static_cast<quintptr>(parent.row() + 1))
                                                      : QModelIndex();
}

QModelIndex ParamModel::parent(const QModelIndex &child) const
{
    if (!child.isValid() || child.internalId() == GROUP_TAG)
        return {};
    return createIndex(static_cast<int>(child.internalId() - 1), 0, GROUP_TAG);
}

int ParamModel::rowCount(const QModelIndex &parent) const
{
    if (!parent.isValid())
        return static_cast<int>(groups_.size());
    if (parent.internalId() != GROUP_TAG || parent.column() != 0)
        return 0;
    return static_cast<int>(members_[groups_[parent.row()]].size());
}

QModelIndex ParamModel::index_of(unsigned id, int col) const
{
    const Group g = fw::desc(id).group;
    const auto gi = std::ranges::find(groups_, g) - groups_.begin();
    const auto &m = members_[g];
    const auto row = std::ranges::find(m, id) - m.begin();
    return createIndex(static_cast<int>(row), col, static_cast<quintptr>(gi + 1));
}

QString ParamModel::locked_reason(unsigned id) const
{
    if (dev_->link() != Device::Link::online || !dev_->params_valid())
        return tr("нет связи с приводом");
    if ((fw::desc(id).flags & PF_OFF) && drive_on_)
        return tr("меняется только при отключённом моторе");
    return {};
}

QVariant ParamModel::data(const QModelIndex &idx, int role) const
{
    if (!idx.isValid())
        return {};
    if (idx.internalId() == GROUP_TAG) {
        if (role == ID_ROLE)
            return -1;
        if (role == Qt::DisplayRole && idx.column() == c_name)
            return fw::group_name(groups_[idx.row()]);
        if (role == Qt::FontRole) {
            QFont f;
            f.setBold(true);
            return f;
        }
        return {};
    }

    const unsigned id  = members_[groups_[idx.internalId() - 1]][idx.row()];
    const ParamDesc &d = fw::desc(id);
    const auto value   = dev_->param(id);

    switch (role) {
    case ID_ROLE:
        return static_cast<int>(id);
    case Qt::DisplayRole:
        switch (idx.column()) {
        case c_name:    return fw::qs(d.name);
        case c_value:   return value ? fw::format(d, *value, false) : u"—"_s;
        case c_unit:    return fw::unit_text(d.unit);
        case c_default: return fw::format(d, d.def, false);
        case c_range:
            if (fw::is_enum(d)) {
                QStringList o;
                for (unsigned k = 0; !d.opt_name(k).empty(); k++)
                    o << fw::qs(d.opt_name(k));
                return o.join(u" | "_s);
            }
            return u"%1 … %2"_s.arg(fw::format(d, d.min, false), fw::format(d, d.max, false));
        case c_addr: {
            QString s = u"%1"_s.arg(regs::H_PARAMS + id);
            if (d.flags & PF_OFF)
                s += u"  O"_s;
            if (d.flags & PF_REBOOT)
                s += u"  R"_s;
            return s;
        }
        default: return {};
        }
    case Qt::EditRole:
        if (idx.column() != c_value || !value)
            return {};
        return fw::is_enum(d) ? QVariant(static_cast<int>(*value)) : QVariant(fw::to_value(d, *value));
    case Qt::ToolTipRole: {
        QString t = u"<b>%1</b><br>%2"_s.arg(fw::qs(d.name).toHtmlEscaped(), fw::param_help(static_cast<Par>(id)));
        if (d.flags & PF_OFF)
            t += tr("<br><i>O — меняется только при отключённом моторе</i>");
        if (d.flags & PF_REBOOT)
            t += tr("<br><i>R — действует после перезагрузки</i>");
        if (const QString why = locked_reason(id); !why.isEmpty() && idx.column() == c_value)
            t += tr("<br><font color='#c0392b'>Сейчас нельзя: %1</font>").arg(why);
        return t;
    }
    case Qt::FontRole:
        if (idx.column() == c_value && value) {
            QFont f;
            f.setBold(*value != d.def);     // отличается от умолчания
            f.setItalic(dev_->write_pending(id)); // запись в пути
            return f;
        }
        return {};
    case Qt::ForegroundRole:
        if (idx.column() == c_value && !locked_reason(id).isEmpty())
            return QPalette().color(QPalette::Disabled, QPalette::Text);
        if (idx.column() >= c_default)
            return QPalette().color(QPalette::PlaceholderText);
        return {};
    case Qt::TextAlignmentRole:
        if (idx.column() == c_value || idx.column() == c_default)
            return QVariant(Qt::AlignRight | Qt::AlignVCenter);
        return {};
    default:
        return {};
    }
}

bool ParamModel::setData(const QModelIndex &idx, const QVariant &value, int role)
{
    if (role != Qt::EditRole || idx.column() != c_value || idx.internalId() == GROUP_TAG)
        return false;
    const unsigned   id = members_[groups_[idx.internalId() - 1]][idx.row()];
    const ParamDesc &d  = fw::desc(id);
    const uint16_t raw  = fw::is_enum(d) ? static_cast<uint16_t>(value.toInt()) : fw::from_value(d, value.toDouble());
    if (dev_->param(id) == raw)
        return false;
    dev_->write_param(id, raw);
    return true;
}

Qt::ItemFlags ParamModel::flags(const QModelIndex &idx) const
{
    if (!idx.isValid())
        return Qt::NoItemFlags;
    Qt::ItemFlags f = Qt::ItemIsEnabled | Qt::ItemIsSelectable;
    if (idx.internalId() != GROUP_TAG && idx.column() == c_value) {
        const unsigned id = members_[groups_[idx.internalId() - 1]][idx.row()];
        if (locked_reason(id).isEmpty())
            f |= Qt::ItemIsEditable;
    }
    return f;
}

QVariant ParamModel::headerData(int section, Qt::Orientation o, int role) const
{
    if (o != Qt::Horizontal || role != Qt::DisplayRole)
        return {};
    switch (section) {
    case c_name:    return tr("Параметр");
    case c_value:   return tr("Значение");
    case c_unit:    return tr("Ед.");
    case c_default: return tr("По умолч.");
    case c_range:   return tr("Пределы");
    case c_addr:    return tr("Регистр");
    default:        return {};
    }
}

void ParamModel::refresh_param(unsigned id)
{
    if (id < P_COUNT)
        Q_EMIT dataChanged(index_of(id, 0), index_of(id, c_count - 1));
}

void ParamModel::refresh_all()
{
    for (int g = 0; g < static_cast<int>(groups_.size()); g++) {
        const QModelIndex parent = index(g, 0);
        const int n = rowCount(parent);
        if (n)
            Q_EMIT dataChanged(index(0, 0, parent), index(n - 1, c_count - 1, parent));
    }
}

// ---------------------------------------------------------------- редактор

QWidget *ParamDelegate::createEditor(QWidget *parent, const QStyleOptionViewItem &, const QModelIndex &idx) const
{
    const int id = ParamModel::param_id(idx);
    if (id < 0)
        return nullptr;
    const ParamDesc &d = fw::desc(static_cast<unsigned>(id));
    if (fw::is_enum(d)) {
        auto *cb = new QComboBox(parent);
        for (unsigned k = 0; !d.opt_name(k).empty() && k <= d.max; k++)
            cb->addItem(fw::qs(d.opt_name(k)), k);
        return cb;
    }
    auto *sb = new QDoubleSpinBox(parent);
    sb->setDecimals(d.dec);
    sb->setRange(fw::to_value(d, d.min), fw::to_value(d, d.max));
    sb->setSingleStep(fw::scale(d));
    sb->setAlignment(Qt::AlignRight);
    sb->setKeyboardTracking(false);
    sb->setAccelerated(true);
    return sb;
}

void ParamDelegate::setEditorData(QWidget *editor, const QModelIndex &idx) const
{
    const QVariant v = idx.data(Qt::EditRole);
    if (auto *cb = qobject_cast<QComboBox *>(editor))
        cb->setCurrentIndex(cb->findData(v.toInt()));
    else if (auto *sb = qobject_cast<QDoubleSpinBox *>(editor))
        sb->setValue(v.toDouble());
}

void ParamDelegate::setModelData(QWidget *editor, QAbstractItemModel *model, const QModelIndex &idx) const
{
    if (auto *cb = qobject_cast<QComboBox *>(editor))
        model->setData(idx, cb->currentData(), Qt::EditRole);
    else if (auto *sb = qobject_cast<QDoubleSpinBox *>(editor)) {
        sb->interpretText();
        model->setData(idx, sb->value(), Qt::EditRole);
    }
}
