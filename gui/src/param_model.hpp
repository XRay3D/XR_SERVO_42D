// Параметры привода деревом «группа → параметр» и редактор значения
// (число со своими пределами и шагом либо список вариантов).
#pragma once
#include "device.hpp"
#include <QAbstractItemModel>
#include <QStyledItemDelegate>
#include <array>
#include <vector>

class ParamModel : public QAbstractItemModel {
    Q_OBJECT
public:
    enum Column { c_name, c_value, c_unit, c_default, c_range, c_addr, c_count };
    static constexpr int ID_ROLE = Qt::UserRole + 1; // номер параметра; −1 у группы

    explicit ParamModel(Device *dev, QObject *parent = nullptr);

    QModelIndex index(int row, int col, const QModelIndex &parent = {}) const override;
    QModelIndex parent(const QModelIndex &child) const override;
    int         rowCount(const QModelIndex &parent = {}) const override;
    int         columnCount(const QModelIndex & = {}) const override { return c_count; }
    QVariant    data(const QModelIndex &idx, int role) const override;
    bool        setData(const QModelIndex &idx, const QVariant &value, int role) override;
    Qt::ItemFlags flags(const QModelIndex &idx) const override;
    QVariant    headerData(int section, Qt::Orientation o, int role) const override;

    static int param_id(const QModelIndex &idx) { return idx.data(ID_ROLE).toInt(); }
    // Почему параметр сейчас нельзя менять; пусто — можно.
    QString locked_reason(unsigned id) const;

private:
    void refresh_param(unsigned id);
    void refresh_all();
    QModelIndex index_of(unsigned id, int col) const;

    Device *dev_;
    std::vector<Group>                 groups_;     // непустые группы по порядку
    std::array<std::vector<unsigned>, G_COUNT> members_{}; // параметры каждой группы
    bool drive_on_ = false;
};

class ParamDelegate : public QStyledItemDelegate {
    Q_OBJECT
public:
    using QStyledItemDelegate::QStyledItemDelegate;
    QWidget *createEditor(QWidget *parent, const QStyleOptionViewItem &opt, const QModelIndex &idx) const override;
    void     setEditorData(QWidget *editor, const QModelIndex &idx) const override;
    void     setModelData(QWidget *editor, QAbstractItemModel *model, const QModelIndex &idx) const override;
};
