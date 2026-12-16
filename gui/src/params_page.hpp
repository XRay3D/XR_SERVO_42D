// Вкладка «Параметры»: таблица с правкой на месте, сохранение во flash, файлы настроек.
#pragma once
#include "device.hpp"
#include <QWidget>

class ParamModel;
class QLabel;
class QPushButton;
class QSortFilterProxyModel;
class QTreeView;

class ParamsPage : public QWidget {
    Q_OBJECT
public:
    explicit ParamsPage(Device *dev, QWidget *parent = nullptr);

    void export_file();
    void import_file();
    void save_flash();
    void load_defaults();

private:
    void update_buttons();

    Device                *dev_;
    ParamModel            *model_ = nullptr;
    QSortFilterProxyModel *proxy_ = nullptr;
    QTreeView             *view_ = nullptr;
    QLabel                *help_ = nullptr;
    QPushButton           *save_ = nullptr, *defaults_ = nullptr, *reload_ = nullptr, *import_ = nullptr,
                          *export_ = nullptr;
};
