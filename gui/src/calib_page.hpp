// Вкладка «Калибровка и Tune»: запуск, ход, итоги.
#pragma once
#include "device.hpp"
#include <QWidget>

class QLabel;
class QProgressBar;
class QPushButton;

class CalibPage : public QWidget {
    Q_OBJECT
public:
    explicit CalibPage(Device *dev, QWidget *parent = nullptr);

private:
    void refresh();

    Device       *dev_;
    QPushButton  *cal_ = nullptr, *erase_ = nullptr, *tune_ = nullptr, *stop_ = nullptr;
    QProgressBar *progress_ = nullptr;
    QLabel       *cal_state_ = nullptr, *cal_result_ = nullptr, *motor_ = nullptr;
    QLabel       *tune_state_ = nullptr, *tune_result_ = nullptr;
};
