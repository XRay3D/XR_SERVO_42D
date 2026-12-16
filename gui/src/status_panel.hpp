// Сводка состояния привода: режим, аварии, флаги, показания; кнопки «Стоп» и «Сбросить аварию».
#pragma once
#include "device.hpp"
#include <QWidget>
#include <map>

class QLabel;
class QPushButton;

class StatusPanel : public QWidget {
    Q_OBJECT
public:
    explicit StatusPanel(Device *dev, QWidget *parent = nullptr);

private:
    void update_from(const Telemetry &t);
    void set_offline();

    Device      *dev_;
    QLabel      *state_ = nullptr;
    QLabel      *faults_ = nullptr;
    QLabel      *flags_ = nullptr;
    std::map<QString, QLabel *> values_;
    QPushButton *stop_ = nullptr, *clear_ = nullptr;
};
