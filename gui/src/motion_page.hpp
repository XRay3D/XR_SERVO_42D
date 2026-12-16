// Вкладка «Движение»: тестовое вращение и ходы, их параметры, тренды телеметрии.
#pragma once
#include "device.hpp"
#include <QElapsedTimer>
#include <QWidget>

class PlotWidget;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;

class MotionPage : public QWidget {
    Q_OBJECT
public:
    explicit MotionPage(Device *dev, QWidget *parent = nullptr);

private:
    void bind(QDoubleSpinBox *sb, unsigned id);
    void on_telemetry(const Telemetry &t);
    void update_enabled();

    Device      *dev_;
    QPushButton *jog_neg_ = nullptr, *jog_pos_ = nullptr, *move_ = nullptr, *stop_ = nullptr;
    QCheckBox   *hold_ = nullptr, *pause_ = nullptr;
    QComboBox   *window_ = nullptr;
    QLabel      *pos_ = nullptr, *speed_ = nullptr, *err_ = nullptr;
    std::vector<QDoubleSpinBox *> spins_;
    PlotWidget  *p_speed_ = nullptr, *p_err_ = nullptr, *p_cur_ = nullptr;
    int          s_speed_ = 0, s_cmdspeed_ = 0, s_err_ = 0, s_iq_ = 0, s_iqref_ = 0, s_id_ = 0;
    QElapsedTimer clock_;
    int32_t      prev_cmd_ = 0;
    double       prev_t_ = -1;
};
