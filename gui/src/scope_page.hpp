// Вкладка «Осциллограф»: запись до четырёх сигналов быстрого контура.
// Каналы с одной единицей рисуются на общем графике, графики связаны по оси времени.
#pragma once
#include "device.hpp"
#include <QWidget>
#include <array>
#include <optional>

class PlotWidget;
class QCheckBox;
class QComboBox;
class QLabel;
class QPushButton;
class QSpinBox;
class QSplitter;

class ScopePage : public QWidget {
    Q_OBJECT
public:
    explicit ScopePage(Device *dev, QWidget *parent = nullptr);

private:
    ScopeSetup setup() const;
    void update_info();
    void update_enabled();
    void show_capture(const ScopeCapture &cap);
    void export_csv();

    Device      *dev_;
    std::array<QComboBox *, scope::MAX_CHANNELS> ch_{};
    QComboBox   *trig_ = nullptr;
    QSpinBox    *decim_ = nullptr;
    QCheckBox   *continuous_ = nullptr;
    QPushButton *arm_ = nullptr, *stop_ = nullptr, *csv_ = nullptr;
    QLabel      *info_ = nullptr, *state_ = nullptr;
    QSplitter   *plots_ = nullptr;
    std::vector<PlotWidget *> plot_list_;
    std::optional<ScopeCapture> last_;
};
