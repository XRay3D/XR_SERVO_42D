// Вкладка «Подбор»: поправки на мотор по ровному ходу — отставание потока (Flux lag,
// Flux delay) и индуктивность на ходу. Ход подбора — FluxFit.
#pragma once
#include "flux_fit.hpp"
#include <QWidget>

class QCheckBox;
class QLabel;
class QProgressBar;
class QPushButton;
class QTableWidget;

class FitPage : public QWidget {
    Q_OBJECT
public:
    explicit FitPage(Device *dev, QWidget *parent = nullptr);

private:
    void refresh();
    void add_row(const FluxFit::Row &r);
    void show_result(bool ok, const QString &text);
    void apply();

    Device       *dev_;
    FluxFit      *fit_;
    QCheckBox    *with_ld_ = nullptr, *apply_l_ = nullptr;
    QPushButton  *start_ = nullptr, *stop_ = nullptr, *apply_ = nullptr;
    QProgressBar *progress_ = nullptr;
    QLabel       *plan_ = nullptr, *state_ = nullptr, *result_ = nullptr, *current_ = nullptr;
    QTableWidget *table_ = nullptr;
    bool          have_result_ = false;
};
