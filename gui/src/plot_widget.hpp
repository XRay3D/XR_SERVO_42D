// Простой график на QPainter: несколько линий с общей осью X, сетка, легенда,
// курсор со значениями. Колесо — масштаб по X, перетаскивание — сдвиг, двойной щелчок —
// показать всё. Режим «окно» показывает последние N секунд (тренды).
#pragma once
#include <QColor>
#include <QString>
#include <QWidget>
#include <optional>
#include <vector>

class PlotWidget : public QWidget {
    Q_OBJECT
public:
    explicit PlotWidget(QWidget *parent = nullptr);

    int  add_series(const QString &name, const QColor &color);
    void clear_series();
    void set_data(int series, std::vector<double> x, std::vector<double> y);
    void append(int series, double x, double y);
    // Удалить точки левее x (для трендов).
    void trim_before(double x);
    void clear_data();

    void set_y_unit(const QString &unit);
    void set_x_unit(const QString &unit);
    void set_title(const QString &title);
    // Показывать последние `span` единиц X, следя за новыми точками. 0 — выключить.
    void set_follow(double span);
    // Видимый диапазон X; без аргументов — по данным.
    void set_x_range(double lo, double hi);
    void fit_x();
    std::pair<double, double> x_range() const { return { x_lo_, x_hi_ }; }
    // Ось Y всегда включает ноль (удобно для токов и ошибок).
    void set_y_include_zero(bool on) { y_zero_ = on; update(); }

Q_SIGNALS:
    // Пользователь сдвинул или масштабировал ось X — для синхронизации соседних графиков.
    void x_range_changed(double lo, double hi);

protected:
    void paintEvent(QPaintEvent *) override;
    void wheelEvent(QWheelEvent *) override;
    void mousePressEvent(QMouseEvent *) override;
    void mouseMoveEvent(QMouseEvent *) override;
    void mouseReleaseEvent(QMouseEvent *) override;
    void mouseDoubleClickEvent(QMouseEvent *) override;
    void leaveEvent(QEvent *) override;
    QSize sizeHint() const override { return { 400, 200 }; }
    QSize minimumSizeHint() const override { return { 200, 110 }; }

private:
    struct Series {
        QString             name;
        QColor              color;
        std::vector<double> x, y;
        bool                visible = true;
    };

    QRectF plot_rect() const;
    std::pair<double, double> data_x_range() const;
    std::pair<double, double> y_range() const;
    void user_changed_x();

    std::vector<Series> series_;
    QString             title_, x_unit_, y_unit_;
    double              x_lo_ = 0, x_hi_ = 1;
    double              follow_ = 0;
    bool                auto_x_ = true; // диапазон X следует за данными, пока его не тронули
    bool                y_zero_ = false;
    std::optional<double> cursor_x_;
    std::optional<QPointF> drag_from_;
    double              drag_lo_ = 0, drag_hi_ = 0;
    std::vector<QRectF> legend_boxes_;
};
