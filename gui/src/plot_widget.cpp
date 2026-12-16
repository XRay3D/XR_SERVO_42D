#include "plot_widget.hpp"
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <limits>

using namespace Qt::StringLiterals;

namespace {

// «Круглый» шаг сетки: 1, 2 или 5 × 10^n, около `target` делений на диапазон.
double nice_step(double range, int target)
{
    if (!(range > 0))
        return 1;
    const double raw  = range / std::max(target, 1);
    const double mag  = std::pow(10.0, std::floor(std::log10(raw)));
    const double norm = raw / mag;
    return (norm < 1.5 ? 1 : norm < 3.5 ? 2 : norm < 7.5 ? 5 : 10) * mag;
}

QString tick_text(double v, double step)
{
    const int dec = std::clamp(static_cast<int>(-std::floor(std::log10(step) + 1e-9)), 0, 6);
    if (std::abs(v) < step * 1e-6)
        v = 0;
    return QString::number(v, 'f', dec);
}

// Индекс первой точки с x ≥ v (x отсортирован).
size_t first_from(const std::vector<double> &x, double v)
{
    return static_cast<size_t>(std::lower_bound(x.begin(), x.end(), v) - x.begin());
}

} // namespace

PlotWidget::PlotWidget(QWidget *parent) : QWidget(parent)
{
    setMouseTracking(true);
    setAttribute(Qt::WA_OpaquePaintEvent);
    setFocusPolicy(Qt::ClickFocus);
}

int PlotWidget::add_series(const QString &name, const QColor &color)
{
    series_.push_back({ name, color, {}, {}, true });
    update();
    return static_cast<int>(series_.size()) - 1;
}

void PlotWidget::clear_series()
{
    series_.clear();
    update();
}

void PlotWidget::set_data(int s, std::vector<double> x, std::vector<double> y)
{
    if (s < 0 || s >= static_cast<int>(series_.size()))
        return;
    series_[s].x = std::move(x);
    series_[s].y = std::move(y);
    if (auto_x_)
        fit_x();
    update();
}

void PlotWidget::append(int s, double x, double y)
{
    if (s < 0 || s >= static_cast<int>(series_.size()))
        return;
    series_[s].x.push_back(x);
    series_[s].y.push_back(y);
    if (follow_ > 0 && auto_x_) {
        // Пока данных меньше окна, окно начинается с первой точки.
        const double first = data_x_range().first;
        x_hi_ = std::max(x, first + follow_);
        x_lo_ = x_hi_ - follow_;
    }
    update();
}

void PlotWidget::trim_before(double x)
{
    for (auto &s : series_) {
        const size_t n = first_from(s.x, x);
        if (n > 0) {
            s.x.erase(s.x.begin(), s.x.begin() + static_cast<long>(n));
            s.y.erase(s.y.begin(), s.y.begin() + static_cast<long>(n));
        }
    }
}

void PlotWidget::clear_data()
{
    for (auto &s : series_) {
        s.x.clear();
        s.y.clear();
    }
    auto_x_ = true;
    update();
}

void PlotWidget::set_y_unit(const QString &u) { y_unit_ = u; update(); }
void PlotWidget::set_x_unit(const QString &u) { x_unit_ = u; update(); }
void PlotWidget::set_title(const QString &t) { title_ = t; update(); }

void PlotWidget::set_follow(double span)
{
    follow_ = span;
    auto_x_ = true;
    if (span > 0)
        fit_x();
    update();
}

void PlotWidget::set_x_range(double lo, double hi)
{
    if (!(hi > lo))
        return;
    x_lo_   = lo;
    x_hi_   = hi;
    auto_x_ = false;
    update();
}

void PlotWidget::fit_x()
{
    auto [lo, hi] = data_x_range();
    if (follow_ > 0) {
        hi = std::max(hi, lo + follow_);
        lo = hi - follow_;
    }
    x_lo_   = lo;
    x_hi_   = hi > lo ? hi : lo + 1;
    auto_x_ = true;
    update();
}

std::pair<double, double> PlotWidget::data_x_range() const
{
    double lo = std::numeric_limits<double>::max(), hi = std::numeric_limits<double>::lowest();
    for (const auto &s : series_)
        if (!s.x.empty()) {
            lo = std::min(lo, s.x.front());
            hi = std::max(hi, s.x.back());
        }
    if (lo > hi)
        return { 0, 1 };
    return { lo, hi };
}

std::pair<double, double> PlotWidget::y_range() const
{
    double lo = std::numeric_limits<double>::max(), hi = std::numeric_limits<double>::lowest();
    for (const auto &s : series_) {
        if (!s.visible)
            continue;
        const size_t a = first_from(s.x, x_lo_), b = std::min(first_from(s.x, x_hi_) + 1, s.x.size());
        for (size_t i = a > 0 ? a - 1 : 0; i < b; i++) {
            lo = std::min(lo, s.y[i]);
            hi = std::max(hi, s.y[i]);
        }
    }
    if (lo > hi)
        return { -1, 1 };
    if (y_zero_) {
        lo = std::min(lo, 0.0);
        hi = std::max(hi, 0.0);
    }
    if (hi - lo < 1e-9) {
        const double d = std::max(std::abs(hi) * 0.1, 1e-3);
        lo -= d;
        hi += d;
    }
    const double m = (hi - lo) * 0.06;
    return { lo - m, hi + m };
}

QRectF PlotWidget::plot_rect() const
{
    const QFontMetrics fm(font());
    const double left = fm.horizontalAdvance(u"-00000.00"_s) + 8;
    const double top  = fm.height() * (title_.isEmpty() ? 1.2 : 2.3);
    return QRectF(left, top, width() - left - 12, height() - top - fm.height() * 2.2);
}

void PlotWidget::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, false);
    const QPalette pal = palette();
    p.fillRect(rect(), pal.base());
    const QRectF r = plot_rect();
    if (r.width() < 20 || r.height() < 20)
        return;

    const auto [y_lo, y_hi] = y_range();
    const double xs = r.width() / (x_hi_ - x_lo_), ys = r.height() / (y_hi - y_lo);
    auto px = [&](double x) { return r.left() + (x - x_lo_) * xs; };
    auto py = [&](double y) { return r.bottom() - (y - y_lo) * ys; };

    const QFontMetrics fm(font());
    QColor grid = pal.color(QPalette::Text);
    grid.setAlpha(35);
    QColor axis_text = pal.color(QPalette::Text);
    axis_text.setAlpha(170);

    // Сетка и подписи.
    p.setPen(grid);
    const double xstep = nice_step(x_hi_ - x_lo_, std::max(2, static_cast<int>(r.width() / 90)));
    for (double v = std::ceil(x_lo_ / xstep) * xstep; v <= x_hi_ + xstep * 1e-6; v += xstep) {
        const double x = px(v);
        p.setPen(grid);
        p.drawLine(QPointF(x, r.top()), QPointF(x, r.bottom()));
        p.setPen(axis_text);
        const QString t = tick_text(v, xstep);
        p.drawText(QPointF(x - fm.horizontalAdvance(t) / 2.0, r.bottom() + fm.ascent() + 3), t);
    }
    const double ystep = nice_step(y_hi - y_lo, std::max(2, static_cast<int>(r.height() / 40)));
    for (double v = std::ceil(y_lo / ystep) * ystep; v <= y_hi + ystep * 1e-6; v += ystep) {
        const double y = py(v);
        p.setPen(grid);
        p.drawLine(QPointF(r.left(), y), QPointF(r.right(), y));
        p.setPen(axis_text);
        const QString t = tick_text(v, ystep);
        p.drawText(QPointF(r.left() - fm.horizontalAdvance(t) - 4, y + fm.ascent() / 2.0 - 1), t);
    }
    if (y_lo < 0 && y_hi > 0) { // линия нуля поярче
        QColor z = grid;
        z.setAlpha(90);
        p.setPen(z);
        p.drawLine(QPointF(r.left(), py(0)), QPointF(r.right(), py(0)));
    }
    p.setPen(axis_text);
    if (!x_unit_.isEmpty())
        p.drawText(QPointF(r.right() - fm.horizontalAdvance(x_unit_), r.bottom() + fm.height() * 2), x_unit_);
    if (!title_.isEmpty() || !y_unit_.isEmpty()) {
        QFont bf = font();
        bf.setBold(true);
        p.setFont(bf);
        p.setPen(pal.color(QPalette::Text));
        QString head = title_;
        if (!y_unit_.isEmpty())
            head += (head.isEmpty() ? QString() : u", "_s) + y_unit_;
        p.drawText(QPointF(4, fm.ascent() + 2), head);
        p.setFont(font());
    }

    // Линии. Точек на пиксель много — рисуем по столбцам min/max, чтобы не тормозить.
    p.save();
    p.setClipRect(r.adjusted(-1, -1, 1, 1));
    p.setRenderHint(QPainter::Antialiasing, true);
    for (const auto &s : series_) {
        if (!s.visible || s.x.empty())
            continue;
        const size_t a = first_from(s.x, x_lo_), b = std::min(first_from(s.x, x_hi_) + 1, s.x.size());
        const size_t from = a > 0 ? a - 1 : 0;
        QPainterPath path;
        bool started = false;
        for (size_t i = from; i < b; i++) {
            const QPointF pt(px(s.x[i]), py(s.y[i]));
            if (!std::isfinite(s.y[i]))
                continue;
            if (!started) {
                path.moveTo(pt);
                started = true;
            } else {
                path.lineTo(pt);
            }
        }
        p.setPen(QPen(s.color, 1.6));
        p.drawPath(path);
        if (b - from == 1) // одиночная точка
            p.drawEllipse(QPointF(px(s.x[from]), py(s.y[from])), 2, 2);
    }
    p.restore();

    // Рамка.
    QColor frame = pal.color(QPalette::Text);
    frame.setAlpha(80);
    p.setPen(frame);
    p.drawRect(r);

    // Курсор: вертикальная линия и значения в ближайших точках.
    std::vector<QString> values(series_.size());
    if (cursor_x_ && *cursor_x_ >= x_lo_ && *cursor_x_ <= x_hi_) {
        const double cx = px(*cursor_x_);
        QColor cc = pal.color(QPalette::Highlight);
        p.setPen(QPen(cc, 1, Qt::DashLine));
        p.drawLine(QPointF(cx, r.top()), QPointF(cx, r.bottom()));
        for (size_t k = 0; k < series_.size(); k++) {
            const auto &s = series_[k];
            if (!s.visible || s.x.empty())
                continue;
            size_t i = first_from(s.x, *cursor_x_);
            if (i >= s.x.size())
                i = s.x.size() - 1;
            if (i > 0 && std::abs(s.x[i - 1] - *cursor_x_) < std::abs(s.x[i] - *cursor_x_))
                i--;
            p.setPen(Qt::NoPen);
            p.setBrush(s.color);
            p.drawEllipse(QPointF(px(s.x[i]), py(s.y[i])), 3, 3);
            values[k] = QString::number(s.y[i], 'g', 5);
        }
        p.setBrush(Qt::NoBrush);
        const QString xt = QString::number(*cursor_x_, 'g', 6) + (x_unit_.isEmpty() ? QString() : QChar(u' ') + x_unit_);
        p.setPen(axis_text);
        p.drawText(QPointF(r.right() - fm.horizontalAdvance(xt) - 4, r.top() - 4), xt);
    }

    // Легенда сверху; щелчок по пункту прячет линию.
    legend_boxes_.assign(series_.size(), QRectF());
    double lx = r.left() + 6;
    const double ly = r.top() + 4;
    for (size_t k = 0; k < series_.size(); k++) {
        const auto &s = series_[k];
        QString t = s.name;
        if (!values[k].isEmpty())
            t += u" = "_s + values[k];
        const double w = fm.horizontalAdvance(t) + 22;
        const QRectF box(lx, ly, w, fm.height() + 2);
        legend_boxes_[k] = box;
        QColor bg = pal.color(QPalette::Base);
        bg.setAlpha(200);
        p.fillRect(box, bg);
        QColor c = s.color;
        if (!s.visible)
            c.setAlpha(60);
        p.fillRect(QRectF(lx + 3, ly + fm.height() / 2.0 - 1, 12, 3), c);
        QColor tc = pal.color(QPalette::Text);
        if (!s.visible)
            tc.setAlpha(90);
        p.setPen(tc);
        p.drawText(QPointF(lx + 18, ly + fm.ascent() + 1), t);
        lx += w + 4;
    }
}

void PlotWidget::user_changed_x()
{
    auto_x_ = false;
    update();
    Q_EMIT x_range_changed(x_lo_, x_hi_);
}

void PlotWidget::wheelEvent(QWheelEvent *e)
{
    const QRectF r = plot_rect();
    const double steps = e->angleDelta().y() / 120.0;
    if (steps == 0 || r.width() <= 0)
        return;
    const double k  = std::pow(0.8, steps);
    const double at = x_lo_ + (e->position().x() - r.left()) / r.width() * (x_hi_ - x_lo_);
    x_lo_ = at - (at - x_lo_) * k;
    x_hi_ = at + (x_hi_ - at) * k;
    user_changed_x();
}

void PlotWidget::mousePressEvent(QMouseEvent *e)
{
    if (e->button() != Qt::LeftButton)
        return;
    for (size_t k = 0; k < legend_boxes_.size(); k++)
        if (legend_boxes_[k].contains(e->position())) {
            series_[k].visible = !series_[k].visible;
            update();
            return;
        }
    drag_from_ = e->position();
    drag_lo_   = x_lo_;
    drag_hi_   = x_hi_;
    setCursor(Qt::ClosedHandCursor);
}

void PlotWidget::mouseMoveEvent(QMouseEvent *e)
{
    const QRectF r = plot_rect();
    if (drag_from_ && r.width() > 0) {
        const double dx = (e->position().x() - drag_from_->x()) / r.width() * (drag_hi_ - drag_lo_);
        x_lo_ = drag_lo_ - dx;
        x_hi_ = drag_hi_ - dx;
        user_changed_x();
    }
    if (r.contains(e->position()))
        cursor_x_ = x_lo_ + (e->position().x() - r.left()) / r.width() * (x_hi_ - x_lo_);
    else
        cursor_x_.reset();
    update();
}

void PlotWidget::mouseReleaseEvent(QMouseEvent *)
{
    drag_from_.reset();
    unsetCursor();
}

void PlotWidget::mouseDoubleClickEvent(QMouseEvent *)
{
    fit_x();
    Q_EMIT x_range_changed(x_lo_, x_hi_);
}

void PlotWidget::leaveEvent(QEvent *)
{
    cursor_x_.reset();
    update();
}
