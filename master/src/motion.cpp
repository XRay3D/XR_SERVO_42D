#include "motion.hpp"
#include <algorithm>
#include <cmath>

namespace motion {

void Axis::reset(double pos)
{
    mode_ = Mode::idle;
    pos_  = pos;
    goal_ = pos;
    vel_  = 0.0;
}

void Axis::move(double dist, double v, double a)
{
    if (v <= 0.0 || a <= 0.0)
        return;
    goal_ = (mode_ == Mode::move ? goal_ : pos_) + dist;
    vmax_ = v;
    acc_  = a;
    mode_ = Mode::move;
}

void Axis::jog(double v, double a)
{
    if (a <= 0.0)
        return;
    vmax_ = v;
    acc_  = a;
    mode_ = Mode::jog;
}

void Axis::halt(double a)
{
    if (mode_ == Mode::idle)
        return;
    jog(0.0, a > 0.0 ? a : acc_);
}

double Axis::step(double dt)
{
    const double dv = acc_ * dt;
    double       v  = vel_;
    switch (mode_) {
    case Mode::idle:
        return pos_;
    case Mode::jog:
        v = std::clamp(vmax_, vel_ - dv, vel_ + dv);
        if (vmax_ == 0.0 && v == 0.0)
            mode_ = Mode::idle;
        break;
    case Mode::move: {
        // В координатах «к цели»: D — остаток пути, u — скорость к цели. Путь за шаг —
        // (u + w)·dt/2, а торможение с w линейно по шагам проходит ровно w²/(2a). Наибольшая w,
        // после которой ещё можно встать в цели: D − (u + w)·dt/2 ≥ w²/(2a).
        const double d  = goal_ - pos_;
        const double sg = d < 0.0 ? -1.0 : 1.0;
        const double D  = std::fabs(d);
        const double u  = vel_ * sg;
        const double h  = 0.5 * acc_ * dt;
        const double wcap = -h + std::sqrt(std::max(0.0, h * h + 2.0 * acc_ * D - acc_ * u * dt));
        const double w    = std::clamp(std::min(vmax_, wcap), u - dv, u + dv);
        const double rest = D - 0.5 * (u + w) * dt;
        // Дошли на малой скорости — встать точно в цель.
        if (u <= dv * 1.001 && w <= dv && std::fabs(rest) <= dv * dt) {
            pos_  = goal_;
            vel_  = 0.0;
            mode_ = Mode::idle;
            return pos_;
        }
        v = w * sg;
        break;
    }
    }
    pos_ += 0.5 * (vel_ + v) * dt;
    vel_ = v;
    return pos_;
}

void Path::begin(unsigned ix, unsigned iy, double x, double y, double v, double a)
{
    active_ = stopping_ = false;
    n_  = 0;
    ix_ = ix;
    iy_ = iy;
    v_  = v;
    a_  = a;
    ex_ = x_ = x;
    ey_ = y_ = y;
    vx_ = vy_ = 0.0;
}

bool Path::line_to(double x, double y)
{
    const double dx = x - ex_, dy = y - ey_, len = std::hypot(dx, dy);
    if (len <= 0.0)
        return true;
    if (n_ >= MAX_SEG)
        return false;
    seg_[n_++] = { false, ex_, ey_, dx / len, dy / len, 0.0, 0.0, 0.0, len };
    ex_ = x;
    ey_ = y;
    return true;
}

bool Path::arc(double cx, double cy, double ang)
{
    const double r = std::hypot(ex_ - cx, ey_ - cy);
    if (r <= 0.0 || ang == 0.0)
        return true;
    if (n_ >= MAX_SEG)
        return false;
    const double th0 = std::atan2(ey_ - cy, ex_ - cx);
    seg_[n_++] = { true, ex_, ey_, cx, cy, r, th0, ang < 0.0 ? -1.0 : 1.0, r * std::fabs(ang) };
    ex_ = cx + r * std::cos(th0 + ang);
    ey_ = cy + r * std::sin(th0 + ang);
    return true;
}

void Path::next()
{
    if (!active_ || k_ >= n_) {
        active_ = false;
        return;
    }
    s_.reset(0.0);
    s_.move(seg_[k_].len, v_, a_);
}

void Path::eval(const Seg &g, double s, double sv)
{
    if (!g.arc) {
        x_  = g.x0 + g.ux * s;
        y_  = g.y0 + g.uy * s;
        vx_ = g.ux * sv;
        vy_ = g.uy * sv;
        return;
    }
    const double th = g.th0 + g.dir * s / g.r;
    const double c = std::cos(th), sn = std::sin(th), w = g.dir * sv;
    x_  = g.ux + g.r * c;
    y_  = g.uy + g.r * sn;
    vx_ = -sn * w;
    vy_ = c * w;
}

bool Path::step(double dt)
{
    if (!active_)
        return false;
    const double s = s_.step(dt);
    eval(seg_[k_], s, s_.vel());
    if (!s_.busy()) {
        vx_ = vy_ = 0.0;
        if (stopping_ || ++k_ >= n_)
            active_ = stopping_ = false;
        else
            next();
    }
    return true;
}

} // namespace motion
