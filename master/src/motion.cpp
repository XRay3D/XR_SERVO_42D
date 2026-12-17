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

} // namespace motion
