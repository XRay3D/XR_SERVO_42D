// Задание одной оси для испытаний: ход с трапецией скорости и толчок (постоянная скорость).
// Единицы — обороты вала привода, время — секунды. Шаг расчёта — цикл шины.
#pragma once

#include <array>

namespace motion {

class Axis {
public:
    // Задание стоит в точке pos (ось не включена или только что включена).
    void   reset(double pos);
    // Ход на dist оборотов от текущего конечного положения; v — предел скорости, a — ускорение.
    void   move(double dist, double v, double a);
    // Постоянная скорость v (знак — направление), разгон с a; v = 0 — остановиться.
    void   jog(double v, double a);
    // Остановиться с ускорением a (или с текущим, если a ≤ 0).
    void   halt(double a = 0.0);
    // Следующая точка через dt.
    double step(double dt);

    // Положение и скорость задаёт контур (Path): ось стоит в этой точке.
    void   follow(double pos, double vel)
    {
        mode_ = Mode::idle;
        pos_  = pos;
        goal_ = pos;
        vel_  = vel;
    }

    double pos() const { return pos_; }
    double vel() const { return vel_; }
    bool   busy() const { return mode_ != Mode::idle; }

private:
    enum class Mode { idle, move, jog };
    Mode   mode_ = Mode::idle;
    double pos_ = 0.0, vel_ = 0.0;
    double goal_ = 0.0;      // ход: конечная точка
    double vmax_ = 0.0;      // ход: предел скорости; толчок: заданная скорость
    double acc_ = 1000.0;
};

// Контур на плоскости двух осей: очередь отрезков и дуг. Каждый проходится трапецией скорости
// по пути (разгон с a до v и остановка в конце), поэтому углы многоугольника — с остановкой, а на
// дуге центростремительное ускорение — v²/r. Положение по пути ведёт Axis: halt тормозит прямо
// на контуре.
class Path {
public:
    static constexpr unsigned MAX_SEG = 72;

    // Начать заполнение: оси ix, iy (индексы узлов), начальная точка (x, y), скорость и ускорение.
    void begin(unsigned ix, unsigned iy, double x, double y, double v, double a);
    // Отрезок до точки (x, y) и дуга вокруг (cx, cy) на угол ang (рад, знак — направление).
    bool line_to(double x, double y);
    bool arc(double cx, double cy, double ang);
    void start() { active_ = n_ > 0; k_ = 0; next(); }

    void halt() { if (active_) { stopping_ = true; s_.halt(); } }
    void cancel() { active_ = false; n_ = 0; }
    // Следующая точка через dt; false — контур кончился (или не начат).
    bool step(double dt);

    bool     active() const { return active_; }
    unsigned ix() const { return ix_; }
    unsigned iy() const { return iy_; }
    double   x() const { return x_; }
    double   y() const { return y_; }
    double   vx() const { return vx_; }
    double   vy() const { return vy_; }

private:
    struct Seg {
        bool   arc;
        double x0, y0;  // начало
        double ux, uy;  // отрезок: направление; дуга: центр
        double r, th0;  // дуга: радиус, начальный угол
        double dir;     // дуга: ±1
        double len;     // длина пути
    };
    void next();
    void eval(const Seg &g, double s, double sv);

    std::array<Seg, MAX_SEG> seg_{};
    unsigned n_ = 0, k_ = 0, ix_ = 0, iy_ = 1;
    bool     active_ = false, stopping_ = false;
    double   v_ = 1.0, a_ = 1.0;
    double   ex_ = 0.0, ey_ = 0.0;  // конец заполненной части
    double   x_ = 0.0, y_ = 0.0, vx_ = 0.0, vy_ = 0.0;
    Axis     s_;
};

} // namespace motion
