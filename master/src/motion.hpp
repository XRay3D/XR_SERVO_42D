// Задание одной оси для испытаний: ход с трапецией скорости и толчок (постоянная скорость).
// Единицы — шаги (Steps/rev привода), время — секунды. Шаг расчёта — цикл шины.
#pragma once

namespace motion {

class Axis {
public:
    // Задание стоит в точке pos (ось не включена или только что включена).
    void   reset(double pos);
    // Ход на dist шагов от текущего конечного положения; v — предел скорости, a — ускорение.
    void   move(double dist, double v, double a);
    // Постоянная скорость v (знак — направление), разгон с a; v = 0 — остановиться.
    void   jog(double v, double a);
    // Остановиться с ускорением a (или с текущим, если a ≤ 0).
    void   halt(double a = 0.0);
    // Следующая точка через dt.
    double step(double dt);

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

} // namespace motion
