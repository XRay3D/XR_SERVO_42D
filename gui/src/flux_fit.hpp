// Подбор поправок на мотор по ровному ходу: отставание оси потока (Flux lag, Flux delay) и
// индуктивность по оси d в области ослабления поля.
//
// Как меряется. На ровном ходу установившиеся напряжения по модели мотора
//   vd = R·id − ωэ·L·iq,   vq = R·iq + ωэ·(L·id + ψ).
// Если оси прошивки повёрнуты относительно настоящего потока, вектор выданного напряжения
// повёрнут на тот же угол относительно расчётного. Ниже ослабления поля (id ≈ 0) напряжение
// почти целиком — ЭДС по оси q, и угол меряется точно. Поворот складывается из постоянной части
// и растущей со скоростью; прямая по трём скоростям даёт Flux lag и Flux delay. Проход
// повторяется с найденными значениями, второй уточняет первый.
// Каждая скорость меряется в обе стороны: кроме отставания по ходу вращения бывает постоянное
// смещение осей (у платы 14.12.2026 — 2–3° электрических; электрический ноль калибровки?).
// Отставание — полусумма углов вперёд и назад, смещение — полуразность; поправкой отставания
// смещение не убирается и только показывается.
// Индуктивность — по напряжению q при ощутимом токе d (выше скорости, где ЭДС равна
// напряжению питания): Ld = (vq − R·iq − ωэ·ψ) / (ωэ·id), с потоком из параметров — именно
// эта связка нужна прошивке для круга достижимых токов.
//
// Ход — вращение (Jog) поочерёдно в обе стороны со скоростью точки. Запись осциллографа
// начинается после разгона с запасом и длится ровно 2N оборотов: неуравновешенная нагрузка
// (рычаг на валу) меняет момент за оборот, и только окно из целых оборотов её усредняет, а
// половины окна (проверка, что скорость установилась) сравнимы между собой. Стоп — сразу
// после записи. На время подбора меняются Test vel, Test acc,
// Regen max (не больше 1 Вт: на торможении с большой скорости шине некуда деть мощность),
// Flux lag и Flux delay; в конце все возвращаются, найденное применяется отдельно.
#pragma once
#include "device.hpp"
#include <QObject>
#include <QTimer>
#include <cmath>
#include <functional>
#include <map>
#include <numbers>
#include <optional>
#include <vector>

namespace fit {

struct Motor {
    double r   = 0; // Ом
    double l   = 0; // Гн
    double psi = 0; // В·с на электрический рад/с
    double pp  = 50;
};

// Средние за окно ровного хода, В и А.
struct Cruise {
    double vd = 0, vq = 0, id = 0, iq = 0;
    double steady = 0; // расхождение vq между половинами окна, доля
    int    n      = 0;
};

// Окно [t0, t1] секунд записи с каналами vd, vq, iq, id.
std::optional<Cruise> cruise(const ScopeCapture &cap, double t0, double t1);

inline double omega_e(double rpm, double pp) { return rpm / 60.0 * 2.0 * std::numbers::pi * pp; }

// На сколько ось потока отстаёт от осей прошивки, электрические градусы (по ходу вращения).
double extra_angle_deg(const Cruise &c, const Motor &m, double rpm);
// Индуктивность по оси d, Гн.
double ld(const Cruise &c, const Motor &m, double rpm);

// Поправка прошивки на скорости rpm: Flux lag (°) + Flux delay (мкс) — в электрических градусах.
inline double comp_deg(double lag_deg, double delay_us, double rpm, double pp)
{
    return lag_deg + 6.0 * pp * std::fabs(rpm) * delay_us * 1e-6;
}

// Прямая y = a + b·x по точкам (x — об/мин, y — градусы) с a ≥ 0, b ≥ 0 (так задаются параметры).
struct Line {
    double a = 0, b = 0;
};
Line fit_line(const std::vector<std::pair<double, double>> &pts);

} // namespace fit

class FluxFit : public QObject {
    Q_OBJECT
public:
    struct Row {
        double rpm = 0;
        int    pass = 0;                   // 0, 1 — отставание потока; 2 — индуктивность
        double id_ma = NAN, iq_ma = NAN;
        double angle_deg = NAN;            // отставание при поправке, действовавшей в проходе
        double ld_mh = NAN;
        QString note;                      // почему точка не взята
    };
    struct Result {
        double lag_was = 0, delay_was = 0, l_was_mh = 0;
        double lag = NAN, delay = NAN;     // найденное: °, мкс
        double ld_mh = NAN;                // NAN — не мерили или нет годных точек
        double offset_deg = NAN;           // постоянное смещение осей, электрические градусы
        double vbus = 0;
        std::vector<Row> rows;
    };

    explicit FluxFit(Device *dev, QObject *parent = nullptr);

    // Пусто — можно начинать, иначе причина.
    QString can_start() const;
    // Скорости точек и сколько оборотов вал сделает за самую быструю.
    QString plan_text(bool with_ld) const;

    void start(bool with_ld);
    void abort();
    bool running() const { return stage_ != Stage::idle; }
    const Result &result() const { return res_; }

Q_SIGNALS:
    void progress(int percent, const QString &text);
    void row_added(const FluxFit::Row &row);
    void finished(bool ok, const QString &text);

private:
    enum class Stage { idle, params, spinup, arm, moving, stopping, pause, restore };
    struct Run {
        int    pass;
        double rpm; // со знаком направления
    };
    struct Plan {
        std::vector<double> low, high; // об/мин
        double base = 0;               // где ЭДС подходит к напряжению питания
        double decim = 1, t_cap = 0, revs_max = 0;
    };

    Plan     make_plan(bool with_ld) const;
    fit::Motor motor() const;
    void     next_run();
    void     start_run();
    void     on_capture(const ScopeCapture &cap);
    void     finish_pass(int pass);
    void     write(const std::map<unsigned, uint16_t> &values, std::function<void()> then);
    void     fail(const QString &why);
    void     restore(bool ok, const QString &text);
    void     set_stage(Stage s, int timeout_ms);
    void     on_telemetry(const Telemetry &t);
    uint16_t decim_for(double rpm) const;
    double   window_s(double rpm) const;  // окно замера: 2N оборотов, не короче ~0,1 с
    double   spinup_s(double rpm) const;  // от начала вращения до начала записи
    void     arm();
    double   t_accel(double rpm) const { return std::fabs(rpm) / 60.0 / accel(); }
    // Разгон и торможение, об/с²: не больше 1000 и не больше трети того, что мотор даёт на
    // I max по Accel/Amp (с тяжёлой нагрузкой иначе разгон не уложится в расчётное время).
    double   accel() const;

    Device          *dev_;
    Stage            stage_ = Stage::idle;
    QTimer           timeout_;
    std::vector<Run> runs_;
    size_t           cur_ = 0;
    bool             stop_sent_ = false;
    int              done_pass_ = -1;
    std::function<void()> after_write_;
    bool             ok_end_ = false;
    QString          end_text_;
    double           lag_ = 0, delay_ = 0; // поправка, действующая в текущем проходе
    std::map<unsigned, uint16_t> saved_;
    std::vector<double> vbus_;
    Result           res_;
};
