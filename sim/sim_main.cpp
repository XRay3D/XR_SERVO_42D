// Прогон модели из командной строки: ход по трапеции с записью сигналов в CSV.
//   sim_run [--rpm 600] [--acc 100] [--revs 2] [--jmul 1] [--load 0] [--csv файл]
//           [--motor R,L,PSI,J]  мотор модели и те же параметры в прошивке: Ом, мГн, мВб
//                                (потокосцепление), г·см². Мотор платы 12.12.2026:
//                                --motor 2.551,3.44,2.942,47.4
//           [--test СЕКУНД]  вместо внешних шагов — тестовый ход прошивки «туда-обратно»
//                            (Test vel/acc/dist берутся из --rpm, --acc, --revs)
//           [--supply В]     напряжение источника питания (по умолчанию 24)
//           [--model R,L,PSI,J]  мотор только в модели: прошивка остаётся при параметрах из
//                                --motor или --par — проверка работы при неточных параметрах
//           [--lag ГРАД,МКС]  отставание потока от ротора в модели: постоянная часть
//                             (электрические градусы) и запаздывание (мкс)
//           [--d2 В] [--tvs В]  диоды на шине, напряжение пробоя: штатный SMF26A (по умолчанию
//                             30,4; 0 — нет) и припаянный вдобавок SMCJ (по умолчанию нет)
//           [--coulomb Н·м]  сухое трение в модели
//           [--par ИМЯ=значение ...]   (имя параметра — как на экране, напр. "Pos Kp=200")
// Таблица коррекции берётся идеальной; для проверки калибровки есть tests/test_loop.
#include "core/app.hpp"
#include "core/ctl.hpp"
#include "core/params.hpp"
#include "hal_host.hpp"
#include "sim_rig.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

int main(int argc, char **argv)
{
    double      rpm = 600, acc = 100, revs = 2, jmul = 1, load = 0;
    double test_s = 0, supply = 0, tvs = 0, d2 = 30.4, coulomb = -1;
    double mr = 0, ml = 0, mpsi = 0, mj = 0;
    double xr = 0, xl = 0, xpsi = 0, xj = 0;
    double lag_deg = 0, lag_us = 0;
    const char *csv = nullptr;

    host::reset();
    host::en_pin = true;
    params::set_defaults();
    for (int i = 1; i + 1 < argc; i += 2) {
        std::string k = argv[i];
        const char *v = argv[i + 1];
        if (k == "--rpm") rpm = atof(v);
        else if (k == "--acc") acc = atof(v);
        else if (k == "--revs") revs = atof(v);
        else if (k == "--jmul") jmul = atof(v);
        else if (k == "--load") load = atof(v);
        else if (k == "--csv") csv = v;
        else if (k == "--test") test_s = atof(v);
        else if (k == "--supply") supply = atof(v);
        else if (k == "--tvs") tvs = atof(v); // TVS на шине: напряжение пробоя, В
        else if (k == "--d2") d2 = atof(v);
        else if (k == "--coulomb") coulomb = atof(v); // сухое трение, Н·м   // штатный SMF26A платы: напряжение пробоя, В
        else if (k == "--motor") {
            if (std::sscanf(v, "%lf,%lf,%lf,%lf", &mr, &ml, &mpsi, &mj) != 4 || mr <= 0 || ml <= 0 || mpsi <= 0 || mj <= 0) {
                std::fprintf(stderr, "--motor: нужно R,L,PSI,J (Ом, мГн, мВб, г·см²)\n");
                return 2;
            }
        }
        else if (k == "--model") {
            if (std::sscanf(v, "%lf,%lf,%lf,%lf", &xr, &xl, &xpsi, &xj) != 4 || xr <= 0 || xl <= 0 || xpsi <= 0 || xj <= 0) {
                std::fprintf(stderr, "--model: нужно R,L,PSI,J (Ом, мГн, мВб, г·см²)\n");
                return 2;
            }
        }
        else if (k == "--lag") {
            if (std::sscanf(v, "%lf,%lf", &lag_deg, &lag_us) != 2) {
                std::fprintf(stderr, "--lag: нужно ГРАД,МКС\n");
                return 2;
            }
        }
        else if (k == "--par") {
            const char *eq = std::strchr(v, '=');
            bool found = false;
            for (unsigned id = 0; eq && id < P_COUNT; id++)
                if (G_PARAM_DESC[id].name == std::string_view(v, eq - v)) {
                    found = params::set(id, atoi(eq + 1), false) == params::SetResult::ok;
                    break;
                }
            if (!found) {
                std::fprintf(stderr, "параметр не принят: %s\n", v);
                return 2;
            }
        } else {
            std::fprintf(stderr, "неизвестный ключ %s\n", k.c_str());
            return 2;
        }
    }

    if (mr > 0) {
        params::set(P_R_MOHM, static_cast<int>(std::lround(mr * 1e3)), false);
        params::set(P_L_10UH, static_cast<int>(std::lround(ml * 1e2)), false);
        params::set(P_FLUX, static_cast<int>(std::lround(mpsi * 1e3)), false);
        // ускорение на ампер = момент на ампер / инерция, в оборотах
        params::set(P_ACCEL_A, static_cast<int>(std::lround(50 * mpsi * 1e-3 / (2 * M_PI * mj * 1e-7))), false);
    }
    if (test_s > 0) {
        params::set(P_TEST_VEL, static_cast<int>(rpm), false);
        params::set(P_TEST_ACC, static_cast<int>(acc), false);
        params::set(P_TEST_DIST, static_cast<int>(revs * 100), false);
    }
    Rig rig;
    rig.init_bare();
    if (supply > 0) {
        rig.m.v_supply = supply;
        rig.m.vbus     = supply - rig.m.v_diode;
        rig.vbus_meas  = rig.m.vbus;
    }
    rig.m.v_tvs = tvs;
    rig.m.v_d2  = d2;
    if (coulomb >= 0)
        rig.m.m_coulomb = coulomb;
    if (mr > 0) {
        rig.m.r   = mr;
        rig.m.l   = ml * 1e-3;
        rig.m.psi = mpsi * 1e-3;
        rig.m.j   = mj * 1e-7;
    }
    if (xr > 0) {
        rig.m.r   = xr;
        rig.m.l   = xl * 1e-3;
        rig.m.psi = xpsi * 1e-3;
        rig.m.j   = xj * 1e-7;
    }
    rig.m.j *= jmul;
    rig.m.flux_lag   = lag_deg * M_PI / 180.0;
    rig.m.flux_delay = lag_us * 1e-6;
    rig.ideal_lut();
    g_ctl.calibrated = true;
    g_ctl.req_enable = true;
    rig.run(0.3);
    rig.m.m_load = load;

    FILE *f = csv ? std::fopen(csv, "w") : nullptr;
    if (f)
        std::fprintf(f, "t,cmd_rps,w_rps,err_deg,iq,iq_ref,id,id_ref,vq,vd,vbus,ia,ib\n");

    const double spr = g_par[P_STEPS_REV];
    StepGen g;
    if (test_s > 0) {
        g_ctl.request_test(ctl::TestReq::move);
    } else {
        g.move(revs * spr, rpm / 60 * spr, acc * spr);
    }
    const double start = rig.m.turns();
    double emax = 0, e2 = 0, vbmax = 0, imax = 0;
    long   n = 0, after = 0;
    while (after < 0.3 / rig.period && g_ctl.state != ctl::State::fault) {
        const int32_t sn = g.tick(rig.period);
        rig.tick(sn, g.age);
        const double e = g_ctl.pos_err * 360.0;
        emax = std::max(emax, std::fabs(e));
        e2 += e * e;
        vbmax = std::max(vbmax, rig.m.vbus);
        imax  = std::max(imax, std::hypot(rig.m.ia, rig.m.ib));
        if (f && n % 5 == 0)
            std::fprintf(f, "%.6f,%.4f,%.4f,%.5f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.4f,%.4f\n", n * rig.period,
                         static_cast<double>(g_ctl.cmdf.vel), rig.m.w / (2 * M_PI), e, static_cast<double>(g_ctl.foc.iq),
                         static_cast<double>(g_ctl.iq_ref), static_cast<double>(g_ctl.foc.id),
                         static_cast<double>(g_ctl.id_ref), static_cast<double>(g_ctl.foc.vq),
                         static_cast<double>(g_ctl.foc.vd), rig.m.vbus, rig.m.ia, rig.m.ib);
        n++;
        if (test_s > 0 ? n * rig.period >= test_s : g.done())
            after += test_s > 0 ? 1000000 : 1;
    }
    if (f)
        std::fclose(f);

    std::printf("состояние %d, аварии 0x%X\n", static_cast<int>(g_ctl.state.get()), static_cast<unsigned>(g_ctl.faults));
    std::printf("ошибка слежения: до %.3f°, СКО %.4f°; в конце хода (по валу) %.4f°\n", emax, std::sqrt(e2 / n),
                test_s > 0 ? 0.0 : (rig.m.turns() - start - revs) * 360.0);
    std::printf("ток до %.2f А, шина до %.2f В\n", imax, vbmax);
    if (d2 > 0)
        std::printf("D2: до %.0f Вт, %.3f Дж, в среднем %.2f Вт за %.2f с\n", rig.m.p_d2, rig.m.e_d2, rig.m.e_d2 / rig.m.t, rig.m.t);
    if (tvs > 0)
        std::printf("TVS: до %.0f Вт, %.2f Дж, в среднем %.2f Вт за %.2f с\n", rig.m.p_tvs, rig.m.e_tvs,
                    rig.m.e_tvs / rig.m.t, rig.m.t);
    return g_ctl.state == ctl::State::fault ? 1 : 0;
}
