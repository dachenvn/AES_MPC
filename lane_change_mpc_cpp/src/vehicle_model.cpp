#include "vehicle_model.h"
#include <algorithm>

Vec6 SingleTrackModel::dynamics(const Vec6& state,
                                 double ax, double delta_f) const {
    double vx    = state(0);
    double vy    = state(1);
    double r     = state(2);
    double epsi  = state(3);
    // ey = state(4), s = state(5) -- used below

    double vx_safe = std::max(std::abs(vx), 0.5);

    double Fzf, Fzr;
    tire.computeVerticalLoads(ax, Fzf, Fzr);

    double alpha_f, alpha_r;
    tire.computeSlipAngles(vx_safe, vy, r, delta_f, alpha_f, alpha_r);

    double Fxf = p.m * ax + p.FR;
    double Fyf = tire.computeLateralForce(alpha_f, Fzf, Fxf, p.C_alpha_f);
    double Fyr = tire.computeLateralForce(alpha_r, Fzr, 0.0, p.C_alpha_r);

    Vec6 xdot;
    xdot(0) = ax;                                         // (1a)
    xdot(1) = (Fyf + Fyr) / p.m - vx_safe * r;           // (1b)
    xdot(2) = (p.lf * Fyf - p.lr * Fyr) / p.Iz;          // (1c)
    xdot(3) = r;                                          // (1d)
    xdot(4) = vx * epsi + vy;                             // (1e)
    xdot(5) = vx;                                         // (1f)
    return xdot;
}

Vec6 SingleTrackModel::simulateStep(const Vec6& state,
                                     double ax, double delta_f, double dt) const {
    Vec6 k1 = dynamics(state, ax, delta_f);
    Vec6 k2 = dynamics(state + 0.5 * dt * k1, ax, delta_f);
    Vec6 k3 = dynamics(state + 0.5 * dt * k2, ax, delta_f);
    Vec6 k4 = dynamics(state + dt * k3, ax, delta_f);
    return state + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}

void SingleTrackModel::getLongitudinalMatrices(Mat2& A_lon, Mat21& B_lon) const {
    A_lon << 0.0, 1.0,
             0.0, 0.0;
    B_lon << 0.0,
             1.0;
}

void SingleTrackModel::getLateralMatrices(double vx, Mat4& A, Mat41& B) const {
    double vx_safe = std::max(std::abs(vx), 0.5);
    double C_ar = p.C_alpha_r;

    A << -C_ar / (p.m * vx_safe),     C_ar * p.lr / (p.m * vx_safe) - vx_safe, 0.0, 0.0,
          C_ar * p.lr / (p.Iz * vx_safe), -C_ar * p.lr * p.lr / (p.Iz * vx_safe), 0.0, 0.0,
         0.0,                          1.0,                                       0.0, 0.0,
         1.0,                          0.0,                                       vx_safe, 0.0;

    B << 1.0 / p.m,
         p.lf / p.Iz,
         0.0,
         0.0;
}

double SingleTrackModel::computeSteadyStateYawRateMax(
    double vx, const ControllerParams& cp) const {
    double vx_safe = std::max(std::abs(vx), 0.5);
    return p.C_alpha_r * cp.alpha_r_lim * (1.0 + p.lr / p.lf)
           / (p.m * vx_safe);
}

