#include "constraints.h"
#include <algorithm>
#include <limits>

void StabilityConstraints::getHandlingEnvelope(
    double vx,
    Eigen::Matrix<double, 2, 4>& Hsh,
    Eigen::Vector2d& Gsh) const {

    double vx_safe = std::max(std::abs(vx), 0.5);

    // 公式(30): 最大稳态横摆角速度
    double rss_max = vp.C_alpha_r * cp.alpha_r_lim * (1.0 + vp.lr / vp.lf)
                     / (vp.m * vx_safe);

    Hsh << 1.0 / vx_safe, -vp.lr / vx_safe, 0.0, 0.0,
           0.0,            1.0,              0.0, 0.0;

    Gsh << cp.alpha_r_lim, rss_max;
}

void StabilityConstraints::getFrictionCircleConstraints(
    double /*Fxf*/, double Fzf,
    Eigen::VectorXd& Ly, Eigen::VectorXd& Lx,
    Eigen::VectorXd& M_vec) const {

    int n = cp.n_halfspace;
    double k_coeff = 0.9;

    Ly.resize(n);
    Lx.resize(n);
    M_vec.resize(n);

    for (int i = 1; i <= n; ++i) {
        double angle = i * 2.0 * M_PI / n - M_PI / n;
        Ly(i - 1) = std::sin(angle);
        Lx(i - 1) = std::cos(angle);
        M_vec(i - 1) = std::cos(M_PI / n) * k_coeff * vp.mu * Fzf;
    }
}

void StabilityConstraints::computeFyfBounds(
    double Fxf, double Fzf,
    double& Fyf_min, double& Fyf_max) const {

    Eigen::VectorXd Ly, Lx, M_vec;
    getFrictionCircleConstraints(Fxf, Fzf, Ly, Lx, M_vec);

    Eigen::VectorXd rhs = M_vec - Lx * Fxf;

    Fyf_max = std::numeric_limits<double>::infinity();
    Fyf_min = -std::numeric_limits<double>::infinity();

    for (int i = 0; i < Ly.size(); ++i) {
        if (std::abs(Ly(i)) < 1e-10) continue;
        double bound = rhs(i) / Ly(i);
        if (Ly(i) > 0)
            Fyf_max = std::min(Fyf_max, bound);
        else
            Fyf_min = std::max(Fyf_min, bound);
    }
}

void StabilityConstraints::getEnvConstraints(
    double ey_max, double ey_min, double ds,
    Eigen::Matrix<double, 2, 4>& Henv,
    Eigen::Vector2d& Genv) const {

    Henv << 0.0, 0.0, 0.0,  1.0,
            0.0, 0.0, 0.0, -1.0;

    Genv << ey_max - ds,
            -(ey_min + ds);
}

StabilityCheckResult StabilityConstraints::checkStability(
    const Vec4& xi, double vx) const {

    double vx_safe = std::max(std::abs(vx), 0.5);
    double vy = xi(0), r = xi(1);

    double alpha_r = (vy - vp.lr * r) / vx_safe;
    double rss_max = vp.C_alpha_r * cp.alpha_r_lim * (1.0 + vp.lr / vp.lf)
                     / (vp.m * vx_safe);

    StabilityCheckResult res;
    res.in_envelope = (std::abs(alpha_r) <= cp.alpha_r_lim && std::abs(r) <= rss_max);
    res.alpha_r = alpha_r;
    res.rss = r;
    res.alpha_r_lim = cp.alpha_r_lim;
    res.rss_max = rss_max;
    return res;
}

