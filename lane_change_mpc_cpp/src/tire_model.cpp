#include "tire_model.h"

void BrushTireModel::computeVerticalLoads(double ax,
                                           double& Fzf, double& Fzr) const {
    double L = p.lf + p.lr;
    Fzf = (p.m * p.g * p.lr - p.m * p.h * ax) / L;
    Fzr = (p.m * p.g * p.lf + p.m * p.h * ax) / L;
}

double BrushTireModel::computeDeratingFactor(double Fz, double Fx) const {
    double mu_Fz = p.mu * Fz;
    double val = mu_Fz * mu_Fz - Fx * Fx;
    if (val < 0.0) return 0.0;
    return std::sqrt(val) / mu_Fz;
}

//函数：论文公式2计算横向力Fy
double BrushTireModel::computeLateralForce(double alpha, double Fz,
                                            double Fx, double C_alpha) const {
    double eta = computeDeratingFactor(Fz, Fx);   //耦合退化因子 η（论文公式3）
    double mu_Fz = p.mu * Fz;

    // 临界侧偏角
    double denom = (eta * mu_Fz > 1e-10) ? eta * mu_Fz : 1e-10;
    double alpha_crit = std::atan(3.0 * denom / C_alpha);

    double Fy;
    if (std::abs(alpha) < alpha_crit) {
        double tan_a = std::tan(alpha);
        Fy = -C_alpha * tan_a
             + C_alpha * C_alpha / (3.0 * denom) * std::abs(tan_a) * tan_a
             - C_alpha * C_alpha * C_alpha / (27.0 * denom * denom) * tan_a * tan_a * tan_a;
    } else {
        Fy = -eta * mu_Fz * ((alpha > 0) ? 1.0 : -1.0);
    }
    return Fy;
}

void BrushTireModel::computeSlipAngles(double vx, double vy, double r,
                                        double delta_f,
                                        double& alpha_f, double& alpha_r) const {
    double vx_safe = std::max(std::abs(vx), 0.5);
    alpha_f = (vy + p.lf * r) / vx_safe - delta_f;
    alpha_r = (vy - p.lr * r) / vx_safe;
}

double BrushTireModel::computeRearForceLinear(double alpha_r) const {
    return p.C_alpha_r * alpha_r;
}

double BrushTireModel::inverseTireForce(double Fyf, double Fxf, double Fzf) const {
    double alpha_low = -0.5, alpha_high = 0.5;
    for (int i = 0; i < 50; ++i) {
        double alpha_mid = (alpha_low + alpha_high) / 2.0;
        double Fy_mid = computeLateralForce(alpha_mid, Fzf, Fxf, p.C_alpha_f);
        if (Fy_mid > Fyf)
            alpha_low = alpha_mid;
        else
            alpha_high = alpha_mid;
    }
    return (alpha_low + alpha_high) / 2.0;
}

double BrushTireModel::FyfToSteering(double Fyf, double vx, double vy,
                                      double r, double ax) const {
    double vx_safe = std::max(std::abs(vx), 0.5);
    double Fxf = p.m * ax + p.FR;
    double Fzf, Fzr;
    computeVerticalLoads(ax, Fzf, Fzr);
    double alpha_f = inverseTireForce(Fyf, Fxf, Fzf);
    double delta_f = (vy + p.lf * r) / vx_safe - alpha_f;
    return delta_f;
}

