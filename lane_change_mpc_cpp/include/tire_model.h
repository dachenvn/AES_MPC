#pragma once
/**
 * 修正 Brush 轮胎模型
 * 论文公式(2)-(5), (7)-(9)
 */

#include "params.h"
#include <cmath>
#include <algorithm>

class BrushTireModel {
public:
    VehicleParams p;

    explicit BrushTireModel(const VehicleParams& params = VehicleParams())
        : p(params) {}

    // 计算前后轮垂直载荷 - 公式(4)
    void computeVerticalLoads(double ax, double& Fzf, double& Fzr) const;

    // 计算耦合退化因子 η - 公式(3)
    double computeDeratingFactor(double Fz, double Fx) const;

    // 修正Brush模型横向力 - 公式(2)
    double computeLateralForce(double alpha, double Fz,
                               double Fx, double C_alpha) const;

    // 计算前后轮侧偏角 - 公式(5)
    void computeSlipAngles(double vx, double vy, double r,
                           double delta_f,
                           double& alpha_f, double& alpha_r) const;

    // 后轮横向力线性近似 - 公式(9)
    double computeRearForceLinear(double alpha_r) const;

    // 逆轮胎力映射 (二分法)
    double inverseTireForce(double Fyf, double Fxf, double Fzf) const;

    // 前轮横向力 → 前轮转角 - 公式(7)(8)
    double FyfToSteering(double Fyf, double vx, double vy,
                         double r, double ax) const;
};

