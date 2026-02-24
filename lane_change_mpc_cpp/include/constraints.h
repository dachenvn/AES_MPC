#pragma once
/**
 * 安全约束模块
 * 稳定处理包络 + 摩擦圆约束
 * 论文公式(28)-(32)
 */

#include "params.h"
#include "vehicle_model.h"  // for Vec4
#include <Eigen/Dense>
#include <cmath>

struct StabilityCheckResult {
    bool   in_envelope;
    double alpha_r;
    double rss;
    double alpha_r_lim;
    double rss_max;
};

class StabilityConstraints {
public:
    VehicleParams vp;
    ControllerParams cp;

    StabilityConstraints(const VehicleParams& v = VehicleParams(),
                          const ControllerParams& c = ControllerParams())
        : vp(v), cp(c) {}

    // 稳定处理包络 - 公式(28)-(30)
    void getHandlingEnvelope(double vx,
                              Eigen::Matrix<double, 2, 4>& Hsh,
                              Eigen::Vector2d& Gsh) const;

    // 摩擦圆半空间近似 - 公式(31)-(32)
    void getFrictionCircleConstraints(double Fxf, double Fzf,
                                       Eigen::VectorXd& Ly,
                                       Eigen::VectorXd& Lx,
                                       Eigen::VectorXd& M_vec) const;

    // Fyf上下界
    void computeFyfBounds(double Fxf, double Fzf,
                           double& Fyf_min, double& Fyf_max) const;

    // 环境约束矩阵 - 公式(26)
    void getEnvConstraints(double ey_max, double ey_min, double ds,
                            Eigen::Matrix<double, 2, 4>& Henv,
                            Eigen::Vector2d& Genv) const;

    // 稳定性检查
    StabilityCheckResult checkStability(const Vec4& xi, double vx) const;
};

