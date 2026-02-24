#pragma once
/**
 * 单轨(自行车)车辆动力学模型
 * 论文公式(1), (6), (10)-(12)
 */

#include "params.h"
#include "tire_model.h"
#include <Eigen/Dense>

using Vec6 = Eigen::Matrix<double, 6, 1>;
using Vec4 = Eigen::Matrix<double, 4, 1>;
using Mat4 = Eigen::Matrix<double, 4, 4>;
using Mat41 = Eigen::Matrix<double, 4, 1>;
using Mat2 = Eigen::Matrix<double, 2, 2>;
using Mat21 = Eigen::Matrix<double, 2, 1>;

class SingleTrackModel {
public:
    VehicleParams p;
    BrushTireModel tire;

    explicit SingleTrackModel(const VehicleParams& params = VehicleParams())
        : p(params), tire(params) {}

    // 连续时间非线性动力学 - 公式(1a)-(1f)
    Vec6 dynamics(const Vec6& state, double ax, double delta_f) const;

    // RK4单步仿真
    Vec6 simulateStep(const Vec6& state, double ax, double delta_f, double dt) const;

    // 纵向状态空间矩阵 - 公式(6)
    void getLongitudinalMatrices(Mat2& A_lon, Mat21& B_lon) const;

    // 横向线性时变状态空间矩阵 - 公式(12)
    void getLateralMatrices(double vx, Mat4& A, Mat41& B) const;

    // 最大稳态横摆角速度 - 公式(30)
    double computeSteadyStateYawRateMax(double vx, const ControllerParams& cp) const;
};

