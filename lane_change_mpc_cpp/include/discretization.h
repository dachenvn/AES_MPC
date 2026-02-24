#pragma once
/**
 * 变时间步长离散化模块
 * ZOH (零阶保持) 和 FOH (一阶保持)
 * 论文公式(13)-(19)
 */

#include "params.h"
#include "vehicle_model.h"
#include "matrix_exp.h"
#include <Eigen/Dense>
#include <vector>

struct DiscretizedMatrices {
    std::vector<Mat4>  As_list;  // ZOH短时间步矩阵
    std::vector<Mat41> Bs_list;
    std::vector<Mat4>  Al_list;  // FOH长时间步矩阵
    std::vector<Mat41> B1_list;
    std::vector<Mat41> B2_list;
    std::vector<Mat2>  A_lon_list;
    std::vector<Mat21> B_lon_list;
    std::vector<double> time_steps;
};

class VariableTimeStepDiscretizer {
public:
    VehicleParams vp;
    ControllerParams cp;
    SingleTrackModel model;

    VariableTimeStepDiscretizer(const VehicleParams& veh = VehicleParams(),
                                 const ControllerParams& ctrl = ControllerParams())
        : vp(veh), cp(ctrl), model(veh) {}

    // ZOH 离散化 - 公式(13)-(15)
    void discretizeLateralZOH(double vx, double t_step,
                               Mat4& As, Mat41& Bs) const;

    // FOH 离散化 - 公式(16)-(18)
    void discretizeLateralFOH(double vx, double t_step,
                               Mat4& Al, Mat41& B1, Mat41& B2) const;

    // 纵向离散化 - 公式(19)
    void discretizeLongitudinal(double t_step,
                                 Mat2& A_lon_d, Mat21& B_lon_d) const;

    // 预测时域时间步长序列
    std::vector<double> getPredictionTimeSteps() const;

    // 预测时域累积时间
    std::vector<double> getPredictionTimes() const;

    // 构建完整预测矩阵
    DiscretizedMatrices buildPredictionMatrices(
        const std::vector<double>& vx_profile) const;
};

