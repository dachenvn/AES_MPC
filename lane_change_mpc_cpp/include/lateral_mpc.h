#pragma once
/**
 * 横向MPC控制器
 * 论文公式(33)
 * 使用分层预测策略:
 *   近端 k < Ns: ZOH 零阶保持, 步长 t_short (公式13-15)
 *   远端 k >= Ns: FOH 一阶保持, 步长 t_long  (公式16-18)
 * QP求解使用投影梯度法
 */

#include "params.h"
#include "discretization.h"
#include "constraints.h"
#include "tire_model.h"
#include <Eigen/Dense>
#include <vector>

struct MPCResult {
    std::vector<double> Fyf_opt;  // Np+1
    double delta_f;
    double cost;
    bool   success;
    double Fyf_first;
};

class LateralMPCController {
public:
    VehicleParams vp;
    ControllerParams cp;
    LaneChangeParams lcp;
    VariableTimeStepDiscretizer discretizer;
    StabilityConstraints stability;
    BrushTireModel tire;
    double Fyf_prev;

    LateralMPCController(const VehicleParams& veh = VehicleParams(),
                          const ControllerParams& ctrl = ControllerParams(),
                          const LaneChangeParams& lc = LaneChangeParams())
        : vp(veh), cp(ctrl), lcp(lc),
          discretizer(veh, ctrl),
          stability(veh, ctrl),
          tire(veh),
          Fyf_prev(0.0) {}

    MPCResult solve(const Vec4& xi_current,
                    const std::vector<double>& vx_profile,
                    const std::vector<double>& ax_profile,
                    const std::vector<double>& ey_max_arr,
                    const std::vector<double>& ey_min_arr,
                    const std::vector<double>& ey_ref);

private:
    // 变步长状态预测 (近端ZOH + 远端FOH)
    Eigen::MatrixXd predict(const Vec4& xi0,
                             const Eigen::VectorXd& Fyf_seq,
                             const std::vector<double>& vx_profile) const;

    // 构建稠密QP (变步长 ZOH+FOH, LTV)
    void buildDenseQP(const Vec4& xi0,
                       const std::vector<double>& vx_profile,
                       const std::vector<double>& ey_ref,
                       const std::vector<double>& ey_max_arr,
                       const std::vector<double>& ey_min_arr,
                       Eigen::MatrixXd& H, Eigen::VectorXd& f_vec);

    // 投影梯度法QP求解 (支持逐步不同的 box 约束)
    Eigen::VectorXd solveQP_ProjectedGradient(
        const Eigen::MatrixXd& H, const Eigen::VectorXd& f_vec,
        const Eigen::VectorXd& lb_vec, const Eigen::VectorXd& ub_vec,
        int N, const Eigen::VectorXd& u0, int max_iter = 500);
};
