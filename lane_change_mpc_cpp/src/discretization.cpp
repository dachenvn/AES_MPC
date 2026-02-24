#include "discretization.h"

void VariableTimeStepDiscretizer::discretizeLateralZOH(
    double vx, double t_step, Mat4& As, Mat41& Bs) const {

    Mat4 A;
    Mat41 B;
    model.getLateralMatrices(vx, A, B);

    // 公式(14): As = I + A*t_step (一阶近似)
    As = Mat4::Identity() + A * t_step;
    // Bs = B*t_step
    Bs = B * t_step;
}

void VariableTimeStepDiscretizer::discretizeLateralFOH(
    double vx, double t_step, Mat4& Al, Mat41& B1, Mat41& B2) const {

    Mat4 A;
    Mat41 B;
    model.getLateralMatrices(vx, A, B);
    int n = 4;

    // 构建增广矩阵 Gl (6×6) - 论文公式(17)
    // 增广状态: [x(4), w, v]' 其中 w=u(k), v=u(k+1)-u(k)
    // dw/dt = (1/T)*v → 线性插值 u(t) = u(k) + (u(k+1)-u(k))*t/T
    Eigen::MatrixXd Gl = Eigen::MatrixXd::Zero(n + 2, n + 2);
    Gl.block<4, 4>(0, 0) = A;
    Gl.block<4, 1>(0, n) = B;
    Gl(n, n) = 0.0;
    Gl(n, n + 1) = 1.0 / t_step;    // 关键: 1/T 保证 FOH 线性插值正确
    Gl(n + 1, n + 1) = 0.0;

    // 步骤2：计算矩阵指数 exp(Gl * t_step) → 标准FOH离散核心   公式（17）
    Eigen::MatrixXd eGl = matrix_utils::expm(Gl * t_step);

    // 提取子矩阵
    Al = eGl.block<4, 4>(0, 0);
    Eigen::Vector4d Gamma1 = eGl.block<4, 1>(0, n);
    Eigen::Vector4d Gamma2 = eGl.block<4, 1>(0, n + 1);

    // 公式(18): B1 = Gamma1 - Gamma2, B2 = Gamma2
    B1 = Gamma1 - Gamma2;
    B2 = Gamma2;
}

void VariableTimeStepDiscretizer::discretizeLongitudinal(
    double t_step, Mat2& A_lon_d, Mat21& B_lon_d) const {
    A_lon_d << 1.0, t_step,
               0.0, 1.0;
    B_lon_d << 0.5 * t_step * t_step,
               t_step;
}

std::vector<double> VariableTimeStepDiscretizer::getPredictionTimeSteps() const {
    std::vector<double> ts(cp.Np);
    for (int k = 0; k < cp.Np; ++k) {
        // 核心逻辑：前Ns步用短步长(t_short)，后续用长步长(t_long)
        ts[k] = (k < cp.Ns) ? cp.t_short : cp.t_long;
    }
    return ts;
}

std::vector<double> VariableTimeStepDiscretizer::getPredictionTimes() const {
    auto ts = getPredictionTimeSteps();
    std::vector<double> times(cp.Np + 1, 0.0);
    for (int k = 0; k < cp.Np; ++k) {
        times[k + 1] = times[k] + ts[k];
    }
    return times;
}

DiscretizedMatrices VariableTimeStepDiscretizer::buildPredictionMatrices(
    const std::vector<double>& vx_profile) const {

    DiscretizedMatrices mats;
    mats.time_steps = getPredictionTimeSteps();

    for (int k = 0; k < cp.Np; ++k) {
        double vx_k = vx_profile[k];
        if (k < cp.Ns) {
            Mat4 As; Mat41 Bs;
            discretizeLateralZOH(vx_k, cp.t_short, As, Bs);
            mats.As_list.push_back(As);
            mats.Bs_list.push_back(Bs);
        } else {
            Mat4 Al; Mat41 B1, B2;
            discretizeLateralFOH(vx_k, cp.t_long, Al, B1, B2);
            mats.Al_list.push_back(Al);
            mats.B1_list.push_back(B1);
            mats.B2_list.push_back(B2);
        }

        double t_step = mats.time_steps[k];
        Mat2 A_lon_d; Mat21 B_lon_d;
        discretizeLongitudinal(t_step, A_lon_d, B_lon_d);
        mats.A_lon_list.push_back(A_lon_d);
        mats.B_lon_list.push_back(B_lon_d);
    }

    return mats;
}

