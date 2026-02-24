#pragma once
/**
 * 矩阵指数的Padé近似实现
 * 替代 scipy.linalg.expm
 * 使用 Scale & Square + Padé(6,6) 近似
 */

#include <Eigen/Dense>
#include <cmath>

namespace matrix_utils {

// 计算矩阵指数 exp(A), 输入 Eigen::MatrixXd
inline Eigen::MatrixXd expm(const Eigen::MatrixXd& A) {
    int n = A.rows();

    // 确定缩放因子 s, 使得 ||A/2^s||_inf <= 1
    double norm_A = A.lpNorm<Eigen::Infinity>();
    int s = 0;
    if (norm_A > 0) {
        s = std::max(0, (int)std::ceil(std::log2(norm_A)));
    }

    Eigen::MatrixXd As = A / std::pow(2.0, s);

    // Padé(6,6) 系数
    double b[] = {1.0, 0.5, 1.0/12.0, 1.0/120.0, 1.0/1680.0,
                  1.0/30240.0, 1.0/720720.0};

    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(n, n);
    Eigen::MatrixXd A2 = As * As;
    Eigen::MatrixXd A4 = A2 * A2;
    Eigen::MatrixXd A6 = A4 * A2;

    Eigen::MatrixXd U = As * (b[1] * I + b[3] * A2 + b[5] * A4);
    Eigen::MatrixXd V = b[0] * I + b[2] * A2 + b[4] * A4 + b[6] * A6;

    Eigen::MatrixXd N_mat = V + U;
    Eigen::MatrixXd D_mat = V - U;

    // R = D^(-1) * N
    Eigen::MatrixXd R = D_mat.fullPivLu().solve(N_mat);

    // 反向缩放: R = R^(2^s)
    for (int i = 0; i < s; ++i) {
        R = R * R;
    }

    return R;
}

}  // namespace matrix_utils
