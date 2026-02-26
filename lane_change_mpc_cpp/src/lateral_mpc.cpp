#include "lateral_mpc.h"
#include <algorithm>
#include <iostream>
#include <cmath>

// ============================================================
// 变步长状态预测 (近端ZOH + 远端FOH)
// 近端 k < Ns: x(k+1) = As*x(k) + Bs*u(k)         (ZOH)
// 远端 k >= Ns: x(k+1) = Al*x(k) + B1*u(k) + B2*u(k+1) (FOH)
// ============================================================
Eigen::MatrixXd LateralMPCController::predict(
    const Vec4& xi0, const Eigen::VectorXd& Fyf_seq,
    const std::vector<double>& vx_profile) const {

    int N = cp.Np;
    Eigen::MatrixXd xi_pred(N + 1, 4);
    xi_pred.row(0) = xi0.transpose();

    for (int k = 0; k < N; ++k) {
        Vec4 xi_k = xi_pred.row(k).transpose();
        double vx_k = std::max(vx_profile[k], 0.5);

        if (k < cp.Ns) {
            // ZOH: x(k+1) = As * x(k) + Bs * u(k)
            Mat4 As; Mat41 Bs;
            discretizer.discretizeLateralZOH(vx_k, cp.t_short, As, Bs);
            Vec4 xi_next = As * xi_k + Bs * Fyf_seq(k);
            xi_pred.row(k + 1) = xi_next.transpose();
        } else {
            // FOH: x(k+1) = Al * x(k) + B1 * u(k) + B2 * u(k+1)
            Mat4 Al; Mat41 B1, B2;
            discretizer.discretizeLateralFOH(vx_k, cp.t_long, Al, B1, B2);
            double u_next = (k + 1 < N) ? Fyf_seq(k + 1) : Fyf_seq(k);
            Vec4 xi_next = Al * xi_k + B1 * Fyf_seq(k) + B2 * u_next;
            xi_pred.row(k + 1) = xi_next.transpose();
        }
    }
    return xi_pred;
}

// ============================================================
// 构建稠密QP (变步长 ZOH+FOH, LTV线性化)
// 论文公式(33): 状态预测 X = Phi*x(0) + Psi*U
//   近端: ZOH → Psi 下三角
//   远端: FOH → Psi 含上对角线 (B2*u(k+1) 项)
// ============================================================
void LateralMPCController::buildDenseQP(
    const Vec4& xi0,
    const std::vector<double>& vx_profile,
    const std::vector<double>& ey_ref,
    const std::vector<double>& ey_max_arr,
    const std::vector<double>& ey_min_arr,
    Eigen::MatrixXd& H, Eigen::VectorXd& f_vec) {

    int N = cp.Np;
    int nx = 4;

    // ---- 构建预测矩阵 Phi (nx*N × nx) 和 Psi (nx*N × N) ----
    // 状态预测: X = Phi * x(0) + Psi * U
    // 其中 X = [x(1); ...; x(N)], U = [u(0); ...; u(N-1)]
    Eigen::MatrixXd Phi = Eigen::MatrixXd::Zero(nx * N, nx);   //nx=4 状态量维度，N=预测步数25
    Eigen::MatrixXd Psi = Eigen::MatrixXd::Zero(nx * N, N);

    for (int k = 0; k < N; ++k) {
        double vx_k = std::max(vx_profile[k], 0.5);

        if (k < cp.Ns) {
            // ---- ZOH 步: x(k+1) = As*x(k) + Bs*u(k) ----
            Mat4 As; Mat41 Bs;
            discretizer.discretizeLateralZOH(vx_k, cp.t_short, As, Bs);

            //状态转移As对x(k+1)的贡献
            if (k == 0) {
                // 第0步：x(1) = As * x(0) + Bs * u(0)
                Phi.block(0, 0, nx, nx) = As;
            } else {
                // 第k步：x(k+1) = As * x(k) = As * (As_prev * x(0) + ...)
                Phi.block(k * nx, 0, nx, nx) =
                    As * Phi.block((k - 1) * nx, 0, nx, nx);
                // 传播此前所有控制输入的贡献：Psi的前j列（j<=k）
                for (int j = 0; j <= k; ++j)
                    Psi.block(k * nx, j, nx, 1) =
                        As * Psi.block((k - 1) * nx, j, nx, 1);
            }
            // 控制输入u(k)对x(k+1)的直接贡献：Bs * u(k)
            Psi.block(k * nx, k, nx, 1) += Bs;

        } else {
            // ---- FOH 步: x(k+1) = Al*x(k) + B1*u(k) + B2*u(k+1) ----
            Mat4 Al; Mat41 B1, B2;
            // 矩阵指数用 Padé 近似 + 缩放 - 平方计算，避免低速除 0，末步控制做合理假设
            discretizer.discretizeLateralFOH(vx_k, cp.t_long, Al, B1, B2);

            // Phi 传播
            Phi.block(k * nx, 0, nx, nx) =
                Al * Phi.block((k - 1) * nx, 0, nx, nx);

            // Psi 传播: columns 0..k (包括可能由前一FOH步B2设置的列k)
            for (int j = 0; j <= k; ++j)
                Psi.block(k * nx, j, nx, 1) =
                    Al * Psi.block((k - 1) * nx, j, nx, 1);

            // 直接贡献: B1 * u(k)
            Psi.block(k * nx, k, nx, 1) += B1;

            // 直接贡献: B2 * u(k+1)
            if (k + 1 < N) {
                Psi.block(k * nx, k + 1, nx, 1) += B2;
            } else {
                // 末步: 假设 u(N) = u(N-1)
                Psi.block(k * nx, k, nx, 1) += B2;
            }
        }
    }

    // ---- 自由响应 ----
    // 自由响应：无控制输入时（U=0），初始状态x0自然演化的轨迹
    Eigen::VectorXd xi_free = Phi * xi0;  //只有 Phi，没有 Psi

    // ---- 参考轨迹 ----
    // xi_ref_all：N步预测的参考状态（4N维），仅关注侧向偏移ey（状态索引3）
    Eigen::VectorXd xi_ref_all = Eigen::VectorXd::Zero(nx * N);
    for (int k = 0; k < N; ++k) {
        if (k + 1 < (int)ey_ref.size())
            xi_ref_all(k * nx + 3) = ey_ref[k + 1];  // ey 在状态中索引为 3
    }

    Eigen::VectorXd e_free = xi_free - xi_ref_all;

    // ---- 状态权重 ----
    // 状态顺序: [vy, r, epsi, ey]
    Eigen::Vector4d Q_diag;
    Q_diag << 10.0, 10.0, 100.0, 500.0;

    Eigen::MatrixXd Q_big = Eigen::MatrixXd::Zero(nx * N, nx * N);
    for (int k = 0; k < N; ++k) {
        // 按时间步长加权: 长步长覆盖更长时域, 权重相应增大
        double dt_k = (k < cp.Ns) ? cp.t_short : cp.t_long;
        double w = dt_k / cp.t_short;   // ZOH: 1.0, FOH: t_long/t_short
        for (int j = 0; j < nx; ++j)
            Q_big(k * nx + j, k * nx + j) = Q_diag(j) * w;
    }

    // ---- 走廊软约束: 自适应ey权重 ----
    // 走廊越窄, ey跟踪权重越大, 使预测轨迹更紧贴参考
    double W_corridor = 100.0;
    for (int k = 0; k < N; ++k) {
        int ey_idx = k * nx + 3;
        double ey_max_k = (k + 1 < (int)ey_max_arr.size())
                          ? ey_max_arr[k + 1] : ey_max_arr.back();
        double ey_min_k = (k + 1 < (int)ey_min_arr.size())
                          ? ey_min_arr[k + 1] : ey_min_arr.back();
        double half_w = (ey_max_k - ey_min_k) / 2.0;
        if (half_w > 0.01) {
            Q_big(ey_idx, ey_idx) += W_corridor / (half_w * half_w);
        }
    }

    // ---- 输入变化率权重 ----
    Eigen::MatrixXd R_delta = Eigen::MatrixXd::Zero(N, N);
    double gamma = 1e-5;
    for (int k = 0; k < N; ++k) {
        R_delta(k, k) += gamma;
        if (k > 0) {
            R_delta(k, k) += gamma;
            R_delta(k, k - 1) -= gamma;
            R_delta(k - 1, k) -= gamma;
            R_delta(k - 1, k - 1) += gamma;
        }
    }

    Eigen::MatrixXd R_reg = Eigen::MatrixXd::Identity(N, N) * 1e-8;

    // ---- H 和 f ----
    H = Psi.transpose() * Q_big * Psi + R_delta + R_reg;
    f_vec = Psi.transpose() * Q_big * e_free;

    // 变化率对 Fyf_prev 的贡献
    f_vec(0) -= gamma * Fyf_prev;

    // 确保对称正定
    H = 0.5 * (H + H.transpose()) + Eigen::MatrixXd::Identity(N, N) * 1e-10;
}

// ============================================================
// Box-constrained QP 求解器 (支持逐步不同的 box 约束)
// Step 1: Cholesky 直接求解无约束最优
// Step 2: 谱范数步长投影梯度法精化 (处理 box 约束)
// lb_vec(i) <= u(i) <= ub_vec(i)  -- 摩擦圆约束使每步上下界不同
// ============================================================
Eigen::VectorXd LateralMPCController::solveQP_ProjectedGradient(
    const Eigen::MatrixXd& H, const Eigen::VectorXd& f_vec,
    const Eigen::VectorXd& lb_vec, const Eigen::VectorXd& ub_vec,
    int N, const Eigen::VectorXd& u0, int max_iter) {

    // min 0.5 * u^T * H * u + f^T * u
    // s.t. lb_vec(i) <= u(i) <= ub_vec(i)

    // Step 1: 无约束最优解 (Cholesky 分解, O(N³) 对 N=25 很快)
    Eigen::VectorXd u = H.ldlt().solve(-f_vec);

    // 投影到逐步 box
    for (int i = 0; i < N; ++i)
        u(i) = std::max(lb_vec(i), std::min(ub_vec(i), u(i)));

    // Step 2: 投影梯度精化 (使用谱范数 = λ_max 计算正确步长)
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(H, Eigen::EigenvaluesOnly);
    double lambda_max = es.eigenvalues().maxCoeff();
    double step = (lambda_max > 1e-12) ? (1.0 / lambda_max) : 1e-6;

    for (int iter = 0; iter < max_iter; ++iter) {
        Eigen::VectorXd grad = H * u + f_vec;
        Eigen::VectorXd u_new = u - step * grad;

        // 投影到逐步 [lb_vec(i), ub_vec(i)]
        for (int i = 0; i < N; ++i)
            u_new(i) = std::max(lb_vec(i), std::min(ub_vec(i), u_new(i)));

        double diff = (u_new - u).norm();
        u = u_new;
        if (diff < 1e-10) break;
    }
    return u;
}

// ============================================================
// MPC 主求解入口
// 使用完整 Np 步决策变量 (近端ZOH + 远端FOH)
// ============================================================
MPCResult LateralMPCController::solve(
    const Vec4& xi_current,
    const std::vector<double>& vx_profile,
    const std::vector<double>& ax_profile,
    const std::vector<double>& ey_max_arr,
    const std::vector<double>& ey_min_arr,
    const std::vector<double>& ey_ref) {

    int N = cp.Np;

    // 构建QP (变步长 ZOH+FOH, LTV)
    Eigen::MatrixXd H;
    Eigen::VectorXd f_vec;
    buildDenseQP(xi_current, vx_profile, ey_ref,
                 ey_max_arr, ey_min_arr, H, f_vec);

    // ---- 摩擦圆约束: 根据每步 Fxf/Fzf 动态计算 Fyf 上下界 ----
    // 论文公式(31)-(32): Lx*Fxf + Ly*Fyf <= M (半空间近似摩擦圆)
    Eigen::VectorXd lb_vec(N), ub_vec(N);
    for (int k = 0; k < N; ++k) {
        double ax_k = ax_profile[k];
        double Fxf_k = vp.m * ax_k + vp.FR;   // 前轴纵向力
        double Fzf_k, Fzr_k;
        tire.computeVerticalLoads(ax_k, Fzf_k, Fzr_k);  // 载荷转移

        double Fyf_min_k, Fyf_max_k;
        stability.computeFyfBounds(Fxf_k, Fzf_k, Fyf_min_k, Fyf_max_k);

        lb_vec(k) = Fyf_min_k;
        ub_vec(k) = Fyf_max_k;
    }

    Eigen::VectorXd u0 = Eigen::VectorXd::Constant(N, Fyf_prev);

    // 求解 (使用摩擦圆约束的逐步 box 约束)
    Eigen::VectorXd Fyf_opt = solveQP_ProjectedGradient(
        H, f_vec, lb_vec, ub_vec, N, u0);

    // 预测
    Eigen::MatrixXd xi_pred = predict(xi_current, Fyf_opt, vx_profile);

    // 结果
    MPCResult result;
    result.Fyf_opt.resize(N + 1);
    for (int k = 0; k < N; ++k)
        result.Fyf_opt[k] = Fyf_opt(k);
    result.Fyf_opt[N] = Fyf_opt(N - 1);

    // 转为转角 (使用第一步的最优 Fyf)
    double vx0 = std::max(vx_profile[0], 0.5);
    result.delta_f = tire.FyfToSteering(
        Fyf_opt(0), vx0, xi_current(0), xi_current(1),
        ax_profile[0]);

    Fyf_prev = Fyf_opt(0);

    result.Fyf_first = Fyf_opt(0);
    result.cost = 0.5 * Fyf_opt.dot(H * Fyf_opt) + f_vec.dot(Fyf_opt);
    result.success = true;

    return result;
}
