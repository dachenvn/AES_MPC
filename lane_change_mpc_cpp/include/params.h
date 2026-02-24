#pragma once
/**
 * 论文参数配置
 * Dynamic Modeling and Control of High-speed Automated Vehicles
 * for Lane Change Maneuver (IEEE TIV 2018)
 */

#include <cmath>

// ==================== 车辆物理参数 ====================
struct VehicleParams {
    double m       = 1500.0;    // 车辆质量 (kg)
    double Iz      = 2500.0;    // 绕垂直轴的转动惯量 (kg·m^2)
    double lf      = 1.2;      // 质心到前轴距离 (m)
    double lr      = 1.6;      // 质心到后轴距离 (m)
    double h       = 0.5;      // 质心高度 (m)
    double g       = 9.81;     // 重力加速度 (m/s^2)
    double mu      = 0.9;      // 最大轮胎/路面摩擦系数
    double C_alpha_f = 80000.0; // 前轮胎侧偏刚度 (N/rad)
    double C_alpha_r = 80000.0; // 后轮胎侧偏刚度 (N/rad)
    double FR      = 200.0;    // 耗散力 (N)

    double L() const { return lf + lr; }
};

// ==================== 控制器参数 (Table III) ====================
struct ControllerParams {
    int    Np       = 25;       // 预测步数
    int    Ns       = 10;       // 短/长时间步分界点
    double Ts_MPC   = 0.05;    // MPC执行周期 (s)
    double t_short  = 0.05;    // 短时间步长 (s)
    double t_long   = 0.5;     // 长时间步长 (s)
    double tp       = 8.0;     // 固定预测时域 (s)

    double alpha_r_lim = 5.0 * M_PI / 180.0; // 后轮胎线性区域边界 (rad)

    // 权重归一化
    double dFyf_max  = 10000.0;
    double ey_max_w  = 3.0;
    double epsi_max  = 0.15;
    double r_max     = 1.0;
    double vy_max_ratio = 0.17;

    // 权重优先级
    double We  = 500.0;
    double Wr  = 50.0;
    double Wvy = 50.0;
    double Qey = 1.0;
    double Qepsi = 1.0;
    double R_max = 5.0;

    int    n_halfspace = 12;
    double upsilon_max = 5000.0;
};

// ==================== 换道过程参数 (Table II) ====================
struct LaneChangeParams {
    double vx_min   = 0.0;
    double vx_max   = 30.0;
    double ax_min   = -3.0;
    double ax_max   = 2.0;
    double tau_min  = 0.5;
    double tau_max  = 2.0;
    double epsilon  = 3.0;      // 最小安全距离 (m)
    double t_lat    = 3.0;      // 横向段保守持续时间 (s)
    int    n_lat    = 6;        // 横向段离散时间步数
    double lane_width = 3.75;   // 车道宽度 (m)
    double ds       = 0.3;      // 舒适距离 (m)
    double vehicle_width  = 1.8;
    double vehicle_length = 4.5;
    double ay_max   = 3.0;
    int    n_max    = 40;
    double ax_resolution = 0.01;
};

// ==================== 仿真参数 ====================
struct SimParams {
    double dt      = 0.01;
    double t_total = 10.0;
    double tau     = 1.0;
};

