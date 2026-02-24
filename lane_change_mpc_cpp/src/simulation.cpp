#include "simulation.h"
#include <iostream>
#include <algorithm>
#include <cmath>

LaneChangeSimulation::LaneChangeSimulation(int sc)
    : model(vp), tire(vp), planner(vp, cp, lcp, sp),
      mpc(vp, cp, lcp), discretizer(vp, cp), stability(vp, cp),
      scenario(sc), ego_vx0(0), ego_s0(0) {
    setupScenario(sc);
}

void LaneChangeSimulation::setupScenario(int sc) {
    scenario = sc;
    vehicles.clear();
    if (sc == 1) {
        // 场景1: 需要减速换道
        // ego 距 S2(目标车道前车) 仅15m, 安全裕度=18m, 间距不足
        // 必须先减速让 S2 拉开距离, 再进行横向换道
        double v_all = 15.0;
        ego_vx0 = v_all;
        ego_s0 = 0.0;
        vehicles["S1"] = SurroundingVehicle(80.0, v_all, "S1");
        vehicles["S2"] = SurroundingVehicle(15.0, v_all, "S2");   // 目标车道前车, 紧邻
        vehicles["S3"] = SurroundingVehicle(-60.0, v_all, "S3");
        vehicles["S4"] = SurroundingVehicle(-40.0, v_all, "S4");  // 目标车道后车
    } else if (sc == 2) {
        // 场景2: 需要加速换道
        // S2(目标车道前车) 在25m处以25m/s行驶, ego初始太近
        // 必须先加速缩小速差, 再进行横向换道
        double v_ego = 15.0, v_target = 25.0;
        ego_vx0 = v_ego;
        ego_s0 = 0.0;
        vehicles["S1"] = SurroundingVehicle(80.0, v_ego, "S1");
        vehicles["S2"] = SurroundingVehicle(25.0, v_target, "S2");  // 目标车道前车, 近距离高速
        vehicles["S3"] = SurroundingVehicle(-60.0, v_ego, "S3");
        vehicles["S4"] = SurroundingVehicle(-80.0, v_target, "S4"); // 目标车道后车, 高速追赶
    }
}

std::vector<double> LaneChangeSimulation::generateReferenceTrajectory(
    double t_current, double t_lon_end, double t_lat_end) const {

    auto predTimes = discretizer.getPredictionTimes();
    std::vector<double> ey_ref(cp.Np + 1, 0.0);

    for (int k = 0; k <= cp.Np; ++k) {
        double t = t_current + predTimes[k];
        if (t <= t_lon_end) {
            ey_ref[k] = 0.0;
        } else if (t <= t_lat_end) {
            double progress = (t - t_lon_end) / std::max(t_lat_end - t_lon_end, 0.1);
            ey_ref[k] = lcp.lane_width * 0.5 * (1.0 - std::cos(M_PI * progress));
        } else {
            ey_ref[k] = lcp.lane_width;
        }
    }
    return ey_ref;
}

void LaneChangeSimulation::generateCorridor(
    double t_current, double t_lon_end, double t_lat_end,
    std::vector<double>& ey_max_arr, std::vector<double>& ey_min_arr) const {

    auto predTimes = discretizer.getPredictionTimes();
    double half_lane = lcp.lane_width / 2.0;
    double ds = lcp.ds;

    ey_max_arr.resize(cp.Np + 1);
    ey_min_arr.resize(cp.Np + 1);

    for (int k = 0; k <= cp.Np; ++k) {
        double t = t_current + predTimes[k];
        if (t <= t_lon_end) {
            ey_max_arr[k] = half_lane - ds;
            ey_min_arr[k] = -(half_lane - ds);
        } else if (t <= t_lat_end) {
            double progress = (t - t_lon_end) / std::max(t_lat_end - t_lon_end, 0.1);
            double center = lcp.lane_width * 0.5 * (1.0 - std::cos(M_PI * progress));
            ey_max_arr[k] = center + half_lane - ds;
            ey_min_arr[k] = center - half_lane + ds;
        } else {
            ey_max_arr[k] = lcp.lane_width + half_lane - ds;
            ey_min_arr[k] = lcp.lane_width - half_lane + ds;
        }
    }
}

SimHistory LaneChangeSimulation::run() {
    SimHistory history;

    // 初始状态: [vx, vy, r, epsi, ey, s]
    Vec6 state;
    state << ego_vx0, 0.0, 0.0, 0.0, 0.0, ego_s0;

    // ---- Step 1: 纵向规划 ----
    std::cout << std::string(60, '=') << std::endl;
    std::cout << "场景 " << scenario << ": 纵向轨迹规划..." << std::endl;

    auto lonResult = planner.planLongitudinalTrajectory(  //纵向运动规划
        ego_s0, ego_vx0, vehicles);

    if (!lonResult.success) {
        std::cout << "纵向规划失败! 换道被中止。" << std::endl;
        history.success = false;
        return history;
    }

    std::cout << "  最优加速度: " << lonResult.best_ax << " m/s²" << std::endl;
    std::cout << "  纵向段结束步: Nlon = " << lonResult.best_Nlon << std::endl;

    auto predTimes = discretizer.getPredictionTimes();
    double t_lon_end = (lonResult.best_Nlon < (int)predTimes.size())
                       ? predTimes[lonResult.best_Nlon] : 0.0;
    double t_lat_duration = lcp.t_lat;
    double t_lat_end = t_lon_end + t_lat_duration;
    std::cout << "  纵向段结束时间: " << t_lon_end << "s" << std::endl;
    std::cout << "  横向段结束时间: " << t_lat_end << "s" << std::endl;

    // ---- Step 2: 闭环MPC仿真 ----
    std::cout << "场景 " << scenario << ": 开始闭环MPC仿真..." << std::endl;
    int n_steps = static_cast<int>(sp.t_total / cp.Ts_MPC);
    int mpc_interval = std::max(static_cast<int>(cp.Ts_MPC / sp.dt), 1);

    double ax_current = lonResult.best_ax;
    auto timeSteps = discretizer.getPredictionTimeSteps();

    for (int step = 0; step < n_steps; ++step) {
        double t = step * cp.Ts_MPC;

        history.time.push_back(t);
        history.state.push_back(state);
        history.ax.push_back(ax_current);

        // 横向状态
        Vec4 xi_current;
        xi_current << state(1), state(2), state(3), state(4);
        double vx_current = state(0);

        // 参考和走廊
        auto ey_ref = generateReferenceTrajectory(t, t_lon_end, t_lat_end);
        std::vector<double> ey_max_arr, ey_min_arr;
        generateCorridor(t, t_lon_end, t_lat_end, ey_max_arr, ey_min_arr);

        history.ey_ref.push_back(ey_ref[0]);
        history.ey_max.push_back(ey_max_arr[0]);
        history.ey_min.push_back(ey_min_arr[0]);

        // 速度剖面
        std::vector<double> vx_profile(cp.Np + 1, vx_current);
        std::vector<double> ax_profile(cp.Np, ax_current);
        for (int k = 0; k < cp.Np; ++k) {
            vx_profile[k + 1] = vx_profile[k] + ax_current * timeSteps[k];
            vx_profile[k + 1] = std::max(0.5,
                std::min(vx_profile[k + 1], lcp.vx_max));
        }

        // MPC求解
        double delta_f_val = 0.0;
        double Fyf_val = 0.0;
        try {
            auto mpcRes = mpc.solve(xi_current, vx_profile, ax_profile,
                                     ey_max_arr, ey_min_arr, ey_ref);
            delta_f_val = mpcRes.delta_f;
            Fyf_val = mpcRes.Fyf_first;
        } catch (...) {
            if (step < 3)
                std::cout << "  MPC异常 (t=" << t << "s)" << std::endl;
        }

        // 限制转角
        double max_steer = 30.0 * M_PI / 180.0;
        delta_f_val = std::max(-max_steer, std::min(max_steer, delta_f_val));

        history.delta_f.push_back(delta_f_val);
        history.Fyf.push_back(Fyf_val);

        // 稳定性检查
        auto stab = stability.checkStability(xi_current, vx_current);
        history.alpha_r.push_back(stab.alpha_r);
        history.rss_max.push_back(stab.rss_max);
        history.Fxf.push_back(vp.m * ax_current + vp.FR);

        // 动力学积分
        for (int sub = 0; sub < mpc_interval; ++sub) {
            state = model.simulateStep(state, ax_current, delta_f_val, sp.dt);
        }
        state(0) = std::max(0.5, std::min(state(0), lcp.vx_max));
    }

    history.success = true;
    std::cout << "场景 " << scenario << ": 仿真完成!" << std::endl;
    std::cout << "  最终侧向位置: " << state(4) << " m" << std::endl;
    std::cout << "  目标车道中心: " << lcp.lane_width << " m" << std::endl;
    std::cout << std::string(60, '=') << std::endl;

    return history;
}

