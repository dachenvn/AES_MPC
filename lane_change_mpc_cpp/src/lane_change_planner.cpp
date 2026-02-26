#include "lane_change_planner.h"
#include <algorithm>
#include <iostream>

double LaneChangePlanner::computeSafetyMargin(double v_sj) const {
    return v_sj * sp.tau + lcp.epsilon;
}

void LaneChangePlanner::computeLongitudinalSafetyCorridor(
    double /*ego_s0*/, double /*ego_vx0*/,
    const std::map<std::string, SurroundingVehicle>& vehicles,
    int Nlon, const std::vector<double>& predTimes,
    std::vector<double>& s_max, std::vector<double>& s_min) const {

    int Np = cp.Np;

    // 根据 t_lat 和变步长结构动态计算横向段结束步索引
    // 而不是使用固定的 n_lat (它忽略了 ZOH/FOH 步长差异)
    double t_lat_end_abs = predTimes[Nlon] + lcp.t_lat;
    int Nlat = Nlon;
    for (int k = Nlon; k <= Np; ++k) {
        if (predTimes[k] <= t_lat_end_abs)
            Nlat = k;
        else
            break;
    }
    Nlat = std::min(Nlat, Np);

    s_max.assign(Np + 1, std::numeric_limits<double>::infinity());
    s_min.assign(Np + 1, -std::numeric_limits<double>::infinity());

    for (int k = 0; k <= Np; ++k) {
        double t_k = predTimes[k];

        if (k <= Nlon) {
            // 纵向段 - 公式(21)
            auto it1 = vehicles.find("S1");
            if (it1 != vehicles.end()) {
                double sS1 = it1->second.predictPosition(t_k);
                double sm1 = computeSafetyMargin(it1->second.vx);
                s_max[k] = sS1 - sm1;
            }
            auto it3 = vehicles.find("S3");
            if (it3 != vehicles.end()) {
                double sS3 = it3->second.predictPosition(t_k);
                double sm3 = computeSafetyMargin(it3->second.vx);
                s_min[k] = sS3 + sm3;
            }
        } else if (k <= Nlat) {
            // 横向段 - 公式(22)
            double smax_val = std::numeric_limits<double>::infinity();
            double smin_val = -std::numeric_limits<double>::infinity();

            auto it1 = vehicles.find("S1");
            if (it1 != vehicles.end()) {
                double sS1 = it1->second.predictPosition(t_k);
                double sm1 = computeSafetyMargin(it1->second.vx);
                smax_val = std::min(smax_val, sS1 - sm1);
            }
            auto it2 = vehicles.find("S2");
            if (it2 != vehicles.end()) {
                double sS2 = it2->second.predictPosition(t_k);
                double sm2 = computeSafetyMargin(it2->second.vx);
                smax_val = std::min(smax_val, sS2 - sm2);
            }
            auto it3 = vehicles.find("S3");
            if (it3 != vehicles.end()) {
                double sS3 = it3->second.predictPosition(t_k);
                double sm3 = computeSafetyMargin(it3->second.vx);
                smin_val = std::max(smin_val, sS3 + sm3);
            }
            auto it4 = vehicles.find("S4");
            if (it4 != vehicles.end()) {
                double sS4 = it4->second.predictPosition(t_k);
                double sm4 = computeSafetyMargin(it4->second.vx);
                smin_val = std::max(smin_val, sS4 + sm4);
            }
            s_max[k] = smax_val;
            s_min[k] = smin_val;
        } else {
            // 保持段 - 公式(23)
            auto it2 = vehicles.find("S2");
            if (it2 != vehicles.end()) {
                double sS2 = it2->second.predictPosition(t_k);
                double sm2 = computeSafetyMargin(it2->second.vx);
                s_max[k] = sS2 - sm2;
            }
            auto it4 = vehicles.find("S4");
            if (it4 != vehicles.end()) {
                double sS4 = it4->second.predictPosition(t_k);
                double sm4 = computeSafetyMargin(it4->second.vx);
                s_min[k] = sS4 + sm4;
            }
        }
    }
}

LongitudinalPlanResult LaneChangePlanner::planLongitudinalTrajectory(
    double ego_s0, double ego_vx0,
    const std::map<std::string, SurroundingVehicle>& vehicles) {

    auto predTimes = discretizer.getPredictionTimes();      //预测时间序列
    auto timeSteps = discretizer.getPredictionTimeSteps();      //预测时间步长序列
    int Np = cp.Np;      //预测时域离散时间步数，轨迹点 - 1

    // 生成可达轨迹集合
    int n_samples = static_cast<int>(1.0 / lcp.ax_resolution) + 1;      //加速度分辨率,采样的加速度数量
    double ax_lo = lcp.ax_min, ax_hi = lcp.ax_max;      //加速度上下限

    // 定义轨迹结构体：加速度+位移序列+速度序列
    struct ReachTraj {
        double ax;
        std::vector<double> s;
        std::vector<double> vx;
    };

    std::vector<ReachTraj> RT;  //可达轨迹集合
    for (int i = 0; i < n_samples; ++i) {
        //当前采样的加速度值 ax
        double ax = ax_lo + (ax_hi - ax_lo) * i / std::max(n_samples - 1, 1);
        ReachTraj rt;
        rt.ax = ax;
        rt.s.resize(Np + 1);
        rt.vx.resize(Np + 1);
        rt.s[0] = ego_s0;
        rt.vx[0] = ego_vx0;

        bool feasible = true;
        for (int k = 0; k < Np; ++k) {
            double dt = timeSteps[k];
            double vx_next = rt.vx[k] + ax * dt;
            if (vx_next < lcp.vx_min || vx_next > lcp.vx_max) {
                feasible = false;
                break;
            }
            double s_next = rt.s[k] + rt.vx[k] * dt + 0.5 * ax * dt * dt;
            rt.vx[k + 1] = vx_next;
            rt.s[k + 1] = s_next;
        }
        if (feasible) RT.push_back(rt);
    }

    LongitudinalPlanResult result;

    // Fig. 6 算法: 从最小 Nlon 开始遍历, 找到第一个可行的即停止
    // (优先最早开始换道, 在该 Nlon 下选择最小 |ax|)
    for (int Nlon = 0; Nlon <= Np; ++Nlon) {
        // 检查 Nlon 是否留足横向段空间
        double t_nlon = predTimes[Nlon];
        if (t_nlon + lcp.t_lat > predTimes[Np])
            break;  // 剩余预测时域不足以完成横向换道

        std::vector<double> s_max_vec, s_min_vec;
        computeLongitudinalSafetyCorridor(
            ego_s0, ego_vx0, vehicles, Nlon, predTimes, s_max_vec, s_min_vec);

        // 搜索当前 Nlon 下的可行轨迹, 选最小 |ax|
        double best_local_ax = 0.0;
        bool found_local = false;
        std::vector<double> best_s, best_vx;

        for (auto& rt : RT) {
            bool ok = true;
            if (rt.ax < ax_lo || rt.ax > ax_hi) { ok = false; }
            for (int k = 0; k <= Np && ok; ++k) {
                if (rt.s[k] > s_max_vec[k] || rt.s[k] < s_min_vec[k])
                    ok = false;
                if (rt.vx[k] < lcp.vx_min || rt.vx[k] > lcp.vx_max)
                    ok = false;
            }
            if (ok) {
                if (!found_local || std::abs(rt.ax) < std::abs(best_local_ax)) {
                    best_local_ax = rt.ax;
                    best_s = rt.s;
                    best_vx = rt.vx;
                    found_local = true;
                }
            }
        }

        // 找到第一个可行 Nlon 即选定 (Fig. 6: 优先最早换道)
        if (found_local) {
            result.best_ax = best_local_ax;
            result.best_Nlon = Nlon;
            result.s_traj = best_s;
            result.vx_traj = best_vx;
            break;
        }
    }

    result.success = (result.best_Nlon >= 0);
    fsmState = result.success ? LaneChangeState::LONGITUDINAL_SEGMENT
                              : LaneChangeState::SUSPENDED;
    return result;
}

void LaneChangePlanner::computeLateralSafetyCorridor(
    const std::vector<double>& /*s_traj*/, int Nlon,
    const std::map<std::string, SurroundingVehicle>& /*vehicles*/,
    const std::vector<double>& predTimes,
    std::vector<double>& ey_max, std::vector<double>& ey_min) const {

    int Np = cp.Np;

    // 根据 t_lat 和变步长结构动态计算横向段结束步索引
    double t_lat_end_abs = predTimes[Nlon] + lcp.t_lat;
    int Nlat_star = Nlon;
    for (int k = Nlon; k <= Np; ++k) {
        if (predTimes[k] <= t_lat_end_abs)
            Nlat_star = k;
        else
            break;
    }
    Nlat_star = std::min(Nlat_star, Np);

    double half_lane = lcp.lane_width / 2.0;
    double ds = lcp.ds;

    ey_max.resize(Np + 1);
    ey_min.resize(Np + 1);

    for (int k = 0; k <= Np; ++k) {
        if (k <= Nlon) {
            ey_max[k] = half_lane - ds;
            ey_min[k] = -(half_lane - ds);
        } else if (k <= Nlat_star) {
            double progress = static_cast<double>(k - Nlon)
                              / std::max(Nlat_star - Nlon, 1);
            ey_max[k] = half_lane - ds + progress * lcp.lane_width;
            ey_min[k] = -(half_lane - ds) + progress * lcp.lane_width;
        } else {
            ey_max[k] = lcp.lane_width + half_lane - ds;
            ey_min[k] = lcp.lane_width - half_lane + ds;
        }
    }
}

