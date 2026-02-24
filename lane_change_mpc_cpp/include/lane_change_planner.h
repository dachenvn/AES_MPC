#pragma once
/**
 * 换道过程模型与纵向规划模块
 * 论文公式(20)-(25), Fig. 4-6
 */

#include "params.h"
#include "discretization.h"
#include <vector>
#include <string>
#include <map>
#include <cmath>
#include <limits>

enum class LaneChangeState {
    LANE_KEEPING_CURRENT = 0,
    LONGITUDINAL_SEGMENT = 1,
    LATERAL_SEGMENT      = 2,
    LANE_KEEPING_TARGET  = 3,
    SUSPENDED            = 4
};

struct SurroundingVehicle {
    double s0;    // 初始纵向位置
    double vx;    // 纵向速度(恒速)
    std::string id;

    SurroundingVehicle() : s0(0), vx(0) {}
    SurroundingVehicle(double s0_, double vx_, const std::string& id_)
        : s0(s0_), vx(vx_), id(id_) {}

    double predictPosition(double t) const { return s0 + vx * t; }
};

struct LongitudinalPlanResult {
    double best_ax   = 0.0;
    int    best_Nlon = -1;
    std::vector<double> s_traj;
    std::vector<double> vx_traj;
    bool   success = false;
};

class LaneChangePlanner {
public:
    VehicleParams vp;
    ControllerParams cp;
    LaneChangeParams lcp;
    SimParams sp;
    VariableTimeStepDiscretizer discretizer;
    LaneChangeState fsmState;

    LaneChangePlanner(const VehicleParams& veh = VehicleParams(),
                       const ControllerParams& ctrl = ControllerParams(),
                       const LaneChangeParams& lc = LaneChangeParams(),
                       const SimParams& sim = SimParams())
        : vp(veh), cp(ctrl), lcp(lc), sp(sim),
          discretizer(veh, ctrl),
          fsmState(LaneChangeState::LANE_KEEPING_CURRENT) {}

    // 安全间距 - 公式(24)
    double computeSafetyMargin(double v_sj) const;

    // 纵向安全走廊 - 公式(21)-(23)
    void computeLongitudinalSafetyCorridor(
        double ego_s0, double ego_vx0,
        const std::map<std::string, SurroundingVehicle>& vehicles,
        int Nlon, const std::vector<double>& predTimes,
        std::vector<double>& s_max, std::vector<double>& s_min) const;

    // 纵向轨迹规划 - Fig. 6
    LongitudinalPlanResult planLongitudinalTrajectory(
        double ego_s0, double ego_vx0,
        const std::map<std::string, SurroundingVehicle>& vehicles);

    // 横向安全走廊 - Fig. 7
    void computeLateralSafetyCorridor(
        const std::vector<double>& s_traj, int Nlon,
        const std::map<std::string, SurroundingVehicle>& vehicles,
        const std::vector<double>& predTimes,
        std::vector<double>& ey_max, std::vector<double>& ey_min) const;
};

