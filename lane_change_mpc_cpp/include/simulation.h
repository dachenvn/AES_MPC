#pragma once
/**
 * 换道仿真引擎
 * 论文 Section IV
 */

#include "params.h"
#include "vehicle_model.h"
#include "tire_model.h"
#include "discretization.h"
#include "lane_change_planner.h"
#include "lateral_mpc.h"
#include "constraints.h"
#include <vector>
#include <string>
#include <map>

struct SimHistory {
    std::vector<double> time;
    std::vector<Vec6>   state;
    std::vector<double> ax;
    std::vector<double> delta_f;
    std::vector<double> Fyf;
    std::vector<double> ey_max;
    std::vector<double> ey_min;
    std::vector<double> ey_ref;
    std::vector<double> alpha_r;
    std::vector<double> rss_max;
    std::vector<double> Fxf;
    bool success = false;
};

class LaneChangeSimulation {
public:
    VehicleParams vp;
    ControllerParams cp;
    LaneChangeParams lcp;
    SimParams sp;

    SingleTrackModel model;
    BrushTireModel tire;
    LaneChangePlanner planner;
    LateralMPCController mpc;
    VariableTimeStepDiscretizer discretizer;
    StabilityConstraints stability;

    int scenario;
    std::map<std::string, SurroundingVehicle> vehicles;
    double ego_vx0;
    double ego_s0;

    explicit LaneChangeSimulation(int scenario = 1);

    void setupScenario(int sc);

    std::vector<double> generateReferenceTrajectory(
        double t_current, double t_lon_end, double t_lat_end) const;

    void generateCorridor(double t_current, double t_lon_end, double t_lat_end,
                           std::vector<double>& ey_max_arr,
                           std::vector<double>& ey_min_arr) const;

    SimHistory run();
};

