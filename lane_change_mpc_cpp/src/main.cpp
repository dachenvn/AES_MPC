/**
 * 主程序入口
 * 复现论文: Dynamic Modeling and Control of High-speed Automated Vehicles
 *          for Lane Change Maneuver
 * 作者: Kai Liu, Jianwei Gong, Arda Kurt, Huiyan Chen, Umit Ozguner
 * 来源: IEEE Transactions on Intelligent Vehicles, 2018
 *
 * 输出CSV文件, 可用 plot_results.py 绘图
 */

#include "simulation.h"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <string>
#include <cmath>

static void saveHistoryCSV(const SimHistory& history, int scenario) {
    std::string filename = "scenario_" + std::to_string(scenario) + "_data.csv";
    std::ofstream fout(filename);
    if (!fout.is_open()) {
        std::cerr << "无法打开文件: " << filename << std::endl;
        return;
    }

    fout << std::fixed << std::setprecision(8);
    fout << "time,vx,vy,r,epsi,ey,s,ax,delta_f,Fyf,ey_max,ey_min,ey_ref,alpha_r,rss_max,Fxf\n";

    size_t N = history.time.size();
    for (size_t i = 0; i < N; ++i) {
        const Vec6& st = history.state[i];
        fout << history.time[i] << ","
             << st(0) << "," << st(1) << "," << st(2) << ","
             << st(3) << "," << st(4) << "," << st(5) << ","
             << history.ax[i] << ","
             << history.delta_f[i] << ","
             << history.Fyf[i] << ","
             << history.ey_max[i] << ","
             << history.ey_min[i] << ","
             << history.ey_ref[i] << ","
             << history.alpha_r[i] << ","
             << history.rss_max[i] << ","
             << history.Fxf[i] << "\n";
    }

    fout.close();
    std::cout << "结果已保存到 " << filename << std::endl;
}

int main() {
    std::cout << std::string(60, '=') << std::endl;
    std::cout << "论文复现: Dynamic Modeling and Control of High-speed" << std::endl;
    std::cout << "         Automated Vehicles for Lane Change Maneuver" << std::endl;
    std::cout << "作者: Kai Liu et al., IEEE TIV 2018" << std::endl;
    std::cout << std::string(60, '=') << std::endl;

    // ---- 场景 1 ----
    std::cout << "\n>>> 运行场景 1 (所有车辆 15 m/s, 需要减速换道)..." << std::endl;
    LaneChangeSimulation sim1(1);
    SimHistory history1 = sim1.run();
    if (history1.success)
        saveHistoryCSV(history1, 1);

    // ---- 场景 2 ----
    std::cout << "\n>>> 运行场景 2 (E=15m/s, S2,S4=25m/s, 需要加速换道)..." << std::endl;
    LaneChangeSimulation sim2(2);
    SimHistory history2 = sim2.run();
    if (history2.success)
        saveHistoryCSV(history2, 2);

    std::cout << "\n所有场景完成。" << std::endl;
    return 0;
}

