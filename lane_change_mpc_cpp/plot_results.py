#!/usr/bin/env python3
"""
绘图脚本 - 读取 C++ 仿真输出的 CSV 文件并绘制结果
复现论文: Dynamic Modeling and Control of High-speed Automated Vehicles
         for Lane Change Maneuver (IEEE TIV 2018, Figs. 10-15)

用法:
    python plot_results.py                    # 从 build/ 目录读取CSV
    python plot_results.py path/to/dir        # 指定CSV所在目录
"""

import os
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')  # 非交互后端，确保无 GUI 也能保存
import matplotlib.pyplot as plt

matplotlib.rcParams['font.size'] = 10
matplotlib.rcParams['figure.dpi'] = 150

# 车道参数 (与 C++ params.h 保持一致)
LANE_WIDTH = 3.75
AX_MIN = -3.0
AX_MAX = 2.0


def load_csv(filepath):
    """读取 C++ 输出的 CSV 文件"""
    data = np.genfromtxt(filepath, delimiter=',', names=True)
    return data


def plot_results(data, scenario, output_dir):
    """
    绘制仿真结果 (复现论文 Figs. 10-15)

    8 子图 (4x2):
      左列: 纵向位置, 纵向速度, 纵向加速度, 稳定性包络
      右列: 横向位置+走廊, 横向速度, 轮胎力+转角, 航向角偏差
    """
    time    = data['time']
    vx      = data['vx']
    vy      = data['vy']
    r       = data['r']
    epsi    = data['epsi']
    ey      = data['ey']
    s       = data['s']
    ax      = data['ax']
    delta_f = data['delta_f']
    Fyf     = data['Fyf']
    ey_max  = data['ey_max']
    ey_min  = data['ey_min']
    ey_ref  = data['ey_ref']
    alpha_r = data['alpha_r']
    rss_max = data['rss_max']
    Fxf     = data['Fxf']

    fig, axes = plt.subplots(4, 2, figsize=(14, 16))
    fig.suptitle(f'Scenario {scenario} — Lane Change Simulation Results (C++)',
                 fontsize=14, fontweight='bold')

    # ==================== 左列: 纵向结果 ====================

    # 1) 纵向位置
    ax1 = axes[0, 0]
    ax1.plot(time, s, 'b-', linewidth=1.5, label='Ego Vehicle')
    ax1.set_ylabel('Lon. Position (m)')
    ax1.set_title('Longitudinal Position')
    ax1.legend()
    ax1.grid(True, alpha=0.3)

    # 2) 纵向速度
    ax2 = axes[1, 0]
    ax2.plot(time, vx, 'b-', linewidth=1.5, label='vx')
    ax2.set_ylabel('Lon. Velocity (m/s)')
    ax2.set_title('Longitudinal Velocity')
    ax2.legend()
    ax2.grid(True, alpha=0.3)

    # 3) 纵向加速度
    ax3 = axes[2, 0]
    ax3.plot(time, ax, 'b-', linewidth=1.5, label='ax')
    ax3.axhline(y=AX_MIN, color='r', linestyle='--', alpha=0.5, label='ax bounds')
    ax3.axhline(y=AX_MAX, color='r', linestyle='--', alpha=0.5)
    ax3.set_ylabel('Lon. Acceleration (m/s²)')
    ax3.set_title('Longitudinal Acceleration')
    ax3.legend()
    ax3.grid(True, alpha=0.3)

    # 4) 稳定性包络 (vy-r 相平面)
    ax4 = axes[3, 0]
    ax4.plot(vy, r, 'b-', linewidth=1.5, label='Velocity states')
    # 绘制稳定处理包络矩形
    if len(rss_max) > 0:
        r_max_val = rss_max[0]
        alpha_lim = np.deg2rad(5.0)
        vx_ref = vx[0]
        vy_lim = alpha_lim * vx_ref
        envelope_vy = np.array([-vy_lim, vy_lim, vy_lim, -vy_lim, -vy_lim])
        envelope_r  = np.array([-r_max_val, -r_max_val, r_max_val,
                                 r_max_val, -r_max_val])
        ax4.plot(envelope_vy, envelope_r, 'r--', linewidth=1.5,
                 label='Stable handling envelope')
    ax4.set_xlabel('Lateral Velocity vy (m/s)')
    ax4.set_ylabel('Yaw Rate r (rad/s)')
    ax4.set_title('Stable Handling Envelope')
    ax4.legend()
    ax4.grid(True, alpha=0.3)

    # ==================== 右列: 横向结果 ====================

    # 5) 横向位置 + 安全走廊
    ax5 = axes[0, 1]
    ax5.plot(time, ey, 'b-', linewidth=1.5, label='Planned traj.')
    ax5.plot(time, ey_ref, 'k:', linewidth=1.0, alpha=0.6, label='Reference')
    ax5.plot(time, ey_max, 'r--', linewidth=1.0, label='ey_max')
    ax5.plot(time, ey_min, 'g--', linewidth=1.0, label='ey_min')
    ax5.axhline(y=LANE_WIDTH, color='gray', linestyle=':',
                alpha=0.5, label='Target lane center')
    ax5.set_ylabel('Lat. Position (m)')
    ax5.set_title('Lateral Position & Safety Corridor')
    ax5.legend(fontsize=8)
    ax5.grid(True, alpha=0.3)

    # 6) 横向速度
    ax6 = axes[1, 1]
    ax6.plot(time, vy, 'b-', linewidth=1.5, label='vy')
    ax6.set_ylabel('Lat. Velocity (m/s)')
    ax6.set_title('Lateral Velocity')
    ax6.legend()
    ax6.grid(True, alpha=0.3)

    # 7) 前轮横向力 + 转向角 (双轴)
    ax7 = axes[2, 1]
    ax7_twin = ax7.twinx()
    l1 = ax7.plot(time, Fyf, 'b-', linewidth=1.5, label='Optimal Fyf')
    l2 = ax7_twin.plot(time, np.rad2deg(delta_f), 'r-',
                        linewidth=1.5, label='Steering angle')
    ax7.set_ylabel('Lat. Tire Force (N)', color='b')
    ax7_twin.set_ylabel('Steering Angle (deg)', color='r')
    ax7.set_title('Lateral Tire Force & Steering Angle')
    lines = l1 + l2
    labels = [l.get_label() for l in lines]
    ax7.legend(lines, labels, fontsize=8)
    ax7.grid(True, alpha=0.3)

    # 8) 航向角偏差
    ax8 = axes[3, 1]
    ax8.plot(time, np.rad2deg(epsi), 'b-', linewidth=1.5, label='eψ')
    ax8.set_xlabel('Time (s)')
    ax8.set_ylabel('Heading Error (deg)')
    ax8.set_title('Heading Angle Error')
    ax8.legend()
    ax8.grid(True, alpha=0.3)

    # x 轴标签
    for ax_obj in [axes[3, 0], axes[3, 1]]:
        ax_obj.set_xlabel('Time (s)')

    plt.tight_layout()
    out_path = os.path.join(output_dir, f'scenario_{scenario}_results.png')
    plt.savefig(out_path, dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(f"  详细结果图已保存: {out_path}")


def plot_overview(data, scenario, output_dir):
    """
    绘制换道过程俯视图 (Bird's Eye View)
    """
    s  = data['s']
    ey = data['ey']

    fig, ax = plt.subplots(1, 1, figsize=(14, 4))

    # 车道线
    for lane_y in [-LANE_WIDTH / 2, LANE_WIDTH / 2, LANE_WIDTH * 3 / 2]:
        ax.axhline(y=lane_y, color='gray', linestyle='--', linewidth=1)
    # 道路边界
    ax.axhline(y=-LANE_WIDTH / 2, color='k', linewidth=2)
    ax.axhline(y=LANE_WIDTH * 3 / 2, color='k', linewidth=2)

    # 车道中心标注
    ax.axhline(y=0, color='lightblue', linestyle=':', alpha=0.5)
    ax.axhline(y=LANE_WIDTH, color='lightblue', linestyle=':', alpha=0.5)

    # 自车轨迹
    ax.plot(s, ey, 'b-', linewidth=2, label='Ego Vehicle')
    ax.plot(s[0], ey[0], 'go', markersize=10, label='Start')
    ax.plot(s[-1], ey[-1], 'rs', markersize=10, label='End')

    ax.set_xlabel('Longitudinal Position (m)')
    ax.set_ylabel('Lateral Position (m)')
    ax.set_title(f"Scenario {scenario} — Lane Change Overview (Bird's Eye View, C++)")
    ax.legend()
    ax.grid(True, alpha=0.3)
    ax.set_aspect('equal')

    plt.tight_layout()
    out_path = os.path.join(output_dir, f'scenario_{scenario}_overview.png')
    plt.savefig(out_path, dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(f"  俯视图已保存: {out_path}")


def plot_tire_forces(data, scenario, output_dir):
    """
    额外图: 轮胎力 & 后轮侧偏角 时间历程
    """
    time    = data['time']
    Fyf     = data['Fyf']
    Fxf     = data['Fxf']
    alpha_r = data['alpha_r']
    rss_max = data['rss_max']

    fig, axes = plt.subplots(2, 1, figsize=(12, 8))
    fig.suptitle(f'Scenario {scenario} — Tire Forces & Stability (C++)',
                 fontsize=13, fontweight='bold')

    # 轮胎力
    ax1 = axes[0]
    ax1.plot(time, Fyf, 'b-', linewidth=1.5, label='Fyf (lateral)')
    ax1.plot(time, Fxf, 'r-', linewidth=1.5, label='Fxf (longitudinal)')
    ax1.set_ylabel('Force (N)')
    ax1.set_title('Front Tire Forces')
    ax1.legend()
    ax1.grid(True, alpha=0.3)

    # 后轮侧偏角 + 限值
    ax2 = axes[1]
    alpha_r_lim = np.deg2rad(5.0)
    ax2.plot(time, np.rad2deg(alpha_r), 'b-', linewidth=1.5,
             label='αr (rear slip angle)')
    ax2.axhline(y=5.0, color='r', linestyle='--', alpha=0.5,
                label='αr limit (±5°)')
    ax2.axhline(y=-5.0, color='r', linestyle='--', alpha=0.5)
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Rear Slip Angle (deg)')
    ax2.set_title('Rear Tire Slip Angle')
    ax2.legend()
    ax2.grid(True, alpha=0.3)

    plt.tight_layout()
    out_path = os.path.join(output_dir, f'scenario_{scenario}_tire_forces.png')
    plt.savefig(out_path, dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(f"  轮胎力图已保存: {out_path}")


def main():
    # 确定 CSV 所在目录
    if len(sys.argv) > 1:
        data_dir = sys.argv[1]
    else:
        # 默认在 build/ 目录下
        script_dir = os.path.dirname(os.path.abspath(__file__))
        data_dir = os.path.join(script_dir, 'build')

    if not os.path.isdir(data_dir):
        print(f"错误: 目录不存在 - {data_dir}")
        sys.exit(1)

    output_dir = data_dir  # 图片也保存在同一目录

    print("=" * 60)
    print("C++ 仿真结果绘图脚本")
    print("=" * 60)

    for scenario in [1, 2]:
        csv_path = os.path.join(data_dir, f'scenario_{scenario}_data.csv')
        if not os.path.isfile(csv_path):
            print(f"\n场景 {scenario}: CSV 文件不存在，跳过 ({csv_path})")
            continue

        print(f"\n场景 {scenario}: 读取 {csv_path}")
        data = load_csv(csv_path)
        print(f"  数据点数: {len(data)}")

        plot_results(data, scenario, output_dir)
        plot_overview(data, scenario, output_dir)
        plot_tire_forces(data, scenario, output_dir)

    print("\n" + "=" * 60)
    print("所有绘图完成!")
    print("=" * 60)


if __name__ == '__main__':
    main()

