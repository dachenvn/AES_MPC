# 高速自动驾驶车辆换道动态建模与控制 — C++ 实现

> 论文复现: *Dynamic Modeling and Control of High-speed Automated Vehicles for Lane Change Maneuver*
> 作者: Kai Liu, Jianwei Gong, Arda Kurt, Huiyan Chen, Umit Ozguner
> 来源: IEEE Transactions on Intelligent Vehicles, 2018

---

## 1. 环境依赖

| 依赖 | 版本要求 | 用途 |
|------|---------|------|
| **g++** | ≥ 9.0 | C++ 编译器 (需支持 C++14) |
| **CMake** | ≥ 3.10 | 构建系统 |
| **Eigen3** | ≥ 3.3 | 线性代数库 |
| **Python 3** | ≥ 3.6 | 绘图脚本 |
| **numpy** | — | CSV 数据读取 |
| **matplotlib** | — | 结果可视化 |

### 安装依赖 (Ubuntu)

```bash
# C++ 编译工具链
sudo apt install build-essential cmake

# Eigen3 线性代数库
sudo apt install libeigen3-dev

# Python 绘图依赖
pip install numpy matplotlib
```

---

## 2. 项目结构

```
lane_change_mpc_cpp/
├── CMakeLists.txt              # CMake 构建配置
├── README.md                   # 本文档
├── plot_results.py             # Python 绘图脚本
├── include/                    # 头文件
│   ├── params.h                # 车辆/控制器/换道/仿真参数
│   ├── tire_model.h            # 修正 Brush 轮胎模型
│   ├── vehicle_model.h         # 单轨车辆动力学模型
│   ├── matrix_exp.h            # 矩阵指数 (Padé 近似)
│   ├── discretization.h        # 变时间步离散化 (ZOH/FOH)
│   ├── lane_change_planner.h   # 换道纵向规划器
│   ├── constraints.h           # 稳定性与环境约束
│   ├── lateral_mpc.h           # 横向 MPC 控制器
│   └── simulation.h            # 仿真引擎
└── src/                        # 源文件
    ├── tire_model.cpp
    ├── vehicle_model.cpp
    ├── discretization.cpp
    ├── lane_change_planner.cpp
    ├── constraints.cpp
    ├── lateral_mpc.cpp
    ├── simulation.cpp
    └── main.cpp                # 主程序入口
```

---

## 3. 编译流程

```bash
# 进入项目目录
cd lane_change_mpc_cpp

# 创建并进入构建目录
mkdir -p build && cd build

# CMake 配置
cmake ..

# 编译 (使用所有CPU核心)
make -j$(nproc)
```

编译成功后会在 `build/` 目录下生成可执行文件 `lane_change_mpc`。

---

## 4. 运行仿真

```bash
# 在 build/ 目录下运行
cd build
./lane_change_mpc
```

### 运行输出示例

```
============================================================
论文复现: Dynamic Modeling and Control of High-speed
         Automated Vehicles for Lane Change Maneuver
作者: Kai Liu et al., IEEE TIV 2018
============================================================

>>> 运行场景 1 (所有车辆 15 m/s, 需要减速换道)...
  最优加速度: 0 m/s²
  纵向段结束步: Nlon = 0
  纵向段结束时间: 0s
  横向段结束时间: 3s
场景 1: 仿真完成!
  最终侧向位置: 3.75 m
  目标车道中心: 3.75 m
结果已保存到 scenario_1_data.csv

>>> 运行场景 2 (E=15m/s, S2,S4=25m/s, 需要加速换道)...
  最优加速度: 1.6 m/s²
  纵向段结束步: Nlon = 0
  纵向段结束时间: 0s
  横向段结束时间: 3s
场景 2: 仿真完成!
  最终侧向位置: 3.696 m
  目标车道中心: 3.75 m
结果已保存到 scenario_2_data.csv

所有场景完成。
```

仿真会在 `build/` 目录下输出两个 CSV 文件：

| 文件 | 说明 |
|------|------|
| `scenario_1_data.csv` | 场景1 仿真数据 (等速换道) |
| `scenario_2_data.csv` | 场景2 仿真数据 (加速换道) |

---

## 5. 绘制结果图

```bash
# 回到项目根目录运行绘图脚本
cd ..
python plot_results.py

# 或指定 CSV 所在目录
python plot_results.py build/
```

### 生成图片

每个场景生成 3 张图，保存在 `build/` 目录下：

| 图片文件 | 内容 |
|---------|------|
| `scenario_X_results.png` | 8子图详细结果 (纵向位置/速度/加速度、稳定性包络、横向位置+走廊、横向速度、轮胎力+转角、航向角偏差) |
| `scenario_X_overview.png` | 换道轨迹俯视图 (Bird's Eye View) |
| `scenario_X_tire_forces.png` | 前轮纵/横向力、后轮侧偏角时间历程 |

---

## 6. 完整运行命令 (一键执行)

```bash
cd lane_change_mpc_cpp
mkdir -p build && cd build
cmake .. && make -j$(nproc)
./lane_change_mpc
cd ..
python plot_results.py
```

---

## 7. 仿真场景说明

### 场景 1: 等速换道

- 自车与周围车辆均以 **15 m/s** 行驶
- 周围车辆: S1(前方80m), S2(目标车道前方40m), S3(后方-60m), S4(目标车道后方-30m)
- 需要寻找合适间隙完成换道

### 场景 2: 加速换道

- 自车初速 **15 m/s**，目标车道车辆 S2、S4 以 **25 m/s** 行驶
- 需要加速以匹配目标车道车流速度
- 纵向规划器自动选择最优加速度

---

## 8. 模块与论文公式对应关系

| 模块 | 论文章节 | 关键公式 |
|------|---------|---------|
| `params.h` | Table I, II, III | 车辆/控制器/换道参数 |
| `tire_model` | §II-A | 公式(2)-(5), (7)-(9): Brush轮胎模型 |
| `vehicle_model` | §II-B | 公式(1), (6), (10)-(12): 单轨动力学 |
| `matrix_exp.h` | — | Padé(6,6) 矩阵指数近似 |
| `discretization` | §II-C | 公式(13)-(19): ZOH/FOH离散化 |
| `lane_change_planner` | §III-A | 公式(20)-(25), Fig.4-6: 纵向规划 |
| `constraints` | §III-B | 公式(26)-(32), Fig.8-9: 安全约束 |
| `lateral_mpc` | §III-C | 公式(33), Table III: MPC控制 |
| `simulation` | §IV | 闭环仿真 |

---

## 9. 关键技术实现说明

| Python 原版 | C++ 替代方案 |
|------------|-------------|
| `numpy` 矩阵运算 | **Eigen3** 固定/动态大小矩阵 |
| `scipy.linalg.expm` 矩阵指数 | 自实现 **Padé(6,6) + Scale-and-Square** |
| `scipy.optimize.minimize(SLSQP)` QP求解 | 自实现 **投影梯度法** box-constrained QP |
| `matplotlib` 绘图 | 输出 **CSV** + Python `plot_results.py` 后处理 |

---

## 10. 参数调整

如需调整仿真参数，编辑 `include/params.h` 中对应结构体：

- `VehicleParams` — 车辆物理参数 (质量、轴距、轮胎刚度等)
- `ControllerParams` — MPC控制器参数 (预测步数、时间步长、权重等)
- `LaneChangeParams` — 换道过程参数 (速度/加速度范围、车道宽度等)
- `SimParams` — 仿真参数 (步长、总时长)

修改参数后需重新编译：

```bash
cd build && make -j$(nproc) && ./lane_change_mpc
```

