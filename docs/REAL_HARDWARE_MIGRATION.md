# EGO-Planner 仿真至真机迁移记录与问题台账

本文档记录 `Foudetoi-SSLY/ego-planner`（分支 `feature/d405`）从内部仿真逐步迁移至真机的架构规划、代码审查发现的问题台账、ROS1 Noetic RealSense 驱动安装与验证指南，以及分阶段推进计划。

---

## 1. 目标真机架构与分阶段定位

- **最终真机技术路线**：
  - **深度感知**：Intel RealSense **D435i**
  - **位姿 / 里程计定位**：**动捕系统（Motion Capture）**，场地静态范围 **长 9 m (X) × 宽 6 m (Y) × 高 3 m (Z)**（保持静态 `GridMap` 边界，不引入额外动态滑窗复杂度）
  - **飞控与控制执行**：**PX4 + MAVROS**
- **当前过渡阶段（Step 1：桌面半实物深度替换）**：
  - 使用 **Intel RealSense D405** 替换原 `mockamap + pcl_render_node` 仿真深度输入；
  - 暂时保留 `so3_quadrotor_simulator + so3_control` 提供仿真里程计 `/visual_slam/odom` 与动力学闭环；
  - 目标是先彻底跑通 `真实深度相机 -> ROS 驱动 -> GridMap (pose_type=2) -> EGO-Planner 重规划 -> RViz 可视化` 数据链路，再平滑过渡到 `动捕 -> D435i -> PX4`。

---

## 2. 审查发现的问题台账（Issue Tracker）

| 编号 | 级别 | 模块 / 位置 | 问题描述与根因 | 状态 | 处理措施 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **ISS-01** | **P0** | `grid_map.cpp` (`depthOdomCallback`, `setCacheOccupancy`) + `simulator.xml` + `advanced_param.xml` | 原 `simulator.xml` 设 `init_z=0.0`，`grid_map.cpp` 硬编码 `cam2body_(2,3)=-0.02`，`ground_height=-0.01`，导致启动时相机 Z 坐标 `-0.02` 落在地图下界外；而 `depthOdomCallback` 未做 `isInMap()` 校验且 `setCacheOccupancy()` 未做体素索引边界检查，存在数组越界或体素写串风险。 | **已修复（Step 1）** | 1. `depthOdomCallback` 增加 `isInMap()` 保护与节流告警；<br>2. `setCacheOccupancy` 增加 `isInMap(id)` 越界防御；<br>3. `clearAndInflateLocalMap` 虚拟天花板 `ceil_id` 增加边界检查；<br>4. `advanced_param.xml` 默认 `ground_height` 调为 `-0.2`，`run_d405_hil.launch` 设初始悬停 `init_z=1.0`。 |
| **ISS-02** | **P0** | `grid_map.cpp` (`projectDepthImage`) | 1. 上游指针错位 Bug：`row_ptr` 先自增 `skip_pixel_` 再判断 `*row_ptr == 0`，导致用下一像素的空洞误判当前有效障碍像素；<br>2. 真机深度 `0` 值空洞（弱纹理/反光/过近/超量程）被赋值为 `max_ray_length_ + 0.1` 做 Raycast，会把真实近处障碍擦除为 Free。 | **已修复（Step 1）** | 改为按索引 `row_ptr[u]` 读取当前像素 `raw_depth`；新增参数 `grid_map/skip_zero_depth`（默认 `true`），真机模式下直接跳过 `raw_depth == 0` 的无效像素。 |
| **ISS-03** | **P1** | `advanced_param.xml` / `run_in_sim.launch` | D405 硬件最佳工作距离仅 `0.07 ~ 0.50 m`（18 mm 短基线，>1 m 噪声大），但原 launch 沿用中远距参数（`depth_filter_maxdist=5.0`、`max_ray_length=4.5`、`resolution=0.1`、`planning_horizon=7.5`、`max_vel=2.0`、`max_acc=3.0`），会导致远距噪点污染地图且制动距离超过有效视距。 | **已修复（Step 1）** | `advanced_param.xml` 参数化全部地图/优化关键量，并新增专用于桌面半实物联调的 `run_d405_hil.launch`（`resolution=0.05`、`maxdist=1.0`、`max_vel=0.4`、`planning_horizon=2.5`）；后续换 D435i 时另建真机参数配置，不污染原配置。 |
| **ISS-04** | **P1** | RealSense ROS 驱动 | 仓库自带的 `modified_realsense2_camera.zip` 是 2020 年基于 `librealsense2 2.30.0` 的老驱动，不支持 D405；ROS apt 默认包 `ros-noetic-realsense2-camera`（对应 tag `2.3.2`）中 `RS405_PID=0x0b0c`，接量产 D405（`0x0B5B`）会报 `Unsupported device! Product ID: 0x0B5B`；仓库原无 D405 ROS 启动文件。 | **已修复（Step 1）** | 已核实官方 `IntelRealSense/realsense-ros` 的 `ros1-legacy` 分支同时支持 D405（`0x0B5B`）与 D435i（`0x0B3A`）；本文档第 3 节给出完整编译步骤，并新增 `src/planner/plan_manage/launch/d405.launch`。 |
| **ISS-05** | **P1** | `grid_map.cpp` (`cam2body_`, `proj_points_`, 深度单位与时间同步) | 1. `cam2body_` 外参硬编码，不便于真机标定；<br>2. `proj_points_` 固定按 `640*480` 分配，切到 `848x480` 或 `1280x720` 会越界；<br>3. D405 原生 `depth_scale=0.0001`（0.1 mm），依赖 `realsense2_camera` 的 `fix_depth_scale()` 转成 1 mm 才匹配 `k_depth_scaling_factor=1000.0`；<br>4. `ApproximateTime` 同步失败时无可见诊断日志。 | **已修复（Step 1）** | 1. `grid_map/cam2body` 改为 ROS 参数（16 元素行主序 4x4 矩阵）；<br>2. `proj_points_` 按实际图像尺寸动态扩容；<br>3. 增加 `cv_bridge` 异常捕获与 encoding 检查；<br>4. 增加 `grid_map/show_depth_sync` 节流日志输出图像分辨率、encoding、深度-里程计时间差与中心像素距离。 |
| **ISS-06** | **P2** | `simple_run.launch` / `default.rviz` | 1. `simple_run.launch` 为 `flight_type=2` 自动航点起飞，桌面静止相机下会导致地图拖影；<br>2. `default.rviz` 残留 `SyncSource: simulation_map` 且默认关闭 `depth` 视图。 | **已修复（Step 1）** | Step 1 联调使用 `run_d405_hil.launch`（`flight_type=1` 手动 2D Nav Goal）；清理 `default.rviz` 残留项并默认开启 `depth` 图像预览。 |
| **ISS-07** | **P1** | `ego_replan_fsm.cpp` / `traj_server.cpp` | 1. `ego_replan_fsm.cpp`（L119）手动目标高度硬编码为 `1.0 m`；<br>2. `traj_server.cpp`（L74）偏航角速度上限默认 `PI` rad/s（180°/s）对真机偏激进；<br>3. 缺少 `PositionCommand -> PX4 MAVROS` 桥接与真机安全状态机。 | **待后续阶段（Step 4）** | 在接入 PX4 + 动捕真机联调阶段统一改造。 |

---

## 3. ROS1 Noetic RealSense 驱动选型与安装指南（兼容 D405 与 D435i）

### 3.1 驱动核查结论（为什么不能直接用 apt 或仓库旧 zip）

- **不要使用**仓库根目录的 `modified_realsense2_camera.zip`：基于 `librealsense2 2.30.0`（2020 年），不包含 D405 支持。
- **不要使用** `sudo apt install ros-noetic-realsense2-camera`：该 apt 二进制包停留在 tag `2.3.2`，其 `constants.h` 中 `RS405_PID = 0x0b0c`（早期工程样机 PID），连接量产 D405（`0x0B5B`）会直接报：
  `[FATAL] Unsupported device! Product ID: 0x0B5B`
- **推荐方案（官方源码，同时支持 D405 与 D435i）**：
  - 仓库：[IntelRealSense/realsense-ros](https://github.com/IntelRealSense/realsense-ros/tree/ros1-legacy) 的 **`ros1-legacy`** 分支（**不要切回 2.3.2 tag**）。
  - 实测核查依据：
    - `ros1-legacy` 分支已合入官方 PR #2915（commit `de76e14` / `0d17ab5`），将 `RS405_PID` 更新为 `0x0B5B`，并原生包含 `RS435i_RGB_PID = 0x0B3A`；
    - 已合入 PR #3500（硬件时钟重置检测与 ROS 时间基准重锚）；
    - `BaseRealSenseNode::fix_depth_scale()` 会自动根据 `get_depth_scale()` 将 D405 原生 `0.0001 m` 深度重缩放为 ROS REP-118 标准毫米单位（`16UC1`，与 `k_depth_scaling_factor = 1000.0` 一致）；
    - 官方 GitHub Actions CI（`.github/workflows/main.yml`）已验证在 **Ubuntu 20.04 + ROS Noetic + Intel 官方 apt `librealsense2-dev`** 下可直接编译通过。
  - 社区参考（备用）：[rjwb1/realsense-ros (`development`)](https://github.com/rjwb1/realsense-ros/tree/development)（D405 PID 补丁的原始来源，已合入官方 `ros1-legacy`）。

### 3.2 Ubuntu 20.04 + ROS Noetic 安装步骤

> 建议把 `realsense-ros` 单独放在独立 catkin 工作空间（如 `~/realsense_ws`）或与 `ego-planner` 同空间编译；若系统先前用 apt 装过 `ros-noetic-realsense2-camera`，请先卸载避免版本冲突。

```bash
# 1. 移除可能冲突的 ROS apt 旧版 realsense2_camera
sudo apt-get purge -y ros-noetic-realsense2-camera ros-noetic-realsense2-description

# 2. 注册 Intel RealSense 官方 apt 源并安装 librealsense2 SDK (>= 2.50.0)
sudo apt-get update
sudo apt-get install -y apt-transport-https ca-certificates curl gnupg lsb-release
sudo mkdir -p /etc/apt/keyrings
curl -sSf https://librealsense.intel.com/Debian/librealsense.pgp | sudo tee /etc/apt/keyrings/librealsense.pgp > /dev/null
echo "deb [signed-by=/etc/apt/keyrings/librealsense.pgp] https://librealsense.intel.com/Debian/apt-repo $(lsb_release -cs) main" | \
  sudo tee /etc/apt/sources.list.d/librealsense.list
sudo apt-get update
sudo apt-get install -y librealsense2-dkms librealsense2-utils librealsense2-dev

# 安装 ROS 依赖 ddynamic_reconfigure
sudo apt-get install -y ros-noetic-ddynamic-reconfigure

# 验证底层 SDK 已识别 D405（输出应包含 Intel RealSense D405 且 USB 3.x）
rs-enumerate-devices -s

# 3. 源码编译官方 IntelRealSense/realsense-ros (ros1-legacy 分支)
mkdir -p ~/realsense_ws/src
cd ~/realsense_ws/src
git clone -b ros1-legacy https://github.com/IntelRealSense/realsense-ros.git
cd ~/realsense_ws
source /opt/ros/noetic/setup.bash
catkin_make -DCATKIN_ENABLE_TESTING=False -DCMAKE_BUILD_TYPE=Release
source ~/realsense_ws/devel/setup.bash
```

> **Jetson / ARM64 提示**：若机载电脑为 Jetson 平台，请按照 Intel 官方 [Jetson 安装指南](https://github.com/IntelRealSense/librealsense/blob/master/doc/installation_jetson.md) 安装 `librealsense2` 后，再执行上述第 3 步源码编译 `realsense-ros (ros1-legacy)`。

---

## 4. Step 1（D405 桌面半实物联调）运行与验收清单

### 4.1 编译本仓库

```bash
source /opt/ros/noetic/setup.bash
source ~/realsense_ws/devel/setup.bash
cd <your_ego_planner_ws>
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

### 4.2 终端 1：启动 D405 深度流并核验三项指标

```bash
roslaunch ego_planner d405.launch
```

在新终端逐项检查：

```bash
# 1) 检查深度图帧率（应稳定在 ~30 Hz）
rostopic hz /camera/depth/image_rect_raw

# 2) 检查编码与内参（确认 encoding=16UC1，K 矩阵 fx/fy/cx/cy 与 launch 一致）
rostopic echo -n 1 /camera/depth/camera_info

# 3) 用已知距离核验深度单位：在镜头正前方 0.30 m 放置平整障碍物
python3 -c "
import rospy, numpy as np
from sensor_msgs.msg import Image
rospy.init_node('check_d405_depth')
msg = rospy.wait_for_message('/camera/depth/image_rect_raw', Image, timeout=5.0)
img = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
patch = img[msg.height//2-5:msg.height//2+5, msg.width//2-5:msg.width//2+5]
valid = patch[patch > 0]
print('encoding:', msg.encoding, 'shape:', img.shape, 'center_raw_median:', np.median(valid) if len(valid) else 0)
"
```

- 若 `0.30 m` 处 `center_raw_median` ≈ **300** → 驱动已正确输出毫米，`k_depth_scaling_factor:=1000.0` 正确。
- 若 `0.30 m` 处 `center_raw_median` ≈ **3000** → 驱动输出的是 D405 原始 `0.1 mm`，启动 HIL 时需显式传参 `k_depth_scaling_factor:=10000.0`。

### 4.3 终端 2：启动 D405 半实物建图与规划

```bash
# 默认独立于 d405.launch 启动，并自动打开 RViz
roslaunch ego_planner run_d405_hil.launch

# 也可以一键同时拉起 D405 驱动与规划节点：
# roslaunch ego_planner run_d405_hil.launch launch_camera:=true
```

### 4.4 Step 1 验收标准

1. **同步日志正常**：终端每 2 秒打印 `[GridMap] Synced depth ... dt=...ms, center=...m`，`|dt|` 应稳定在几十毫秒内且中心距离与实测尺子一致（误差 `< 2 cm`）。
2. **建图位置与朝向正确**：仿真无人机默认悬停于 `(0, 0, 1.0)`、朝向 `+X`；在 D405 前 `0.30 m` 和 `0.50 m` 放置纸箱，RViz 中 `/grid_map/occupancy` 与 `/grid_map/occupancy_inflate` 应在无人机前方 `+X` 约 `0.30 m / 0.50 m` 处稳定成块，左右移动障碍物时 RViz 中方向与现实一致（不发生上下/左右镜像）。
3. **无障碍误擦除**：将手靠近镜头 `< 7 cm` 或对准空白低纹理墙面产生 `0` 值空洞时，已有障碍物不应被异常擦除，节点无越界/崩溃。
4. **避障重规划有效**：在 RViz 使用 `2D Nav Goal` 在障碍后方 `1.0 ~ 1.5 m` 处下发目标，`/ego_planner_node/optimal_list` 应生成绕过障碍物的平滑 B 样条轨迹并驱动仿真无人机绕障到达目标。

---

## 5. 后续真机迁移路线图（D435i + PX4 + 动捕）

### Step 2：动捕定位替换仿真里程计（仍不装桨 / 先不接飞控执行）
- 接入动捕 ROS 驱动（如 `vrpn_client_ros` / `nokov_mocap_ros` / `vicon_bridge`），将动捕刚体位姿统一到 ENU `world` 坐标系；
- 两种推荐里程计接入方式（二选一）：
  1. **直接接入 PX4 EKF2 融合结果（推荐）**：动捕位姿 -> `/mavros/vision_pose/pose` -> PX4 EKF2 融合 IMU -> 输出高频率、低噪声、带速度估计的 `/mavros/local_position/odom` 给 EGO-Planner 的 `odom_topic`；
  2. **独立里程计转换节点**：动捕位姿做微分/EKF 滤波生成 `nav_msgs/Odometry`（需包含有效 `twist.twist.linear` 线速度，供 `EGOReplanFSM` 与重规划初值使用）。
- **外参标定与手持建图验收**：实测机身中心（动捕刚体原点）到相机光学中心的平移与俯仰/偏航角，写入 `grid_map/cam2body`；**不装桨**手持整机在动捕场地走动并录制 rosbag，验证静态环境建图无重影、无漂移。

### Step 3：切换最终深度相机为 D435i
- 复用同一套 `realsense-ros (ros1-legacy)` 驱动，新增 `d435i.launch`（`640x480@30fps`，仅深度流或按需开启红外发射器，关闭不必要的彩色流与点云降低机载 CPU/USB 占用）；
- 实测读取 D435i `/camera/depth/camera_info` 内参并更新真机 launch；
- 恢复面向中远距避障的建图与规划参数（示例起点：`resolution=0.1`、`depth_filter_mindist=0.25`、`depth_filter_maxdist=4.5`、`max_ray_length=4.5`、`planning_horizon=6.0~7.5`、`obstacles_inflation=机体实际半径+安全裕量`，初期实飞速度保守限制在 `max_vel=0.5~1.0 m/s`、`max_acc=1.0~1.5 m/s²`）。

### Step 4：PX4 + MAVROS 飞控桥接与真机安全机制
- 新建独立真机 launch（彻底移除 `simulator.xml`），保留 `ego_planner_node` + `traj_server` + `waypoint_generator` + `d435i.launch`；
- 搭建位置控制桥接：将 `/planning/pos_cmd`（`quadrotor_msgs/PositionCommand`）转为 `mavros_msgs/PositionTarget`（`/mavros/setpoint_raw/local`，前馈位置+速度+加速度+偏航），或接入成熟开源飞控跟踪器（如 `ZJU-FAST-Lab/Fast-Drone-250` 中的 `px4ctrl`）；
- 真机适配改造：
  - 降低 `traj_server.cpp` 中的偏航角速度上限 `YAW_DOT_MAX_PER_SEC`（从 `PI` 压到 `0.5 ~ 1.0 rad/s`）；
  - 将 `ego_replan_fsm.cpp` 中 2D Nav Goal 写死的 `1.0 m` 目标高度改为参数可配置并做安全高度上下限夹紧；
  - 完善安全机制：遥控器开关触发 Offboard、规划指令超时自动原地悬停、动捕数据超时/跳变保护、三维电子围栏。
- **分级实飞验证顺序**：不装桨整机联调（确认 `/mavros/setpoint_raw/local` 方向与数值正确）→ 动捕下纯 Offboard 定点悬停 → 无障碍指点飞行 → 单障碍低速绕障 → 逐步提升速度与复杂度。
