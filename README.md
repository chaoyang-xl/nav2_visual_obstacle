# nav2_visual_obstacle (`feat/VoxelLayer`)

面向单线激光雷达移动机器人的 **ROS 2 深度视觉避障功能包（C++17 · 3D `VoxelLayer` 双稀疏源版）**。在保留原车激光层、静态层和膨胀层的前提下，将深度相机补盲接入 Nav2 独立的 `VoxelLayer` 三维体素层，**按真实三维高度分层标记与清除**，彻底解决 2D 障碍层近距逼近悬空障碍时下方空地射线误擦上方悬空物的问题。

## 核心特性

- **3D `VoxelLayer` 同图层双稀疏观测源（兼容 Humble & Jazzy）**：
  - **`visual_mark`（`/visual_obstacle/points`）**：仅输出经抗飞点、地面拟合与激光去重后的高置信 3D 障碍体素（实车约 **`250 ~ 270` 点/帧**），`marking: true, clearing: false`；
  - **`visual_clear`（`/visual_obstacle/clear_points`）**：相机光学帧下的稀疏 3D 清障射线端点（`640×480`、`clear_pixel_stride: 10`，实测约 **`2,150 ~ 2,500` 点/帧**，带 2D R2 帧间相移消除静态 3D 体素漏扫、向上射线自动截断至 `max_h + 0.15 m` 防被高度上限丢弃），`marking: false, clearing: true`；
  - 一次性解决 **ROS 2 Humble 单源“地板误报 vs 残影清不掉”死结**、**近距悬空障碍误擦**、**方案 A 激光去重冲突**，且 3D 射线点数相比原始深度点云（`60,000 ~ 75,000` 点/帧）降低约 **25 ~ 30 倍**，香橙派 RK3588 上 `controller_server` CPU 仅 `16.6%`（相对 2D 仅 `+0.1%`）。
- **双深度编码自动识别**：自动兼容实车 `16UC1`（毫米，奥比中光 Gemini 336L）与仿真 `32FC1`（米，Gazebo 深度相机）。
- **零源码侵入解耦接入**：内置可选静态外参 TF 发布（`publish_camera_extrinsic_tf`），无需修改原底盘/导航工程源码。
- **受约束地面平面拟合（自适应零点）**：可选启用 `enable_ground_plane_fit`，在 TF 地面先验带内做快速 RANSAC + 最小二乘平面拟合与 EMA 平滑（倾角 `≤ 5°`、原点偏移 `|z0| ≤ 0.08 m`），自动吸收实车地板偏移与底盘微倾，内点不足安全回退。
- **三级抗飞点与孤岛去噪**：原始深度图 4 邻域深度跳变飞点滤除（`max_depth_jump_m`）+ 2D 垂直柱像素密度过滤（`min_points_per_cell`）+ 3×3 邻域连通孤岛柱滤除（`min_neighbors_per_cell`），同时用于过滤清障射线飞点。
- **激光辅助增量去重（方案 A）**：订阅单线激光 `/scan`（默认 `RELIABLE` 防止高负载丢包断流），剔除已被激光覆盖的重合墙面/立柱及背后杂物，视觉层仅标记低矮/悬空增量障碍，激光超时自动回退全量视觉。

## 目录结构

```text
nav2_visual_obstacle/
├── CMakeLists.txt
├── LICENSE
├── README.md
├── package.xml
├── config/
│   ├── visual_obstacle_real_params.yaml # 真机测试参数配置（MoveBot + Gemini 336L 16UC1，实车调优版）
│   └── visual_obstacle_sim_params.yaml  # 仿真参数配置（Gazebo 32FC1，默认启动配置）
├── imgs/
│   ├── Nav2_Distance.png
│   └── Nav2_Height.png
├── launch/
│   └── nav2_visual_obstacle.launch.py   # 独立启动入口（支持 params_file / use_sim_time 覆盖）
└── src/
    └── depth_obstacle_node.cpp          # C++17 深度滤波、地面拟合、激光去重与双稀疏 3D 点云发布节点
```

## 算法流程

```text
深度图 (/camera/depth/image_raw) + CameraInfo + TF 树 + 单线激光 (/scan, RELIABLE)
  │
  ├─ [1] 帧/像素降采样、16UC1/32FC1 自动解码与 4 邻域深度跳变飞点滤除 (max_depth_jump_m)
  ├─ [2] TF 反投影到 base_footprint；可选执行受约束地面平面拟合 (enable_ground_plane_fit) 更新地面零点 h = n·p + d
  ├─ [3] 相对拟合地面的高度四分区过滤 [min_h + slope*d, max_h] + 距离/横向裁剪
  ├─ [4] 2D 垂直柱密度过滤 (min_points_per_cell) + 方案 A 激光去重 + 3×3 孤岛柱滤除 (min_neighbors_per_cell)
  └─ [5] 同图层双稀疏 3D 点云输出 → Nav2 VoxelLayer (local_costmap & global_costmap)
           ├─ /visual_obstacle/points       (base_footprint, ~260 障碍体素)    ──► visual_mark  (marking=true, clearing=false)
           └─ /visual_obstacle/clear_points (光学帧, ~2,200 稀疏射线端点)     ──► visual_clear (marking=false, clearing=true)
```

> **为什么不会误擦近距悬空障碍？**
> 当小车逼近高度 `0.60 ~ 0.85 m` 的悬空椅背/桌面（使其走出相机垂直上视场）时，`/visual_obstacle/clear_points` 发出的三维射线沿实际光路穿过椅背下方（`z ≈ 0.05 ~ 0.45 m`），`VoxelLayer` 只清除射线经过的低层体素，**高处悬空体素不会被误擦**；当悬空障碍移走后，穿透高处的远景墙面射线与地面射线共同将其三维体素清干净。

## 话题与坐标系

### 订阅话题

| 话题 | 类型 | 默认 QoS | 说明 |
| --- | --- | --- | --- |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | `RELIABLE` | 深度图（自动识别 `16UC1` 毫米 / `32FC1` 米） |
| `/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | `RELIABLE` | 相机内参 |
| `/scan` | `sensor_msgs/msg/LaserScan` | `RELIABLE` | 单线激光扫描（方案 A 激光去重；`enable_lidar_filter: false` 时不依赖） |

### 发布话题

| 话题 | 类型 | 坐标系 | 说明 |
| --- | --- | --- | --- |
| `/visual_obstacle/points` | `sensor_msgs/msg/PointCloud2` | `base_footprint` | 去噪 + 地面拟合 + 激光去重后的 3D 障碍体素（供 `VoxelLayer` 标障） |
| `/visual_obstacle/clear_points` | `sensor_msgs/msg/PointCloud2` | 相机光学帧 | 稀疏 3D 清障射线端点（供 `VoxelLayer` 清除；`sensor_frame: ""` 自动取相机光心） |
| `/visual_obstacle/markers` | `visualization_msgs/msg/MarkerArray` | `visual_scan_frame` | RViz2 检测扇区与 HUD 状态（`Columns` / `LidarCut` / `Gnd`） |
| `/visual_obstacle/scan` | `sensor_msgs/msg/LaserScan` | `visual_scan_frame` | 仅在 `voxel_mode: false` 时发布的 2D 虚拟扫描兼容话题 |

## 编译与启动

```bash
colcon build --symlink-install --packages-select nav2_visual_obstacle
source install/setup.bash

# 1. 真机测试启动（MoveBot + Orbbec Gemini 336L，自动发布解耦相机外参 TF）
ros2 launch nav2_visual_obstacle nav2_visual_obstacle.launch.py \
  params_file:=$(ros2 pkg prefix nav2_visual_obstacle)/share/nav2_visual_obstacle/config/visual_obstacle_real_params.yaml

# 2. Gazebo 仿真启动（默认加载 visual_obstacle_sim_params.yaml）
ros2 launch nav2_visual_obstacle nav2_visual_obstacle.launch.py use_sim_time:=true
```

## 常用参数与在线热调

完整参数与中文说明见 [`config/visual_obstacle_real_params.yaml`](config/visual_obstacle_real_params.yaml)（真机）与 [`config/visual_obstacle_sim_params.yaml`](config/visual_obstacle_sim_params.yaml)（仿真）。常用参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `voxel_mode` | `true` | `true` = 3D `VoxelLayer` 双稀疏点云模式（默认）；`false` = 2D `LaserScan` 兼容模式 |
| `publish_camera_extrinsic_tf` | `false` | 仿真设为 `false`；实车若原工程未发 `laser_link -> camera_link` 则设为 `true` |
| `min_obstacle_height` / `max_obstacle_height` | `0.06` / `1.20` m | 障碍有效高度范围（相对拟合地面） |
| `ground_slope_tolerance` | `0.005` | 随距离放宽的坡度补偿（有效下限 = `min_h + slope * d`） |
| `enable_ground_plane_fit` | `true` | 受约束地面平面拟合开关（自动吸收地板高度与倾角偏移；`false` 退回固定 `z=0`） |
| `min_points_per_cell` | `4` | 2D 垂直柱内最少障碍像素数（实车配合硬件去噪推荐 `6`） |
| `min_neighbors_per_cell` | `1` | 3×3 邻域最少相邻障碍柱数（`0` 关闭，`1` 滤除单格孤岛） |
| `max_depth_jump_m` | `0.15` m | 4 邻域深度跳变飞点阈值（`0.0` 关闭） |
| `clear_pixel_stride` | `10` | 稀疏 3D 清障点云像素步长（越大越省算力，建议 `8 ~ 14`） |
| `clear_endpoint_backoff_m` | `0.05` m | 清障射线端点回退距离（防削减静止障碍前表面） |
| `enable_lidar_filter` | `true` | 方案 A 激光辅助去重开关 |
| `lidar_use_best_effort_qos` | `false` | `/scan` 订阅 QoS：`false` = `RELIABLE`（防高负载断流）；纯 `BEST_EFFORT` 雷达改为 `true` |
| `lidar_max_age_sec` | `1.5` s | 激光有效时效（超时自动回退全量视觉） |

```bash
# 在线热调示例（无需重启）
ros2 param set /depth_obstacle_node enable_ground_plane_fit true
ros2 param set /depth_obstacle_node min_obstacle_height 0.06
ros2 param set /depth_obstacle_node clear_pixel_stride 12
ros2 param set /depth_obstacle_node enable_lidar_filter true
```

## 接入 Nav2 代价地图配置示例（Humble & Jazzy 通用）

在 `local_costmap` 和 `global_costmap` 的 `plugins` 中将 `visual_obstacle_layer` 放到 `inflation_layer` 之前。**两个版本（Humble / Jazzy）使用完全同一套配置，无需针对 Humble 改参数**：

### 1. `local_costmap`

```yaml
plugins: ["obstacle_layer", "visual_obstacle_layer", "inflation_layer"]

visual_obstacle_layer:
  plugin: "nav2_costmap_2d::VoxelLayer"
  enabled: true
  footprint_clearing_enabled: false
  combination_method: 1
  origin_z: -0.04
  z_resolution: 0.08
  z_voxels: 16
  mark_threshold: 0
  unknown_threshold: 15
  publish_voxel_map: false
  max_obstacle_height: 1.25
  observation_sources: visual_mark visual_clear
  visual_mark:
    topic: /visual_obstacle/points
    sensor_frame: ""
    data_type: "PointCloud2"
    clearing: false
    marking: true
    obstacle_max_range: 6.0
    obstacle_min_range: 0.25
    min_obstacle_height: -0.05
    max_obstacle_height: 1.25
    observation_persistence: 0.0
    expected_update_rate: 0.0
  visual_clear:
    topic: /visual_obstacle/clear_points
    sensor_frame: ""
    data_type: "PointCloud2"
    clearing: true
    marking: false
    raytrace_max_range: 6.5
    raytrace_min_range: 0.25
    min_obstacle_height: -0.25
    max_obstacle_height: 2.50
    observation_persistence: 0.0
    expected_update_rate: 0.0
```

### 2. `global_costmap`

```yaml
plugins: ["static_layer", "obstacle_layer", "visual_obstacle_layer", "inflation_layer"]

visual_obstacle_layer:
  plugin: "nav2_costmap_2d::VoxelLayer"
  enabled: true
  footprint_clearing_enabled: false
  combination_method: 1
  origin_z: -0.04
  z_resolution: 0.08
  z_voxels: 16
  mark_threshold: 0
  unknown_threshold: 15
  publish_voxel_map: false
  max_obstacle_height: 1.25
  observation_sources: visual_mark visual_clear
  visual_mark:
    topic: /visual_obstacle/points
    sensor_frame: ""
    data_type: "PointCloud2"
    clearing: false
    marking: true
    obstacle_max_range: 6.0
    obstacle_min_range: 0.25
    min_obstacle_height: -0.05
    max_obstacle_height: 1.25
    observation_persistence: 0.0
    expected_update_rate: 0.0
  visual_clear:
    topic: /visual_obstacle/clear_points
    sensor_frame: ""
    data_type: "PointCloud2"
    clearing: true
    marking: false
    raytrace_max_range: 8.0
    raytrace_min_range: 0.25
    min_obstacle_height: -0.25
    max_obstacle_height: 2.50
    observation_persistence: 0.0
    expected_update_rate: 0.0
```

## 距离与 3D 高度配置图解

![3D 体素层视觉检测与 Nav2 距离范围](imgs/Nav2_Distance.png)

![3D 体素分层标障与悬空防误擦机制](imgs/Nav2_Height.png)

- **距离协同**：视觉标障 `min/max_obstacle_distance`（`0.25 ~ 6.00 m`）与 Nav2 `visual_mark` 严格对齐；`visual_clear` 局部清障 `6.50 m`、全局清障 `8.00 m`（均 `> 6.00 m` 标障上限），确保障碍移走或小车后退时远近体素都能被清零。
- **3D 分层与体素物理尺寸**：`VoxelLayer` 建立 16 层三维体素网格（`origin_z: -0.04`、`z_resolution: 0.08`、`z_voxels: 16`，覆盖 `-0.04 ~ 1.24 m`），叠加代价地图水平分辨率 `resolution: 0.05`，单个 Nav2 三维体素尺寸为 **`5 cm × 5 cm × 8 cm`**（视觉节点内部打包 `/visual_obstacle/points` 的降采样体素 `voxel_size` 为 `5 cm × 5 cm × 5 cm`）。地板点只进 `visual_clear`（`marking: false`），绝不触发地板误报；逼近悬空椅背时下方空地射线只经过低层体素，高处悬空体素完整保留。
- **清障射线保护**：`clear_endpoint_backoff_m: 0.05 m` 防止清障射线削减静止障碍前表面；向上射线截断至 `max_obstacle_height + 0.15 m`（`1.35 m`）防止被 `ObservationBuffer` 超高丢弃；2D R2 准随机帧间相移消除稀疏步长下的静态 3D 漏扫。

### 同图层双稀疏源 vs 原单源 `VoxelLayer` 方案优势对比

| 对比维度 | 原单源方案（直接喂原始降采样点云） | **现同图层双稀疏源（`visual_mark` + `visual_clear`）** |
| :--- | :--- | :--- |
| **ROS 2 Humble 地板死结** | Humble 不支持图层与观测源分开配 `min_obstacle_height`：设 `0.06` 则地板进不了清障射线留残影，设 `-0.05` 则实车地板误报 | 地板点仅进 `visual_clear`（`marking=false`）清残影、绝不进 `visual_mark`，**Humble & Jazzy 通用，0 地板误报且残影彻底清零** |
| **去噪 / 地面拟合 / 激光去重** | 喂裸点云则无抗飞点、无地面拟合与激光去重；喂去噪去重后点云则丢失地板/背景墙无法清障 | `visual_mark` 完整保留地面拟合 + 三级抗噪 + 方案 A 激光去重，`visual_clear` 保留地板与背景墙射线，互不冲突 |
| **输入点量与板端算力** | `640×480`（`pixel_stride=2`）约 **`5.8 ~ 7.5 万` 点/帧**，双代价地图 3D 射线追踪计算量大 | `~260` 标障点 + `~2,200` 清障点（降 **`25 ~ 30 倍`**），实测香橙派 `controller_server` CPU 仅 **`16.6%`**（vs 2D 仅 `+0.1%`） |
| **清障射线精细控制** | 无法针对清障射线单独调优 | `visual_clear` 独立支持 **2D R2 帧间相移**、**`5 cm` 端点回退**与 **`z ≤ 1.35 m` 向上射线截断** |

## 真机完整部署流程（MoveBot · 香橙派 RK3588 · ROS 2 Humble）

以下为在实车上**零源码侵入**部署并验收 3D `VoxelLayer` 双稀疏源版的完整步骤（以 MoveBot + Orbbec Gemini 336L + LSLiDAR M10P 为例）：

### 1. 独立工作空间编译（不侵入原车 `~/movebot_ws/src/`）

```bash
mkdir -p ~/visual_avoidance_ws/src
# 将 nav2_visual_obstacle（feat/VoxelLayer 分支）同步至 ~/visual_avoidance_ws/src/
source /opt/ros/humble/setup.bash
cd ~/visual_avoidance_ws
colcon build --symlink-install --packages-select nav2_visual_obstacle
source install/setup.bash
```

### 2. 开启深度相机硬件去噪过滤（强烈推荐）

奥比中光 Gemini 336L 内置芯片级硬件去噪过滤（`HardwareNoiseRemovalFilter`），开启后**零掉帧、零额外板端 CPU 占用**，可减少 **30% ~ 44%** 边缘杂散柱且不影响 `9 ~ 15 cm` 矮障检出。提供两种开启方式：

- **方式 A：固化到相机启动脚本（推荐，重启后持久生效）**
  1. 备份原车启动脚本：
     ```bash
     cp ~/movebot_ws/scripts/start_rgbd.sh ~/movebot_ws/scripts/start_rgbd.sh.bak_before_hw_filter
     ```
  2. 在 `orbbec_camera` 的 `gemini_330_series.launch.py` 启动参数中追加：
     ```bash
     enable_hardware_noise_removal_filter:=true
     ```
  3. 重启深度相机进程，确认 `/camera/depth/image_raw` 恢复 `10 Hz` 正常输出。
- **方式 B：运行期在线热开关（免重启相机，即时生效）**
  ```bash
  # 开启硬件去噪过滤
  ros2 service call /camera/set_filter orbbec_camera_msgs/srv/SetFilter \
    "{filter_name: 'HardwareNoiseRemovalFilter', filter_enable: true, filter_param: [0.2]}"

  # 如需关闭恢复默认
  ros2 service call /camera/set_filter orbbec_camera_msgs/srv/SetFilter \
    "{filter_name: 'HardwareNoiseRemovalFilter', filter_enable: false, filter_param: [0.2]}"
  ```
  > 若未开启硬件去噪，建议将 `min_points_per_cell` 从 `6` 适当调高至 `8`。

### 3. 解耦外参 TF 与真机参数启动

真机直接使用仓库自带的 [`config/visual_obstacle_real_params.yaml`](config/visual_obstacle_real_params.yaml)（已默认启用 `voxel_mode: true`、`publish_camera_extrinsic_tf: true` 自动发布 `laser_link -> camera_link` 外参 TF，**免改原车 `robot_tf.yaml`**；若原车已发该 TF 则改为 `false` 避免冲突）：

```bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
source /opt/ros/humble/setup.bash
source ~/visual_avoidance_ws/install/setup.bash

ros2 launch nav2_visual_obstacle nav2_visual_obstacle.launch.py \
  params_file:=$(ros2 pkg prefix nav2_visual_obstacle)/share/nav2_visual_obstacle/config/visual_obstacle_real_params.yaml
```

### 4. Nav2 3D `VoxelLayer` 接入与控制器协同调优

1. 先备份原车 `nav2_params.yaml`：
   ```bash
   cp ~/movebot_ws/src/movebot_nav/config/nav2_params.yaml \
      ~/movebot_ws/src/movebot_nav/config/nav2_params.yaml.bak_before_visual
   ```
2. 按上文「接入 Nav2 代价地图配置示例」将 `visual_obstacle_layer`（`nav2_costmap_2d::VoxelLayer` + 双源 `visual_mark visual_clear`）分别加入 `local_costmap` 与 `global_costmap`（置于 `inflation_layer` 之前）。
3. **大转弯半径底盘提前转向调优（绕近距矮障强烈推荐）**：若底盘角速度受限（如 `max_vel_theta: 0.20`），默认 `RotationShimController.angular_dist_threshold: 1.57 rad` 会导致小车贴近矮障后才急转并可能因 `failure_tolerance` 触发 `ClearEntireCostmap` 清掉盲区体素。建议修改 `FollowPath` 下 `RotationShimController` 参数（或运行期在线热调）：
   ```yaml
   angular_dist_threshold: 0.45       # 航向偏差 > 26° 即提前原地转正绕行方向
   angular_disengage_threshold: 0.25  # 对齐至 < 14° 后平滑切回主控制器
   ```
   ```bash
   # 也支持运行期免重启热调
   ros2 param set /controller_server FollowPath.angular_dist_threshold 0.45
   ros2 param set /controller_server FollowPath.angular_disengage_threshold 0.25
   ```
4. **重启 Nav2 安全守则**：若开发机通过跨版本 ROS 2（如本机 Jazzy 连板端 Humble）开着 `rviz2`，**重启板端 Nav2 前务必先关闭本机 `rviz2`**，防止跨版本 DDS 发现拖卡生命周期激活。

### 5. 跨机 Wi-Fi / RViz2 调试、验收基准与一键回滚

- **2.4 GHz Wi-Fi 调试建议**：跨机 RViz2 只勾选轻量话题（`/map`、`/scan`、`/local_costmap/costmap`、`/visual_obstacle/points`、`/visual_obstacle/markers`、`/plan`），**切勿在 2.4 GHz Wi-Fi 下长期订阅原始深度图 `/camera/depth/image_raw` 或高频原始点云**，避免带宽打满导致控制延迟。
- **2026-12-30 MoveBot 实车验收基准（香橙派 RK3588 + Gemini 336L + LSLiDAR M10P）**：

| 验收项 | 实车实测结果 |
| --- | --- |
| 标障点云 `/visual_obstacle/points` | `10.8 ~ 11.1 Hz`，均 `~250 ~ 270` 点/帧（已去重、去噪） |
| 稀疏清障点云 `/visual_obstacle/clear_points` | `10.8 ~ 11.1 Hz`，均 `~2,150 ~ 2,500` 点/帧（较原始深度降 `25 ~ 30×`） |
| 板端 CPU 开销（RK3588） | `depth_obstacle_node ~20%`，`controller_server ~16.6%`（相对 2D 仅 `+0.1%`） |
| 空场洁净度与地面自适应 | 空场零点率 `96.5% ~ 99.4%`；自动吸收 `-4.8 ~ +2.3 cm` 地板起伏，**0 地板误报** |
| 悬空黑椅绕行（盲区防误擦） | 抵近盲区高处致命体素持续保留（`155 ~ 170` 格），`4.96 m / 20.8 s` 零恢复丝滑绕过 |
| 动态撤障清除 | 推走障碍后 `local_costmap` 与 `global_costmap` 障碍体素均彻底清零，恢复直行 |
| `9 ~ 15 cm` 矮障 + 提前转向 (`0.45 / 0.25`) | 提前原地对准绕行路径，最小中心净距 **`0.811 m`**（原默认 `1.57` 为 `0.20 m` 擦碰），零恢复通过 |

- **两份参数配置差异**：
  - 真机 [`config/visual_obstacle_real_params.yaml`](config/visual_obstacle_real_params.yaml)：`publish_camera_extrinsic_tf: true`、`min_points_per_cell: 6`；
  - 仿真 [`config/visual_obstacle_sim_params.yaml`](config/visual_obstacle_sim_params.yaml)：`publish_camera_extrinsic_tf: false`、`min_points_per_cell: 4`；
  - 两者共用：`voxel_mode: true`、`enable_ground_plane_fit: true`、`min_obstacle_height: 0.06`、`ground_slope_tolerance: 0.005`、`clear_pixel_stride: 10`、`lidar_use_best_effort_qos: false`、`lidar_max_age_sec: 1.5`。
- **一键回滚纯单线激光**：
  - 临时停用：将 `nav2_params.yaml` 两处 `visual_obstacle_layer.enabled` 设为 `false` 即可；
  - 彻底还原：停止 `depth_obstacle_node` 并删除 `~/visual_avoidance_ws`，用 `.bak_before_visual` 与 `.bak_before_hw_filter` 恢复原车配置，调用 `/camera/set_filter` 关闭硬件过滤后重启 Nav2 即可回到 100% 纯激光原车状态。
