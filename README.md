# nav2_visual_obstacle

面向单线激光雷达移动机器人的 **ROS 2 深度视觉避障功能包**（C++17，同时兼容 **ROS 2 Humble** 与 **ROS 2 Jazzy**）。

用于弥补单线 2D 激光雷达无法检测**低矮地面障碍**（如矮纸箱、路沿、地锁）和**悬挑障碍**（如桌沿、货架边）的盲区，并以独立 `ObstacleLayer` 无侵入式接入 Nav2 代价地图。

## 核心特性

- **双深度编码自动识别**：自动兼容实车 `16UC1`（毫米，如奥比中光 Gemini 336L）与仿真 `32FC1`（米，Gazebo 深度相机）。
- **零源码侵入解耦接入**：内置可选静态外参 TF 发布（`publish_camera_extrinsic_tf`），无需修改原机器人底盘/导航源码。
- **受约束地面平面拟合（自适应零点）**：可选启用 `enable_ground_plane_fit`，在 TF 地面先验带内做快速 RANSAC + 最小二乘平面拟合与 EMA 平滑，严格限制法向倾角（`≤ 5°`）和原点偏移（`|z0| ≤ 0.08 m`），自动吸收实车外参 Z 偏差与底盘微倾，内点不足时安全回退，绝不误拟合墙面/桌面。
- **三级抗飞点与孤岛去噪**：原始深度图 4 邻域深度跳变飞点滤除（`max_depth_jump_m`）+ 2D 垂直柱像素密度过滤（`min_points_per_cell`）+ 3×3 邻域连通孤岛柱滤除（`min_neighbors_per_cell`），在无硬件滤波的实车深度图上也能干净滤除浮空飞点，同时不会把 8~12 cm 矮障碍沿 Z 轴切碎漏检。
- **体素物理张角连续投影**：按 2D 网格柱物理宽度展开连续水平射线区间，消除近中距实心障碍内部的 `+inf` 漏穿。
- **激光辅助增量去重（方案 A）**：可选订阅单线激光 `/scan`（`enable_lidar_filter`），自动剔除已被激光覆盖的重合墙面/立柱及背后杂物，并在无近处低矮障碍时输出 `+inf` 清除视觉层旧残留；视觉层仅保留低矮/悬空增量障碍，激光断流或超时时自动回退全量视觉。
- **空地清除**：每帧按射线统计有效远景点和符合方向限制的 `+inf` 像素。有效障碍命中优先。仅看到检测范围内的地面时输出 `NaN`，该射线不会清除旧障碍。
- **全参数在线热调**：高度、距离、去噪、帧步长（`frame_stride`）、像素步长（`pixel_stride`）均支持 `ros2 param set` 实时生效，无需重启节点。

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
│   ├── Nav2_Distance.png                # 视觉检测与 Nav2 距离范围
│   └── Nav2_Height.png                  # 障碍高度与地面过滤
├── launch/
│   └── nav2_visual_obstacle.launch.py
└── src/
    └── depth_obstacle_node.cpp          # 核心处理节点（C++17）
```

## 算法流程

```text
深度图 (/camera/depth/image_raw) + 相机内参 (/camera/depth/camera_info) + TF 树
  │
  ├─ [1] 帧级/像素级降采样 (frame_stride / pixel_stride)、编码解码 (16UC1 / 32FC1) 与 4 邻域深度跳变飞点滤除 (max_depth_jump_m)
  ├─ [2] TF 反投影到地面坐标系 base_footprint (z = 0)，自动发布水平投影帧 visual_scan_frame；可选执行受约束地面平面拟合 (enable_ground_plane_fit) 更新地面零点 h = n·p + d
  ├─ [3] 相对拟合地面的高度四分区过滤 + 水平距离 [0.25, 6.00]m + 横向 |y| <= 4.00m 裁剪
  │        z > max_obstacle_height                       ──► 忽略（横梁/天花板）
  │        min_h + slope * d <= z <= max_obstacle_height ──► 障碍点（按 2D 柱统计，按需累计调试体素）
  │        min_ground_height <= z < min_h + slope * d    ──► 检测范围内的地面点（忽略）
  │        z < min_ground_height                         ──► 异常地下噪点（丢弃）
  ├─ [4] 激光辅助去重 (enable_lidar_filter)：投影 `/scan` 剔除 2D 重合及激光后方视觉柱（断流自动回退全量）
  ├─ [5] 2D 柱密度过滤 + 3×3 邻域孤岛滤除 (min_points_per_cell / min_neighbors_per_cell)，按平均方位展开张角并覆盖实测射线，取柱内最近距离
  ├─ [6] 有效命中优先，未命中且空地票数足够或该射线仅见激光重合障碍时输出 +inf，否则保留 NaN
  └─ [7] 接入 Nav2 独立图层 visual_obstacle_layer（推荐仅接单源 visual_scan）
           ├─ /visual_obstacle/scan    (LaserScan, visual_scan_frame, 标记 + 射线清除，Nav2 唯一输入)
           ├─ /visual_obstacle/points  (PointCloud2, base_footprint, 3D 调试点云，实车可关闭)
           └─ /visual_obstacle/markers (MarkerArray, RViz 扇形检测区可视化，按需发布)
```

## 话题与坐标系

### 订阅话题

| 话题（默认值） | 类型 | 说明 |
| --- | --- | --- |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | 深度图（自动识别 `16UC1` / `32FC1`） |
| `/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | 相机内参（`fx, fy, cx, cy`） |
| `/scan` | `sensor_msgs/msg/LaserScan` | 单线激光雷达扫描（可选，供 `enable_lidar_filter` 激光辅助去重） |

### 发布话题

| 话题（默认值） | 类型 | 坐标系 | 说明 |
| --- | --- | --- | --- |
| `/visual_obstacle/scan` | `sensor_msgs/msg/LaserScan` | `visual_scan_frame` | 虚拟 2D 激光（供 Nav2 标记 + 射线清除） |
| `/visual_obstacle/points` | `sensor_msgs/msg/PointCloud2` | `base_footprint` | 去噪后的 3D 障碍物点云（RViz 调试用，`publish_pointcloud: false` 可关） |
| `/visual_obstacle/markers` | `visualization_msgs/msg/MarkerArray` | `visual_scan_frame` | 检测扇区上下界与状态文字（仅在有订阅者时生成） |

### 依赖 TF 链

```text
base_footprint -> ... -> laser_link -> camera_link -> camera_color_optical_frame
               └─> visual_scan_frame (本节点自动发布，z=0 纯水平)
```

## 编译与启动

将本包放入 ROS 2 工作空间的 `src/` 目录：

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --symlink-install --packages-select nav2_visual_obstacle
source install/setup.bash
```

启动节点：

```bash
# 1. 真机测试运行（MoveBot + Orbbec Gemini 336L，自动发布解耦相机外参 TF）
ros2 launch nav2_visual_obstacle nav2_visual_obstacle.launch.py \
  params_file:=$(ros2 pkg prefix nav2_visual_obstacle)/share/nav2_visual_obstacle/config/visual_obstacle_real_params.yaml

# 2. Gazebo 仿真运行（默认加载 visual_obstacle_sim_params.yaml）
ros2 launch nav2_visual_obstacle nav2_visual_obstacle.launch.py use_sim_time:=true

# 3. 指定自定义参数文件
ros2 launch nav2_visual_obstacle nav2_visual_obstacle.launch.py \
  params_file:=/path/to/your_params.yaml
```

## 常用参数与在线热调

完整参数与中文说明见 [`config/visual_obstacle_real_params.yaml`](config/visual_obstacle_real_params.yaml)（真机）与 [`config/visual_obstacle_sim_params.yaml`](config/visual_obstacle_sim_params.yaml)（仿真）。常用参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `publish_camera_extrinsic_tf` | `false` | 仿真设为 `false`；实车若原工程未发 `laser_link -> camera_link` 则设为 `true` |
| `min_obstacle_height` | `0.06` m | 最小障碍高度（低于视为地面/地垫忽略） |
| `max_obstacle_height` | `1.20` m | 最大障碍高度（建议设为整车高度 + 10~15 cm） |
| `ground_slope_tolerance` | `0.005` | 随距离放宽的地面坡度/俯仰误差补偿（有效下限 = `min_h + slope * d`） |
| `enable_ground_plane_fit` | `true` | 受约束地面平面拟合开关（自动吸收地板高度与倾角偏移；`false` 退回固定 `z=0`） |
| `ground_fit_max_tilt_deg` / `ground_fit_max_offset_m` | `5.0`° / `0.08` m | 地面拟合最大允许倾角与原点高度偏移硬约束（防止误拟合墙面/桌面） |
| `min_obstacle_distance` / `max_obstacle_distance` | `0.25` / `6.00` m | 水平检测距离范围（相对相机地面投影点；真机若远距噪点大可收紧至 `2.5~3.5 m`） |
| `frame_stride` | `1` | 帧采样步长（`1` = 逐帧处理；`2`/`3` = 每 2/3 帧处理 1 帧，按硬件负载调节） |
| `pixel_stride` | `2` | 像素降采样步长（`2` 表示每 2×2 采 1 点） |
| `min_points_per_cell` | `4` | 2D 垂直柱内最少障碍像素数（过滤孤立飞点，实车噪点多时可调至 `6~10`） |
| `min_neighbors_per_cell` | `1` | 3×3 邻域最少相邻有效障碍柱数（`0` 关闭，`1` 滤除单格孤岛，`2` 要求至少 3 格连片；薄障碍前表面不建议 `>= 3`） |
| `max_depth_jump_m` | `0.15` m | 原始深度图 4 邻域跳变飞点阈值（`0.0` 关闭；需至少 2 个邻域像素深度差在 `max(阈值, 0.05×深度)` 内） |
| `min_ground_points_per_beam` | `3` | 每条射线所需的远景点和有效 `+inf` 像素合计数下限（沿用原参数名） |
| `enable_lidar_filter` | `true` | 激光辅助去重开关（剔除重合墙面/激光后方杂物；`/scan` 超时自动回退全量视觉） |
| `lidar_scan_topic` / `lidar_max_age_sec` | `"/scan"` / `1.5` s | 单线激光话题与有效时效（超时自动回退全量视觉输出） |
| `lidar_use_best_effort_qos` | `false` | `/scan` 订阅 QoS：`false` = `RELIABLE`（匹配实车 LSLiDAR 与仿真，防止高负载丢包断流）；第三方雷达仅发 `BEST_EFFORT` 时改为 `true` |
| `lidar_match_radius` / `lidar_match_range_scale` | `0.20` m / `0.04` | 2D 激光匹配容差 `radius + scale × dist`（支持在线热调） |
| `lidar_suppress_behind` | `true` | 同射线方向上，剔除位于激光命中之后的视觉障碍（`r_v >= r_l`） |

在线热调示例（无需重启）：

```bash
# 开关受约束地面平面拟合 / 调高地面过滤门槛与坡度补偿
ros2 param set /depth_obstacle_node enable_ground_plane_fit true
ros2 param set /depth_obstacle_node min_obstacle_height 0.10
ros2 param set /depth_obstacle_node ground_slope_tolerance 0.015
# 开关两道抗飞点滤波（设为 0 关闭）
ros2 param set /depth_obstacle_node max_depth_jump_m 0.0
ros2 param set /depth_obstacle_node min_neighbors_per_cell 0
# 开关或微调方案 A 激光辅助去重
ros2 param set /depth_obstacle_node enable_lidar_filter false
ros2 param set /depth_obstacle_node lidar_match_radius 0.25
# 相机 30 Hz 时降低 CPU 负载（每 2 帧处理 1 帧）
ros2 param set /depth_obstacle_node frame_stride 2
```

## 接入 Nav2 代价地图配置示例

在原有 `nav2_params.yaml` 中，将 `visual_obstacle_layer` 加入 `plugins` 列表（**必须放在 `inflation_layer` 之前**，否则视觉障碍不会被膨胀！）：

### 1. `local_costmap`

```yaml
plugins: ["obstacle_layer", "visual_obstacle_layer", "inflation_layer"]

visual_obstacle_layer:
  plugin: "nav2_costmap_2d::ObstacleLayer"
  enabled: true
  footprint_clearing_enabled: false
  combination_method: 1
  observation_sources: visual_scan
  visual_scan:
    topic: /visual_obstacle/scan
    sensor_frame: visual_scan_frame
    data_type: "LaserScan"
    clearing: true
    marking: true
    inf_is_valid: true
    raytrace_max_range: 6.5
    raytrace_min_range: 0.25
    obstacle_max_range: 6.0
    obstacle_min_range: 0.15
    max_obstacle_height: 2.0
    min_obstacle_height: -0.5      # 必须 <= 0，避免误滤 z=0 的虚拟 2D 激光
    observation_persistence: 0.0
    expected_update_rate: 0.0
```

### 2. `global_costmap`（与单线激光 6.0 m 对齐；真机远距噪点多时可收紧）

```yaml
plugins: ["static_layer", "obstacle_layer", "visual_obstacle_layer", "inflation_layer"]

visual_obstacle_layer:
  plugin: "nav2_costmap_2d::ObstacleLayer"
  enabled: true
  footprint_clearing_enabled: false
  combination_method: 1
  observation_sources: visual_scan
  visual_scan:
    topic: /visual_obstacle/scan
    sensor_frame: visual_scan_frame
    data_type: "LaserScan"
    clearing: true
    marking: true
    inf_is_valid: true
    raytrace_max_range: 8.0        # 相机前方 <= 8.0m 触发动态清除（与单线激光一致）
    raytrace_min_range: 0.25
    obstacle_max_range: 6.0        # 相机前方 <= 6.0m 写入全局图（与单线激光一致）
    obstacle_min_range: 0.15
    max_obstacle_height: 2.0
    min_obstacle_height: -0.5
    observation_persistence: 0.0
    expected_update_rate: 0.0
```

## 距离与高度示意图

![视觉检测与 Nav2 距离范围](imgs/Nav2_Distance.png)

![障碍高度与地面过滤](imgs/Nav2_Height.png)

有效障碍高度下限随水平距离增加。按当前配置，1 m 处为 6.5 cm，3 m 处为 7.5 cm，6 m 处为 9 cm。Nav2 视觉层中的同名高度参数作用于投影后的扫描点。

## 距离参数配置

局部和全局视觉层均使用 `visual_scan` 完成标记和清除。`/visual_obstacle/points` 仅用于调试。

| 处理环节 | 配置范围 | 距离基准 |
| --- | --- | --- |
| 原始深度筛选 | 0.20–7.00 m | 相机光轴深度 |
| 视觉障碍输出 | 0.25–6.00 m | 相机地面投影点的水平距离 |
| 局部与全局视觉标障 | 0.15–6.00 m | 实际输入从 0.25 m 开始，且受地图边界限制 |
| 局部视觉射线清除 | 0.25–6.50 m | 相机地面投影点 |
| 全局视觉射线清除 | 0.25–8.00 m | 相机地面投影点 |

### 1. 节点参数文件（发送端：7 个距离参数）

这里所有水平距离均以**车头相机（`visual_scan_frame`）**为起点（对应 [`config/visual_obstacle_real_params.yaml`](config/visual_obstacle_real_params.yaml) / [`config/visual_obstacle_sim_params.yaml`](config/visual_obstacle_sim_params.yaml)）：

1. **`min_depth_raw: 0.20`**（相机原始光轴深度下限）
   - **作用**：滤掉深度相机硬件近距盲区里的乱码像素（`< 0.20 m` 直接丢弃）。
   - **关系**：必须 **`≤ min_obstacle_distance (0.25)`**，否则会抢在检测下限之前把近处点砍掉。
2. **`max_depth_raw: 7.00`**（相机原始光轴深度上限）
   - **作用**：`> 7.00 m` 的像素不再当障碍算，只用于给“空地清除”投票。
   - **关系**：必须 **`≥ max_obstacle_distance (6.00)`**，否则 6 m 还没到就被提前截断。
3. **`min_obstacle_distance: 0.25`**（最小障碍检测水平距离）
   - **作用**：距相机 `< 0.25 m` 的点不标障碍、也不当空地清除。
   - **关系**：与 Nav2 的 `obstacle_min_range (0.15)` **取较大值生效**（`max(0.25, 0.15) = 0.25 m`）。Nav2 故意设更小，把最近距离的控制权完全交给视觉节点。
4. **`max_obstacle_distance: 6.00`**（最大障碍检测水平距离）
   - **作用**：决定视觉节点往外发 `/visual_obstacle/scan` 和 `/visual_obstacle/points` 的最远障碍距离；`> 6.00 m` 的有效点转而作为“远景空地证据”。
   - **关系**：与 Nav2 的 `obstacle_max_range` **取较小值生效**：
     - 进 `local_costmap` 时受画纸限制（5×5 窗口只够到 `1.95 m`）；
     - 进 `global_costmap` 时与全局图 `6.0 m` 对齐（真机如远距噪声大，可收紧到 `2.2 ~ 3.5 m`）；
     - 若想进一步拉远全局标障距离，必须**先改大这个数（及 `max_depth_raw`），再改大全局图的 `obstacle_max_range`**。
5. **`max_lateral_distance: 4.00`**（左右横向半宽 `|y| ≤ 4.00 m`，总宽 `8.0 m`）
   - **作用**：在相机前方只保留左右各 `4 m` 内的障碍（刚好覆盖 6 m 远处 ±41° 完整视场）。
   - **关系**：Nav2 没有单独的横向裁剪参数，它完全在发送端独立生效。
6. **`scan_range_min: 0.20`**（写进 `LaserScan` 消息头的最小标称量程）
   - **作用**：声明虚拟激光的合法测距下限。没什么作用，在最开始需要大于等于 `min_obstacle_distance` 过滤之后才会进行生成，最开始已经需要大于 `min_obstacle_distance` 了。
   - **关系**：应 `≤ min_obstacle_distance (0.25)`（代码内部也会自动取两者较小值），避免 Nav2 把合法近距射线当无效丢弃。
7. **`scan_range_max: 10.0`**（写进 `LaserScan` 消息头的最大标称量程）
   - **作用**：声明虚拟激光最大量程，同时也是 Nav2 处理 `+inf` 清除射线时的终点距离。但本质和 min 不一样，方便替换 inf 数据以用来后续清扫障碍层。
   - **关系**：**必须明显大于 Nav2 里所有的 `obstacle_max_range` 和 `raytrace_max_range`**（目前最大 `8.0 m`），确保 `+inf` 只清扫、绝不在远端画出假弧线障碍。

------

### 2. Nav2 配置 `nav2_params.yaml`（接收端：5 组距离参数）

对应上面接入示例中的 `local_costmap` 与 `global_costmap`（采用单源 `visual_scan`，所有视觉测距均统一以车头相机 `visual_scan_frame` 为起点）：

1. **`local_costmap` 的 `width: 5` / `height: 5`**（起点：**车中心 `base_footprint`**）
   - **作用**：局部滚动地图的“画纸大小”（车中心前后左右各 `2.50 m`）。
   - **关系**：减去相机在车头 `+0.55 m`，画纸前沿只够到相机前方 **`1.95 m`**——它直接卡死了 `local_costmap` 的实际视觉上限（扩成 `6×6` 则变为 `2.45 m`）。
2. **`obstacle_min_range: 0.15`**（`local` 与 `global` 共用）
   - **作用**：Nav2 忽略 `< 0.15 m` 的障碍观测。
   - **关系**：特意设得比发送端 `min_obstacle_distance (0.25)` 更小，相当于全放行，避免两头重复卡死。
3. **`raytrace_min_range: 0.25`**
   - 视觉射线从相机地面投影点前方 0.25 m 开始清除，与视觉检测下限一致。
   - 该设置只限制视觉层的清除起点，无法补回相机未观测到的障碍。
4. **`local_costmap` 的 `obstacle_max_range: 6.0` 与 `raytrace_max_range: 6.5`**
   - **作用**：局部图视觉层的标障上限和清扫上限。
   - **关系**：远大于局部画纸前沿（`1.95 m`），目的就是“局部图图层不卡脖子”；且 `6.5 > 6.0` 保证窗口内标过的红点一定能被扫干净。
5. **`global_costmap` 的 `visual_scan.obstacle_max_range: 6.0` 与 `raytrace_max_range: 8.0`**（起点：**车头相机 `visual_scan_frame`**）
   - **作用**：与原版单线激光全局距离（`6.0 m` 标障 / `8.0 m` 清扫）保持一致，提前规划绕路。
   - **关系**：
     - **`6.0` 对齐发送端 `6.0`**：节点发出的 6 m 内低矮障碍全部同步写入全局图；若实车 4~6 m 远处深度噪点明显，可同步把发送端 `max_obstacle_distance` 与此处收紧到 `2.2 ~ 3.5 m`；
     - **`清扫 8.0 > 标障 6.0`**：清扫半径比标障多出 `2.0 m`（且 `< scan_range_max = 10.0 m`），保证小车就算略微后退，之前标在远处的旧障碍也能被清干净，不留残影。


## 真机完整部署流程（MoveBot · 香橙派 RK3588 · ROS 2 Humble）

以下为在实车上**零源码侵入**部署并验收的完整流程（以 MoveBot + Orbbec Gemini 336L + LSLiDAR M10P 为例）：

### 1. 独立工作空间编译（不侵入原车 `~/movebot_ws/src/`）

```bash
mkdir -p ~/visual_avoidance_ws/src
# 将 nav2_visual_obstacle 放入 ~/visual_avoidance_ws/src/
source /opt/ros/humble/setup.bash
cd ~/visual_avoidance_ws
colcon build --symlink-install --packages-select nav2_visual_obstacle
source install/setup.bash
```

### 2. 相机驱动开启硬件去噪过滤（Orbbec Gemini 336L 强烈推荐）

开启 Gemini 336L 内置硬件去噪过滤可**零掉帧、零额外板端 CPU**，实测可减少 **30% ~ 44%** 的视觉冗余柱并显著压制双目远端飞点：

- **方式 A：持久化写入相机启动脚本（推荐，重启生效）**
  1. 先备份原启动脚本：
     ```bash
     cp ~/movebot_ws/scripts/start_rgbd.sh ~/movebot_ws/scripts/start_rgbd.sh.bak_before_hw_filter
     ```
  2. 在 `orbbec_camera` 的 `gemini_330_series.launch.py` 启动参数中追加：
     ```bash
     enable_hardware_noise_removal_filter:=true
     ```
- **方式 B：运行期在线热开关（无需重启相机）**
  ```bash
  ros2 service call /camera/set_filter orbbec_camera_msgs/srv/SetFilter \
    "{filter_name: 'HardwareNoiseRemovalFilter', filter_enable: true, filter_param: [0.2]}"
  ```
  > 若未开启硬件去噪，建议将 `min_points_per_cell` 从 `6` 适当调高至 `8`。

### 3. 解耦外参 TF 与真机参数启动

真机直接使用仓库自带的 [`config/visual_obstacle_real_params.yaml`](config/visual_obstacle_real_params.yaml)（已启用 `publish_camera_extrinsic_tf: true` 自动发布 `laser_link -> camera_link`，**免改原车 `robot_tf.yaml`**；如原车已发该 TF 则改为 `false` 避免冲突）：

```bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 launch nav2_visual_obstacle nav2_visual_obstacle.launch.py \
  params_file:=$(ros2 pkg prefix nav2_visual_obstacle)/share/nav2_visual_obstacle/config/visual_obstacle_real_params.yaml
```

### 4. Nav2 代价地图接入与协同调优

1. 先备份原车 `nav2_params.yaml`：
   ```bash
   cp ~/movebot_ws/src/movebot_nav/config/nav2_params.yaml \
      ~/movebot_ws/src/movebot_nav/config/nav2_params.yaml.bak_before_visual
   ```
2. 按上文「接入 Nav2 代价地图配置示例」将 `visual_obstacle_layer` 加入 `local_costmap` 与 `global_costmap`（置于 `inflation_layer` 之前）。
3. **重启 Nav2 安全守则**：若开发机通过跨版本 ROS 2（如本机 Jazzy 连板端 Humble）开着 `rviz2`，**重启板端 Nav2 前务必先关闭本机 `rviz2`**，防止跨版本 DDS 拖卡生命周期切换。
4. **控制器协同调优建议**：对于角速度受限（如 `max_vel_theta: 0.20`）的大转弯半径底盘，建议将 `RotationShimController.angular_dist_threshold` 调至 `0.45 rad`、`angular_disengage_threshold` 调至 `0.25 rad`，让车辆在离近距矮障 `> 1.5 m` 时提前原地转正绕行方向，避免大弧度切弯冲进盲区触发 `ClearEntireCostmap`。

### 5. 跨机 Wi-Fi / RViz2 调试与上线验收

- **2.4 GHz 弱信号 Wi-Fi 排障**：若本机 RViz2 卡顿或 ping 延迟偏高，取消勾选大流量话题（`/global_costmap/costmap`、`/camera/...`），仅保留 `/map`、`/scan`、`/local_costmap/costmap`、`/visual_obstacle/scan`、`/plan` 即可恢复流畅；
- **验收要点**：确认 `/visual_obstacle/scan` 稳定约 `10 Hz`、HUD `Gnd` 地面偏移正常跟踪、空旷地板无误报、放低矮纸箱/椅子能稳定在 `local_costmap` 标出并绕行；
- **一键回滚纯激光**：临时关闭只需把 `nav2_params.yaml` 两处 `visual_obstacle_layer.enabled` 设为 `false`；彻底还原只需用 `.bak_before_visual` 与 `.bak_before_hw_filter` 覆盖恢复、关闭相机硬件过滤并停掉视觉节点后重启 Nav2。

### 实车调优参考参数（MoveBot + Orbbec Gemini 336L 实测）

在香橙派 5 Plus（RK3588，ROS 2 Humble）+ 奥比中光 Gemini 336L（`640×480 @ 10 Hz`、`16UC1`、`depth_registration:=true`）+ LSLiDAR M10P 实车调试中，本分支已直接提供独立的真机配置 [`config/visual_obstacle_real_params.yaml`](config/visual_obstacle_real_params.yaml) 与仿真配置 [`config/visual_obstacle_sim_params.yaml`](config/visual_obstacle_sim_params.yaml)：

- **真机 vs 仿真核心差异**：
  - `publish_camera_extrinsic_tf`：真机 `true`（自动补发 `laser_link -> camera_link` 外参 TF），仿真 `false`；
  - `min_points_per_cell`：真机配合相机硬件去噪（`enable_hardware_noise_removal_filter:=true`）推荐 **`6`**（未开硬件滤波时可调至 `8`），仿真 **`4`**；
  - 两者均启用受约束地面平面拟合（`enable_ground_plane_fit: true`，`min_obstacle_height: 0.06`、`ground_slope_tolerance: 0.005`，自动吸收实车 `-4.8 cm ~ +2.3 cm` 地板起伏，零地板误报）与方案 A 激光去重（`lidar_use_best_effort_qos: false` 强制 `RELIABLE` 防断流、`lidar_max_age_sec: 1.5`）。
- **分支选择建议**：若实车场景存在大量**近距悬空障碍**（如高于 `0.55 m` 的椅背/桌面，抵近 `< 1 m` 走出相机上视场时 2D 障碍层下方 `+inf` 射线会误擦上方障碍），建议切换至 **`feat/VoxelLayer` 分支（3D 体素层双稀疏源版）**。
- **实测表现**：满帧率 **`10 Hz`** 输出，RK3588 单核 CPU 占用约 **`16 ~ 17%`**；开启方案 A 后可剔除 97% 以上的激光重合墙面与杂物柱。
