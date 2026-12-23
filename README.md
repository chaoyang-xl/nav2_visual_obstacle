# visual_obstacle_avoidance

面向单线激光雷达移动机器人的 **ROS 2 深度视觉避障功能包**（C++17，同时兼容 **ROS 2 Humble** 与 **ROS 2 Jazzy**）。

用于弥补单线 2D 激光雷达无法检测**低矮地面障碍**（如矮纸箱、路沿、地锁）和**悬挑障碍**（如桌沿、货架边）的盲区，并以独立 `ObstacleLayer` 无侵入式接入 Nav2 代价地图。

## 核心特性

- **双深度编码自动识别**：自动兼容实车 `16UC1`（毫米，如奥比中光 Gemini 336L）与仿真 `32FC1`（米，Gazebo 深度相机）。
- **零源码侵入解耦接入**：内置可选静态外参 TF 发布（`publish_camera_extrinsic_tf`），无需修改原机器人底盘/导航源码。
- **2D 垂直柱体素去噪**：按水平网格柱 `(ix, iy)` 统计障碍像素密度，既能干净滤除孤立飞点，又不会把 8~11 cm 矮路沿沿 Z 轴切碎漏检。
- **近距底边盲区防误擦保护**：障碍物贴近车头压入画面底边时，虚拟激光自动置 `NaN` 禁止误擦，改由仅标记不清除的点云源兜底锁住障碍。
- **严谨空地动态清除**：仅在某方向明确观测到足够数量的有效地面点或远景点时才发布 `+inf` 清除旧障碍，黑区/反光/视野外一律发 `NaN` 不误清。
- **全参数在线热调**：高度、距离、去噪、帧步长（`frame_stride`）、像素步长（`pixel_stride`）均支持 `ros2 param set` 实时生效，无需重启节点。

## 目录结构

```text
visual_obstacle_avoidance/
├── CMakeLists.txt
├── LICENSE
├── README.md
├── package.xml
├── config/
│   └── visual_obstacle_params.yaml      # 全量参数配置文件
├── imgs/
│   └── Nav2_Distance.png                # 视觉与 Nav2 距离区间对照图
├── launch/
│   └── visual_obstacle_avoidance.launch.py
└── src/
    └── depth_obstacle_node.cpp          # 核心处理节点（C++17）
```

## 算法流程

```text
深度图 (/camera/depth/image_raw) + 相机内参 (/camera/depth/camera_info) + TF 树
  │
  ├─ [1] 帧级/像素级降采样 (frame_stride / pixel_stride) & 编码解码 (16UC1 / 32FC1)
  ├─ [2] TF 反投影到地面坐标系 base_footprint (z = 0)，自动发布水平投影帧 visual_scan_frame
  ├─ [3] 高度四分区过滤 + 水平距离 [0.25, 3.00]m + 横向 |y| <= 2.00m 裁剪
  │        z > max_obstacle_height                       ──► 忽略（横梁/天花板）
  │        min_h + slope * d <= z <= max_obstacle_height ──► 障碍点（累计体素与 2D 柱计数）
  │        min_ground_height <= z < min_h + slope * d    ──► 有效地面点（空地清除投票）
  │        z < min_ground_height                         ──► 异常地下噪点（丢弃）
  ├─ [4] 2D 垂直柱体素去噪 (col_count >= min_points_per_cell)
  ├─ [5] 近距底边盲区防误擦保护 (<= 0.50m 且压底边 15% 或前方无地面 -> scan 置 NaN)
  └─ [6] 双源输出接入 Nav2 独立图层 visual_obstacle_layer
           ├─ /visual_obstacle/scan    (LaserScan, visual_scan_frame, 标记 + 射线清除)
           ├─ /visual_obstacle/points  (PointCloud2, base_footprint, 仅标记兜底)
           └─ /visual_obstacle/markers (MarkerArray, RViz 扇形检测区可视化，按需发布)
```

## 话题与坐标系

### 订阅话题

| 话题（默认值） | 类型 | 说明 |
| --- | --- | --- |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | 深度图（自动识别 `16UC1` / `32FC1`） |
| `/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | 相机内参（`fx, fy, cx, cy`） |

### 发布话题

| 话题（默认值） | 类型 | 坐标系 | 说明 |
| --- | --- | --- | --- |
| `/visual_obstacle/scan` | `sensor_msgs/msg/LaserScan` | `visual_scan_frame` | 虚拟 2D 激光（供 Nav2 标记 + 射线清除） |
| `/visual_obstacle/points` | `sensor_msgs/msg/PointCloud2` | `base_footprint` | 去噪后的 3D 障碍物点云（供 Nav2 近距仅标记兜底） |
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
colcon build --symlink-install --packages-select visual_obstacle_avoidance
source install/setup.bash
```

启动节点：

```bash
# 实车运行（使用系统时钟）
ros2 launch visual_obstacle_avoidance visual_obstacle_avoidance.launch.py

# Gazebo 仿真运行
ros2 launch visual_obstacle_avoidance visual_obstacle_avoidance.launch.py use_sim_time:=true

# 指定自定义参数文件
ros2 launch visual_obstacle_avoidance visual_obstacle_avoidance.launch.py \
  params_file:=/path/to/your_params.yaml
```

## 常用参数与在线热调

完整参数与中文说明见 [`config/visual_obstacle_params.yaml`](config/visual_obstacle_params.yaml)。常用参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `publish_camera_extrinsic_tf` | `false` | 仿真设为 `false`；实车若原工程未发 `laser_link -> camera_link` 则设为 `true` |
| `min_obstacle_height` | `0.06` m | 最小障碍高度（低于视为地面/地垫忽略） |
| `max_obstacle_height` | `1.20` m | 最大障碍高度（建议设为整车高度 + 10~15 cm） |
| `ground_slope_tolerance` | `0.005` | 随距离放宽的地面坡度/俯仰误差补偿（有效下限 = `min_h + slope * d`） |
| `min_obstacle_distance` / `max_obstacle_distance` | `0.25` / `3.00` m | 水平检测距离范围（相对相机地面投影点） |
| `frame_stride` | `1` | 帧采样步长（`1` = 逐帧处理；`2`/`3` = 每 2/3 帧处理 1 帧，按硬件负载调节） |
| `pixel_stride` | `2` | 像素降采样步长（`2` 表示每 2×2 采 1 点） |
| `min_points_per_cell` | `4` | 2D 垂直柱内最少障碍像素数（过滤孤立飞点） |
| `min_ground_points_per_beam` | `3` | 单射线确认前方为空地所需的最少地面/远景像素数 |

在线热调示例（无需重启）：

```bash
# 调高地面过滤门槛
ros2 param set /depth_obstacle_node min_obstacle_height 0.08
# 远处地板轻微误报时调大坡度补偿
ros2 param set /depth_obstacle_node ground_slope_tolerance 0.012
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
  observation_sources: visual_scan visual_points
  visual_scan:
    topic: /visual_obstacle/scan
    sensor_frame: visual_scan_frame
    data_type: "LaserScan"
    clearing: true
    marking: true
    inf_is_valid: true
    raytrace_max_range: 6.5
    raytrace_min_range: 0.15
    obstacle_max_range: 6.0
    obstacle_min_range: 0.15
    max_obstacle_height: 2.0
    min_obstacle_height: -0.5      # 必须 <= 0，避免误滤 z=0 的虚拟 2D 激光
    observation_persistence: 0.0
    expected_update_rate: 0.0
  visual_points:
    topic: /visual_obstacle/points
    sensor_frame: base_footprint
    data_type: "PointCloud2"
    clearing: false
    marking: true
    obstacle_max_range: 6.0
    obstacle_min_range: 0.15
    max_obstacle_height: 2.0
    min_obstacle_height: -0.5
    observation_persistence: 0.0
    expected_update_rate: 0.0
```

### 2. `global_costmap`（近距限幅，防止远距噪声污染全局图）

```yaml
plugins: ["static_layer", "obstacle_layer", "visual_obstacle_layer", "inflation_layer"]

visual_obstacle_layer:
  plugin: "nav2_costmap_2d::ObstacleLayer"
  enabled: true
  footprint_clearing_enabled: false
  combination_method: 1
  observation_sources: visual_scan visual_points
  visual_scan:
    topic: /visual_obstacle/scan
    sensor_frame: visual_scan_frame
    data_type: "LaserScan"
    clearing: true
    marking: true
    inf_is_valid: true
    raytrace_max_range: 3.0        # 相机前方 <= 3.0m 触发动态清除
    raytrace_min_range: 0.15
    obstacle_max_range: 2.2        # 相机前方 <= 2.2m 才写入全局图
    obstacle_min_range: 0.15
    max_obstacle_height: 2.0
    min_obstacle_height: -0.5
    observation_persistence: 0.0
    expected_update_rate: 0.0
  visual_points:
    topic: /visual_obstacle/points
    sensor_frame: base_footprint
    data_type: "PointCloud2"
    clearing: false
    marking: true
    obstacle_max_range: 1.2        # 车中心 <= 1.2m（相机前方 ~0.65m）近距盲区兜底
    obstacle_min_range: 0.15
    max_obstacle_height: 2.0
    min_obstacle_height: -0.5
    observation_persistence: 0.0
    expected_update_rate: 0.0
```
## 距离参数配置

![机器人视觉感知与 Nav2 距离区间对照图](imgs/Nav2_Distance.png)

### 1. `visual_obstacle_params.yaml`（发送端：8 个距离参数）

这里所有水平距离均以**车头相机（`visual_scan_frame`）**为起点（对应 [`config/visual_obstacle_params.yaml`](config/visual_obstacle_params.yaml)）：

1. **`min_depth_raw: 0.20`**（相机原始斜距下限）
   - **作用**：滤掉深度相机硬件近距盲区里的乱码像素（`< 0.20 m` 直接丢弃）。
   - **关系**：必须 **`≤ min_obstacle_distance (0.25)`**，否则会抢在检测下限之前把近处点砍掉。
2. **`max_depth_raw: 4.50`**（相机原始斜距上限）
   - **作用**：`> 4.50 m` 的像素不再当障碍算，只用于给“空地清除”投票。
   - **关系**：必须 **`≥ max_obstacle_distance (3.00)`**，否则 3 m 还没到就被提前截断。
3. **`min_obstacle_distance: 0.25`**（最小障碍检测水平距离）
   - **作用**：距相机 `< 0.25 m` 的点不标障碍、也不当空地清除。
   - **关系**：与 Nav2 的 `obstacle_min_range (0.15)` **取较大值生效**（`max(0.25, 0.15) = 0.25 m`）。Nav2 故意设更小，把最近距离的控制权完全交给视觉节点。
4. **`max_obstacle_distance: 3.00`**（最大障碍检测水平距离）
   - **作用**：决定视觉节点往外发 `/visual_obstacle/scan` 和 `/visual_obstacle/points` 的最远障碍距离；`> 3.00 m` 的有效点转而作为“远景空地证据”。
   - **关系**：与 Nav2 的 `obstacle_max_range`**取较小值生效**：    
     - 进 `local_costmap` 时受画纸限制（5×5 窗口只够到 `1.95 m`）；
     - 进 `global_costmap` 时受全局图 `2.2 m` 截断；
     - 以后想让全局图标到 `3.5 m`，必须**先改大这个数，再改大全局图的 `obstacle_max_range`**。
5. **`max_lateral_distance: 2.00`**（左右横向半宽 `|y| ≤ 2.00 m`）
   - **作用**：在相机前方只保留左右各 `2 m`（总宽 `4 m`）内的障碍，忽略侧边太远的杂物。
   - **关系**：Nav2 没有单独的横向裁剪参数，它完全在发送端独立生效（比 `local_costmap` 半宽 `2.5 m` 略窄）。
6. **`near_blind_guard_distance: 0.50`**（近距底边盲区保护距离）
   - **作用**：障碍距相机 `≤ 0.50 m` 且压到图像底边 15%（或前方无地板）时，`visual_scan` 改发 `NaN` 禁止误擦。
   - **关系**：与全局图 **`visual_points.obstacle_max_range (1.2 m)`** 强配对——点云以车中心起算，换算到车头相机是 `1.2 - 0.55 = 0.65 m`，**必须大于 `0.50 m`** 才能无缝接棒锁住障碍。
7. **`scan_range_min: 0.20`**（写进 `LaserScan` 消息头的最小标称量程）
   - **作用**：声明虚拟激光的合法测距下限。没什么作用，在最开始需要大于等于 `min_obstacle_distance` 过滤之后才会进行生成，最开始已经需要大于 `min_obstacle_distance` 了。
   - **关系**：应 `≤ min_obstacle_distance (0.25)`（代码内部也会自动取两者较小值），避免 Nav2 把合法近距射线当无效丢弃。
8. **`scan_range_max: 10.0`**（写进 `LaserScan` 消息头的最大标称量程）
   - **作用**：声明虚拟激光最大量程，同时也是 Nav2 处理 `+inf` 清除射线时的终点距离。但本质和min不一样，方便替换inf数据以用来后续清扫障碍层。
   - **关系**：**必须明显大于 Nav2 里所有的 `obstacle_max_range` 和 `raytrace_max_range`**（目前最大 `6.5 m`），确保 `+inf` 只清扫、绝不在远端画出假弧线障碍。

------

### 2. Nav2 配置 `nav2_params.yaml`（接收端：6 组距离参数）

对应上面接入示例中的 `local_costmap` 与 `global_costmap`：

1. **`local_costmap` 的 `width: 5` / `height: 5`**（起点：**车中心 `base_footprint`**）
   - **作用**：局部滚动地图的“画纸大小”（车中心前后左右各 `2.50 m`）。
   - **关系**：减去相机在车头 `+0.55 m`，画纸前沿只够到相机前方 **`1.95 m`**——它直接卡死了 `local_costmap` 的实际视觉上限（扩成 `6×6` 则变为 `2.45 m`）。
2. **`obstacle_min_range: 0.15`**（`local` 与 `global` 共用）
   - **作用**：Nav2 忽略 `< 0.15 m` 的障碍观测。
   - **关系**：特意设得比发送端 `min_obstacle_distance (0.25)` 更小，相当于全放行，避免两头重复卡死。
3. **`raytrace_min_range: 0.15`**（`visual_scan` 专属）
   - **作用**：射线追踪清除从传感器前方 `0.15 m` 处开始往外清白。
   - **关系**：与 `obstacle_min_range (0.15)` 对齐，小于发送端 `0.25 m`，确保所有曾标过障碍的区域都在清扫起点之内。
4. **`local_costmap` 的 `obstacle_max_range: 6.0` 与 `raytrace_max_range: 6.5`**
   - **作用**：局部图视觉层的标障上限和清扫上限。
   - **关系**：故意设得**远大于**发送端 `3.0 m` 和画纸前沿 `1.95 m`，目的就是“局部图图层不卡脖子”；且 `6.5 > 6.0` 保证窗口内标过的红点一定能被扫干净。
5. **`global_costmap` 的 `visual_scan.obstacle_max_range: 2.2` 与 `raytrace_max_range: 3.0`**（起点：**车头相机 `visual_scan_frame`**）
   - **作用**：全局图里真正起二次限幅作用的开关。
   - **关系**：    
     - **`2.2 < 发送端 3.0`**：从节点发来的 3 m 数据中，只把近处更准的 `2.2 m` 写进全局图，防止远处噪点污染全局路线；
     - **`清扫 3.0 > 标障 2.2`**：清扫半径比标障多出 `0.8 m`（刚好对齐发送端 `3.0 m`），保证小车就算略微后退，之前标在 `2.2 m` 的旧障碍也能被清干净，不留残影。
6. **`global_costmap` 的 `visual_points.obstacle_max_range: 1.2`**（起点：**车中心 `base_footprint`**）
   - **作用**：全局图只标不清的点云兜底半径。
   - **关系**：换算到车头相机 = `1.2 - 0.55 = 0.65 m`，与发送端 `near_blind_guard_distance (0.50 m)` 形成 `15 cm` 重叠，既兜住底边盲区，又不把 `> 0.65 m`、自身不带清除功能的点云重复标进全局图里。


## 实车部署检查清单

1. 核对相机驱动发布的深度图话题与内参话题，更新 `depth_image_topic` 与 `camera_info_topic`。
2. 运行 `ros2 run tf2_ros tf2_echo laser_link camera_link` 检查外参 TF：
   - 若原工程尚未发布，将 `publish_camera_extrinsic_tf` 设为 `true` 并填入标定外参；
   - 若原工程已发布，保持 `false` 避免重复广播冲突。
3. 若相机驱动以 30 Hz 运行且机载算力紧张，可将 `frame_stride` 设为 `2` 或 `3`（或直接在相机驱动中设为 10~15 Hz）。
4. 临时回退纯激光模式：将 `nav2_params.yaml` 中两处 `visual_obstacle_layer.enabled` 设为 `false` 即可。
