# nav2_visual_obstacle

面向单线激光雷达移动机器人的 **ROS 2 深度视觉避障功能包**（C++17）。本分支发布一份光学坐标系下的 XYZ 点云，由 Nav2 的独立 `VoxelLayer` 完成三维清除与障碍标记。保留原工程的雷达层、静态层和膨胀层。

## 核心特性

- **单点云、单观测源**。局部和全局视觉层各订阅一次 `/visual_obstacle/points`，同一个 `visual_cloud` 同时启用标记和清除。
- **兼容两种深度编码**。`16UC1` 默认按毫米解码，`32FC1` 按米解码。零值、负值、NaN 和无穷大不生成射线端点。
- **分开管理采集和过滤**。相机话题、外参和采样在节点 YAML 中设置。高度、距离和体素参数在对接工程的 Nav2 配置中设置。

## 目录结构

```text
nav2_visual_obstacle/
├── CMakeLists.txt
├── LICENSE
├── README.md
├── package.xml
├── config/
│   └── visual_obstacle_params.yaml      # 视觉节点参数配置文件
├── imgs/
│   ├── Nav2_Distance.png
│   └── Nav2_Height.png
├── launch/
│   └── nav2_visual_obstacle.launch.py
└── src/
    └── depth_obstacle_node.cpp
```

## 算法流程

```text
深度图 + CameraInfo → 解码、采样、反投影 → PointCloud2
  ├─ local_costmap  → visual_obstacle_layer → 局部避障
  └─ global_costmap → visual_obstacle_layer → 全局规划
```

Nav2 按时间戳将点云转换到各代价地图坐标系。观测源先筛选高度，再从相机光心沿三维射线清除已观测空间，最后标记有效障碍并投影至二维地图。地面命中不会被扩展为无限长射线。没有新观测时，旧障碍可能残留。

## 话题与坐标系

### 订阅话题

| 话题 | 类型 | 用途 |
| --- | --- | --- |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | 深度图 |
| `/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | 对应深度图的内参 |

### 发布话题

| 话题 | 类型 | 坐标系 |
| --- | --- | --- |
| `/visual_obstacle/points` | `sensor_msgs/msg/PointCloud2` | 深度图的光学帧，包含地面和障碍物 |

### 依赖 TF 链

```text
map → odom_ekf → base_footprint → … → laser_link → camera_link → … → 相机光学帧
```

`sensor_frame: ""` 让 Nav2 使用点云的 `header.frame_id`。用相机实际光学帧核对 TF。若深度已对齐到彩色图，须确认内参与光学帧同样对应对齐后的图像。

## 编译与启动

将本包放入工作空间的 `src/`，在已加载 ROS 2 环境的工作空间根目录执行。

```bash
colcon build --symlink-install --packages-select nav2_visual_obstacle
source install/setup.bash

# 实车：先启动相机和 TF，再单独启动视觉节点
ros2 launch nav2_visual_obstacle nav2_visual_obstacle.launch.py
```

需要自定义参数时追加 `params_file:=/绝对路径/visual_obstacle_params.yaml`。连接已有仿真时追加 `use_sim_time:=true`。本分支默认 `voxel_mode: true`，相机节点只发布单点云。

使用 MoveBot 仿真时，先核对仿真包 `config/nav2_params_sim.yaml` 中的两张代价地图已按下文配置，再运行下列命令。它会同时启动相机、视觉节点与 Nav2，请勿重复启动。对接自有机器人无需安装仿真包。

```bash
ros2 launch movebot_gazebo_sim sim_visual_avoidance.launch.py
```

## 常用参数与在线热调

[视觉节点参数](config/visual_obstacle_params.yaml) 只管理点云生成。改动话题、QoS 或外参后重启节点。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `frame_stride` | `1` | 每 N 帧处理一帧 |
| `pixel_stride` | `2` | 横纵每 N 个像素采样一次，步长越大越容易漏掉远处矮物体 |
| `depth_unit_scale` | `0.001` | 16 位深度到米的转换系数 |
| `use_best_effort_qos` | `false` | 驱动只提供 BEST_EFFORT 时设为 true |
| `publish_camera_extrinsic_tf` | `false` | 仅在缺少相机外参且已核对标定值时启用 |

```bash
ros2 param set /depth_obstacle_node pixel_stride 1
ros2 param set /depth_obstacle_node frame_stride 2
```

## 接入 Nav2 代价地图配置示例

在对接方原有的 `nav2_params.yaml` 中配置局部和全局代价地图。下面给出 MoveBot 的插件顺序、原激光层和视觉层。激光雷达使用 `/scan`，相机使用 `/visual_obstacle/points`。两者各自标记和清除，最后统一膨胀。

- 保留原工程的 `obstacle_layer`、`static_layer`、`inflation_layer` 及其他插件的参数。下方激光参数仅供核对，已有雷达配置时不要重复添加或覆盖。
- 在已有 `plugins` 中将 `visual_obstacle_layer` 放到 `inflation_layer` 前。由 main 升级时，直接替换原来的视觉层整段，移除 `visual_scan` 子项。
- 两处 `visual_cloud.topic` 须与 `output_points_topic` 一致。修改后重启 Nav2。

**Humble 手动接入**时，两张地图都要将 `visual_cloud.min_obstacle_height` 从 `-0.05` 改为 `0.06`，并移除图层外层的 `min_obstacle_height`。上游 [Humble](https://github.com/ros-navigation/navigation2/blob/humble/nav2_costmap_2d/plugins/voxel_layer.cpp#L176-L202) 缺少 [Jazzy 的图层标记高度下限判断](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_costmap_2d/plugins/voxel_layer.cpp#L184-L192)，因此低于 6 cm 的点也不参与清除。Jazzy 直接使用下方配置。

### 1. `local_costmap`

配置位置为 `local_costmap.local_costmap.ros__parameters`。以下片段以该层级为起点。

```yaml
plugins: ["obstacle_layer", "visual_obstacle_layer", "inflation_layer"]

# 单线激光雷达（保留原工程配置）
obstacle_layer:
  plugin: "nav2_costmap_2d::ObstacleLayer"
  enabled: true
  footprint_clearing_enabled: false
  combination_method: 1
  observation_sources: scan
  scan:
    topic: /scan
    sensor_frame: laser_link
    data_type: "LaserScan"
    clearing: true
    marking: true
    inf_is_valid: true
    raytrace_max_range: 4.0
    raytrace_min_range: 0.05
    obstacle_max_range: 3.5
    obstacle_min_range: 0.05
    max_obstacle_height: 2.0
    min_obstacle_height: 0.0
    observation_persistence: 0.0
    expected_update_rate: 0.0

# 深度相机（单点云）
visual_obstacle_layer:
  plugin: "nav2_costmap_2d::VoxelLayer"
  enabled: true
  footprint_clearing_enabled: false
  combination_method: 1
  origin_z: -0.035
  z_resolution: 0.08
  z_voxels: 16
  mark_threshold: 0
  unknown_threshold: 15
  publish_voxel_map: false
  min_obstacle_height: 0.06  # 图层标障下限（m），Humble 移除此行
  max_obstacle_height: 1.20
  observation_sources: visual_cloud
  visual_cloud:
    topic: /visual_obstacle/points
    sensor_frame: ""  # 使用点云 header.frame_id，即相机光学帧
    data_type: "PointCloud2"
    clearing: true
    marking: true
    raytrace_max_range: 6.5
    raytrace_min_range: 0.25
    obstacle_max_range: 6.0
    obstacle_min_range: 0.25
    max_obstacle_height: 1.20
    min_obstacle_height: -0.05  # 观测源接收下限（m），Humble 改为 0.06
    observation_persistence: 0.0
    expected_update_rate: 0.0
```

### 2. `global_costmap`

配置位置为 `global_costmap.global_costmap.ros__parameters`。以下片段以该层级为起点。

```yaml
plugins: ["static_layer", "obstacle_layer", "visual_obstacle_layer", "inflation_layer"]

# 单线激光雷达（保留原工程配置）
obstacle_layer:
  plugin: "nav2_costmap_2d::ObstacleLayer"
  enabled: true
  footprint_clearing_enabled: false
  combination_method: 1
  observation_sources: scan
  scan:
    topic: /scan
    sensor_frame: laser_link
    data_type: "LaserScan"
    clearing: true
    marking: true
    inf_is_valid: true
    raytrace_max_range: 8.0
    raytrace_min_range: 0.05
    obstacle_max_range: 6.0
    obstacle_min_range: 0.05
    max_obstacle_height: 2.0
    min_obstacle_height: 0.0
    observation_persistence: 0.0
    expected_update_rate: 0.0

# 深度相机（单点云）
visual_obstacle_layer:
  plugin: "nav2_costmap_2d::VoxelLayer"
  enabled: true
  footprint_clearing_enabled: false
  combination_method: 1
  origin_z: -0.035
  z_resolution: 0.08
  z_voxels: 16
  mark_threshold: 0
  unknown_threshold: 15
  publish_voxel_map: false
  min_obstacle_height: 0.06  # 图层标障下限（m），Humble 移除此行
  max_obstacle_height: 1.20
  observation_sources: visual_cloud
  visual_cloud:
    topic: /visual_obstacle/points
    sensor_frame: ""  # 使用点云 header.frame_id，即相机光学帧
    data_type: "PointCloud2"
    clearing: true
    marking: true
    raytrace_max_range: 8.0
    raytrace_min_range: 0.25
    obstacle_max_range: 6.0
    obstacle_min_range: 0.25
    max_obstacle_height: 1.20
    min_obstacle_height: -0.05  # 观测源接收下限（m），Humble 改为 0.06
    observation_persistence: 0.0
    expected_update_rate: 0.0
```

## 距离与高度示意图

![视觉标障与射线清除距离](imgs/Nav2_Distance.png)

![Humble 和 Jazzy 的高度过滤](imgs/Nav2_Height.png)

## 距离参数配置

| 观测源参数 | 局部地图 | 全局地图 | 含义 |
| --- | ---: | ---: | --- |
| `obstacle_min_range` | 0.25 m | 0.25 m | 标记下限 |
| `obstacle_max_range` | 6.00 m | 6.00 m | 标记上限 |
| `raytrace_min_range` | 0.25 m | 0.25 m | 射线清除起点 |
| `raytrace_max_range` | 6.50 m | 8.00 m | 射线清除上限 |

标障距离按相机光心到观测点的三维距离计算。清除范围受实测端点和地图边界限制。5 m × 5 m 局部地图中，若相机在车中心正前方约 0.55 m，则正前方可用范围约为 1.95 m。

体素网格 `origin_z: -0.035`、`z_resolution: 0.08`、`z_voxels: 16`，覆盖 −0.035 至 1.245 m。调整高度时要同时确认相机原点与标障高度在网格内。该分支使用固定高度阈值，需实测坡道、俯仰误差和远处地面噪声。

## 实车部署检查清单

1. 核对相机话题、单位和 QoS。检查相机光学帧到两张地图的 TF，避免重复发布外参。
2. 在 RViz 查看原始点云和两张代价地图。点云中应能看到地面，平地不应在地图中形成连续障碍。
3. 静止测试低矮箱体、远处路沿和移走障碍后的清除效果。Humble 需特别检查仅剩地面可见时的残影。
4. 回退时在两张地图的插件列表移除视觉层，保留其他插件并重启 Nav2。

```bash
ros2 topic info /visual_obstacle/points
ros2 param get /local_costmap/local_costmap visual_obstacle_layer.plugin
ros2 param get /global_costmap/global_costmap visual_obstacle_layer.observation_sources
ros2 param get /local_costmap/local_costmap visual_obstacle_layer.visual_cloud.min_obstacle_height
```
