# MID360 + FAST-LIO + Localizer（ROS2 Humble）

## 1. 项目简介
这个仓库是一个基于 Livox MID360 的定位组合工程，包含 3 个功能包：

1. `livox_ros_driver2`：雷达驱动，发布点云和 IMU。
2. `fast_lio`（目录名 `FAST_LIO_ROS2-ros2`）：里程计与建图，输出 `/Odometry` 和体坐标点云，获得扫描点云pcd地图。
3. `localizer`：基于全局 PCD 地图做 ICP 重定位，输出全局里程计 `/relocalized_odom`。

典型数据流：

`MID360 -> /livox/lidar + /livox/imu -> FAST-LIO -> /cloud_registered_body + /Odometry -> localizer -> /relocalized_odom`

---

## 2. 环境与依赖

- Ubuntu 22.04
- ROS2 Humble
- C++17


依赖建议构建时报错缺少什么依赖就再去下什么依赖，因为有些包体可能是ros2自带的，而且有些依赖可能实际上没有使用


### 2.1 Livox SDK2
这是mid360驱动必须的，参考https://github.com/Livox-SDK/Livox-SDK2安装，修改ip也是参考改网址下的readme


## 3. 工作空间组织
请把三个包放在同一个 ROS2 工作空间 `src` 下，例如：

```text
<ws>/src/
  ├─ livox_ros_driver2
  ├─ FAST_LIO_ROS2-ros2
  └─ localizer
```

### 3.1 livox_ros_driver2
这是雷达驱动，主要作用就是处理雷达数据，发布雷达点云话题和imu数据话题
这个包体是我在原版基础上添加了过滤车体点云之后的版本，实际使用直接克隆原版即可，https://github.com/Livox-SDK/livox_ros_driver2
启动ros2 launch livox_ros_driver2 rviz_MID360_launch.py，用于可视化驱动点云，launch文件里的xfer_format   = 0
    ros2 launch livox_ros_driver2 msg_MID360_launch.py  为fastlio输出的点云，launch文件里的xfer_format   = 1

### 3.2 fast_lio
这是基于雷达和imu的快速建图和里程计算法，github上有许多版本，这里使用的是  https://github.com/Ericsii/FAST_LIO_ROS2
输入驱动的雷达和imu数据，输出里程计（当前雷达相对fast_lio启动时的位姿，xyz，旋转四元数），去畸变的雷达点云（用来icp定位），和雷达点云地图
保存地图需要通过service实现，rqt找到对应的service即可，请确保在mid360.yaml配置文件里填入了正确的保存地址

---

## 4. 编译
在工作空间根目录执行：

```bash
cd <ws>
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DROS_EDITION=ROS2 -DHUMBLE_ROS=humble
source install/setup.bash
```

说明：`-DROS_EDITION=ROS2 -DHUMBLE_ROS=humble` 是为了兼容当前仓库中的 `livox_ros_driver2` CMake 分支逻辑。

---

## 5. 启动流程（实机）

### 5.1 配置 Livox 网络
先修改：

- `livox_ros_driver2/config/MID360_config.json`

重点检查：

- `lidar_configs[0].ip`（雷达 IP）
- `host_net_info.*_ip`（主机网卡 IP）
- 端口是否与网段配置匹配

### 5.2 启动雷达驱动

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

### 5.3 启动 FAST-LIO

```bash
ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml
```

### 5.4 配置重定位
修改：

- `localizer/config/localizer.yaml`

至少要改：

- `pcd_path`：全局地图 pcd 绝对路径（不能为空）
- `x/y/z/yaw/pitch/roll`：初始位姿猜测
- `relocalize_times`：连续成功次数，达到后固定 `map<-local` 偏移

### 5.5 启动 Localizer

```bash
ros2 launch localizer localizer_launch.py
```

---

## 6. 关键话题

### 6.1 livox_ros_driver2
- 发布：`/livox/lidar`
- 发布：`/livox/imu`

### 6.2 fast_lio
- 订阅：`/livox/lidar`
- 订阅：`/livox/imu`
- 发布：`/cloud_registered_body`
- 发布：`/Odometry`

### 6.3 localizer
- 订阅：`/cloud_registered_body`
- 订阅：`/Odometry`
- 发布：`/relocalized_odom`
- 发布（可视化）：`/localizer/map_cloud`
- 发布（可视化）：`/localizer/filtered_body_cloud`

---

## 7. 参数匹配注意事项（重要）
`FAST-LIO` 的订阅类型和 `livox_ros_driver2` 的发布类型必须一致：

- 当 `FAST-LIO` 中 `preprocess.lidar_type = 1` 时，代码会按 `livox_ros_driver2/msg/CustomMsg` 订阅。
- 当 `preprocess.lidar_type != 1` 时，代码会按 `sensor_msgs/PointCloud2` 订阅。

请确保与 `livox_ros_driver2` 的 `xfer_format` 配套，不一致会导致 FAST-LIO 没有有效输入。

---

## 8. 快速自检

```bash
# 查看关键话题是否存在
ros2 topic list | grep -E "livox|Odometry|cloud_registered_body|relocalized_odom"

# 查看雷达话题类型（确认是否与 FAST-LIO 配置匹配）
ros2 topic info /livox/lidar

# 查看重定位输出
ros2 topic echo /relocalized_odom --once
```

---

## 9. 常见问题

### 9.1 FAST-LIO 没有点云/里程计输出
- 检查 `MID360_config.json` 的雷达 IP 与主机网卡 IP。
- 检查 `xfer_format` 与 `preprocess.lidar_type` 是否匹配。
- 检查 `/livox/lidar` 是否有数据、数据类型是否正确。

### 9.2 localizer 不发布 `/relocalized_odom`
- `pcd_path` 为空或文件不存在。
- ICP 连续成功次数未达到 `relocalize_times`。
- 初始位姿 `x/y/z/yaw/pitch/roll` 偏差过大。

### 9.3 地图点云看不到
`localizer` 的 `map_cloud` 只有在有订阅者时才发布；请先在 RViz 里订阅 `/localizer/map_cloud`。
