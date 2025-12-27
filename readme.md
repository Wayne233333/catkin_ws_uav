# PX4 Offboard Vision 仿真复现指南

通过下视相机识别红色实心圆圈，并在仿真中自动执行：起飞 → 巡航搜索 → 视觉对齐 → 悬停 3 秒 → 自动降落。本文档对环境准备、资源放置、构建与运行、参数调节及常见问题做了完整说明。

## 环境前置
- ROS Noetic、MAVROS、PX4-Autopilot 已正确安装。
- 使用 Gazebo classic
- 快速自检：在 PX4-Autopilot 路径下运行仿真，并能通过指令起飞。

```bash
make px4_sitl gazebo-classic
# 仿真启动后在 PX4 终端输入：
commander takeoff
```

## 资源准备
1) 将 `other_resources/red_disk` 复制到 `~/.gazebo/models`，用于在场景中插入红色圆盘目标。
2) 进入 `PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models`（注意是 models 目录），先备份 `iris` 文件夹后，用 `other_resources/iris` 覆盖之。
3) 将 `other_resources/plugins` 复制到 `PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic` 下的 `plugins` 目录，按照 Gazebo 插件编译流程构建，并给予执行权限。
4) 为 ROS 节点脚本赋予执行权限：

```bash
cd ~/catkin_ws/src/px4_offboard_vision/scripts
sudo chmod +x udp_image_publisher.py
sudo chmod +x offboard_vision_node.py
```

## 构建工作空间
删除旧的 build，重新编译并加载环境：

```bash
cd ~/catkin_ws
rm -rf build
catkin_make
source devel/setup.bash
```

## 运行仿真
（可选）打开 QGroundControl 观察状态与下视视频。

1) 启动 PX4 仿真并在无人机前方放置红色圆盘（模型名 red_disk）：

```bash
cd ~/PX4-Autopilot
make px4_sitl gazebo-classic_iris
```

2) 启动 offboard 控制：

```bash
cd ~/catkin_ws
roslaunch px4_offboard_vision offboard_vision.launch
```

## 节点说明与参数
- 主控制节点： [src/px4_offboard_vision/scripts/offboard_vision_node.py](src/px4_offboard_vision/scripts/offboard_vision_node.py)
- UDP 图像发布节点： [src/px4_offboard_vision/scripts/udp_image_publisher.py](src/px4_offboard_vision/scripts/udp_image_publisher.py)

关键参数（可在 launch/rosparam 中调整）：
- 任务逻辑
	- **takeoff_alt**: 起飞目标高度（米），默认 4.0。
	- **cruise_speed**: 巡航速度（m/s），默认 1.0。
	- **rate**: 主循环频率（Hz），默认 20。
- 视觉阈值（HSV 与几何）
	- **hue_low1/hue_high1, hue_low2/hue_high2**: 红色双峰 HSV 阈值（默认 0–10 和 170–180）。
	- **sat_low/sat_high, val_low/val_high**: 饱和度与亮度阈值（默认 120–255 / 70–255）。
	- **min_area**: 轮廓面积下限（像素），默认 150。
	- **min_circularity**: 圆度阈值，默认 0.5。
	- **min_radius**: 最小包围圆半径（像素），默认 8。
	- **morph_kernel**: 形态学内核大小，默认 5。
	- **use_clahe**: 是否对 V 通道做 CLAHE 增强。
- 调试与输出
	- **debug_image/publish_mask**: 发布带标注图与二值掩码开关。
	- 话题：`/downward_camera/debug`、`/downward_camera/mask`、`/downward_camera/detection`、`/downward_camera/detected`。
- 视觉对齐与降落逻辑
	- **target_x/target_y**: 期望像素坐标中心，默认 320 / 240。
	- **target_x_tol/target_y_tol**: 容差窗口（像素），默认 8 / 8。
	- **pixel_to_meter**: 像素误差到机体位移的比例（米/像素），需结合相机与高度标定，默认 0.005。
	- **max_xy_step**: 单步最大平移（米），默认 0.6。
	- 行为：对齐成功后悬停 3 秒，随后切换 `AUTO.LAND` 自动降落。

示例（在 launch 文件内加入参数）：

```xml
<node pkg="px4_offboard_vision" type="offboard_vision_node.py" name="offboard_vision_node" output="screen">
	<param name="takeoff_alt" value="4.0"/>
	<param name="cruise_speed" value="1.0"/>
	<param name="target_x" value="320"/>
	<param name="target_y" value="240"/>
	<param name="target_x_tol" value="50"/>
	<param name="target_y_tol" value="35"/>
	<param name="pixel_to_meter" value="0.005"/>
	<param name="max_xy_step" value="0.3"/>
	<param name="debug_image" value="true"/>
	<param name="publish_mask" value="true"/>
</node>
```

## 运行时验证
- 话题检查：

```bash
rostopic list
rostopic echo /downward_camera/detected
rostopic echo /downward_camera/detection
``` 

- 图像可视化：

```bash
rqt_image_view  # 选择 /downward_camera/debug 与 /downward_camera/mask
```

- 日志期望：
	- `Vision: frames=... detected=...`
	- 阶段切换：`Reached altitude -> cruise`、`Target detected -> align`、`Alignment done -> hover`、`Hover timeout reached -> land`

## 常见问题与排查
- Gazebo classic 兼容性：终端会提示到期信息，仍可使用；建议后续迁移到新 Gazebo 并参考官方迁移指南。
- 无法接收相机图像：
	- 确认 `udp_image_publisher.py` 的 UDP 端口与 Gazebo 插件输出一致（默认 5601）。
	- 观察 `roslaunch` 日志是否有 `No frame from UDP stream`，必要时降低帧率或调整管线。
- PX4 进入 failsafe：
	- 确保 offboard 模式下持续发布位置 setpoint（本节点在降落阶段仍发布以防止失联）。
	- 通过 QGC 或 `mavros` 话题检查状态机与模式切换是否成功。

## 项目结构
- 主要目录：
	- 工作空间：`~/catkin_ws`
	- 控制节点与图像节点：`src/px4_offboard_vision/scripts`
	- 启动文件：`src/px4_offboard_vision/launch`
	- Gazebo 模型与插件：`PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic`

---
如需更多参数调优（HSV、像素到米比例、对齐步长等），可在 `offboard_vision.launch` 中直接通过 `rosparam` 修改并复测。建议先在仿真中验证，再用于实机。 