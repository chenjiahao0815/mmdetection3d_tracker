# mmdetection3d_tracker

ROS 2 Humble C++ 节点，识别汽车，按检测框中心跨帧估计地图系平面速度。包中包含 ONNX 权重。

## 构建与运行

需要 Eigen3、ROS 2 Humble 和 ONNX Runtime C++ SDK。本机使用 ONNX Runtime 1.16.3 GPU 版。如果 SDK 安装在自定义位置，可以设置 ONNXRUNTIME_ROOT。默认使用 CUDA，CPU 运行可将 use_cuda 设为 false。

在工作区根目录执行

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths pkgs/mmdetection3d_tracker --packages-select mmdetection3d_tracker
source install/setup.bash
ros2 launch mmdetection3d_tracker tracker.launch.xml
```

自定义参数文件可通过 `params_file:=/absolute/path/tracker.yaml` 传入。录包回放时将 use_sim_time 设为 true，播放 /clock、/tf、/tf_static、/map 及对应的点云话题。地图 QoS 为可靠、瞬态本地，点云使用 SensorDataQoS。

## 处理流程

1. 默认接收 /ground_map_filter/non_ground。按点云采集时刻查询 TF，在 map 系应用高度范围、到 base_footprint 的水平半径和到地图占据格的四邻域距离。地图范围外的点保留。处理频率、过期点云过滤、地图要求和定位跳变保护见 config/tracker.yaml。
2. 保留筛选后每个点的原始位置与可用强度，在雷达坐标系调用 CenterPoint。若输入话题已经转换坐标，请将 lidar_frame 指向实际雷达。XYZ 输入的强度补零，单帧时间差为零。模型内部使用 0.2 m pillar 编码，每柱最多 20 个点；前处理没有额外的下采样或聚类。
3. 解码 nuScenes car 检测头，按置信度阈值和 Circle NMS 保留汽车框。变换框的几何中心和方向至 map 系，用原 dynamic_obstacle_filter 的二维匀速卡尔曼实现估计 vx、vy。跨帧按预测中心距离和框尺寸一对一关联，用窗口位移、速度阈值、起停确认时间判定动静。短时漏检保留轨迹以便重新匹配。
4. RViz 的 Fixed Frame 设为 map，添加 MarkerArray 话题 /mmdetection3d_tracker/markers。方框为检测到的汽车，标签显示 ID、状态和滤波速度（m/s），运动时的箭头表示一秒速度向量。pending 表示尚未确认动静。

## 模型

随包安装的 models/centerpoint_pillar02_nus.onnx 由 MMDeploy 1.3.1 的 voxel-detection_onnxruntime_dynamic 配置导出。[MMDetection3D 官方权重](https://download.openmmlab.com/mmdetection3d/v1.0.0_models/centerpoint/centerpoint_02pillar_second_secfpn_circlenms_4x8_cyclic_20e_nus/centerpoint_02pillar_second_secfpn_circlenms_4x8_cyclic_20e_nus_20220811_031844-191a3822.pth) 对应 centerpoint_pillar02_second_secfpn_head-circlenms_8xb4-cyclic-20e_nus-3d 配置。model_path 支持同一输入几何、检测头布局及类别顺序的兼容 ONNX 模型。

该权重使用 nuScenes 多帧数据训练。车上单帧、地面剔除及零强度输入条件下，需用本车标注数据评估漏检、误报及低速判定。
