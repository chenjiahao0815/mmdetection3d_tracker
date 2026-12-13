# mmdetection3d_tracker

ROS 2 Humble 的近场汽车跟踪节点。CenterPoint 提供汽车类别、位置和朝向，地图系点簇提供连续的运动轨迹。只有两路都支持运动时才输出动态汽车。默认筛选本帧可见点质心距自车 10 m 以内的车辆。

## 构建和启动

依赖 Eigen3、ROS 2 Humble 和 ONNX Runtime C++ SDK。本机验证使用 ONNX Runtime GPU 1.22.0、CUDA 12 和 cuDNN 9。脚本 tools/runtime.bash 读取已设置的 ONNXRUNTIME_ROOT，未设置时查找本机用户目录下的 .local/opt/onnxruntime-gpu-1.22.0，并将本机 NVIDIA Python 包中的库目录添加到当前终端环境。在 vehicle_total 下执行以下命令。

```bash
source /opt/ros/humble/setup.bash
source pkgs/mmdetection3d_tracker/tools/runtime.bash
cd ws
colcon build --base-paths ../pkgs/mmdetection3d_tracker --packages-select mmdetection3d_tracker
colcon test --base-paths ../pkgs/mmdetection3d_tracker --packages-select mmdetection3d_tracker --return-code-on-test-failure
source install/setup.bash
ros2 launch mmdetection3d_tracker tracker.launch.xml
```

本机已构建。在新终端从 vehicle_total 启动时只需要以下三行。

```bash
source ws/install/setup.bash
source pkgs/mmdetection3d_tracker/tools/runtime.bash
ros2 launch mmdetection3d_tracker tracker.launch.xml
```

默认输入 /ground_map_filter/non_ground，地图 /map 必须可靠且持久。回放需要 /clock、/tf、/tf_static、/map 和点云。设置 use_sim_time 为 true。MK38 使用 /vanjee/lidar，临时设 z_min 为 0.50。MK24 使用 /vanjee/non_ground，保留 z_min 为 -0.50。可将参数文件通过 params_file 传入 launch，也可用 ros2 run 覆盖参数。下面是 MK38 回放时的节点命令。

```bash
ros2 run mmdetection3d_tracker tracker --ros-args \
  --params-file "$(ros2 pkg prefix --share mmdetection3d_tracker)/config/tracker.yaml" \
  -p use_sim_time:=true -p cloud_topic:=/vanjee/lidar -p z_min:=0.50
```

## 如何读代码

1. src/node.cpp 和 src/cloud.cpp 用同一轮筛选保留两份坐标。按点云采集时间查询 TF，在 map 系按高度、半径、占用栅格距离裁剪。网络使用雷达系原始密度点云。若上游已变换坐标，设置 lidar_frame 为物理雷达。强度字段缺失时填零。
2. src/centerpoint.cpp 解码 car 通道，将车框转换到 map。score 表示汽车置信度。网络未输出给跟踪器任何运动判定。
3. src/tracker.cpp 和 src/geometry 只移植本项目 dynamic_obstacle_filter 的聚类、车辆关联和刚体运动判断，不依赖旧包或旧节点。保留车框外的点簇用于定位漂移检查。按可见表面刚体平移、速度方向、持续时间和净位移判动。旧包的 t_win 在这里由 rigid_span 取代。
4. src/car_evidence.cpp 在通过方向和尺寸筛选的候选间做一对一匹配。使用点簇质心距离、框内点比例、点簇长边相对车长的比例分配框。每个几何 ID 在 1.5 s 内至少要有 2 帧实测车框。连续点簇允许短暂漏框，几何观测一旦丢失就撤销类别记录。几何 ID 可短时保留，恢复后重新确认类别。
5. 几何判动后，还要沿几何速度方向检查过去 2.5 s 的真实车框中心是否移动至少 0.50 m。少于 4 帧不能确认，4 至 5 帧要求两组位移独立通过，更多观测比较首尾各三帧的投影中位数。上次识别距今超过 max_track_gap 时不启动新的动态状态。预测框不加入样本。
6. 时间倒退、帧间隔超时或定位跳变时清理轨迹。定位冻结期间不判动。所有未确认动态的输出速度均为零。

## 输出

- /mmdetection3d_tracker/vehicles 使用本包的 msg/VehicleArray。header 是点云时刻和 map 坐标系。每辆车提供几何轨迹 ID、状态、三维框、地图系速度、上次汽车分数和 detection_age 秒数。状态 0 未确定、1 动态、2 已静止。空列表表示此帧没有可发布车辆。
- /mmdetection3d_tracker/markers 保持 MarkerArray，RViz 的 Fixed Frame 设为 map。held 表示用实际点簇位移更新上一次车框中心，保留之前的尺寸和朝向。箭头为一秒地图系速度向量。
- 本包只报告汽车。未获汽车确认的目标仍需由现有通用障碍物链路处理。不会写入旧包的 /vehicle_clouds 和 /tracker_dynamic_obstacles。

## 参数与边界

- vehicle_radius 控制输出距离，建议 8 至 10 m。roi_radius 保留 50 m 便于提前建轨。近场距离按可见点计算，车身中心可能在半径之外。
- score_threshold 默认 0.30。box_match_distance 为 2.5 m，车框四周扩展 box_margin 0.25 m，至少一半点落入扩展框。
- min_car_hits 和 evidence_window 控制类别确认。min_box_travel 设为 0 仅关闭车框位移复核。要测试每帧必须有检测框，可将 min_car_hits 设为 1，evidence_window 和 min_box_travel 同时设为 0.0。
- vehicle_min_travel 是几何质心行程门槛，默认 1 m。遮挡、低速起步、急转弯和点云稀疏可能延迟确认。缺少框和点簇的同帧支持时也会减少静止车输出。
- 本包只解码 nuScenes car 检测头，未分别识别摩托、自行车、行人等类别。网络持续把其他目标当成汽车且两路运动一致时，仍可能发生误报。

## 模型

随包安装的 models/centerpoint_pillar02_nus.onnx 由 MMDeploy 1.3.1 的 voxel-detection_onnxruntime_dynamic 配置导出。[MMDetection3D 官方权重](https://download.openmmlab.com/mmdetection3d/v1.0.0_models/centerpoint/centerpoint_02pillar_second_secfpn_circlenms_4x8_cyclic_20e_nus/centerpoint_02pillar_second_secfpn_circlenms_4x8_cyclic_20e_nus_20220811_031844-191a3822.pth) 对应 centerpoint_pillar02_second_secfpn_head-circlenms_8xb4-cyclic-20e_nus-3d 配置。model_path 支持同一输入几何、检测头布局及类别顺序的兼容 ONNX 模型。

该权重使用 nuScenes 多帧数据训练。车上单帧、地面剔除及零强度输入条件下，需用本车标注数据评估漏检、误报及低速判定。
