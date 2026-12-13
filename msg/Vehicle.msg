uint8 PENDING=0
uint8 DYNAMIC=1
uint8 STATIC=2

int32 id
uint8 state
# map 系车框。detection_age > 0 时按本帧点簇位移更新中心，沿用上次的尺寸和朝向。
geometry_msgs/Pose pose
geometry_msgs/Vector3 size
# map 系速度，单位 m/s。仅 DYNAMIC 时有效，其他状态为零。
geometry_msgs/Vector3 velocity
# 上次 CenterPoint 检测的汽车分数和距当前帧的秒数。
float32 score
float32 detection_age
