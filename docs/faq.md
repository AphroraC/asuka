# FAQ

### RViz 里没有 TF？

TF（`world -> imu`）所有权规则：`config_extensions.json` 中 `publish_odometry_imu=true`
时，高频 TF 随 `on_odometry_imu` 流由订阅者（`rviz_viewer`）发布，`rviz_viewer` 的逐关键帧
TF 让位（不受 `publish_tf` 开关限制）；该流无事件或 `rviz_viewer` 未加载时，无人发布 TF。

### pointlio 的 `ros.acc_scale` 为什么必须是 1.0？

Point-LIO 在算法内按 `acc_avr * G_m_s2 / acc_norm` 把加速度归一到单位重力
（`mapping.acc_norm`：g 单位 IMU=1.0，m/s² IMU=9.81），即算法期望收到**原始单位**的
比力；asuka ROS 层的 `acc_scale` 缩放发生在进前端之前，浮点上不可逆——叠加缩放会让
初始化重力对齐与饱和检查的数值偏离上游。因此运行 pointlio 时保持 `ros.acc_scale=1.0`、
`ros.acc_threshold=0`、`ros.imu_time_offset=0`、`ros.time_offset_lidar_to_imu=0`。
同一原因，g 单位 IMU 下 pointlio 与 `imu_prediction` 扩展不兼容（后者按 m/s² 解释
`on_insert_imu`）；IMU 本身为 m/s²（`acc_norm=9.81`）时二者可共存。

### 四元数逐位对拍为什么有 ≤2e-12 rad 的差异？

移植把上游的文件级全局变量+500Hz 轮询主循环重构为插件类成员+事件驱动 `process_once`。
算法源码逐字一致，但编译单元结构不同使 GCC 对同一浮点表达式树的指令调度/内联边界做出
不同选择，ESKF 旋转状态自首帧起累积 10⁻¹⁵→10⁻¹² rad 量级的末位差。该差异低于 float64
位置的舍入阈值（位置流逐位一致），也不影响 float32 存图（逐位一致）；已实验排除编译旗标
（上游换 asuka 旗标重编输出不变）与 FMA 收缩（`-ffp-contract=off` 两侧零变化）两种归因，
属结构性噪声而非算法逻辑差异。

### 切换雷达类型（livox / livox_custom / robosense）要注意什么？

两处要保持一致：`config_ros.json` 的 `lidar_type` 决定消息反序列化路径；外参取自
**所加载前端自己的 `config_odometry` 文件的 `sensor` 块**（每个算法对齐其上游基准外参，
不再有共享的 config_sensor.json）。切雷达时请核对该前端配置的外参是否对应当前设备。
三前端均已实现 `livox_custom` 处理（fastlivo 为上游 avia_handler 直移植，fastlio 为
消息格式适配），无需按前端挑选雷达格式。另外 `RobosensePoint` 的逐点时间戳
契约是纳秒（见 [点云格式](point_type.md)），使用按秒发布的驱动需在录制端转换。

### 为什么编译比普通 ROS 包慢？

CMake 全局定义了 `PCL_NO_PRECOMPILE`（自定义点类型所需），PCL 模板算法在每个使用
单元就地实例化。属预期行为，见[安装](installation.md)。

### LIVO 前端喂无图 bag 为什么变成 0.2x 慢速空转？

`slam_mode: LIVO` 的前端（fastlivo）同步器以图像时刻锚定测量窗：bag 里没有
图像话题时同步器永久等待、内部雷达缓冲持续积压，rosbag 回放的背压门（`workload > 10`
即节流）把喂入压到每 500 ms 一帧——表现为 ~0.2x 回放速率且 CPU 近零。库存配置默认
`ONLY_LIO`（无图素材开箱即跑）；只有显式切到 `LIVO` 又喂无图 bag 才会触发此症状，
处理即改回 `ONLY_LIO`。配置检查见
[参数速查](parameters.md) 的 `config_odometry × lidar_type` 组合告警说明。

### 同一进程能加载多个 asuka nodelet 吗？

不能。`GlobalConfig` 是进程级单例（函数内静态、首次调用定型、线程安全），回调槽等
全局静态对象亦每进程一份；`AsukaROS` 构造函数带进程级单实例守卫，同进程构造第二个
实例（如同一 manager 加载两个 asuka nodelet）会直接抛异常。

### 数据时间回绕（rosbag 循环回放）会怎样？

回环检测统一在 `AsukaROS::handle_loop_back` 完成：检测到时间回退仅告警，不做丢弃、
不清缓冲，数据按新时间线继续流入。各算法内部不再有第二道回环处理。长时间循环回放
前请自行确认所用算法对乱序数据的容忍度，见[里程计插件](odometry.md)。

### 各前端在 liantiao.bag（Mid-360，116 s，~101 m 闭环步行）上的已知表现

统一评测方法：`asuka_rosbag` 全速回放（带背压），以 fastlio 轨迹为参考按时间戳插值
计算位置 RMSE。下表为 2026-10-23 同法重测结果；fastlio 与 fastlivo（ONLY_LIO）终点闭环
漂移 0.561-0.567 m 相互吻合。
fastlivo 与 pointlio 不参与本表（评测素材与逐位基线见 [里程计插件](odometry.md) 与
[性能基准](benchmark.md)）：

| 前端 | RMSE vs fastlio | 备注 |
|---|---|---|
| fastlio | 参考 | 闭环终点漂移 0.567 m |

### 如何添加新算法 / 新扩展？

分别见 [里程计插件](odometry.md) 与
[扩展开发](extend.md)。
