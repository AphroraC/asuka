# Docker

asuka 的开发与运行均在 docker 容器内进行；**宿主机不做任何写操作，也不安装任何依赖环境或开发工具**。

## 进入容器

```bash
docker exec -it dynamicx bash
```

容器内以 root 运行，工作空间挂载于 `/share/mapping_ws`：

```
/share/mapping_ws
├── src/asuka       # 算法库（catkin 包 / 独立 CMake 双模式，见 installation）
├── src/asuka_ros   # ROS 适配包（入口 / rviz_viewer / launch）
├── src/...         # 同仓其他包（与 asuka 无构建依赖）
├── test/...        # 各上游算法原始实现（迁移对照用）
└── build / devel   # catkin_tools 工作空间
```

## 容器内构建与运行

```bash
cd /share/mapping_ws
source /opt/ros/noetic/setup.bash
catkin build asuka asuka_ros
source devel/setup.bash
```

asuka 也可脱离 catkin 单独构建（不 source ROS 环境）：

```bash
cmake -S /share/mapping_ws/src/asuka -B /share/mapping_ws/src/asuka/build \
  -DBUILD_WITH_CATKIN=OFF
cmake --build /share/mapping_ws/src/asuka/build -j
cmake --install /share/mapping_ws/src/asuka/build
```

测试数据位于容器挂载目录：

| 数据 | 路径 |
|---|---|
| rosbag | `/share/rosbag/`：`mapping.bag`（livox PointCloud2，529 s）、`liantiao.bag`（livox PointCloud2，116 s）、`hku.bag` / `garden.bag`（livox CustomMsg + 10 Hz 图像，LIVO 素材）、`2026-10-28-06-16-12.bag`（livox PointCloud2，330 s）、`align.bag`（双 livox 主机 PointCloud2，88 s，livox_driver 对齐素材）、`3.bag`（299 s，哨兵栈话题回放素材） |
| 地图输出 | `/share/pointclouds` |
| 日志 | `src/asuka/logs/`（由 `config.json` 的 `logging.logging_dir` 指定） |
