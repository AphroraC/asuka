# Installation

## 依赖

| 依赖 | 生效项目 | 说明 |
|---|---|---|
| GCC >= 9 / CMake >= 3.0.2 | 两者 | 需要 `<filesystem>` 与完整 C++17 支持 |
| Eigen3 / Boost / PCL / spdlog / OpenCV | asuka | 系统包（`find_package`） |
| ROS1 Noetic | asuka_ros | `roscpp` `nodelet` `pluginlib` `pcl_ros` `pcl_conversions` `std_msgs` `sensor_msgs` `nav_msgs` `geometry_msgs` `tf2_ros` `tf2_eigen` `roslib` `rosbag` |
| cv_bridge | asuka_ros | 图像入口 |

## 工作区布局

```
mapping_ws/
├── asuka/           # 算法库：asuka_core、双前端插件、config/、thirdparty/（独立 CMake 项目）
└── src/
    └── asuka_ros/   # ROS 适配包：AsukaROS 适配层、rviz_viewer、imu_prediction、apps 三入口、launch/
```

`asuka` 不是 catkin 包：它是一个独立 CMake 库项目，安装前缀默认取自己的 build 目录，
并导出 `asuka::` CMake 目标；`asuka_ros` 仍是 catkin 包，经 `ASUKA_PREFIX` CMake 缓存
变量指向 `asuka/build` 消费之。各上游原始实现位于仓库 `test/` 下（仅作迁移对照基准，
不参与 asuka 运行时）。

## 构建

```bash
cmake -S /path/to/asuka -B /path/to/asuka/build
cmake --build /path/to/asuka/build -j
cmake --install /path/to/asuka/build
cd /path/to/catkin_ws
catkin build asuka_ros
```

- asuka 的安装前缀默认为 `asuka/build`（`CMAKE_INSTALL_PREFIX` 未显式给出时自装）；
  头文件装到 `asuka/build/include`，库装到 `asuka/build/lib`，CMake 包装到
  `asuka/build/lib/cmake/asuka`，`config/` 装到 `asuka/build/share/asuka/config`。
- `asuka_ros` 的 `ASUKA_PREFIX` 缓存变量默认 `/share/mapping_ws/asuka/build`，由它
  `find_package(asuka)` 定位导出的 `asuka::` 目标；链接产物的 RUNPATH 自带该目录，
  运行期 dlopen 前端插件无需额外设置 `LD_LIBRARY_PATH`。asuka 的 `config/` 即
  `asuka_ros` 的默认配置目录（`config_path` ROS 参数仍可覆盖）。

CMake 配置变量：

| 变量 | 默认 | 生效项目 | 说明 |
|---|---|---|---|
| `BUILD_ODOMETRY_{FASTLIO,FASTLIVO}` | `ON` | asuka | 每个里程计前端插件的独立编译开关（前端由 config_odometry 运行期 dlopen，关掉不影响核心） |
| `ASUKA_PREFIX` | `/share/mapping_ws/asuka/build` | asuka_ros | asuka 安装前缀（即 `asuka/build`） |

!!! note "PCL_NO_PRECOMPILE"
    asuka 使用自定义点类型，CMake 已全局定义 `PCL_NO_PRECOMPILE`，使 `VoxelGrid` /
    `IterativeClosestPoint` 等 PCL 模板算法从头文件实现对自定义类型就地实例化。
    这也意味着编译比普通 ROS 包更慢、目标文件更大，属预期行为。

## 文档站点

```bash
pip3 install -r requirements.txt   # mkdocs + mkdocs-material
mkdocs build                       # 生成 site/
mkdocs serve                       # 本地预览 http://127.0.0.1:8000
```
