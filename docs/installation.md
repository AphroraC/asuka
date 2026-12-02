# Installation

## 依赖

| 依赖 | 生效项目 | 说明 |
|---|---|---|
| GCC >= 9 / CMake >= 3.0.2 | 两者 | 需要 `<filesystem>` 与完整 C++17 支持 |
| Eigen3 / Boost / PCL / spdlog / OpenCV | 两者 | 系统包（`find_package`） |
| ROS1 Noetic | asuka_ros | `roscpp` `nodelet` `pluginlib` `pcl_ros` `pcl_conversions` `std_msgs` `sensor_msgs` `nav_msgs` `geometry_msgs` `tf2_ros` `tf2_eigen` `roslib` `rosbag` `visualization_msgs` |
| cv_bridge | asuka_ros | 图像入口 |

## 工作区布局

```
mapping_ws/
└── src/
    ├── asuka/       # 算法库：asuka_core、三前端插件、config/、thirdparty/
    └── asuka_ros/   # ROS 适配包：AsukaROS 适配层、rviz_viewer、imu_prediction、apps 三入口、launch/
```

`asuka` 是双模式包：CMakeLists 检测到 catkin 构建体系（`catkin_make` / `catkin build`
传入的 `CATKIN_DEVEL_PREFIX`）时按 catkin 包编译，否则按独立 CMake 库编译，安装前缀
默认取自己的 build 目录并导出 `asuka::` CMake 目标。是否按 catkin 包编译由 `BUILD_WITH_CATKIN` CMake option 控制（默认 `ON`；
无 catkin 的独立构建需显式传 `-DBUILD_WITH_CATKIN=OFF`）。`asuka_ros` 默认以 **catkin 依赖**消费
asuka（`asuka` 列入 catkin COMPONENTS，头文件与库经 `catkin_INCLUDE_DIRS` /
`catkin_LIBRARIES` 合入；asuka 未按 catkin 构建时 configure 直接报错）。各上游原始实现位于仓库 `test/` 下（仅作迁移对照基准，不参与
asuka 运行时）。

## 构建

catkin 模式（推荐，asuka 与 asuka_ros 均在 catkin 工作空间的 `src/` 下）：

```bash
cd /path/to/catkin_ws
catkin build asuka asuka_ros
```

- 库与前端插件进 `devel/lib`，`asukaConfig.cmake` 进 `devel/share/asuka/cmake`，
  `asuka_ros` 经 `find_package(asuka)` 直接消费；asuka 的 `config/` 在运行期经
  rospack 解析源码树 `src/asuka/config`（catkin linked devel 不执行 install 阶段，
  配置读取不依赖 devel 安装产物）。

standalone 模式（无 catkin 环境）：

```bash
cmake -S /path/to/asuka -B /path/to/asuka/build -DBUILD_WITH_CATKIN=OFF
cmake --build /path/to/asuka/build -j
cmake --install /path/to/asuka/build
```

- 安装前缀默认为 `asuka/build`（`CMAKE_INSTALL_PREFIX` 未显式给出时自装）；头文件装到
  `asuka/build/include`，库装到 `asuka/build/lib`，CMake 包装到
  `asuka/build/lib/cmake/asuka`，`config/` 装到 `asuka/build/share/asuka/config`。
- standalone 模式产出的独立安装（`asuka::` 目标）仅供 asuka 自身使用；`asuka_ros`
  不提供独立前缀回退，其依赖一律走 catkin 组件。asuka 的 `config/` 即 `asuka_ros`
  的默认配置目录（`config_path` ROS 参数仍可覆盖）。

两种模式下 asuka 的 `config/` 都是 `asuka_ros` 的默认配置来源：catkin 模式经
`ros::package::getPath("asuka")` 解析到源码树，standalone 模式经
`ASUKA_DEFAULT_CONFIG_DIR` 宏指向安装前缀。

CMake 配置变量：

| 变量 | 默认 | 生效项目 | 说明 |
|---|---|---|---|
| `BUILD_ODOMETRY_{FASTLIO,FASTLIVO,POINTLIO}` | `ON` | asuka | 每个里程计前端插件的独立编译开关（前端由 config_odometry 运行期 dlopen，关掉不影响核心） |
| `BUILD_WITH_CATKIN` | `ON` | asuka | 是否按 catkin 包编译（独立构建显式传 `-DBUILD_WITH_CATKIN=OFF`） |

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
