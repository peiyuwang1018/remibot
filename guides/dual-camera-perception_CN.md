---
layout: handbook
lang: zh-CN
translation_key: dual-camera-perception
title: 双相机感知系统
nav_title: "双相机感知"
section: Robot reference
subgroup: features
nav_order: 6.7
permalink: /guides/dual-camera-perception_CN/
summary: D435i RGB-D、Microdia 光学、ROS 2 Humble C++ 感知、性能基准、故障恢复及实机验收。
---

<ul class="chapter-map">
<li class="cm-learn"><strong>本章内容</strong>双相机分工、采集、标定工具、点云、ROS 接口和仿真安装。</li>
<li class="cm-code"><strong>相关代码</strong><code>perception/</code>、<code>gripper_camera/</code>、<code>src/remibot_perception/</code>, <code>src/remibot_perception_cpp/</code></li>
<li class="cm-next"><strong>下一步</strong>静态实机验收。</li>
</ul>

**贡献者** Junjie Tang · **实验周期** 2026 年 12 月 · **开发分支** `feat/camera`

**第一阶段软件里程碑。** 软件实现和合成验证已完成，静态实机验收仍待进行。


## 1. 架构
{: #architecture}

相机代码已发布在 [`feat/camera` 的 `546bc14`](https://github.com/peiyuwang1018/remibot/commit/546bc14d755e48584e8528649313e9401b72bd3e)。该分支以六轴分支的 `8bff0d5` 为基线。外部 D435i 提供全局 RGB-D（Eye-to-Hand），夹爪 Microdia 提供局部 RGB（Eye-in-Hand）。保留现有六轴 URDF 和 MoveIt 配置，MuJoCo 根据已安装的 URDF 构建相机场景。

| 模块 | 职责 |
| --- | --- |
| `perception/` | RealSense RSUSB 采集、对齐、双目红外与投射器控制、彩色点云、裁剪、滤波、PLY 保存、深度及平面评估 |
| `gripper_camera/` | 稳定 V4L2 设备识别、运行配置、曝光与图像调试、对焦及 FOV 评估、针孔/鱼眼标定与可选去畸变 |
| `src/remibot_perception/` | 真实及仿真 ROS 2 发布、时间戳、光学 TF、虚拟安装评估、RViz 和 Qt 预览 |
| `src/remibot_perception_cpp/` | 可组合采集与处理、原生 JPEG、RGB-D、可配置 AI 图像缩放、诊断及自动恢复 |

[C++ 感知包](https://github.com/peiyuwang1018/remibot/tree/feat/camera/src/remibot_perception_cpp) 运行于 ROS 2 Humble。共享组件容器为同进程订阅者提供进程内通信（IPC），每台相机的采集和处理线程通过单帧覆盖队列交接。需要隔离相机进程崩溃时可使用分离容器。每台相机均提供诊断与有上限的重试机制。机器人控制和安全系统独立运行。

<figure>
  <img src="{{ '/assets/remibot6-camera-phase1.png' | relative_url }}" alt="双相机采集、C++ 处理和外部 ROS 2 订阅者" loading="lazy" decoding="async">
  <figcaption>C++ 相机容器发布标准 ROS 话题。每台相机独立恢复，外部 Python AI 通过 DDS 接收数据。</figcaption>
</figure>


## 2. 硬件与几何基线
{: #hardware}

| 检查 | 实测结果 |
| --- | --- |
| D435i 640×480 RGB-D | 60.030 秒，每路 1,800 帧，29.99 FPS |
| Microdia 1920×1080 MJPEG | 单独 29.77 FPS，双相机 60 秒测试中 29.78 FPS |
| 双采集中的 D435i | 每路 29.98 FPS；该次无序列间断或 USB 断连 |
| Microdia 运行配置 | 手动曝光 10 ms、固定帧率、50 Hz、自动白平衡 |
| Open3D | 62.86 秒测试中点云 29.54 FPS，显示更新 18.79 FPS |

Docker 使用 RSUSB 访问 D435i 的 USB 总线，Microdia 使用 V4L2 视频节点。早期 USB 协议错误在重新连接后恢复，但根因未隔离；后续 ROS 重启再次失败，见第 5 节。

点云采用 RGB 光学坐标系，单位为米。深度门限及观察视角修正解决了极远深度值导致的点云显示过小问题。单视角仅能获取可见表面；非零深度不等于准确测量。

## 3. 评估与标定
{: #calibration}

D435i 初步测试比较了原始数据、空间滤波和时间滤波。复现 librealsense 空间滤波各扫描步的整数舍入后，结果与保存的 14 帧逐像素一致。保留小数后，正向偏差显著减小。Microdia 在已测距离中以 200 mm 的清晰度最高。初步鱼眼模型在原留出集上的 RMS 为 0.235 px，在额外 23 个视图上约为 1.16 px。全视场覆盖、实际 FOV 和调整镜头后的对焦仍需采集验证。

## 4. ROS 与虚拟安装
{: #integration}

| Topic | 数据 |
| --- | --- |
| `/external_camera/color/image_raw` | RGB |
| `/external_camera/depth/image` | 原生轴向深度，32FC1 米 |
| `/external_camera/aligned_depth/image` | RGB 光学轴向深度，32FC1 米 |
| `/external_camera/points` | 彩色 PointCloud2 |
| `/gripper_camera/color/image_raw` | 夹爪 RGB |
| `/gripper_camera/rectified/image_rect` | 可选的已标定校正图像 |
| `/gripper_camera/color/image_raw/compressed` | 可选原生 MJPEG |
| `/gripper_camera/ai/image_raw` | 可配置的 AI 图像 |
| `/camera_diagnostics`、`/perception_health` | 单相机与整套系统诊断 |

各图像流有对应 CameraInfo 与 timing。保留源时钟域，映射 ROS 时间戳，丢弃过期帧。独立 RGB 流采用 40 ms 容差近似配对，不是硬件同步。仿真使用统一时钟、DDS 域 46，名义坐标系模式使用 47。真实安装 TF 必须提供实测外参，物理加载器拒绝仿真参数。

| 仿真选定安装 | XYZ（m） | RPY（rad） | 评估 |
| --- | --- | --- | --- |
| 外部，`base_link` | [0.75, -0.45, 0.62] | [0, 0.77235, 2.35619] | 工作区射线可见 77.9%；抓取区 93.8%，放置区 79.0% |
| 夹爪，`gripper_base` | [0.072, 0, 0.066] | [0, 0.82068, 0] | 假设外壳间隙 28.1 mm；TCP 在 6/9 样本可见；目标距离 113–136 mm |

以上仅为仿真候选参数。夹爪虚拟相机假设垂直 FOV 为 50°，闭合时遮挡明显；真实支架、走线和对焦需要验证。

<figure>
  <a href="{{ '/assets/remibot6-camera-mounts.png' | relative_url }}"><img src="{{ '/assets/remibot6-camera-mounts.png' | relative_url }}" alt="取放姿态下的 MuJoCo 全景、外部相机和夹爪相机画面" loading="lazy" decoding="async"></a>
  <figcaption>MuJoCo 取放姿态。左列为全景，中列为外部 RGB，右列为夹爪 RGB。黄十字标记 TCP，绿十字标记目标表面。</figcaption>
</figure>

## 5. 检查结果与限制
{: #checks}

开启红外的 12 秒真实 ROS 测试中，D435i RGB 17.28 FPS、对齐深度 17.50 FPS、点云 4.81 Hz、Microdia RGB 28.11 FPS。RGB 配对时间差绝对值 P95 为 33.57 ms。随后 D435i 重启出现 UVC −110 和 −71 错误；优化后的对齐路径已通过合成和仿真检查，仍需实机重测。仿真外部 RGB 10.71 FPS、深度 11.98 FPS、夹爪 RGB 11.72 FPS、点云 4.75 Hz。精确时间戳 TF 检查确认外部相机固定、夹爪相机随动。

### 第一阶段合成软件测试结果

| 指标 | 结果 |
| --- | --- |
| 1080p 原生 MJPEG | 30.02–30.03 FPS，合成样本约 1.88 MB/s |
| 1080p 原始 RGB | Python 28.22–29.50 FPS，C++ 29.20–29.60 FPS |
| JPEG 解码 | P95 为 14.3–14.9 ms |
| 30 分钟稳定性测试 | 四路图像在全部 60 个窗口均超过 28 FPS，相机进程 RSS 中位数为 109 MiB |
| 恢复 | 共享、分离和混合部署均从注入的夹爪相机故障中恢复，外部相机持续运行 |
| 回归 | 7 项 C++ 单元测试、3 项 ROS 图测试和 5 项 Python 接口测试通过；MuJoCo 的配对、TF 和点云几何检查通过 |

真实 MJPEG 带宽取决于场景和相机编码。实机双相机吞吐、MJPEG 解码兼容性及带宽、USB 重插恢复、长时间稳定性与曝光同步仍需验收。


## 6. 复现
{: #launch}

在已加载 Humble 环境的实验室工作区编译两个感知包。以下 C++ 命令使用合成输入和推荐的共享容器。Python 启动仍支持实机与 MuJoCo。在运行实机 C++ 测试前，先遵循静态验收流程。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select remibot_perception remibot_perception_cpp --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch remibot_perception_cpp perception_cpp.launch.py source:=synthetic \
  layout:=shared ipc:=true executor:=single
```

```bash
./scripts/run_gripper_camera.sh
ros2 launch remibot_perception cameras.launch.py
ros2 launch remibot_perception cameras.launch.py mode:=sim sim_motion:=true rviz:=true
ros2 launch remibot_perception cameras.launch.py mode:=frames rviz:=true
ros2 launch remibot_perception cameras.launch.py mode:=evaluate
```

[feat/camera 源码](https://github.com/peiyuwang1018/remibot/tree/feat/camera)及详细说明：[Docker](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/realsense_docker.md)、[RGB-D](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/rgbd_perception.md)、[点云](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/point_cloud.md)、[深度评估](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/depth_evaluation.md)、[夹爪相机](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/gripper_camera.md)、[ROS 集成与安装视图](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/ros_camera_integration.md)。

[物理评估（中文）](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/dual_camera_evaluation_report_CN.md) · [English physical evaluation](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/dual_camera_evaluation_report.md) · [软件里程碑说明](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/perception_phase1_release_notes.md) · [架构及 ROS 接口](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/perception_architecture.md) · [性能与可靠性](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/perception_phase1_final_report.md) · [基准复现命令](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/perception_benchmark_protocol.md) · [静态实机验收](https://github.com/peiyuwang1018/remibot/blob/feat/camera/docs/perception_physical_validation.md)
