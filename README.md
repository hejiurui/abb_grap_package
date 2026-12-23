# 基于 ABB 机器人的快递包裹分拣系统设计（Gazebo 仿真）

> 毕业设计项目 · ROS 2 Humble + Gazebo Fortress 6.18 + MoveIt 2 · ABB IRB 1200-7/0.70

## 项目简介

本仓库为毕业设计《基于 ABB 机器人的快递包裹分拣系统设计》的仿真实施资料与基础工程。方案以任务书原型号 **ABB IRB 1200-7/0.70** 六轴机器人为执行机构，在 **Gazebo Fortress** 中搭建快递包裹分拣工作站：

**六包裹主传送带送料 → 主带称重板称重（>3 kg 重物，≤3 kg 轻物）→ 俯视相机 HSV 色标识别（红→山东、绿→河北、蓝→河南）→ 机械臂按地区抓取投放 → 每个地区重物/轻物双皮带输送 → 6 个独立终端通道。**

相较于开题阶段拟采用的 RobotStudio 路线，实施阶段改用开源 ROS 2 + Gazebo 技术栈，便于复现与后续扩展；两者在工艺环节与验证指标上保持一致。

## 核心设计

| 项目 | 参数 |
|---|---|
| 机器人 | ABB IRB 1200-7/0.70（臂展 0.70 m，负载 7 kg） |
| 机器人基座 | 世界坐标 `(0.45, 0.33, 0.45)` m |
| 主传送带 | 中心 `(-1.70, 0.48)`，`3.60 × 0.55 m`，带面 `z=0.55 m` |
| 主带称重板 | `0.98 × 0.53 × 0.02 m`，顶面 `z≈0.552 m`，单取件称重工位 |
| 称重分界 | `>3 kg` 重物；`≤3 kg` 轻物 |
| 包裹 | 6 个动态包裹：1 kg×3（轻物）+ 5 kg×3（重物） |
| 包裹尺寸 | `0.14 × 0.20 × 0.16 m` |
| 包裹外观 | 棕色快递纸箱 + 顶部胶带 + 白色面单 + 黑色条码条纹 + 顶部红/绿/蓝色标 |
| 地区识别 | Gazebo 俯视相机（640×480 @10 Hz，Ogre1 渲染）+ OpenCV HSV 色标识别，发布 `/sorting/region` |
| 相机渲染 | `<render_engine>ogre</render_engine>` + WSLg `DISPLAY=:0`（Ogre2 在 WSL 下崩溃） |
| 地区双皮带 | 山东 / 河北 / 河南，每组一条重物带 + 一条轻物带 |
| 地区带尺寸 | 每组宽 `0.34 m`、长 `1.80 m`；入口 `y=0.80`，停稳 `y=2.64` |
| 输出通道 | 3 地区 × 2 重量类 = **6 个独立通道** |
| 末端夹具 | 双指平行夹爪（开口约 0.21 m） |

![布局预览](layout_preview_v6.png)

俯视相机实拍帧（纸箱、胶带、面单、条码条纹与顶部红色地区色标）：

![包裹顶部色标相机画面](docs/evidence/06_parcel_region_color.png)

## 目录说明

| 路径 | 内容 |
|---|---|
| `快递分拣系统改造方案.md` | **v4.1 总体方案**：IRB 1200-7/0.70、主带称重、包裹纸箱/色标外观、俯视相机 HSV 识别、地区重/轻双皮带、六通道布局、状态机、ROS 2 接口、验证结果与里程碑 |
| `layout_preview_v6.png` | IRB 1200-7/0.70 + 六车道布局俯视预览图 |
| `任务书-基于ABB机器人的快递包裹分拣系统设计.docx` | 学校毕业设计任务书 |
| `开题报告-基于ABB机器人的快递包裹分拣系统设计.doc` | 开题报告 |
| `abb_ros2_check/` | `PickNikRobotics/abb_ros2` Humble 分支源码快照（含 `abb_irb1200_support` 与 MoveIt 配置，Apache-2.0） |
| `src/` | ROS 2 工程源码：`abbsort_*` 功能包 + `abb_irb1200` 描述/MoveIt 配置（与 WSL `~/abbsort_ws/src` 同步） |
| `start_abbsort.sh` / `setup_abbsort_env.sh` / `verify_abbsort.sh` | WSL 启动、环境与验证脚本 |
| `validation_logs/` | 六包裹端到端全流程验证日志 |
| `docs/evidence/` | 仿真证据截图：布局总览、分拣场景、抓取特写、Gazebo 实体树、俯视相机色标画面 `06_parcel_region_color.png` |
| `tools/` | 辅助脚本：截图、位姿采样/分析、相机设置、布局图绘制 |
| `项目遗留问题与未实现功能说明.md` | 当前实现边界、遗留问题与后续计划 |

## 仿真工程

- 仓库内 `src/` 为 WSL 工作空间 `~/abbsort_ws/src` 的同步副本；三个 `.sh` 脚本按本机 `/home/lian/abbsort_ws` 路径编写，换机运行时需修改路径
- WSL2 工作空间：`/home/lian/abbsort_ws`
- Windows 访问：`\\wsl.localhost\Ubuntu-22.04\home\lian\abbsort_ws`
- 主要包：`abbsort_description`、`abbsort_gazebo`、`abbsort_control`、`abbsort_perception`、`abbsort_task`、`abbsort_msgs`
- 快速启动：

```bash
cd ~/abbsort_ws
./start_abbsort.sh          # 无窗口 server + WSLg DISPLAY=:0 渲染相机
source ~/abbsort_ws/setup_abbsort_env.sh
ros2 launch abbsort_task sorting_demo.launch.py   # 含 region_detector + 6 个 weight_node + sorting_fsm
ros2 service call /sorting/start std_srvs/srv/Trigger "{}"
```

## 软件栈

- Ubuntu 22.04（WSL2）
- ROS 2 Humble
- Gazebo Fortress（Gazebo Sim 6.18.0，`ros_gz_sim`）
- MoveIt 2 + Pilz PTP
- `ros2_control` + `gz_ros2_control`
- C++17

## 当前进度

- [x] M0 建立 ROS 2 包结构与启动文件
- [x] M1 机器人、主带、称重板、三组地区双皮带与包裹模型
- [x] M2 Gazebo 俯视相机 + HSV 色标地区识别（红→山东、绿→河北、蓝→河南，六包裹 6/6 已验证）
- [ ] M2b 真实相机标定 / AprilTag / QR 条码解码
- [x] M3 MoveIt 抓取与六种目标位姿 IK 验证
- [x] M4 主带称重、3 kg 分档、地区重/轻双带与 6 个独立出口（六包裹 6/6 已验证）
- [x] M5 状态机、运动学抓取、日志与验证脚本
- [ ] M6 验证视频、截图与论文对应章节

## 说明

`abb_ros2_check/` 为上游开源项目源码快照，版权归原作者所有，许可证见 `abb_ros2_check/LICENSE`。详细方案见 `快递分拣系统改造方案.md`。
