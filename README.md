# VisionLamp-ESP32S3 · 基于 ESP32-S3 的多模态护眼系统

**第九届（2026）全国大学生嵌入式芯片与系统设计竞赛 · 芯片应用赛道 · 东部赛区二等奖**

个人主导项目 · [@q2499491064-gif](https://github.com/q2499491064-gif)　|　ESP32-S3 × 2 · ESP-IDF 5.4 · VL53L1X ToF · OV2640 + ESP-DL · LEDC PWM

[系统架构](docs/architecture.md) · [硬件与接线](docs/hardware.md) · [编译与联调](docs/build.md) · [技术报告全文](docs/report.pdf) · [主机单测](tests/test_algorithms.cpp)

VisionLamp-ESP32S3 是一套完全离线运行的桌面多模态护眼台灯系统。针对伏案学习中的近距离用眼、低头和头部偏离问题，系统将 **VL53L1X ToF 测距** 与 **OV2640 端侧人脸视觉识别** 融合，在检测到用眼距离过近或坐姿不良时，通过 **2700K–6500K 双色 COB 灯珠的柔性冷暖光切换** 引导用户主动调整坐姿，避免蜂鸣器等强打断式提醒干扰学习，同时在本地提供 Web Dashboard 展示实时状态、学习统计与护眼评分。

**为什么采用双 ESP32-S3 架构**　单块 ESP32-S3 同时承担 OV2640 MJPEG 视频流、ESP-DL 人脸推理、ToF 采集、PWM 调光和网页服务时，高负载视觉任务会导致 HTTP 刷新抖动与控制响应延迟。系统将视觉感知与控制执行拆分为两块独立 ESP32-S3 节点，通过局域网 HTTP 接口同步低频姿态事件；所有视觉推理均在端侧完成，图像不上云，兼顾实时性、稳定性与隐私保护。

<p align="center">
  <img src="docs/images/prototype.jpg" width="38%" alt="系统整机实物：顶部左侧 VL53L1X ToF、右侧 OV2640 摄像头、中部双色 COB 灯珠、底部 ESP32-S3 控制底座与右侧 6S 电池组">
  <img src="docs/images/dashboard.jpg" width="58%" alt="本地 Web Dashboard 实机运行界面：显示 418 mm 距离偏近、低头状态、强暖光提醒、学习统计、65 分护眼评分及 B 板端侧视觉画面">
</p>

**我的工作**　本项目由我主导完成，负责双 ESP32-S3 协同架构设计、A/B 双板 ESP-IDF 固件开发、VL53L1X 寄存器级 I2C 驱动、端侧视觉基线标定与融合调光控制策略以及本地 Web Dashboard 实现；竞赛技术报告与获奖成果由两人团队共同完成。

## 系统架构与数据流

<p align="center">
  <img src="docs/images/system_arch.jpg" width="90%" alt="四层系统架构：感知层（OV2640、VL53L1X）、边缘处理层（ESP32-S3 视觉节点与主控节点）、融合控制层与反馈交互层">
</p>

| 节点 | 核心器件 | 职责 | 固件入口 |
| --- | --- | --- | --- |
| **A 板 · 主控节点** | ESP32-S3 + VL53L1X + 双色 COB 恒流驱动 | 500 ms ToF 测距与 XSHUT 故障自恢复、自适应跳变抑制滤波、距离 3 帧防抖、距离×姿态融合决策、5 kHz 13-bit LEDC 斜坡调光、本地 HTTP Dashboard 与 JSON 状态接口 | [firmware/controller_node](firmware/controller_node) |
| **B 板 · 视觉节点** | ESP32-S3 + OV2640（PSRAM） | QQVGA JPEG 采集、`:81/stream` MJPEG 实时预览、Core 1 上 1 Hz ESP-DL `HumanFaceDetect` 推理、3 帧基线自标定、2 帧防抖姿态分类与 HTTP 事件上报 | [firmware/camera_node](firmware/camera_node) |

## 多模态融合控制策略

A 板以 **ToF 用眼距离为主、视觉姿态为修正**，所有输出在 LEDC 驱动层经 20 ms 周期斜坡平滑（单步 `0.0002`）和安全限幅（单通道 ≤ `0.005`，总和 ≤ `0.006`）后输出至恒流驱动板，详见[架构与算法说明](docs/architecture.md)。

| 条件组合 | 距离状态（3 帧防抖） | 视觉姿态（2 帧防抖） | 暖光 PWM | 冷光 PWM | 灯光反馈 |
| --- | --- | --- | ---: | ---: | --- |
| 视距过近 | `VERY_NEAR`（≤ 300 mm） | 任意姿态 | `0.0050` | `0.0002` | 强暖光提醒 |
| 低头修正 | `NEAR` / `NORMAL` / `FAR` | `HEAD_DOWN` | `≥ 0.0045` | `≤ 0.0005` | 强暖光提醒 |
| 头部偏离 | `NEAR` / `NORMAL` / `FAR` | `DEVIATION` | `≥ 0.0038` | `≤ 0.0008` | 暖光提醒 |
| 距离偏近 | `NEAR`（301–450 mm） | `NORMAL` | `0.0038` | `0.0008` | 暖光提醒 |
| 正常学习 | `NORMAL`（451–650 mm） | `NORMAL` | `0.0026` | `0.0026` | 正常白光 |
| 距离偏远 | `FAR`（> 650 mm） | `NORMAL` | `0.0015` | `0.0035` | 偏冷白光 |

除双板离散融合输出通路外，A 板还实现了连续 7 维坐姿风险评分（距离、俯仰、偏航、翻滚、中心偏移、丢脸时长、持续时长，0–100 分）、`NORMAL / FUZZY_ADJUST / ALERT` 状态机、`2700K–6500K` 双色混光器（[led_mixer.cpp](firmware/controller_node/main/led_mixer.cpp)）以及 5 点关键点几何姿态估计与双 α 自适应 EMA 滤波器（[face_pose.cpp](firmware/controller_node/main/face_pose.cpp)、[pose_filter.cpp](firmware/controller_node/main/pose_filter.cpp)）。

## 双节点 HTTP 通信接口

| 节点与接口 | 用途 |
| --- | --- |
| A 板 `GET /` | 本地 Web Dashboard（自动轮询 `/control_result` 与 `/system_result`，内嵌 B 板 `:81/stream`） |
| A 板 `GET /set_pose?state=NORMAL\|HEAD_DOWN\|DEVIATION&source=vision` | B 板向 A 板同步姿态状态（也支持 `source=manual` 联调测试） |
| A 板 `GET /system_result` · `/control_result` · `/range_result` · `/fusion_result` · `/debug` | 全量遥测 JSON 与工程调试页 |
| B 板 `GET :81/stream` | OV2640 QQVGA MJPEG 实时预览流 |
| B 板 `GET :80/reset_baseline` | 重置端侧人脸坐姿基线，重新采集 3 帧稳定样本 |

## 快速开始与验证

### 1. 运行主机侧核心算法单元测试（无需 ESP-IDF 硬件）

主机测试直接编译双板固件中的 5 个核心纯 C++17 模块（[led_mixer.cpp](firmware/controller_node/main/led_mixer.cpp)、[control_logic.cpp](firmware/controller_node/main/control_logic.cpp)、[face_pose.cpp](firmware/controller_node/main/face_pose.cpp)、[pose_filter.cpp](firmware/controller_node/main/pose_filter.cpp)、[pose_classifier.cpp](firmware/camera_node/main/pose_classifier.cpp)），需要 Python 3.10+ 与 C++17 编译器（Linux/macOS 的 `g++`/`clang++` 或 Windows MSVC）：

```bash
git clone https://github.com/q2499491064-gif/VisionLamp-ESP32S3.git
cd VisionLamp-ESP32S3
python tests/run_host_tests.py
```

### 2. 编译并烧录双节点固件（ESP-IDF v5.4.x）

两块节点均为独立 ESP-IDF 工程，依赖自动通过 ESP Component Registry 拉取（`esp32-camera`、`esp-dl`、`human_face_detect`），无需额外克隆 `esp-who`：

```bash
# A 板主控节点
cd firmware/controller_node
idf.py set-target esp32s3
idf.py menuconfig   # VisionLamp Controller Node -> 配置 Wi-Fi SSID / Password 与 B 板默认 IP
idf.py build flash monitor

# B 板视觉节点
cd firmware/camera_node
idf.py set-target esp32s3
idf.py menuconfig   # VisionLamp Camera Node -> 配置同一 Wi-Fi 与 A 板 IP
idf.py build flash monitor
```

完整引脚映射、安全驱动注意事项与联调检查见[硬件与接线](docs/hardware.md)和[编译与联调指南](docs/build.md)。

**验证范围**　整机实物已完成双板 Wi-Fi 联动、VL53L1X 测距、OV2640 端侧人脸姿态识别、双色 COB PWM 混光与 Web Dashboard 实测（见上方实机图与[技术报告](docs/report.pdf) 3.3–3.4 节）。本仓库在整理上传阶段完成了三项工程化改进（剥离未启用的 `esp-who` 本地相对路径依赖、将比赛展位 15 s 姿态轮播改为默认关闭的 `CONFIG_AILAMP_POSE_DEMO_CAROUSEL` Kconfig 选项、抽离纯算法模块），已通过 196 项[主机单元测试](tests/test_algorithms.cpp)与 [GitHub Actions CI](.github/workflows/ci.yml) 上的双节点 ESP-IDF v5.4.2 交叉编译验证；整理后的固件版本暂未再次上板回归。

## 竞赛获奖与开源材料

<details>
<summary>查看脱敏荣誉证书（第九届全国大学生嵌入式芯片与系统设计竞赛 · 东部赛区二等奖）</summary>
<p align="center">
  <img src="docs/images/award_redacted.png" width="460" alt="第九届（2026）全国大学生嵌入式芯片与系统设计竞赛芯片应用赛道东部赛区二等奖荣誉证书（已脱敏）">
</p>
</details>

- [技术报告全文](docs/report.pdf)：保留参赛提交的 16 页正文、架构图、原理图、测试数据与参考文献（不含个人敏感信息）。
- [荣誉证书（脱敏版）](docs/images/award_redacted.png)：已遮盖队员与指导老师姓名及证书编号，仅保留赛事、赛区、奖项与作品名称。
- 仓库中的 Wi-Fi 配置默认留空，不包含任何真实 SSID/密码或本地绝对路径。项目代码采用 [MIT License](LICENSE) 开源。
