# 编译、烧录、单元测试与联调指南

[返回首页](../README.md) · [系统架构](architecture.md) · [硬件与接线](hardware.md)

## 1. 环境准备

- **主机侧单元测试**：Python 3.10+ 与任意 C++17 编译器（Linux/macOS 的 `g++` / `clang++`，或 Windows 的 Visual Studio Build Tools `cl.exe`）。
- **固件交叉编译**：[ESP-IDF v5.4.x](https://docs.espressif.com/projects/esp-idf/en/v5.4.2/esp32s3/get-started/)（GitHub Actions CI 使用 `v5.4.2` 验证）。首次编译时 ESP-IDF Component Manager 会自动从官方 Registry 下载 `espressif/esp32-camera`、`espressif/esp-dl` 与 `espressif/human_face_detect`。

## 2. 主机侧核心算法测试

主机测试直接编译双节点固件中的 5 个无 RTOS 依赖纯算法模块，不依赖任何第三方测试框架：

```bash
python tests/run_host_tests.py
```

覆盖模块与检查项（共 196 项断言）：

| 固件源文件 | 验证内容 |
| --- | --- |
| `firmware/controller_node/main/led_mixer.cpp` | 2700K–6500K 边界与中点色温混光、总功率等比裁剪、安全测试单通道限幅、NaN/非法输入保护 |
| `firmware/controller_node/main/control_logic.cpp` | 距离四段分类、3 帧连续防抖与故障复位、跳变抑制距离 EMA、距离×姿态融合矩阵与全组合安全上限、7 维坐姿风险评分与模糊微调等级 |
| `firmware/controller_node/main/face_pose.cpp` | 5 点人脸关键点几何 `pitch / yaw / roll` 估算、越界与过小人脸拒绝 |
| `firmware/controller_node/main/pose_filter.cpp` | 双 α（0.25 / 0.65）自适应 EMA、剧烈跳变重置、5 帧丢脸保持与第 6 帧失效、中性零点校准 |
| `firmware/camera_node/main/pose_classifier.cpp` | 3 帧稳定基线标定与突变复位、`dx / dy` 归一化姿态分类、2 帧防抖、丢脸保持不误报、`HEAD_UP → DEVIATION` 映射 |

## 3. 编译与烧录双板固件

### A 板：主控节点

```bash
cd firmware/controller_node
idf.py set-target esp32s3
idf.py menuconfig
```

在 `VisionLamp Controller Node` 菜单中配置：

- `Wi-Fi SSID` / `Wi-Fi password`：2.4 GHz 局域网或手机热点名称与密码；
- `Default B-board camera node IP`：B 板获取到局域网 IP 后可在此预设，也可直接在网页中动态修改；
- `Enable offline 15s pose demo carousel`：保持默认 `n`（真实双板视觉联动）；仅在无 B 板的单板展位演示时开启 `y`。

编译烧录并查看串口输出的局域网 IP（例如 `http://172.20.10.12/`）：

```bash
idf.py -p <PORT_A> flash monitor
```

### B 板：视觉节点

```bash
cd firmware/camera_node
idf.py set-target esp32s3
idf.py menuconfig
```

在 `VisionLamp Camera Node` 菜单中配置：

- `Wi-Fi SSID` / `Wi-Fi password`：与 A 板接入同一局域网；
- `A-board controller IP`：填入上一步 A 板串口打印的 IP 地址；
- `Enable low-frequency automatic pose detection`：保持默认 `y`。

编译烧录并查看串口输出的 B 板视频流地址（例如 `http://172.20.10.13:81/stream`）：

```bash
idf.py -p <PORT_B> flash monitor
```

## 4. 双板联调与接口验证

1. 打开浏览器访问 A 板地址 `http://<A_IP>/`，在右侧“端侧视觉画面”中确认 B 板 IP 并点击“切换摄像头”。
2. 保持正常坐姿约 3 秒，待 B 板串口输出 `baseline calibrated` 且自动发送初始 `NORMAL` 后，网页“当前坐姿”从“等待视觉识别”切换为“坐姿正常”。
3. 验证各状态链路：
   - 靠近至 300 mm 以内：距离状态变为 `VERY_NEAR`，COB 灯切换为强暖光提醒；
   - 保持 500 mm 正常距离并低头：B 板约 2 秒内通过 `/set_pose?state=HEAD_DOWN&source=vision` 上报，A 板增强暖光；
   - 可用 `curl` 单独验证 A 板接口：
     ```bash
     curl "http://<A_IP>/ping"
     curl "http://<A_IP>/set_pose?state=HEAD_DOWN&source=manual"
     curl "http://<A_IP>/control_result"
     curl "http://<B_IP>/reset_baseline"
     ```

## 5. 相对比赛提交压缩包的工程整理说明

为便于复现与代码评审，本仓库相对原始比赛提交代码压缩包做了以下透明整理：

1. **独立工程解耦**：移除 A 板 `CMakeLists.txt` 与 `app_main.cpp` 中仅在未启用分支引用 `esp-who` 相对路径的示例残余（`who_recognition_app`、`frame_cap_pipeline`），统一使用 ESP Component Registry 声明标准依赖，使 A/B 双板均可直接脱离 `esp-who` 独立编译。
2. **修复演示轮播覆写视觉上报**：原提交压缩包的 `control_policy.cpp` 中硬编码调用 `update_demo_pose_carousel()`，会覆盖 B 板通过 `/set_pose` 上报的视觉姿态。整理后改为 Kconfig 选项 `CONFIG_AILAMP_POSE_DEMO_CAROUSEL`（默认关闭），默认恢复双板真实视觉联动与报告图 3-4 对应的 Web Dashboard，同时完整保留轮播演示模式供按需开启。
3. **纯算法抽离与自动化验证**：将 A/B 双板的纯算法逻辑抽离为 `control_logic.{hpp,cpp}` 与 `pose_classifier.{hpp,cpp}`，补齐主机 C++17 单元测试与 GitHub Actions ESP-IDF v5.4.2 交叉编译工作流；移除提交副本中的 `sdkconfig` 与本地路径说明，杜绝 Wi-Fi 凭证与本机环境残留。
