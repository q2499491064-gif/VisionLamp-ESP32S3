# 系统架构与核心算法说明

[返回首页](../README.md) · [硬件与接线](hardware.md) · [编译与联调](build.md)

![双节点软件模块流程与输入输出关系](images/software_flow.jpg)

## 1. 为什么拆分为双 ESP32-S3 节点

在单板原型阶段，同一块 ESP32-S3 同时承担 OV2640 DVP 采集、MJPEG HTTP 推流、ESP-DL 人脸推理、VL53L1X I2C 轮询、LEDC PWM 调光和 Web Dashboard 服务，实测出现两类资源竞争：

1. 摄像头单帧缓冲（`fb_count = 1`）在推流与推理间互斥争用，导致网页视频流掉帧；
2. 神经网络推理耗时叠加 HTTP 长连接占用，造成主控端网页刷新抖动和控制任务延迟。

将视觉感知独立到 B 板后，两块节点按职责解耦：

- **B 板（视觉节点）** 专注图像采集、`:81/stream` MJPEG 推流与低频 1 Hz 端侧人脸姿态推理，仅在稳定状态变化时通过短连接 HTTP 向 A 板推送几十字节的状态事件；
- **A 板（主控节点）** 专注 ToF 测距、多源融合决策、20 ms 节拍 LEDC 斜坡调光与 `:80` Web Dashboard 服务，不再受图像解码和神经网络推理阻塞。

## 2. A 板主控节点任务与数据流

A 板（[firmware/controller_node/main](../firmware/controller_node/main)）包含 5 个核心 FreeRTOS 任务，模块间通过互斥锁保护的快照结构体解耦，不直接跨任务持锁调用外设：

| 任务 | 周期 / 触发 | 核心模块 | 职责 |
| --- | --- | --- | --- |
| `range_sensor_task` | 500 ms | [vl53l1x_driver.cpp](../firmware/controller_node/main/vl53l1x_driver.cpp) · [range_sensor.cpp](../firmware/controller_node/main/range_sensor.cpp) | 手写 ESP-IDF v5 `i2c_master` 寄存器驱动（Long Distance 模式，100 ms timing budget）；连续 10 次读取失败时通过 `XSHUT` 硬件复位自恢复 |
| `fusion_task` | 200 ms | [fusion_state.cpp](../firmware/controller_node/main/fusion_state.cpp) · [control_logic.cpp](../firmware/controller_node/main/control_logic.cpp) | 对原始 ToF 距离执行自适应跳变抑制 EMA（`α = 0.3`，单步跳变 > 300 mm 时衰减为 `0.075`），并维护传感器新鲜度与疑似低头丢脸检测 |
| `control_task` | 200 ms | [control_policy.cpp](../firmware/controller_node/main/control_policy.cpp) · [control_logic.cpp](../firmware/controller_node/main/control_logic.cpp) | 对距离执行四段分类与 3 帧连续防抖，叠加来自 `/set_pose` 的 B 板视觉姿态修正，生成目标冷暖 PWM 并下发给输出任务 |
| `led_output_task` | 20 ms | [led_output.cpp](../firmware/controller_node/main/led_output.cpp) | 以每步 `0.0002` 的斜坡速率平滑逼近目标占空比，写入 5 kHz 13-bit LEDC 硬件通道（GPIO47 暖白 / GPIO48 冷白）；异常故障时强制归零关断 |
| `http_state_cache_task` | 周期异步 | [http_stream_server.cpp](../firmware/controller_node/main/http_stream_server.cpp) | 周期拷贝各模块快照至 HTTP 专用缓存，避免高并发网页请求反压控制与传感器互斥锁 |

### 距离与姿态融合决策（默认双板通路）

核心纯算法位于 [control_logic.cpp](../firmware/controller_node/main/control_logic.cpp)：

1. **距离分段**：`≤ 300 mm` 为 `VERY_NEAR`，`301–450 mm` 为 `NEAR`，`451–650 mm` 为 `NORMAL`，`> 650 mm` 为 `FAR`。
2. **状态防抖**：`DistanceDebounceFilter` 要求连续 3 次采样一致才切换稳定距离状态，瞬时手部遮挡或噪声抖动不会触发灯光闪烁；传感器失效时立即复位至 `UNKNOWN` 并安全关闭目标输出。
3. **姿态修正与优先级**：
   - `VERY_NEAR` 具有最高安全优先级，始终输出强暖光提醒（`warm = 0.0050`, `cool = 0.0002`）；
   - 非 `VERY_NEAR` 时，若 B 板报告 `HEAD_DOWN`，强制将暖光抬升至 `≥ 0.0045` 且冷光压低至 `≤ 0.0005`；若报告 `DEVIATION`，将暖光抬升至 `≥ 0.0038` 且冷光压低至 `≤ 0.0008`；
   - 最终输出经 `apply_distance_light_limits()` 钳位：单通道 ≤ `0.005`、冷暖总和 ≤ `0.006`，在保证 COB 散热与演示安全的前提下维持冷暖比例不变。

### 连续多模态自适应模糊控制与单板视觉扩展通路

代码中同时保留了完整的连续模糊评分与 5 点关键点姿态估计链路，便于后续接入本地或连续角度视觉输入：

- **7 维坐姿风险评分**（`compute_posture_score_pure`）：综合距离（0–35 分 / 过远 0–10 分）、俯仰角（0–35 分）、偏航角（0–10 分）、翻滚角（0–10 分）、画面偏移（0–10 分）、有目标但丢脸时长（0–40 分）与持续不良时长（0–10 分），汇总截断到 `[0, 100]`。
- **自适应模糊等级与速率受限**：在 `FUZZY_ADJUST` 模式下计算 `fuzzy_level = clamp((score - 30) / 40, 0, 1)`，连续降低亮度与色温，并按 `dt` 进行亮度与色温变化率限幅，交由 [led_mixer.cpp](../firmware/controller_node/main/led_mixer.cpp) 将 `(brightness, cct_k)` 映射到 2700K–6500K 双通道占空比。
- **5 点关键点几何姿态与双 α EMA**：[face_pose.cpp](../firmware/controller_node/main/face_pose.cpp) 由双眼、鼻尖与双嘴角估算 `pitch / yaw / roll`；[pose_filter.cpp](../firmware/controller_node/main/pose_filter.cpp) 采用小波动 `α = 0.25`、大角度变化 `α = 0.65`、剧烈跳变重置以及 5 帧丢脸保持机制。

## 3. B 板视觉节点推理与基线标定

B 板（[firmware/camera_node/main](../firmware/camera_node/main)）在 Core 1 上运行 `auto_pose_task`（默认 1 Hz），核心分类器位于 [pose_classifier.cpp](../firmware/camera_node/main/pose_classifier.cpp)：

1. **互斥抓帧与解码**：从 `s_camera_mutex` 获取当前 OV2640 QQVGA JPEG 帧，拷贝至临时缓冲后立即归还 `fb`，最小化对 `:81/stream` MJPEG 推流的阻塞，再调用 ESP-DL 解码为 RGB565 并执行 `HumanFaceDetect`（`MSRMNP_S8_V1`，置信度阈值 0.55），选取画面中面积最大的人脸框。
2. **个性化基线自标定**：系统不假设固定相机安装高度。启动后（或访问 `GET /reset_baseline` 后）连续采集 3 帧稳定人脸框（相对当前均值中心偏移 `≤ 0.18`、宽高变化 `≤ 0.25`），取均值作为用户正常坐姿基线 `(base_cx, base_cy, base_w, base_h)`；标定期间若人脸大幅移动则自动复位重新采样。标定完成后立即向 A 板发送初始 `NORMAL` 状态。
3. **尺度无关偏移判定与防抖**：计算相对基线人脸尺寸的归一化位移：
   - `dx = (cx - base_cx) / base_w`
   - `dy = (cy - base_cy) / base_h`
   - 判定规则：`dy > 0.22` → `HEAD_DOWN`；否则 `|dx| > 0.38` → `DEVIATION`；否则 `NORMAL`（`HEAD_UP` 统一映射为 `DEVIATION`）。
   - 连续 2 帧判定一致才更新稳定状态 `stable`；仅在 `stable` 相对上次成功上报值发生变化时发起一次 `GET http://<A_IP>/set_pose?state=...&source=vision` 请求。
   - **丢脸保护**：当画面短暂无人脸（如低头超出镜头或转身取物）时，保持最近稳定姿态而不发送误报 `DEVIATION`。

## 4. 已知工程边界

- B 板姿态识别基于 QQVGA 单目人脸框相对基线的归一化位移，当用户调整座椅高度或明显前后挪动灯体位置时，应调用 B 板 `GET /reset_baseline` 重新建立正常坐姿基线。
- A 板默认开启安全测试 PWM 限幅（`AILAMP_LED_SAFE_TEST_PWM_LIMIT = 0.005`，`AILAMP_LED_TOTAL_PWM_LIMIT = 0.006`），用于大功率 7 W COB 在桌面无大型散热片近距离演示时防止过曝与过热；若接入完整散热灯具，可在 [led_mixer.hpp](../firmware/controller_node/main/led_mixer.hpp) 与 [led_output.hpp](../firmware/controller_node/main/led_output.hpp) 中按恒流驱动板规格重新标定上限。
- Web Dashboard 的学习时长、异常占比与护眼评分在浏览器会话内累计，未持久化至 Flash/NVS，刷新网页后重新计时。
