# 硬件组成、供电与引脚接线说明

[返回首页](../README.md) · [系统架构](architecture.md) · [编译与联调](build.md)

## 1. 核心硬件清单（BOM）

| 模块 | 型号 / 规格 | 数量 | 说明 |
| --- | --- | ---: | --- |
| 主控与视觉 MCU | ESP32-S3 开发板（推荐 N8R8 / N16R8，带 Octal PSRAM） | 2 | A 板负责测距、控制与网页；B 板负责摄像头采集与 ESP-DL 推理 |
| 激光 ToF 测距模块 | ST VL53L1X（I2C，默认地址 `0x29`） | 1 | 面向用户安装，实测有效工作段 250–900 mm |
| 摄像头模块 | OV2640 DVP 模组（带板载外部晶振） | 1 | QQVGA JPEG 输出，用于 MJPEG 预览与端侧人脸检测 |
| 双色照明光源 | 共阳双色 COB LED（`+/C-/W-`，2700K/6500K，20–22 V / 300 mA / 7 W / Ra95） | 1 | 无声化柔性冷暖光护眼提醒执行器 |
| 恒流 LED 驱动板 | 双通道 PWM 调光恒流驱动（控制接口 `J3: GND / PWM2 / PWM1 / VCC`） | 1 | 高电平有效 PWM 调光，承担 COB 功率驱动 |
| 供电系统 | 6S 锂电池组（标称 22.2 V / 满电 25.2 V）+ LM2596 DC-DC 降压模块（输出 5.0 V） | 1 套 | 电池直供恒流驱动板，经 LM2596 降压至 5 V 供开发板与驱动控制端 |

> **功率驱动安全提示**：ESP32-S3 的 GPIO 严禁直接驱动 COB 灯珠，必须接入外部恒流驱动板的 `PWM / DIM` 控制脚，且 ESP32-S3 与 LED 恒流驱动板必须严格 **共地（Common GND）**。

## 2. A 板主控节点接线

![A 板主控节点与 ToF 测距、双色 COB 驱动接口原理图](images/schematic_controller.png)

### VL53L1X ToF 测距模块（I2C0，100 kHz）

| VL53L1X 引脚 | ESP32-S3-A 引脚 | 固件定义位置 | 说明 |
| --- | --- | --- | --- |
| `VCC / VIN` | `3V3` | — | 3.3 V 供电 |
| `GND` | `GND` | — | 共地 |
| `SDA` | `GPIO8` | `range_sensor.cpp: kSdaGpio` | I2C0 数据线（固件启用内部上拉） |
| `SCL` | `GPIO9` | `range_sensor.cpp: kSclGpio` | I2C0 时钟线 |
| `XSHUT` | `GPIO10`（或直连 `3V3`） | `range_sensor.cpp: kXshutGpio` | 接 `GPIO10` 时支持连续 10 次失败自动硬件复位；直连 `3V3` 时保持常开亦可运行 |
| `INT` | 不接（预留 `GPIO21`） | `range_sensor.cpp: kIntGpio` | 固件采用 I2C 轮询数据就绪位，未使用外部中断 |

### 双色 COB 恒流驱动控制（LEDC 5 kHz，13-bit）

| 信号 | ESP32-S3-A 引脚 | 固件定义位置 | 说明 |
| --- | --- | --- | --- |
| 暖白 PWM（2700K，`W-`） | `GPIO47` | `led_output.hpp: AILAMP_LED_WARM_PWM_GPIO` | 接驱动板 `PWM1`，`static_assert` 锁定引脚 |
| 冷白 PWM（6500K，`C-`） | `GPIO48` | `led_output.hpp: AILAMP_LED_COOL_PWM_GPIO` | 接驱动板 `PWM2`，`static_assert` 锁定引脚 |
| 共地参考 | `GND` | — | 与恒流驱动板 `GND` 直连 |
| 演示预切换绿灯（可选） | `GPIO3` | `demo_status_led.cpp` | 仅开启 `CONFIG_AILAMP_POSE_DEMO_CAROUSEL` 时使用 |

## 3. B 板视觉节点接线

![B 板视觉节点与 OV2640 摄像头接口原理图](images/schematic_camera.png)

### OV2640 DVP 摄像头接口

| OV2640 信号 | ESP32-S3-B 引脚 | 固件配置（`camera_node/main/app_main.cpp`） |
| --- | --- | --- |
| `SCCB SDA` | `GPIO4` | `.pin_sccb_sda = 4` |
| `SCCB SCL` | `GPIO5` | `.pin_sccb_scl = 5` |
| `D0` | `GPIO2` | `.pin_d0 = 2` |
| `D1` | `GPIO15` | `.pin_d1 = 15` |
| `D2` | `GPIO14` | `.pin_d2 = 14` |
| `D3` | `GPIO13` | `.pin_d3 = 13` |
| `D4` | `GPIO12` | `.pin_d4 = 12` |
| `D5` | `GPIO18` | `.pin_d5 = 18` |
| `D6` | `GPIO17` | `.pin_d6 = 17` |
| `D7` | `GPIO16` | `.pin_d7 = 16` |
| `VSYNC` | `GPIO6` | `.pin_vsync = 6` |
| `HREF` | `GPIO7` | `.pin_href = 7` |
| `PCLK` | `GPIO11` | `.pin_pclk = 11` |
| `XCLK` / `RESET` / `PWDN` | 未接（`-1`） | 见下方原理图与实装差异核对 |

### 原理图与实装固件差异核对

为确保复现时不踩坑，特将技术报告原理图与实机稳定固件之间的两处引脚差异说明如下（**复现时请以代码与本表为准**）：

1. **B 板 OV2640 的 `XCLK / RESET / PWDN`**：技术报告图 2-4 中标注了 `GPIO42 / GPIO46 / GPIO45`；实际使用的 OV2640 模组自带板载时钟晶振，实装接线与 `firmware/camera_node/main/app_main.cpp` 均配置为 `pin_xclk = -1`、`pin_pwdn = -1`、`pin_reset = -1`（`xclk_freq_hz = 10000000`），且实测短排线稳定性最佳，不建议使用过长杜邦线。
2. **A 板 VL53L1X 的 `XSHUT`**：技术报告图 2-3 中将 `XSHUT` 上拉至 `3V3`；固件 `range_sensor.cpp` 在 `GPIO10` 上输出复位脉冲，若硬件直连 `3V3` 可免去该导线（此时失去连续失败硬件复位能力），若接入 `GPIO10` 则可启用完整故障自恢复链路。
