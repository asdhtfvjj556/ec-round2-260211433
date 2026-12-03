# 四自由度舵机机械臂（STM32F103C8T6）

CVIR 电控二轮考核 —— 四自由度舵机机械臂嵌入式工程。

> **AI 使用记录见根目录 [AI.MD](./AI.MD)**（含协作约定、已修复项、协议要点）。
> 设计说明见 [机械臂_设计说明.md](./机械臂_设计说明.md)，供电检查表见 [机械臂_供电与接口安全检查表.md](./机械臂_供电与接口安全检查表.md)。

## 一、工程概览

| 项目 | 内容 |
|---|---|
| 主控 | STM32F103C8T6（蓝板，Flash 64KB / RAM 20KB） |
| 开发方式 | STM32CubeMX 生成 + HAL 库 + CMake 构建（非 Keil / Arduino） |
| 系统时钟 | 72MHz（PLL ×9，USB 分频 1.5 → 48MHz） |
| 核心功能 | 四路舵机 50Hz PWM + 梯形插补、MPU6050 姿态检测与故障安全、USB CDC 通讯 |
| 通讯协议 | 任务书《附件一：通讯协议 V1.0》，A5 帧头 + CRC8(poly 0x07) + 19B 状态帧 |

## 二、目录结构

```
s/
├── CMakeLists.txt          # 顶层构建脚本（业务源文件在此登记）
├── CMakePresets.json       # Debug / Release 预设
├── s.ioc                   # CubeMX 配置源（改外设请改这里再重新生成）
├── STM32F103xx_FLASH.ld    # 链接脚本（64KB，匹配 C8T6）
├── Core/
│   ├── Inc/                # 头文件；app_config.h 集中所有可调参数
│   └── Src/                # main.c + servo.c/imu.c/usb_report.c 业务源码
├── Drivers/                # HAL 驱动 + CMSIS
├── Middlewares/            # USB Device 栈
├── USB_DEVICE/             # CDC 类设备描述符与回调
├── cmake/                  # 工具链文件
├── test/                   # T3 越界状态位移植验证（mock HAL + gcc 主机自测）
└── .vscode/                # VS Code 构建 / 烧录 / 调试配置
```

> **T3「越界钳位状态位」口径（答辩会被问）**：协议 status 只有 bit0~5、bit6~7 保留填 0（附件一 4.1），
> 没有越界专用位。本工程把 T3 的「状态位」落在设备内部状态字 `Servo_GetLimitFlags()`
> （`servo.c` 中 `s_limitFlags`，bit0~3 对应四轴）：收到 `0x20` 时先清再按轴置位，
> 输出路径 `angleToCcr`/`Servo_Tick` 只夹不置，绝不污染。协议字节不动，`0x10` 帧回报钳位后的
> `q_tgt`（下发 200°→回报限位值）。`s_limitFlags` 断电不保存，与「零位复现 ≤1°」（靠 `g_calib` + 上电回零）无关。
> 主机可复现验证：`sh test/run_t3_port_test.sh`（用 mock HAL 编译真实 servo.c，常规 + UBSan 全过）。

## 三、环境与构建

### 工具链版本

| 工具 | 版本 | 说明 |
|---|---|---|
| STM32CubeMX | 6.12 及以上 | 用 CMake 工具链生成工程，`s.ioc` 随仓库提交 |
| CMake | ≥ 3.22（实测 3.28.3） | CMakePresets.json 定义 Debug/Release |
| Ninja | 1.11+ | 生成器 |
| arm-none-eabi-gcc | 13.2.1（STM32CubeCLT 自带） | C17 / `-std=gnu17`，`-Wall -Wextra` |
| C 标准 | C17 | `CMAKE_C_STANDARD 17` |
| 调试 | ST-Link + ST-Link GDB Server | `.vscode/launch.json` 随仓库提交 |

依赖：CMake + Ninja + `arm-none-eabi-gcc` + OpenOCD / ST-Link GDB Server。

命令行构建：

```bash
cmake --preset Debug
cmake --build --preset Debug
# 产物：build/Debug/s.elf
```

VS Code：装官方 `stm32-vscode-extension`（STM32CubeIDE for VS Code），
`Ctrl+Shift+P` → `CMake: Build` 选 Debug；按 **F5** 通过 ST-Link 烧录调试。
`.vscode/launch.json` 已配好 `s.elf` 路径，设备型号 `STM32F103C8T6`。

ST-Link 接线：SWDIO / SWCLK / GND / 3.3V 四线；BOOT0 拉低正常启动。

## 四、接线表（引脚分配）

| 外设 | 引脚 | 说明 |
|---|---|---|
| 舵机 PWM ×4 | PA0 / PA1 / PA2 / PA3 | TIM2 CH1~CH4，PSC=71、ARR=19999 → 50Hz |
| MPU6050 (I2C1) | SCL=PB6 / SDA=PB7 | 400kHz 快速模式 |
| 调试串口 USART1 | TX=PA9 / RX=PA10 | 115200，printf 重定向 |
| 板载 LED | PC13 | 低电平点亮 |
| 用户按键 | PB0 | 输入上拉，按下为低 |
| USB CDC | 板载 USB 口 | 虚拟串口，通讯用 |

> 注意：USB CDC（板载 USB 口）与调试打印（USART1）是**两个不同接口**。

## 五、关键参数（都在 `Core/Inc/app_config.h`）

- 插补节拍 `INTERP_PERIOD_MS = 5`（200Hz）；一次移动共享归一化进度 s，
  梯形速度曲线（加/减速各 25%，匀速 50%），保证四轴同起同停、速度连续。
- 舵机脉宽 500~2500us 对应 0°~180°，带软限位防扫齿。
- IMU 每 10ms 采样，互补滤波 α=0.98；连续失败 5 次或超时 1 秒进 FAULT。
- USB 状态帧 20Hz 上报；3 秒无 0x20/心跳置位 status bit5 并保持姿态。

## 六、自检与验证

上电自检：LED 闪 3 次 + 串口打印（含复位原因）；未接 MPU6050 会进 FAULT（LED 常亮）属正常。

协议验证：用 `机械臂_上位机验证.py`（含任务书 5 个示例帧）校验 CRC8 与各命令。
切自动帧为 `A5 21 01 01 8B`（任务书示例帧载荷笔误，按正文 4.3 实现）。

## 七、注意事项

1. 舵机外部供电必须与 MCU **共地**。
2. 程序已用 `__HAL_AFIO_REMAP_SWJ_NOJTAG()` 保留 SWD，不会因运行程序锁死调试口。
3. 改外设请改 `s.ioc` 后重新生成；只改业务参数改 `app_config.h` 即可。
4. Git 仓库已初始化，改坏可 `git checkout -- .` 恢复。
