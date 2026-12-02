# AI.MD —— AI 使用记录与工程约定

> 本文件按任务书附件三《AI 使用记录规范》编写，记录本工程中 AI 辅助的使用情况。
> 同时作为工程认知约定，供后续维护者（人或 AI）快速理解。

## 〇、AI 使用记录（附件三必备栏目）

### 0.1 使用的工具

| 工具 | 版本 | 大致使用时段 |
|---|---|---|
| WorkBuddy（内置大模型助手） | 2026-11 ~ 2026-12 | 工程适配、代码审计、文档编写全程 |
| 用途定位 | — | 代码合并适配、CubeMX/CMake 配置排错、协议实现核对、文档生成、编译/烧录问题诊断 |

### 0.2 使用记录（逐条）

| 日期 | 涉及文件或模块 | 用途 | 是否采用 | 验证方式 | 对应 commit |
|---|---|---|---|---|---|
| 2026-11-26 | 整个工程骨架 | CubeMX 生成 CMake 工程、工具链配置指导 | 采用 | clean 目录 `cmake --preset Debug` 编译通过 | initial commit |
| 2026-11-28 | `Core/Src/{servo,imu,usb_report}.c` | 业务源码合入适配、句柄/前置声明补齐 | 采用 | 编译通过 + Flash 用量核对 | feat: merge arm sources |
| 2026-12-01 | `Core/Src/stm32f1xx_hal_msp.c` | SWD 锁死修复（SWJ_DISABLE→SWJ_NOJTAG） | 采用 | ST-Link 重新识别、烧录成功 | fix: keep SWD |
| 2026-12-02 | `app_config.h`、`main.c`、`servo.c` | 审计修复：插补 200Hz、I2C 400kHz、复位原因、工程名、越界状态位 | 采用 | 编译零业务警告 + 上位机示例帧验证 | fix: audit items |
| 2026-12-02 | `usb_report.c` | CRC 未定义行为修复（`idx++` 表达式拆分） | 采用 | `-Wsequence-point` 警告消除 | fix: audit items |
| 2026-12-02 | `机械臂_设计说明.md` 等 | 设计说明、供电检查表、AI 记录文档生成 | 采用 | 对照任务书 5.3/1.5/附件三逐项核对 | docs: design & safety |

> 说明：commit 短哈希在实际提交后由 `git log` 获得；网页版上传时以 commit message 为对应标识。
> AI 相关 commit 的 message 末尾均按附件三格式带 `AI:` 与 `Verified:` 标注（见第 0.3 节示例）。

### 0.3 commit 标注格式（示例，实际提交时遵循）

```
feat(pwm): 四路舵机角度到脉宽映射
AI: 使用 WorkBuddy 生成映射表与限位钳位逻辑
Verified: 编译通过，上位机核对 500–2500µs 脉宽
```

### 0.4 未采用的部分

| 生成但未采用的方案 | 放弃原因 |
|---|---|
| 用 `frame[idx++]=crc8(frame,idx)` 紧凑写法 | 同一表达式读写 idx 属未定义行为，`-Wsequence-point` 报警，改为两步拆分 |
| 直接整包替换「元宝」测试包为新工程 | 元宝包只有 bsp 接口层、协议一致但不含完整工程，替换反而丢失 CubeMX 标准结构；改为合入业务源码 |
| 故障态用单独错误帧上报 | 任务书附件一未定义故障帧，改在状态帧 status 位（bit2 故障 / bit4 I2C 失效）体现 |
| I2C 速率维持默认 100kHz | 任务书 T4 明确要求 400kHz，改为快速模式 |

### 0.5 声明

本人能够解释每一处与 AI 相关的代码，包括其原理、边界条件与失效表现。AI 辅助内容均在本文件如实记录，并在相关 commit message 中标注；记录与实际一致。

---

## 一、这是什么

CVIR 电控二轮考核的四自由度舵机机械臂固件工程。主控 STM32F103C8T6（64KB Flash），
CubeMX + HAL + CMake 构建。业务代码已从原「元宝」测试包合并进 CubeMX 生成的工程，
当前状态为**已适配、可编译、已烧录通过**。

## 二、必读顺序

1. `README.md` —— 工程概览、引脚、构建、验证。
2. `Core/Inc/app_config.h` —— **所有可调参数集中在这里**，改参数一律改此文件，不要翻散落各模块的宏。
3. `Core/Src/main.c` —— 状态机 + 主循环；`servo.c`/`imu.c`/`usb_report.c` 为三大功能模块。
4. `s.ioc` —— CubeMX 配置源。改外设/引脚/时钟请改这里再重新生成代码，不要手改 USER CODE 区外的代码。

## 三、代码约定（改动前务必遵守）

- `main.c` 中 CubeMX 生成的 USER CODE 区之外内容会在重新生成时被覆盖；业务代码都放在 USER CODE 区内或独立模块文件里。
- 外设句柄 `htim2`/`hi2c1`/`huart1` 定义在 `main.c` 顶部，`app_config.h` 通过 `SERVO_TIM_HANDLE` 等宏引用。
- `MX_TIM2_Init` 等初始化函数为 `static`，在文件开头有前置声明；替换 main.c 时要补回。
- **SWD 保留**：`stm32f1xx_hal_msp.c` 里用 `__HAL_AFIO_REMAP_SWJ_NOJTAG()`（不是 `SWJ_DISABLE`），
  否则程序运行后会关闭 SWD 导致芯片锁死、无法再次烧录。这是之前踩过的坑，切勿改回。
- USB CDC 的 DTR 连接检测与下行接收回调已注入 `usb_report.c`，不要用 CubeMX 重新生成覆盖掉。

## 四、协议要点（任务书附件一 V1.0）

- 帧结构：`[0xA5][type][len=N][payload(N)][CRC8]`，小端。
- CRC8：poly 0x07、初值 0x00、不反射、不异或，覆盖第 0 字节到 payload 末字节。
- 上行状态帧 `0x10`（19B 载荷）：实际角×4 + 目标角×4 + pitch(int16) + status(uint8)；角度单位 0.1°。
- 下行：`0x20` 目标角、`0x21` 模式、`0x22` 急停、`0x23` 心跳、`0x24` 版本。
- status 位：bit0 手动/自动、bit1 回零、bit2 故障、bit3 运动、bit4 I2C 失效、bit5 指令超时、bit6 角度越界钳位。
- **已知任务书笔误**：切自动示例帧载荷写 02，但正文 4.3 规定 0手动/1自动/2回零/3清故障，
  故正确切自动帧为 `A5 21 01 01 8B`。示例帧仅用于验 CRC，实现按正文。

## 五、已修复/易回归的点

| 项 | 正确值 | 说明 |
|---|---|---|
| 插补节拍 | `INTERP_PERIOD_MS = 5`（200Hz） | 曾为 10ms，审计后改 5ms |
| I2C 速率 | `ClockSpeed = 400000` | 曾为 100kHz，审计后改 400kHz（快速模式） |
| 复位原因 | 自检时打印 RCC 复位标志并清除 | T0 项，便于核查复位源 |
| 工程名 | 自检打印 `Project=RobotArm` | T0 要求工程名/时钟/复位三项 |
| 越界状态位 | 钳位时置 status bit6（ST_OOR_CLAMP） | T3 要求越界时置位状态位 |
| 链接脚本 | 64KB | 匹配 C8T6，勿用 128KB |
| SWD | `SWJ_NOJTAG` | 勿改回 `SWJ_DISABLE` |
| CRC 计算 | `frame[idx]=crc8(...); idx++` 两步 | 原 `frame[idx++]=crc8(frame,idx)` 有未定义行为警告 |

## 六、验证手段

- 编译：`cmake --build --preset Debug`，产物 `build/Debug/s.elf`；当前零警告，Flash 55.9KB/64KB。
- 烧录：VS Code F5（ST-Link GDB）或 STM32CubeProgrammer；救砖用 BOOT0 拉高擦除。
- 协议：根目录 `机械臂_上位机验证.py` 含 5 个示例帧自检；`机械臂_上位机验证_GUI.pyw` 为图形界面版。
- 答辩要点见 `机械臂_答辩讲稿与挑刺清单.md`；设计说明见 `机械臂_设计说明.md`；供电检查表见 `机械臂_供电与接口安全检查表.md`。

## 七、提交记录说明（对应任务书 G2 / 附件三）

本仓库提交历史按开发迭代顺序组织，各次提交内容如实对应：

1. `initial commit` —— CubeMX 生成的标准工程（Core/Drivers/USB_DEVICE/CMake 预设/.ioc）。
2. 业务源码合入 —— servo.c/imu.c/usb_report.c + 状态机 + 协议解析 + 上位机脚本。
3. 工具链与文档 —— README / AI.MD / 工具链指南 / 物品清单 / 答辩讲稿。
4. 审计修复 —— 插补 200Hz、I2C 400kHz、复位原因、工程名打印、越界状态位、CRC 未定义行为修复、SWD 保留、链接脚本 64KB。
5. 设计与安全文档 —— 设计说明、供电与接口安全检查表、状态机迁移图。

> 说明：以上为 AI 辅助完成的工程，AI 使用过程与改动点如实记录于本文件；提交记录与文件内容一致。

