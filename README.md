# 乙组算法重写 —— 视觉识别 + 决策 + 上下位机联动

ESP32-S3-EYE 独立完成全流程：下位机发 `tp` → 拍图做 YOLO 推理 → 识别蓝区/红区并画框存卡 → 按结果直接给 STM32 发行进指令字。**不需要连电脑**。

---

## 1. 三个文件的职责

| 目录 | 文件 | 行数 | 跑在哪 | 干什么 |
|---|---|---|---|---|
| `识别模型/` | `zone2_detect.cpp` | 142 | ESP32 | 相机、推理、画框、存图。对外只有 `zone2_init()` 和 `zone2_run()` |
| `上位机和下位机通信/` | `Evidence_Save.cpp` | 62 | ESP32 | **主程序**：串口收发、`tp` 分支、发指令 |
| `决策方案/` | `Move.cpp` | 8 | ESP32 | **决策**：`move_side(x)` 判蓝区在左还是右->小车往左还是往右 |

`识别模型/zone2_detect/` 是编译目录：`zone2_detect.ino` 按顺序把三个 `.cpp` 和 `zone2_model_data.cpp` include 成一个编译单元（Arduino 只编译 sketch 目录内的文件）。

**职责边界（重要）**：

- `zone2_detect.cpp` **不知道"左右"这回事**，它只报告蓝框中心的 x 坐标（`-1` = 没看到蓝区）。
- `Move.cpp` 拿到 x，判 `x < 160` 记 `Blue_L`，否则 `Blue_R`，`-1` 返回 `None`。
- `Evidence_Save.cpp` 按结果发指令字。
- 三个文件都在 ESP32 上，决策不经过 PC。

---

## 2. 硬件与引脚

| 用途 | 引脚 / 参数 |
|---|---|
| 相机 XCLK | GPIO 15 |
| 相机 SCCB | SDA=4, SCL=5 |
| 相机数据 D0–D7 | 11, 9, 8, 10, 12, 18, 17, 16 |
| 相机同步 | VSYNC=6, HREF=7, PCLK=13 |
| TF 卡（SD_MMC 1 线） | CLK=39, CMD=38, D0=40（**必须先 `setPins` 再 `begin`**） |
| 下位机 UART1 | ESP32 RX=44 ← STM32 TX，ESP32 TX=43 → STM32 RX，115200 8N1 |
| 与 PC 通信 | 原生 USB（USB-Serial-JTAG），枚举为 COM 口。**仅调试用，拔掉不影响运行** |

---

## 3. 模型规格

| 项 | 值 |
|---|---|
| 输入 | int8 `[1, 128, 128, 3]`，量化 scale=1/255，zp=−128（等价于 rgb−128） |
| 输出 | int8 `[1, 6, 336]`，6 行依次是 `cx, cy, w, h, c0, c1` |
| anchor 数 | 336 = 16×16 + 8×8 + 4×4（三个 stride） |
| 类别 | 行 4 = 类别 0（`CH_BLUE`），行 5 = 类别 1（`CH_RED`）；`tp` 实测确认行 4 是蓝 |
| 置信度门 | 蓝 `CONF_BLUE = 0.35`、红 `CONF_RED = 0.45`（沿用旧版实测值） |
| arena | 实测 330 KB，给 1 MB（PSRAM） |
| 算子 | 17 个，`MicroMutableOpResolver<17>`，逐条 `Add*` |

**预处理**：QVGA 320×240 RGB565 → 等比 letterbox 到 128×96，上下各补 16 行灰边（**灰值 114**，ultralytics 约定）。
**后处理**：每个类别取 int8 最高分的 anchor，反量化出 `cx,cy,w,h`，再把归一化坐标映射回 320×240（横向 ×2.5；纵向先减 16 再 ×2.5），画 1 像素框：蓝 `0x001F`、红 `0xF800`。

**坑（踩过一次，识别全失败）**：`fb->buf` 里的 RGB565 是**大端**存的，必须按字节读 `(p[0] << 8) | p[1]`。若按 `uint16_t*` 小端读，R 和 B 会互换——蓝垫被识别成红、两类都过不了阈值。判定方法：对同一帧调 `fmt2rgb888()` 取平均色当基准，只有一种读法的平均色能和它对上。

---

## 4. 串口协议

### 下位机 → ESP32（UART1）

| 收到 | 动作 | 回复 |
|---|---|---|
| `tp` | 拍一张：推理 → 画框 → 存图 → **判左右 → 发指令** | — |
| 其他任意行 | 追加到 `/sdcard/rec.log`，`flush()` | `OK\r\n`（经 UART1 回下位机） |

### ESP32 → 下位机（UART1，仅在 `tp` 之后）

| 识别结果 | 依次发送 |
|---|---|
| `Blue_L` | `L\n` × `L_TIMES`（现 5） → `F\n` × `LF_TIMES`（现 50），每条间隔 `STEP_MS` = 100 ms |
| `Blue_R` | `R\n` × `R_TIMES`（现 5） → `F\n` × `RF_TIMES`（现 50），每条间隔 100 ms |
| `None` | 不发任何东西 |

### ESP32 → PC（USB，仅调试）

只有三种：`Blue_L` / `Blue_R` / `None`。

### PC → ESP32（USB，后门，不影响脱机运行）

| 收到 | 动作 |
|---|---|
| 任意行 | 去掉首尾空白后原样转发到 UART1（用于手工往 STM32 插指令） |

---

## 5. 完整流程

```
        下位机 STM32
             │  "tp\n"
             ▼
      ┌────────────────────────────────────────────┐
      │ ESP32（独立运行，不需要 PC）                  │
      │                                            │
      │  zone2_run():                              │
      │    取帧 → letterbox 128×128 → TFLM 推理      │
      │    → 蓝/红各取最高分 anchor                  │
      │    → 画框 → fmt2jpg(80) → /sdcard/z000xx.jpg│
      │    → 返回蓝框中心 x（-1 = 没蓝区）            │
      │                                            │
      │  move_side(x) → Blue_L / Blue_R / None      │
      │                                            │
      │  Blue_L → 发 L×5 → F×50                     │
      │  Blue_R → 发 R×5 → F×50                     │
      │  None   → 不发                               │
      │           （每条隔 100 ms）                  │
      └──────────────────┬─────────────────────────┘
                         │  UART1（TX=43）
                         ▼
                   下位机执行动作
                         │
                         └── 下一轮再来 "tp"
```

### 时序

1. **上电**：挂 SD、打开 `/rec.log`、初始化相机与模型，然后停在 `loop()` 等串口。
2. **下位机发 `tp`**（以 `\n` 结尾）。
3. **ESP32 拍一张**：取帧 → letterbox → 推理 → 双类解码 → 画框 → `fmt2jpg` → 存图（约 10 KB/张，quality 80）。耗时约 1–2 秒。
4. **判左右**：`move_side(zone2_run())`。
5. **发指令**：`Blue_L` 先发 `L_TIMES` 个 `L` 再发 `LF_TIMES` 个 `F`；`Blue_R` 同理用 `R`；`None` 不发。每条间隔 100 ms。
6. **调试输出**：同时往 USB 打一行结果（不接电脑也无妨）。
7. 下位机执行完动作，再发下一个 `tp`。

---

## 6. 文件产物（TF 卡根目录）

| 文件 | 内容 |
|---|---|
| `/sdcard/z00000.jpg`、`z00001.jpg`… | 每个 `tp` 一张，带蓝/红框，约 10 KB |
| `/sdcard/rec.log` | **入站**：下位机发来的非 `tp` 内容，逐行追加（行尾 CRLF） |
| `/sdcard/out.log` | **出站**：识别结果 + 实际发给下位机的指令，每行 `毫秒 内容`，整轮 flush 一次 |

**注意**：`z*` 的编号计数器不持久化，每次上电从 0 重新开始，会覆盖同名旧图。

**坑（踩过一次）**：代码里传给 `SD_MMC.open()` 的路径**不能带 `/sdcard` 前缀**。`SD_MMC` 自己会拼挂载点，写成 `/sdcard/x.jpg` 会变成 `/sdcard/sdcard/x.jpg`，`open()` 直接返回失败且**不报错**——照片曾经因此一张都没写成功，卡上只有日志（日志路径恰好没带前缀）。正确写法是 `/z00000.jpg`、`/rec.log`、`/out.log`。

---

## 7. 编译与烧录

`arduino-cli.exe` 就在 `识别模型/` 下。

```powershell
$env:ARDUINO_DIRECTORIES_DATA = "E:\tools\arduino-data"   # esp32 core / 库装在这里
$cli = "E:\Robot_Vision_Redo\识别模型\arduino-cli.exe"
$fqbn = "esp32:esp32:esp32s3:CDCOnBoot=cdc,PSRAM=opi,FlashSize=16M,PartitionScheme=custom"
$sk = "E:\Robot_Vision_Redo\识别模型\zone2_detect"

& $cli compile --fqbn $fqbn --build-path E:\Robot_Vision_Redo_build $sk
& $cli upload -p COM9 --fqbn $fqbn --build-path E:\Robot_Vision_Redo_build $sk
```

`-p` 后面换成板子枚举出来的 COM 口（原生 USB 口，`USB 串行设备 (COMx)`）。
`--build-path` 放在仓库外，编译产物不会弄脏仓库。

---

## 8. STM32F103C8T6 手柄触发 ESP32 拍照

`PS2/PS2_ESP32_Trigger.c/.h` 是 STM32F1 HAL 侧代码。它按资料中的接线读取 PS2 数字模式数据，并在 R1 每次从松开变为按下时返回一次事件，避免按住期间重复发送。

### 接线与串口

| 用途 | STM32F103C8T6 引脚 |
|---|---|
| PS2 CLK / ATT / CMD / DAT | PA11 / PA12 / PA13 / PA14 |
| STM32 USART2_TX → ESP32 UART1_RX | PA2 → GPIO44 |
| 共地 | STM32 GND 与 ESP32 GND 相连 |

USART2 在 CubeMX 中配置为 **115200、8 数据位、无校验、1 停止位**。PA13/PA14 同时是 SWDIO/SWCLK；该示例为匹配资料接线会关闭 SWD。若需要 ST-Link 在线调试，请把 PS2 的 CMD、DAT 改接到其他空闲 GPIO，并同步修改源文件中的引脚定义及初始化。

### 接入 `main.c`

将 `.c/.h` 加入 STM32 HAL 工程，并在 `MX_USART2_UART_Init()` 后初始化。主循环调用 `PS2_ESP32_PollR1()`，事件成立时发带换行符的 `tp\n`（ESP32 端按 `\n` 分帧）：

```c
#include "PS2_ESP32_Trigger.h"
#include "usart.h"

/* MX_GPIO_Init() 和 MX_USART2_UART_Init() 已由 CubeMX 生成 */
PS2_ESP32_Init();

while (1) {
    if (PS2_ESP32_PollR1()) {
        static uint8_t command[] = {'t', 'p', '\n'};
        if (HAL_UART_Transmit(&huart2, command, sizeof(command), 100U) != HAL_OK) {
            Error_Handler();
        }
    }
    HAL_Delay(10U);
}
```

`PS2_ESP32_PollR1()` 使用 DWT 周期计数器生成 PS2 时序延时；按约 10 ms 周期轮询即可。

---

## 9. ESP32 底盘指令控制

`END/Chassis_Command.c/.h` 是 STM32F103C8T6 + HAL 的 USART2 接收模块，复用参考底盘代码的 `Chassis_Drive()` / `Chassis_Stop()` 接口。USART2 配置为 **115200、8N1**，ESP32 TX 接 STM32 PA3（USART2_RX），并连接共地。

| USART2 收到的整行 | 动作 |
|---|---|
| `L\n` | 原地左转 |
| `R\n` | 原地右转 |
| `F\n` | 向前行驶 |

参考底盘实现中，`Chassis_Drive()` 的正 `right_turn` 表示顺时针，因此左转使用负旋转量。电机占空比上限沿用参考代码的 **40%**。指令每次收到后持续执行；超过 300 ms 未收到新指令，或收到无效行（空行也算）时停车。ESP32 当前每 100 ms 重发动作字符，能够保持动作持续并满足超时保护。

### 接入主循环

将 `END/Chassis_Command.c/.h` 加入 STM32 HAL 工程，并确保工程中包含参考仓库的 `chassis.c/.h`、`motor.c/.h`。在 USART2 和电机完成初始化后启动模块，在主循环持续轮询：

```c
#include "Chassis_Command.h"
#include "usart.h"

/* MX_USART2_UART_Init() 与 Motor_Init() 已完成 */
if (END_ChassisCommand_Init(&huart2) != HAL_OK) {
    Error_Handler();
}

while (1) {
    const HAL_StatusTypeDef status = END_ChassisCommand_Poll();
    if ((status != HAL_OK) && (status != HAL_TIMEOUT)) {
        Error_Handler();
    }
}
```

`END_ChassisCommand_Poll()` 每次最多等待 1 ms 接收一个字节；正常无数据时返回 `HAL_TIMEOUT`，这是轮询中的预期状态。
