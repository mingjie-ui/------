# 乙组算法—— 视觉识别 + 决策 + 上下位机联动

ESP32-S3-EYE 独立完成全流程：下位机发 `tp` → 拍图做 YOLO 推理 → 识别蓝区/红区并画框存卡 → 按结果直接给 STM32 发行进指令字。**不需要连电脑**。

---

## 1. 文件职责

| 目录 | 文件 | 行数 | 跑在哪 | 干什么 |
|---|---|---|---|---|
| `识别模型/` | `zone2_detect.cpp` | 167 | ESP32 | 相机、推理、画框、存图、输出两类检测结果。对外 `zone2_init()`、`zone2_run()`、`zone2_line_blue/red()` |
| `识别模型/` | `detect.py` | 327 | **PC（可选）** | 同一模型的 PC 版推理，读板子拍的 `z*.jpg` 出框与左右判定。**不进固件**，用于答辩演示 / 板端对照 |
| `上位机和下位机通信/` | `Evidence_Save.cpp` | 69 | ESP32 | **主程序**：串口收发、`tp` 分支、发指令 |
| `决策方案/` | `Move.cpp` | 8 | ESP32 | **决策**：`move_side(x)` 判蓝区在左还是右->小车往左还是往右 |

`识别模型/zone2_detect/` 是编译目录：`zone2_detect.ino` 按顺序把三个 `.cpp` 和 `zone2_model_data.cpp` include 成一个编译单元（Arduino 只编译 sketch 目录内的文件）。

`detect.py` 是**整条链路的 PC 镜像**：同一个模型、同样的 letterbox（imgsz=128、面积平均缩放、灰边 114）、同样的 `x<160` 判左右规则，用来验证板端 int8 推理的结论是否一致。

**职责边界（重要）**：

- `zone2_detect.cpp` 报告蓝框中心的 x 坐标（`-1` = 没看到蓝区）。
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

**模型来源**：当前固件打包的是重训版 `weight/zone2_yolov8n_128_best.pt` → int8 导出 + `fix_depthwise.py` → `weight/zone2_yolov8n_128_int8.tflite`（3,222,605 B）→ `pack_model.py` → `zone2_model_data.cpp`。旧版权重 `best.pt` / `zone2_lit.tflite`（2,897,904 B）仍留在 `weight/` 备查。完整环境与命令见第 10 节。

| 项 | 值 |
|---|---|
| 当前打包模型 | `zone2_yolov8n_128_best.pt`（6,200,746 B），类别 `blue_zone` / `red_zone`，imgsz=128 |
| 旧版模型记录 | `zone2_lit`：1358 训练 / 205 验证，45 epochs、batch=8、amp=False、17.3 分钟（MX250），mAP50 = 0.9821 |
| 模型文件 | `zone2_yolov8n_128_int8.tflite`（3,222,605 B）→ `zone2_model_data.cpp`（16.7 MB 文本） |

| 项 | 值 |
|---|---|
| 输入 | int8 `[1, 128, 128, 3]`，量化 scale=1/255，zp=−128（等价于 rgb−128） |
| 输出 | int8 `[1, 6, 336]`，6 行依次是 `cx, cy, w, h, c0, c1` |
| anchor 数 | 336 = 16×16 + 8×8 + 4×4（三个 stride） |
| 类别 | 行 4 = 类别 0（`CH_BLUE`），行 5 = 类别 1（`CH_RED`）；`tp` 实测确认行 4 是蓝 |
| 置信度门 | 蓝 `CONF_BLUE = 0.35`、红 `CONF_RED = 0.45`（沿用旧版实测值） |
| arena | 实测 330 KB，给 1 MB（PSRAM） |
| 算子 | 17 个，`MicroMutableOpResolver<17>`，逐条 `Add*` |

**预处理**：QVGA 320×240 RGB565 → 等比 letterbox 到 128×96，上下各补 16 行灰边（**灰值 114**，ultralytics 约定）。缩放必须用**面积平均**（等价 `cv2.INTER_AREA`，逐目标像素覆盖的源矩形取均值）。
**后处理**：每个类别取 int8 最高分的 anchor，反量化出 `cx,cy,w,h`，再把归一化坐标映射回 320×240（横向 ×2.5；纵向先减 16 再 ×2.5），画 1 像素框：蓝 `0x001F`、红 `0xF800`。

**坑一（识别全失败）**：`fb->buf` 里的 RGB565 是**大端**存的，必须按字节读 `(p[0] << 8) | p[1]`。若按 `uint16_t*` 小端读，R 和 B 会互换——蓝垫被识别成红、两类都过不了阈值。判定方法：对同一帧调 `fmt2rgb888()` 取平均色当基准，只有一种读法的平均色能和它对上。

**坑二（识别全失败，分数只有 0.2）**：320→128 是 2.5 倍下采样，**不能用最近邻**。最近邻跳着取样会破坏信号，实测同一帧蓝类只有 0.198；改成面积平均后同一帧跳到 **0.870**。旧代码输入 320、与原图同尺寸所以不需要缩放，这个坑只有小输入模型才会遇到。

---

## 4. 串口协议

### 下位机 → ESP32（UART1）

| 收到 | 动作 | 回复 |
|---|---|---|
| `tp` | 拍一张：推理 → 画框 → 存图 → **判左右 → 发指令** | — |
| 其他任意行 | 追加到 `/sdcard/rec.log`，`flush()` | `OK\r\n`（经 UART1 回下位机） |

### `tp` 之后 ESP32 → PC（USB）与 `/sdcard/out.log` 的输出

每次 `tp` 固定输出 **3 行**：两类的检测结果 + 决策。类别固定在行首，位置单位是 320×240 像素，`ok=0` 时位置给 `-1`、置信度仍给实际值。

```
blue cls=0 ok=1 cx=198 cy=179 w=72 h=34 conf=0.369
red  cls=1 ok=0 cx=-1 cy=-1 w=-1 h=-1 conf=0.000
Blue_R
```

| 字段 | 含义 |
|---|---|
| `cls` | 0 = 蓝区（`blue_zone`），1 = 红区（`red_zone`） |
| `cx, cy` | 框中心在 320×240 原图上的像素坐标 |
| `w, h` | 框宽高（像素） |
| `conf` | 该类最高分 anchor 的置信度（0~1） |
| `ok` | 是否过阈值（蓝 0.35 / 红 0.45） |
| 第 3 行 | 决策结果 `Blue_L` / `Blue_R` / `None` |

`out.log` 里额外每行带毫秒时间戳，USB 上不带。

### 单张耗时（实测）

| 阶段 | 耗时 |
|---|---|
| 取帧 | 0 ms（相机持续出帧） |
| **推理（TFLM int8）** | **1057 ms**（91%） |
| JPEG 编码 | 76 ms |
| 写 SD 卡 | 22 ms |
| **合计** | **1156 ms** |

一次 `tp` ≈ 1.2 s；若判出方向，再加 5.5 s 发指令（55 条 × 100 ms）。

> 推理 1.06 s 偏慢：固件里 `esp_nn_depthwise_conv_s8_opt` 已链接，但**普通卷积走的是 `esp_nn_conv_s8_ansi`（纯 C）**。换 ESP_TF 2.1.2 + `build_opt.h` 的三个宏（`-DESP_NN -DCONFIG_NN_OPTIMIZED -DARCH_ESP32_S3`）理论上可压到 0.3~0.5 s。


### 现场实测（2026-12-13，出发点朝向蓝垫）

连拍 50 张的蓝类置信度统计：

| 项 | 值 |
|---|---|
| 平均 | **0.5948** |
| 最小 / 最大 | 0.013 / **0.923** |
| 过 0.35 阈值 | 36 / 50（72%） |
| 红类平均 | 0.299（最大 0.791） |
| 判定分布 | `Blue_R` 36 次 / `None` 14 次 |

分布是**双峰**：32 张 ≥0.7（集中在 0.80~0.92），12 张 <0.3（其中 5 张 0.013）。低分组推测是曝光跳变或画面被瞬间遮挡，不是模型随机性。

> ⚠ 已知问题：`rect()` 写框颜色时用了 `uint16_t*`（小端），而帧缓冲是大端，导致**蓝框显示成绿色、红框显示成蓝色**。不影响识别和决策，但存进 SD 的证据图颜色是错的。修法：按字节写 `q[2i]=c>>8; q[2i+1]=c&0xFF`。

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

---

## 10. 训练与模型转换环境

训练和模型转换成 `.tflite` 在**电脑**上做（赛规允许），板端只跑转换后的 int8 模型。

### 10.1 版本（实测环境，**不要换**）

| 件 | 版本 |
|---|---|
| Python | 3.12.10（`D:\robot_vision\.venv`） |
| torch / torchvision | 2.7.1+cu126 / 0.22.1+cu126 |
| ultralytics | **8.4.82** |
| tensorflow / tf_keras | 2.21.0 / 2.21.0 |
| onnx / onnx2tf | 1.23.2 / 1.28.8 |
| onnxruntime / ai-edge-litert | 1.32.0 / 2.4.0 |
| numpy / opencv-python | 2.5.5 / 5.1.0.95 |
| flatbuffers / pyserial | 25.12.19 / 3.5 |

⭐ **这几个版本钉死是有原因的**：`ultralytics 8.4.82` + `tensorflow 2.21.0` + `onnx2tf 1.28.8` 这一组才能产出 `*_full_integer_quant.tflite`（全整数 int8）。换版本经常只产出 `dynamic_range_quant`（int8 权重 + float 激活），**TFLM 直接拒收**，表现为板子启动即 abort 重启。

### 10.2 本机训练耗时（参考）

| 项 | 值 |
|---|---|
| GPU | NVIDIA GeForce MX250（2 GB 显存） |
| 配置 | imgsz=128、45 epochs、batch=8、amp=False、workers=2 |
| 耗时 | **17.3 分钟** |
| 结果 | mAP50 **0.9821**、mAP50-95 0.9136、精确率 0.9302、召回 0.9861 |

显存占用约 420 MiB，2 GB 显卡足够；换更强的显卡只需改 `--device`。

### 10.3 流水线（训练 + 导出 + 手术 + 打包，3 条命令，全默认参数）

```powershell
cd D:\乙组算法重写\识别模型\weight
$py = D:\robot_vision\.venv\Scripts\python.exe

$py 训练与导出\train_lit.py --epochs 45     # ① 训练 → runs/zone2_lit/weights/best.pt
$py 训练与导出\fix_depthwise.py             # ② 手术 → zone2_lit_full.tflite → zone2_lit.tflite
$py 训练与导出\pack_model.py                # ③ 打包 → ..\zone2_model_data.cpp + .h
```

需要从现成 `.pt` 单独导出（不重新训练）时用第 ② 步的替代入口：

```powershell
$py 训练与导出\export_int8_from_pt.py `
    --pt best.pt --data dataset\zone2_lit\data.yaml `
    --imgsz 128 --out zone2_lit_full.tflite
```

**第 ③ 步之后必须重新编译烧录**，模型是编译期嵌进固件的。

### 10.4 目录约定（脚本已全部改成相对路径）

```
weight/
├─ best.pt              训练产物
├─ yolo11n.pt           迁移学习起点（官方预训练权重）
├─ zone2_lit.tflite     导出的 int8 模型
├─ zone2_lit_full.tflite  手术前中间件（生成物）
├─ runs/                训练日志与 checkpoint（生成物）
├─ dataset/             数据集（需自行放入，见下）
└─ 训练与导出/          四个脚本
```

**数据集**：`train_lit.py` 默认读 `weight/dataset/zone2_lit`（1358 训练 / 205 验证，含 `data.yaml`）。要完整复现，把原数据集复制到这里；只做推理则不需要。

### 10.5 为什么导出后必须跑 `fix_depthwise.py`

yolo11 注意力块里有一个分组卷积，onnx2tf 会导出成普通 `CONV_2D`（filter 形状 `[128,3,3,1]`）。TFLite 的 XNNPACK 能算，但 **TFLM 的参考卷积会撞断言 `input_depth(128) != filter.dim3(1)` → abort() 重启**。

`fix_depthwise.py` 只改这一个 op：filter 重排成 `[1,3,3,128]` + 换成 `DEPTHWISE_CONV_2D` + 沿用原 stride/padding/激活。bias 和 per-channel 量化参数不动。实测改完 op 数不变、文件从 2,898,387 → 2,897,904 B。
