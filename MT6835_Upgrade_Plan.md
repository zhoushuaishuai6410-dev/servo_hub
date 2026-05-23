# MT6835 磁编码器移植 — 修改可行性评估与方案报告

## 一、ABZ 编码器当前代码排查结果

### 1.1 代码分布矩阵

| 层级 | 文件 | 行/位置 | 内容 |
|------|------|---------|------|
| **硬件层** | `embedded_project/.../Board/board.h:90-94` | L90-94 | `ENCODER1_ABZ_TIM_HANDLE = htim3`（TIM3编码器模式） |
| **硬件层** | `embedded_project/.../Core/Src/main.c:826-881` | L826-881 | `MX_TIM3_Init()`：Encoder Mode TI12, ARR=3999 |
| **硬件层** | `embedded_project/.../Core/Inc/main.h:80-83` | L80-83 | `ENC1_A_Pin`(PA6), `ENC1_B_Pin`(PA7), `ENC1_Z_Pin`(PE4) |
| **驱动头文件** | `embedded_project/.../Board/drv_encoder.h:8` | L8 | `#define ENCODER_TYPE_INC_AB_ABZ 0x01` |
| **驱动头文件** | `embedded_project/.../Board/drv_encoder.h:10` | L10 | `#define ENCODER_TYPE_ABS_SPI_MT68XX 0x03` （**已有，直接复用**） |
| **驱动头文件** | `embedded_project/.../Board/drv_encoder.h:135-138` | L135-138 | ABZ专用字段：`abz_ab_cnt`, `abz_z_first_flag`, `abz_z_first_ab_cnt`, `abz_z_last_ab_cnt` |
| **驱动实现** | `embedded_project/.../Board/drv_encoder.c:391-497` | L391-497 | 完整的 ABZ init/read/process + Z相中断回调 |
| **驱动实现** | `embedded_project/.../Board/drv_encoder.c:603-698` | L603-698 | **已存在** MT68XX init/read/process，彻底无需新增 |
| **参数配置** | `board_public/motor_parameter_acm80_abz.h:24-28` | L24-28 | `ENCODER1_TYPE_OPTION = ENCODER_TYPE_INC_AB_ABZ`, 分辨率4000 |
| **参数模板** | `board_public/motor_parameter_gim6010_spi.h:23-25` | L23-25 | **克隆源模板**：已使用 `ENCODER_TYPE_ABS_SPI_MT68XX`，分辨率2097152 |
| **控制层接口** | `motor_control/motor_ctl_loop.c:190` | L190 | `kAxis.motor_pos_sensor_input.enc_counts_now_p = bsp_get_encoder_cnt()` |
| **BSP封装** | `embedded_project/.../Board/bsp_api.c:393-399` | L393-399 | `bsp_get_encoder_cnt()` → `get_encoder_cnt()` |
| **控制算法层** | `motor_control/motor_ctl_sm.c:306-308` | L306-308 | `motor_pos_sensor(&input, &config, &output, &dw)` Simulink块 |
| **Simulink块配置** | `motor_control/motor_ctl_sm.c:121-125` | L121-125 | `motor_pos_sensor_config.enc_line_p_n=4000`, `init_pos_p=0`, `pn=4`, `elec_angle_bias_rad=0` |
| **数据库定义** | `simulink_code_gen/servo_hub_database_type.h:476-514` | L476-514 | `MotorPosSensorConfig`/`Input`/`Output` 结构体定义 |

### 1.2 ABZ 编码器数据流

```
硬件定时器TIM3 (Encoder Mode)
  ├── 初始化: MX_TIM3_Init()                    [main.c:826]
  │     EncoderMode=TI12, ARR=3999 (=4000-1)
  │
  ├── 读取: ABZ_Encoder_Data_Read()             [drv_encoder.c:429]
  │     abz_ab_cnt = htim3.Instance->CNT        (16位/32位硬件计数器)
  │
  ├── 处理: ABZ_Encoder_Data_Process()          [drv_encoder.c:438]
  │     a_single_raw = abz_ab_cnt / single_less_factor
  │     a_multi_raw = 0  (无多圈)
  │     错误校验: Z相脉冲间隔偏差>5%→报错
  │
  ├── Z相归零: ENCODER_ABZ_TIM_Z_IRQ_TASK()     [drv_encoder.c:472]
  │     首次Z相→记录基准值
  │     后续Z相→CNT复位到基准值+偏差检测
  │     实现"单圈自动归零"
  │
  └── 统一处理: EncoderDataProcess()            [drv_encoder.c:198]
       方向取反→溢出处理→双编码器映射→single_cnt/multi_turns
```

### 1.3 ABZ 特有逻辑要点

| 逻辑 | 实现方式 |
|------|----------|
| **脉冲读取** | `TIM3->CNT` 硬件自动4倍频计数，软件只读 |
| **溢出处理** | ARR=3999，CNT在0~3999自动回绕，配合Z相修正；`EncoderDataProcess()`中方向取反也用`res - 1 - val`防止溢出 |
| **零位校准** | Z相首次触发记录`abz_z_first_ab_cnt`，后续每圈Z相重置CNT到该基准值 |
| **偏差检测** | 相邻Z相间CNT差值 > 5%分辨率 → 认为丢脉冲 → 错误计数+1 |
| **速度计算** | 由Simulink块 `motor_pos_sensor` 通过 enc_counts_now_p 差分得出 |

---

## 二、从增量式 Timer 计数切换到绝对式 SPI 读取的核心差异

### 2.1 数据源差异

| 对比维度 | ABZ (TIM3) | MT6835 (SPI3) |
|----------|------------|---------------|
| **数据类型** | 相对增量 | 21位绝对位置 (0~2^21-1) |
| **读取方式** | `TIM3->CNT` 直接读寄存器 | SPI DMA 发送命令帧→接收数据帧 |
| **分辨率** | 4000 P/R (4倍频) | 2097152 (2^21) P/R |
| **是否有Z相** | 有 (硬件触发电角度0位) | 无 (绝对位置无需Z相) |
| **溢出行为** | 硬件自动回绕(0~3999) | 21位满量程回绕(0→0) |
| **多圈信息** | 无 (需外部累加) | 无 (需外部累加，同增量式) |

### 2.2 变量/类型调整

| 项 | ABZ 当前 | MT6835 需要 | 变更说明 |
|----|----------|------------|----------|
| `a_single_res` | 4000 | 2097152 (2^21) 或降分辨率后值 | 在参数头文件的 `PMSM_MOTOR_ENC_LINE_ORG` 中配置 |
| `a_single_less_factor` | 1 | 由 `PMSM_MOTOR_ENC_LINE_P_N` 的 divisor 决定 | 例如 `/ 512u` → 4096 P/R |
| `a_single_raw` | `uint32_t` (0~3999) | `uint32_t` (0~2097151) | 类型不变，值域变大 |
| `abz_*` 字段 | 使用中 | **不使用**（保持原值/清零） | 结构体字段保留不动 |
| `tim_handle` | 指向 `&htim3` | **置 NULL**（不使用TIM） | 不删除字段，仅不赋值 |
| `elec_angle_bias_rad` | Z相对齐后偏移 | 绝对式零点 = 编码器0点 + 偏置 | 含义相同，但初始值不同 |
| `enc_line_p_n` | 4000 | 降分辨率后的值 (如4096) | 反映实际控制分辨率 |
| 溢出处理逻辑 | Z相基准值重置CNT | **不需要** (21位自然回绕) | `EncoderDataProcess()` 中通用溢出已处理 |

### 2.3 Z相归零 → 绝对式零点映射

ABZ的核心机制是 Z相归零：

```
Z相首次触发 → CNT基准值 → 每圈重置 → 确保单圈值在正确范围
```

MT6835使用绝对位置，这个机制**完全不需要**：

```
SPI读取 → 21位绝对位置(0~2^21-1) → 直接对应0°~360°机械角度
                               → 减去 elec_angle_bias_rad 得到电气角度
```

**电角度偏移量的计算变化**：

| | ABZ | MT6835 |
|----|-----|--------|
| 偏移含义 | Z相位置 → 电角度0点的差值 | 编码器0点 → 电角度0点的差值 |
| 获取方式 | 电角度辨识自动测量 | 同，电角度辨识自动测量 |
| 写入位置 | `kAxis.motor_pos_sensor_config.elec_angle_bias_rad` | 同，同一变量 |

---

## 三、原地重构方案

### 3.1 核心发现：项目已有完整 MT68XX 代码框架

`drv_encoder.c` 已经包含完整的 `MT68XX_Encoder_Init/Read/Process` 实现（第603-698行），`drv_encoder.h` 已定义 `ENCODER_TYPE_ABS_SPI_MT68XX 0x03`。

**这意味着不需要新增任何驱动代码。** 重构只需做配置切换。

### 3.2 方案：克隆模板头文件 + 条件编译切换

#### 修改清单（仅3处）

| 序号 | 文件 | 操作 | 说明 |
|------|------|------|------|
| 1 | `board_public/motor_parameter_mt6835_spi.h` | **新建** | 以 `motor_parameter_gim6010_spi.h` 为模板克隆，保持结构和前缀风格，填入 MT6835 + ACM80 电机的实际参数 |
| 2 | `embedded_project/.../Board/servo_system_cfg.h:8` | **修改** | `#include` 从 `motor_parameter_acm80_abz.h` 切换到 `motor_parameter_mt6835_spi.h` |
| 3 | 无需第三处 | — | 现有 `drv_encoder.c` 的条件编译和 MT68XX 驱动实现已经完整覆盖 |

#### 克隆模板对照（gim6010_spi → mt6835_spi）

| 参数段 | 源值 (gim6010_spi) | 目标值 (mt6835_spi) | 说明 |
|--------|-------------------|---------------------|------|
| `PMSM_J` | 5.00e-05f | **1.50e-04f** | 沿用 ACM80 惯量 |
| `PMSM_Lp2p` | 0.82e-03f | **0.31e-03f** | 沿用 ACM80 电感 |
| `PMSM_Rp2p` | 1.45f | **0.09f** | 沿用 ACM80 电阻 |
| `PMSM_RATED_CURRENT` | 3.8f | **3.0f** | 沿用 ACM80 额定电流 |
| `PMSM_PEAK_CURRENT` | 19.5f | **9.0f** | 沿用 ACM80 峰值电流 |
| `PMSM_PN` | 14.0f | **4.0f** | 沿用 ACM80 极对数 |
| `PMSM_SPEED_MAX_RPM` | 2500.0f | **4000.0f** | 沿用 ACM80 最大转速 |
| `PMSM_TORQUE_CONSTANT_MNM_A` | 1200.00f | **130.0f** | 沿用 ACM80 转矩常数 |
| `ENCODER1_TYPE_OPTION` | ENCODER_TYPE_ABS_SPI_MT68XX | **ENCODER_TYPE_ABS_SPI_MT68XX** | **完全相同，不变** |
| `ENCODER2_TYPE_OPTION` | ENCODER_TYPE_ABS_SPI_MT68XX | **ENCODER_TYPE_NONE** | ACM80仅电机端编码器 |
| `PMSM_MOTOR_ENC_LINE_ORG` | 2097152u | **2097152u** | MT6835 原生21位分辨率 |
| `PMSM_MOTOR_ENC_LINE_P_N` | ORG / 1u | **ORG / 1u** | 不降分辨率 |
| `PMSM_MOTOR_ENC_MULTI_LINE_P_N` | 0u | 0u | 无多圈（同ABZ） |
| `PMSM_MOTOR_ENC_DIR` | 0u | 0u | 不变 |
| `PMSM_LOAD_ENC_LINE_ORG` | 2097152u | **4000u** | 无负载编码器时保留默认值 |
| `PMSM_LOAD_ENC_LINE_P_N` | ORG / 1u | **ORG / 1u** | — |
| `GEAR_RATIO_*` | 8:1 | **1:1** | ACM80无减速器 |
| `CURRENT_CTL_CONFIG_*` | GIM6010参数 | **ACM80参数** | 沿用 ACM80 电流环参数 |
| `POS_SPEED_CTL_CONFIG_*` | GIM6010参数 | **ACM80参数** | 沿用 ACM80 位置速度环参数 |
| `SPEED_OBS_PLL_WN_HZ` | 1200.0f | **960.0f** | 沿用 ACM80 速度观测器带宽 |
| `MT6835_STATUS_DEF` / `MT6835_REG_DEF` | 已定义 | **保留不变** | 通用寄存器/状态定义 |
| 编码器校准参数 | 已定义 | **保留不变** | 通用校准参数模板 |

#### 克隆操作要点

1. **严格保留模板结构**：文件头注释格式、`#pragma` 分段格式（`// -----...-----`）、宏定义对齐缩进均与模板一致
2. **前缀风格不变**：所有宏保持 `PMSM_`、`CURRENT_CTL_CONFIG_`、`POS_SPEED_CTL_CONFIG_` 等前缀
3. **仅替换数值**：核心电机参数用 ACM80 的已知值填入，编码器参数（`ENCODER1_TYPE_OPTION`、分辨率）改为 MT6835 规格
4. **保留 `typedef enum` 寄存器定义**：`MT6835_STATUS_DEF` 和 `MT6835_REG_DEF` 从模板完整保留

### 3.3 为什么不需要修改的文件

以下文件**完全不需要动**：

- `motor_ctl_loop.c` — 只调用 `bsp_get_encoder_cnt()`，BSP层抽象了编码器类型差异
- `motor_ctl_sm.c` — `motor_pos_sensor()` Simulink块只接收 `enc_counts_now_p`，不关心来源
- `bsp_api.c` — `bsp_get_encoder_cnt()` 已通过 `get_encoder_cnt()` 桥接到驱动层
- `drv_encoder.c` — 已有完整的MT68XX实现（第603-698行），条件编译 `#if ENCODER1_TYPE_OPTION == ENCODER_TYPE_ABS_SPI_MT68XX` 自动选中
- `drv_encoder.h` — 已有 `ENCODER_TYPE_ABS_SPI_MT68XX 0x03`，**严禁新增任何宏定义**
- `board.h` — `ENCODER1_SPI_HANDLE = hspi3` 已配置，MT68XX使用的正是 `spi_handle`
- `simulink_code_gen/` — Simulink生成的 `motor_pos_sensor` 模块不感知底层编码器类型
- `app/` — 应用层完全不接触编码器直接数据

### 3.4 架构优势

当前项目的**高集成度参数配置架构**使得切换编码器变得极简：

```
         ┌────────────────────────────────────┐
         │  motor_parameter_mt6835_spi.h      │  ← 克隆自 gim6010_spi.h
         │  ENCODER1_TYPE_OPTION =            │     (只改参数值，不改结构/前缀)
         │    ENCODER_TYPE_ABS_SPI_MT68XX     │     复用已有宏 0x03
         │  PMSM_MOTOR_ENC_LINE_ORG = 2097152 │
         └────────────┬───────────────────────┘
                      │ 条件编译 (#if == ENCODER_TYPE_ABS_SPI_MT68XX)
         ┌────────────▼───────────────────────┐
         │  drv_encoder.c                     │
         │  MT68XX_Encoder_Init()             │  ← 无需修改，已存在
         │  MT68XX_Encoder_Data_Read()        │
         │  MT68XX_Encoder_Data_Process()     │
         │  → a_single_raw (21-bit absolute)  │
         └────────────┬───────────────────────┘
                      │ 统一接口
         ┌────────────▼───────────────────────┐
         │  EncoderDataProcess()              │
         │  → single_cnt / multi_turns        │  ← 统一输出
         └────────────┬───────────────────────┘
                      │
         ┌────────────▼───────────────────────┐
         │  get_encoder_cnt()                 │  ← BSP层统一API
         │  bsp_get_encoder_cnt()             │
         └────────────┬───────────────────────┘
                      │
         ┌────────────▼───────────────────────┐
         │  PosSpeedLoopCtrl()                │  ← 控制层无感知
         │  motor_pos_sensor()                │
         └────────────────────────────────────┘
```

### 3.5 关键注意事项

1. **SPI时序**：MT6835要求 CPOL=1, CPHA=1 (SPI_MODE3)，当前 `drv_encoder.c:617-618` MT68XX_Init 中被注释的 SPI 配置需确认 `board.h` 中 hspi3 初始化（`MX_SPI3_Init()`）已配置正确极性
2. **分辨率匹配**：MT6835原生21位分辨率(2097152)，`motor_pos_sensor_config.enc_line_p_n` 必须与 `PMSM_MOTOR_ENC_LINE_P_N` 一致
3. **Z相中断**：切换到MT6835后，TIM3的 Encoder Mode和IC中断应失能，但**不需要删代码**（条件编译会让ABZ初始化函数不被调用；若TIM3不再用于编码器，可在CubeMX中将TIM3配置为未使用，或保留不动由条件编译保证不启动）
4. **引脚复用**：MT6835使用SPI3(PC10/PC11/PC12 + PA4 NSS)，ABZ使用PA6/PA7/PE4，两组引脚不冲突
5. **CRC校验**：现有 MT68XX CRC8 使用多项式0x07（`drv_encoder.h:209` `MT68XX_CRC8_POLY`），与MT6835规格书一致

---

**总结**：当前架构已为此类切换做好充分准备——`drv_encoder.c` 采用 `init/read/process` 函数指针 + 条件编译模式，MT68XX 驱动代码已就绪。真正的修改量极小：**克隆一个参数头文件 + 改一行 `#include`** 即可完成切换。复用已有 `ENCODER_TYPE_ABS_SPI_MT68XX 0x03` 宏，不新增任何冗余定义。
