# STM32G474 伺服电机控制项目 — 分层架构分析

## 一、项目概述

本项目是一个基于 **STM32G474VET6** 的**伺服驱动器(Servo Hub)**，实现了完整的永磁同步电机(PMSM)伺服控制。关键特性：

- **MCU**: STM32G474VET6 (170MHz Cortex-M4, FPU, CORDIC)
- **PWM**: 20kHz 中心对齐模式，三相互补PWM+死区
- **电流环**: 20kHz (ADC注入中断触发)
- **位置/速度环**: 10kHz (软件中断触发)
- **非实时任务**: 1kHz
- **编码器**: 支持 SPI / UART / BiSS-C / ABZ / Tamagawa 多协议
- **通信**: CAN-FD / CANopen / EtherCAT / MAVLink
- **控制模式**: PP / PV / PT / CSP / CSV / CST / HM / MIT + 多种参数自整定

---

## 二、目录结构

```
servo_hub/
├── app/                              # 应用业务层
│   ├── app_scheduler.c/h             # 应用调度框架
│   ├── app_profile_position_mode.*    # PP 轮廓位置模式
│   ├── app_profile_velocity_mode.*    # PV 轮廓速度模式
│   ├── app_profile_torque_mode.*      # PT 轮廓转矩模式
│   ├── app_cyclic_sync_position_mode.* # CSP 同步位置模式
│   ├── app_cyclic_sync_velocity_mode.* # CSV 同步速度模式
│   ├── app_cyclic_sync_torque_mode.*   # CST 同步转矩模式
│   ├── app_homing_mode.*             # 回零模式
│   ├── app_mit_mode.*                # MIT模式
│   ├── app_trajectory.*              # 轨迹生成
│   ├── app_motion_precondition.*     # 运动前置条件
│   ├── app_status_check.*            # 状态巡检(22种错误检测)
│   ├── app_store_param.*             # 参数Flash存储
│   ├── app_data_type_define.h        # 应用数据结构
│   └── Identify/                     # 参数自整定
│       ├── app_id_dir_mode.*           # 方向辨识
│       ├── app_id_elec_angle_mode.*    # 电角度偏置辨识
│       ├── app_id_elec_mode.*          # 电气参数(Rs/Ld/Lq)辨识
│       ├── app_id_mec_mode.*           # 机械特性(惯量/摩擦)辨识
│       ├── app_id_pole_pairs_mode.*    # 极对数辨识
│       └── app_id_tq_fc_mode.*         # 转矩脉动+摩擦补偿辨识
│
├── motor_control/                    # 控制算法调度层
│   ├── motor_ctl_loop.c/h            # 中断级循环调度(CtrlLoop/PosSpeedLoop/1ms)
│   └── motor_ctl_sm.c/h              # 控制状态机 + 模式运行函数
│
├── simulink_code_gen/                # Simulink生成的控制算法模块
│   ├── servo_hub_example.h           # 统一数据结构(Axis/DW)
│   ├── current_ctl_loop_task.*       # dq轴PI电流控制 + 反Park + SVPWM
│   ├── pos_speed_ctl_pip.*           # P位置环 + IP速度环 + DOB扰动观测器
│   ├── motor_pos_sensor.*            # 电机端位置传感器
│   ├── load_pos_sensor.*             # 负载端位置传感器
│   ├── speed_obs_pll.*               # PLL速度观测器
│   ├── notch_filter.*                # 陷波滤波器(谐振抑制)
│   ├── input_shaping_ei.*            # 输入整形(末端振动抑制)
│   ├── protect_check.*               # 保护检测
│   ├── sim_plant.*                   # 虚拟电机模型(SIL仿真)
│   ├── elec_angle_id.*               # 电角度辨识算法
│   ├── direction_id.*                # 相序方向辨识算法
│   ├── pole_pairs_id.*               # 极对数辨识算法
│   ├── tq_fc_id.*                    # 转矩脉动/摩擦补偿
│   ├── mit_ctl.*                     # MIT控制器
│   ├── cs{p,v,t}_planning.*          # CiA402插值规划器
│   ├── pos_trajectory_planning.*     # S梯形位置规划
│   └── linear_trajectory_planning.*  # 线性规划
│
├── communication/                    # 通信交互层
│   ├── protocol/
│   │   ├── CANopen/                  # CanFestival CANopen(CiA301)协议栈
│   │   ├── CiA402/PDS_FSA/           # CiA402驱动状态机(DS402)
│   │   ├── EtherCAT_LAN925x/         # EtherCAT从站(LAN9252+SSC)
│   │   └── MAVLink/                  # 自定义MAVLink消息集
│   └── callback/
│       ├── canopen/                  # CANopen回调
│       ├── cia402_od/                # CiA402对象字典回调
│       ├── ethercat/                 # EtherCAT回调
│       └── mavlink/                  # MAVLink回调+软件示波器接口
│
├── board_public/                     # 驱动层抽象接口
│   ├── bsp_api.h                     # 统一BSP API
│   ├── system_manage/
│   │   └── system_init.c/h           # HalInit + 母线检测 + 自检 + 电流校准
│   ├── driver_parameter_hw*.h        # 硬件参数配置(ATK/Y01)
│   ├── motor_parameter*.h            # 电机参数(ACM80/GIM6010等)
│   └── flash_db/                     # FlashDB KV数据库
│
├── embedded_project/                 # 嵌入式硬件工程
│   ├── STM32G474VET6/
│   │   ├── Core/Src/main.c           # 入口 + 外设初始化(HAL)
│   │   ├── Core/Src/stm32g4xx_it.c   # 中断向量表
│   │   ├── Core/Src/stm32g4xx_hal_msp.c  # MSP初始化(含SPI3/DMA)
│   │   ├── Board/board.c/h           # 板级适配层(中断回调分发)
│   │   ├── Board/bsp_api.c           # BSP API实现(ADC/PWM/编码器)
│   │   ├── Board/drv_encoder.c       # 编码器驱动(MT68XX/KTM59XX等)
│   │   ├── Board/bsp_fdcan.c         # CAN-FD驱动
│   │   ├── Board/bsp_flash.c         # W25Q128 Flash驱动
│   │   ├── Board/drv_flash.c         # FlashDB接口封装
│   │   ├── Board/system_timer.c      # 系统定时器(代码耗时测量)
│   │   └── Board/EtherCAT/           # EtherCAT硬件适配
│   └── Y01/                          # 另一硬件平台(STM32H743)
│
├── database/                         # 数据库层(跨层共享)
│   ├── data_type_define.h            # 全局类型定义
│   └── data_param.h                  # 全局参数定义
│
├── common/                           # 公共工具层
│   ├── math_lib/                     # 数学库(含libdivide快速除法)
│   ├── ring_buff/                    # 环形缓冲区
│   ├── unit_conversion/              # Clark/Park变换 + 单位换算
│   └── software_scope/               # 软件示波器(在线/离线波形)
│
├── simulink_project/                 # Simulink模型工程
└── tools/                            # EDS生成/数据库工具
```

---

## 三、五层架构详解

### 3.1 硬件层 — MCU外设与物理接口

| 外设 | 用途 | 关键参数 |
|------|------|---------|
| **TIM1** | 三相中心对齐PWM + ADC触发 | ARR=4250, CC1/2/3=OCM=PWM2, TRGO=OC4REF |
| **TIM3** | ABZ增量编码器接口 | EncoderMode TI12, Period=3999 |
| **TIM6** | CANopen定时器 | 1kHz |
| **TIM7** | 1ms非实时任务 | Prescaler=169, ARR=999, 170MHz/170/1000=1kHz |
| **ADC1** | 母线电压(规则DMA) + U相电流(注入TIM1 TRGO) | 12bit, 注入由TIM1触发 |
| **ADC2** | 电机温度(规则DMA) + V相电流(注入TIM1 TRGO) | 注入由TIM1触发 |
| **ADC5** | MCU温度 + NTC温度 | 规则DMA连续转换 |
| **FDCAN1** | CAN-FD通信 | 帧格式FD BRS, 1Mbps |
| **SPI1** | Flash/驱动芯片(AF_SPI) | Full-Duplex Master, Mode0 |
| **SPI3** | 编码器1(MT6835/KTM59XX等) | **Mode3(CPOL=1,CPHA=1)**, 10.625MHz, **NSS=PA4(AF6)**, DMA |
| **SPI4** | 编码器2 | Mode3, DMA |
| **USART1** | 上位机MAVLink调试 | 921600bps + DMA + IDLE中断 |
| **USART3** | 双编码器UART(Tamagawa) | 2500000bps |
| **GPIO** | 限位开关、抱闸、LED、BKIN制动 | 自定义映射 |

#### 关键硬件参数计算

```
系统时钟:   HSE 25MHz → PLL ×85 ÷2 = 170MHz
TIM1 PWM:  170MHz / 4250 = 20kHz (周期50μs, 中心对齐)
TIM1 死区: 25个时钟周期 = 25/170MHz ≈ 147ns
SPI3速率:  170MHz / 16 = 10.625MHz (SCK周期≈94.1ns)
```

#### SPI3 引脚映射

| 引脚 | 功能 | 备选功能 |
|------|------|---------|
| **PA4** | **SPI3_NSS** (AF6) | SPI1_NSS(AF5) |
| **PC10** | SPI3_SCK (AF6) | — |
| **PC11** | SPI3_MISO (AF6) | — |
| **PC12** | SPI3_MOSI (AF6) | — |

> PA4是本项目一个关键的引脚复用点：`stm32g4xx_hal_msp.c` 中明确配置为 `GPIO_AF6_SPI3`，作为SPI3的硬件片选输出。

#### SPI1 引脚映射(Flash/驱动共用总线)

| 引脚 | 功能 |
|------|------|
| PB4 | SPI1_MISO |
| PB5 | SPI1_MOSI |
| PA5 | SPI1_SCK |
| — | **软件NSS**(GPIO控制: PB8=FLASH_CS, 未定义DRV_CS) |

---

### 3.2 驱动层 — 板级支持包(BSP)

通过 **`bsp_api.h`** 暴露统一接口，隔离上层与硬件寄存器操作。

| 模块 | 关键接口 | 实现文件 |
|------|---------|---------|
| **PWM控制** | `bsp_set_pwm_state()`, `bsp_set_phase_voltage()`, `bsp_get_pwm_state()` | bsp_api.c |
| **电流采样** | `bsp_get_phase_current()` — 读ADC注入结果JDR1→减校准偏置→乘ADC系数 | bsp_api.c |
| **电压输出** | `bsp_set_phase_voltage()` — 浮点电压→CCR定标→写TIM1 CCR1/2/3(含反向逻辑) | bsp_api.c |
| **母线监测** | `bsp_get_dc_bus_voltage()`, `bsp_get_dc_bus_current()` | bsp_api.c |
| **温度采样** | `bsp_get_mos_temperature()`, `bsp_get_mcu_temperature()`, `bsp_get_motor_temp()` | bsp_api.c |
| **编码器** | `bsp_get_encoder_cnt()`, `bsp_get_encoder_turns()`, `bsp_get_encoder_state()` | drv_encoder.c |
| **CAN-FD** | `bsp_set_can_id()`, `bsp_get_can_mg_counts()` | bsp_fdcan.c |
| **FlashDB** | `bsp_flashdb_init/read/write()` | drv_flash.c |
| **系统工具** | `bsp_set_timer_record_start/stop()` (代码执行时间测量) | system_timer.c |

#### 板级初始化流程 (`board.c` → `BspInit()`)

```
BspInit()
├── HAL_ADC_Start_DMA(ADC1, 母线电压)        // 启动母线电压DMA采集
├── 等待母线电压稳定                           // do-while轮询
├── HAL_ADC_Stop_DMA(ADC1)
├── HAL_ADCEx_Calibration_Start(ADC1/2/5)    // ADC偏移校准
├── HAL_ADC_Start_DMA(ADC1/2/5)              // 重启动DMA
├── DRV_GATE_ENABLE()                        // 使能H桥驱动
├── HAL_TIM_Base_Start_IT(TIM7)              // 启动1ms任务
├── PositionLoopInit()                       // 配置EXTI0为位置环软件中断
├── HAL_ADCEx_InjectedStart_IT(ADC1/2)       // 启动ADC注入中断(电流采样)
├── HAL_TIM_PWM_Start(TIM1, CH1~CH3+N)       // 启动PWM输出(初始占空比0)
├── bsp_set_pwm_state(PWM_DISABLE)
├── fdcan_app_init()                         // CAN初始化
├── HAL_UART_Receive_DMA(USART1)             // MAVLink DMA接收
└── __HAL_UART_ENABLE_IT(USART1, IDLE)       // 使能IDLE中断
```

---

### 3.3 控制算法层

#### 数据结构

由 Simulink 模型 `servo_hub_example` 生成，核心为两个大结构体：

**`Axis`** — 所有控制算法的输入(input)、配置(config)、输出(output)参数：

| 子模块 | 说明 |
|--------|------|
| `current_ctl_input/config/output` | 电流环PI控制 |
| `pos_speed_ctl_input/config/output` | P位置环 + IP速度环 |
| `motor_pos_sensor_input/config/output` | 电机端位置传感器 |
| `load_pos_sensor_input/config/output` | 负载端位置传感器 |
| `speed_obs_pll_input/config/output` | PLL速度观测器 |
| `notch_filter_input/config/internal` | 陷波滤波器 |
| `input_shaping_input/config/output` | 输入整形(振动抑制) |
| `motor_ctl_sm_input/config/output` | 控制状态机 |
| `pmsm_config` | 电机物理参数(Rs/Ld/Lq/J/PN/磁链) |
| `elec_id_sin_input/config/output` | 电气参数辨识 |
| `mec_id_input/config/output` | 机械特性辨识 |
| 其他辨识/规划器参数 | 各模式专属参数 |

**`AxisDw`** (即 `DW`) — 各算法模块的内部运行缓存(InstanceData)，每个模块独立 `rtdw`/`rtzce` 用于保持状态。

#### 控制算法模块清单(Simulink生成)

| 模块 | 功能 | 调用频率 | 调用链 |
|------|------|---------|-------|
| `current_ctl_loop_task` | dq轴PI + 解耦补偿 + 反Park变换 + SVPWM | 20kHz | `CurrentLoopCtrl()` |
| `pos_speed_ctl_pip` | P位置环 + IP速度环 + DOB扰动观测器 | 10kHz | `PosSpeedCtlLoopTask()` |
| `motor_pos_sensor` | 编码器读数→电角度/机械角度/累计位置 | 10kHz | `PosSpeedCtlLoopTask()` |
| `load_pos_sensor` | 负载端编码器处理 | 10kHz | `PosSpeedCtlLoopTask()` |
| `speed_obs_pll` | 基于PLL的转速观测(抗噪性强) | 10kHz | `PosSpeedCtlLoopTask()` |
| `notch_filter` | 多阶陷波滤波(机械谐振抑制) | 10kHz | `SpeedStep/PositionStep` |
| `input_shaping_ei` | 输入整形(前馈振动抑制 EI滤波器) | 10kHz | `PositionStep` |
| `protect_check` | 过压/欠压/过温/过速/位置超差 | 10kHz | `PosSpeedCtlLoopTask()` |
| `sim_plant` | 虚拟电机模型(硬件在环SIL) | 20kHz | `SimPlantStep()` |
| `elec_angle_id` | 电角度偏置搜索+辨识 | 10kHz | `ElecAngleIdStep()` |
| `direction_id` | UVW相序方向判定 | 10kHz | `DirectionIdStep()` |
| `pole_pairs_id` | 极对数自动辨识 | 10kHz | `PolePairsIdStep()` |
| `tq_fc_id` | 转矩脉动/摩擦补偿表 | 10kHz | `TqFcIdStep()` |

#### 控制模式定义

| 宏名 | 值 | 说明 |
|------|----|------|
| `MODE_TORQUE` | 1 | 直接转矩(q轴电流)控制 |
| `MODE_SPEED` | 2 | 速度闭环(IP速度环) |
| `MODE_POSITION` | 3 | 位置+速度闭环(P位置环+IP速度环) |
| `MODE_RECIPROCAL_MOTION` | 4 | 往复运动(自动S曲线规划) |
| `MODE_REFERENCE_SIGNAL` | 5 | 参考信号(正弦/方波扫频激励) |
| `MODE_MIT` | 6 | MIT模式(位置-速度PD+前馈转矩) |
| `MODE_CSP` | 8 | 循环同步位置(CiA402插值) |
| `MODE_CSV` | 9 | 循环同步速度 |
| `MODE_CST` | 10 | 循环同步转矩 |
| `MODE_ELECTRIC_ID` | -1 | Rs/Ld/Lq电气参数辨识 |
| `MODE_DIRECTION_ID` | -3 | UVW相序方向辨识 |
| `MODE_ELEC_ANGLE_ID` | -4 | 电角度偏置辨识 |
| `MODE_MECHANICAL_ID` | -5 | 机械特性(惯量/阻尼)辨识 |
| `MODE_TQ_FC_ID` | -6 | 转矩脉动+摩擦补偿辨识 |
| `MODE_VOLTAGE` | 127 | 电压直接开环控制 |

#### 控制状态机

```
                      ┌──────────────────────┐
                      │     DISABLE (0)       │ ◄──── 上电默认
                      └──────┬───────────────┘
                             │ motor_enable: 0→1 (上升沿)
                      ┌──────▼───────────────┐
                      │     ENABLE (1)        │
                      │  ├─ ModeRun()         │
                      │  ├─ 各模式控制运算     │
                      │  └─ PWM使能输出        │
                      └──────┬───────────────┘
                    ┌─────────┼────────────┐
                    │ motor   │  error != 0│
                    │_enable │             │
                    │ = 0    │             │
              ┌─────▼────┐ ┌▼─────────────▼──┐
              │ DISABLE  │ │   ERROR (-1)    │
              │ (重新等待)│ │   错误输出失能   │
              └──────────┘ └───────┬─────────┘
                                   │ motor_enable: 0→3 (清错)
                                   └──→ DISABLE
```

---

### 3.4 通信交互层

| 协议 | 用途 | 实现 | 调用方式 |
|------|------|------|---------|
| **CANopen** (CiA301) | 工业总线控制 | CanFestival协议栈 + SlaveOD | TIM6 1kHz调度 + PDO/SDO回调 |
| **EtherCAT** | 高速工业以太网 | SSC生成+LAN9252 | SYNC0/SYNC1中断 + 硬件中断 |
| **MAVLink** | 调试/参数配置 | 自定义消息集 | USART1 IDLE中断 + DMA双缓冲 |
| **CiA402** (DS402) | 驱动配置文件 | PDS_FSA状态机 | 位置环中间接调用 |

**CiA402驱动配置** (`communication/protocol/CiA402/PDS_FSA/`)：
- `cia402_fsm.c` — CiA402标准状态机: 初始化→待机→使能→运行
- `cia402_statusword.c` — 状态字解析(bit0~bit15标准定义)
- `cia402_error_code.c` — CiA402标准错误码
- `Cia402_ObjectDictionary_Callback/Variable` — 对象字典映射

---

### 3.5 应用业务层

#### 应用调度器 (`app_scheduler.c`) — 表驱动架构

每个应用模式实现统一接口：

```c
typedef struct {
    APP_NAMES name;
    AppResult (*init)();    // 初始化
    AppResult (*start)();   // 启动
    AppResult (*run)();     // 周期运行
    AppResult (*stop)();    // 停止
    AppType type;           // PDS(互斥) / NORMOL(可并发)
} AppTable;
```

注册表：

| 模式 | Init | Start | Run | Stop | 类型 |
|------|------|-------|-----|------|------|
| PP | `PpModeInit` | `PpModeStart` | `PpModeRun` | `PpModeStop` | PDS |
| PV | `PvModeInit` | `PvModeStart` | `PvModeRun` | `PvModeStop` | PDS |
| PT | `PtModeInit` | `PtModeStart` | `PtModeRun` | `PtModeStop` | PDS |
| MIT | `MitModeInit` | `MitModeStart` | `MitModeRun` | `MitModeStop` | PDS |
| HM | `HomingModeInit` | `HomingModeStart` | `HomingModeRun` | `HomingModeStop` | PDS |
| CSP | `CspModeInit` | `CspModeStart` | `CspModeRun` | `CspModeStop` | PDS |
| CSV | `CsvModeInit` | `CsvModeStart` | `CsvModeRun` | `CsvModeStop` | PDS |
| CST | `CstModeInit` | `CstModeStart` | `CstModeRun` | `CstModeStop` | PDS |
| DIR_ID | `IdDirModeInit` | `IdDirModeStart` | `IdDirModeRun` | `IdDirModeStop` | PDS |
| ... | ... | ... | ... | ... | PDS |

**调度规则**：`APP_TYPE_PDS`类型一次只能运行一个(互斥)，`APP_TYPE_NORMOL`可并发运行。

#### 状态巡检 (`app_status_check.c`)

22种错误检测函数注册到 `CheckTable[]`：

| 分组 | 检测项 |
|------|--------|
| **快速检测** (位置环执行) | 峰值过流、过压、欠压、驱动器过温/欠温、超速、位置超差、编码器错误 |
| **慢速检测** (1ms执行) | 过载积分(I²t热量)、CAN总线离线、电机/MCU温度、外部禁止输入 |

- 检测到错误→立即失能PWM→记录错误到Flash
- 状态机支持: `0→3` 控制字切换清错

---

## 四、典型控制周期详解

### 4.1 三级中断时序

```
                     时间轴 (1个完整PWM周期 = 50μs)
                         │
     TIM1计数器     ──────┼──────┬──────┬──────┬──────┬──────┬──
     (中心对齐)    Up     │  Down │  Up  │ Down │  Up  │ Down │
                         │       │      │      │      │      │
     PWM输出             ╲_______/╲_____/╲____/╲_____/╲____/╱
                         │       │      │      │      │
     ADC注入采样  ←←←←←←┘       │      │      │      │
     (TIM1 TRGO)               │      │      │      │
                         ┌─────▼──┐ ┌──▼───┐ ┌──▼───┐
     ADC注入完成中断      │ 电流环 │ │电流环│ │电流环│  ...  20kHz
     CurrentLoopCtrl()   │   #1   │ │  #2  │ │  #3  │
                         └──┬──┬──┘ └──┬───┘ └──┬───┘
                            │  │       │        │
              分频控制      │  0→SWI  │  1→跳过 │  0→SWI
              触发位置环    │         │        │
                         ┌──▼─────┐ ┌────────┐ ┌──▼─────┐
     EXTI0 软中断        │ 位置环 │ │        │ │ 位置环 │  ...  10kHz
     PosSpeedLoopCtrl()  │   #1   │ │   ...  │ │   #2   │
                         └────────┘ └────────┘ └────────┘
                         │                    │
                         └── TIM7 (1kHz) ─────┘
                          UnrealTimeBase1ms()
```

### 4.2 电流环执行流程 (20kHz)

```
CurrentLoopCtrl()                          ← ADC注入完成中断
├── bsp_get_phase_current(iabc_now_A)      ← 读ADC1/2 JDR1寄存器
│   ├── 读取U相电流: ADC1_JDR1 - drift[0] → × K_u
│   ├── 读取V相电流: ADC2_JDR1 - drift[1] → × K_v
│   └── W相电流计算: = -(Iu + Iv)          ← 三相平衡
│
├── CurrentCtlLoopTask(&kAxis, &kAxisDw)   ← Simulink生成
│   └── current_ctl_loop_task()            ← dq电流PI控制
│       ├── Clark变换: Iabc → Iαβ
│       ├── Park变换:  Iαβ → Idq (用电角度)
│       ├── d轴PI: Vd* = Kpd×(Id*-Id) + Ki_d×∫(Id*-Id)dt - ωLqIq
│       ├── q轴PI: Vq* = Kpq×(Iq*-Iq) + Ki_q×∫(Iq*-Iq)dt + ωLdId + ωψf
│       ├── 反Park:  Vdq → Vαβ
│       └── SVPWM:   Vαβ → 占空比Ta/Tb/Tc      ← 7段式SVPWM
│
└── bsp_set_phase_voltage(uabc_tar_comp_V) ← 电压→CCR→TIM1
    └── CCR = V × (ARR/Vdc) + ARR/2        ← 含母线电压归一化
```

### 4.3 位置速度环执行流程 (10kHz)

```
PosSpeedLoopCtrl()                         ← EXTI0软件中断
│
├── [1] 读取编码器位置
│   ├── kAxis.motor_pos_sensor_input.enc_counts_now_p = bsp_get_encoder_cnt(MOTOR)
│   └── kAxis.load_pos_sensor_input.enc_counts_now_p  = bsp_get_encoder_cnt(LOAD)
│
├── [2] 应用层任务(当内部控制权)
│   ├── AppStatusCheck()                   ← DI IO状态更新
│   ├── AppStatusScanFast()                ← 快速错误检测(22项)
│   ├── AppMotionPreConditionRun()         ← 运动前置条件
│   ├── PDS_FSA_Run()                      ← CiA402状态机
│   └── AppRun(hw_ready_state)             ← 调度当前业务模式
│
├── [3] PosSpeedCtlLoopTask(&kAxis, &kAxisDw)
│   ├── motor_pos_sensor()                 ← 编码器→电角度/机械角/累计位置
│   ├── load_pos_sensor()                  ← 负载端编码
│   ├── speed_obs_pll()                    ← PLL速度观测(位置差分+锁相环滤波)
│   ├── protect_check()                    ← 过压/欠压/过温/过速/位置超差
│   ├── 状态机切换(使能/失能/错误)
│   └── ModeRun() → [各模式]               ← 根据 motor_ctl_sm_config.mode 分发
│
├── [4] PWM使能/失能控制
│
├── [5] 更新硬件准备状态
│
└── [6] AppParamSyncUser() + ScopeIsrHandle()  ← 参数同步 + 波形采样
```

### 4.4 位置模式(PP)完整数据流

```
位置指令(pos_tar_p)         ← 来自应用层(上位机或轨迹规划)
    │
    ▼
input_shaping_ei()          ← 输入整形(EI滤波器, 抑制末端残余振动)
    │  pos_cmd_shaping_p
    ▼
pos_speed_ctl_pip()         ← P位置环 (Kp_p) 输出速度目标
    │                               │
    │  speed_tar_rad_s       ← IP速度环 (Kp_s + Ki_s/s) + DOB扰动观测器
    │                               │
    │  iq_tar_A              ← 速度环输出 = q轴电流指令
    ▼
TqFcComStep()               ← 转矩脉动补偿(查表) + 摩擦补偿(符号函数)
    │
    ▼
CommandCurrentFilter()      ← 陷波滤波(notch_filter, 谐振抑制)
    │  iq_tar_filter_A
    ▼
────── 写入电流环输入 ──────
current_ctl_input.idq_tar_A[0] = 0.0    ← d轴电流指令(Id=0控制)
current_ctl_input.idq_tar_A[1] = iq     ← q轴电流指令
current_ctl_input.elec_theta_rad        ← 当前电角度
current_ctl_input.elec_angle_speed_rad_s ← 当前电角速度(用于解耦)
    │
    ▼
电流环中断(20kHz) → CurrentCtlLoopTask()
    │
    ▼
current_ctl_loop_task()     ← dqPI → 反Park → SVPWM
    │
    ▼
bsp_set_phase_voltage()     ← CCR映射 → TIM1 PWM输出
    │
    ▼
三相逆变器 → 电机旋转
```

### 4.5 1ms非实时任务

```
UnrealTimeBase1ms()                       ← TIM7定时器中断(1kHz)
├── 母线电压采样(一阶IIR低通滤波)
├── 驱动器温度采样(滤波)
├── MCU温度采样(滤波)
├── 电机温度采样(滤波)
├── 母线电流读取
├── AppStatusScanSlow()                   ← 过载I²t积分 + CAN掉线检测
├── AppLedStateUpdata1ms()                ← LED状态更新
├── AppStoreUpdata1ms()                   ← Flash延迟写入
└── motor_ctl_test()                      ← 测试模式(可选)
```

---

## 五、关键时序参数汇总

| 参数 | 值 | 计算方式 |
|------|-----|---------|
| 系统时钟 | **170MHz** | HSE 25MHz × PLL85 / 2 |
| PWM频率 | **20kHz** | 170MHz / 4250 (中心对齐) |
| PWM死区 | **147ns** | 25个时钟周期 |
| ADC采样率(注入) | **20kHz** | 与PWM同步，中心触发 |
| 电流环 | **20kHz** (50μs) | ADC注入完成中断 |
| 位置/速度环 | **10kHz** (100μs) | 电流环2分频+软件中断 |
| 1ms任务 | **1kHz** (1ms) | TIM7定时器 |
| SPI3速率 | **10.625MHz** | 170MHz / 16 |
| USART1(MAVLink) | **921600bps** | — |
| USART3(编码器) | **2500000bps** | — |
| FDCAN | **1Mbps** | — |
