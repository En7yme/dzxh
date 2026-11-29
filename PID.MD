# 基于 STM32F103 的直流电机转速闭环（PID）设计说明

> 平台：STM32F103C8T6（STM32_KIT 学习板） + TB6612FNG + 12V / 减速比 1:30 / 11PPR 霍尔编码器电机
> 外设：0.96" OLED（CH1116，I²C）、2 个独立按键、EC11 旋转编码器（仅用按键）

---

## 1. 设计目标

| 编号 | 目标 | 实现方式 |
|---|---|---|
| G1 | PWM 驱动直流电机，代码可改转速 | TIM4_CH3 输出 20kHz PWM，占空比 0~1000‰ 可调 |
| G2 | 实体按键改变设定转速 | KEY1/KEY2 外部中断，±10%（手动）/ ±0.5 rps（闭环） |
| G3 | 屏幕显示设定转速（百分比） | OLED 第一页 + 进度条 |
| G4 | 简单菜单，按键切换模式 | EC11 按键切 3 页：手动 / 监视 / PID |
| G5 | 实时显示电机实际转速（rps） | TIM2 编码器接口 + 滑动窗口测速 |
| G6 | 单级 PID 闭环，响应 < 1 s | 100Hz 速度环，位置式 PID |
| G7 | 同屏显示占空比 / 设定 rps / 当前 rps | OLED 第三页 |

---

## 2. 系统总体结构

```
┌────────────────────────── 应用层（主循环，~10Hz） ──────────────────────────┐
│  UI_Show()  三页菜单渲染          Key_GetDelta()  按键事件      Page_Enter() │
│  ├ PAGE_SET  手动占空比            （EXTI 只做计数）              （模式切换） │
│  ├ PAGE_MON  只监视                                                          │
│  └ PAGE_PID  PID 闭环                                                        │
└───────────────────────────────────┬─────────────────────────────────────────┘
                                    │ g_mode / g_target / g_duty（单向写入）
┌───────────────────────────────────▼──── 控制层（TIM3 中断，100Hz） ─────────┐
│  编码器增量 → 50ms 滑动窗口 → rps ──► PID_Calc() ──► g_out(0~1000)          │
└───────────────────────────────────┬─────────────────────────────────────────┘
                                    │
┌───────────────────────────────────▼──── 驱动层 ─────────────────────────────┐
│  TIM2 编码器接口（PA0/PA1）      TIM4_CH3 PWM（PB8）      I²C1 OLED（PB6/PB7）│
│  TB6612FNG：AIN1/AIN2 定方向，PWMA 调速，STBY 使能                          │
└─────────────────────────────────────────────────────────────────────────────┘
```

**信号闭环**：

```
设定 rps ──► 误差 e ──► PID ──► 占空比 ──► 电机 ──► 编码器计数 ──► 实测 rps
              ▲                                                      │
              └──────────────────── 反馈 ─────────────────────────────┘
```

---

## 3. 硬件资源分配

| 功能 | 引脚 | 外设/模式 | 说明 |
|---|---|---|---|
| PWMA | **PB8** | TIM4_CH3，AF 推挽 | 20kHz，3600 级分辨率 |
| AIN1 | **PB1** | GPIO 推挽输出 | 方向 |
| AIN2 | **PA12** | GPIO 推挽输出 | 方向（PB2 为 BOOT1，被跳线钳制，不可用） |
| STBY | **PB3** | GPIO 推挽输出 | 高电平使能（JTDO，已 `SWJ_NOJTAG` 释放） |
| ENC_A | **PA0** | TIM2_CH1，编码器模式 TI12 | 4 倍频计数 |
| ENC_B | **PA1** | TIM2_CH2，编码器模式 TI12 | |
| OLED SCL/SDA | PB6/PB7 | I²C1，400kHz | 地址 0x7A，板上已焊死 |
| KEY1 / KEY2 | PB12 / PB13 | EXTI 下降沿 + 内部上拉 | PB13 无外部上拉，必须开内部上拉 |
| EC11 按键 | PB15 | EXTI 下降沿 + 内部上拉 | 仅用按键，旋转未使用 |

**电源**：TB6612 的 VM 由外部 12V 供电，VCC 取学习板 3.3V，三者共地。

**定时器分工**（互不冲突）：

| 定时器 | 用途 | 参数 |
|---|---|---|
| TIM2 | 编码器接口 | PSC=0，ARR=65535，TI12 四倍频 |
| TIM3 | 控制时基 | PSC=71，ARR=999 → **1kHz** |
| TIM4 | PWM | PSC=0，ARR=3599 → **20kHz / 3600 级** |

---

## 4. 测速设计

### 4.1 分辨率换算

```
编码器基础脉冲      11 PPR（电机轴）
正交四倍频          ×4
减速比              ×30
────────────────────────────────
输出轴一圈          CPR = 11 × 4 × 30 = 1320 counts
```

```
rps = ΔN / (CPR × Δt)
```

### 4.2 采样策略

| 环节 | 频率 | 做法 |
|---|---|---|
| 读取计数 | 1 kHz | 每次读 `TIM2->CNT`，与上次差值累加进 `acc` |
| 窗口结算 | 100 Hz | 每 10 次（10ms）把 `acc` 推入环形缓冲 |
| 滑动平均 | 100 Hz | 取最近 5 个样本（50ms 窗口）求和后换算 |

```c
idx = (idx + 1) % SPD_WIN;   /* SPD_WIN = 5 */
buf[idx] = acc;  acc = 0;
for (i = 0; i < SPD_WIN; i++) sum += buf[i];
g_speed = (float)sum / (ENC_CPR * (CTRL_DT * SPD_WIN));
```

### 4.3 量化误差分析（为什么用 50ms 窗口）

| 窗口 | 1 个计数对应的速度 | 说明 |
|---|---|---|
| 10 ms | 0.0758 rps | 抖动 ±0.08，PID 会在这级台阶上来回跳 |
| 50 ms | **0.0152 rps** | 分辨率细 5 倍，代价是 25ms 平均延迟 |

50ms 窗口在 1s 响应要求下完全可接受；10ms 的量化台阶会直接变成输出抖动。

### 4.4 两个工程细节

1. **16 位计数器回绕**：`TIM2->CNT` 会在 65535→0 回绕，用
   `int16_t d = (int16_t)(cnt - last)` 做差，回绕与方向都能正确处理。
2. **方向**：计数为负即反转；`g_speed` 保留符号，PID 只用幅值（当前单向运行）。

---

## 5. 电机驱动设计

### 5.1 PWM 频率与分辨率

| 参数 | 取值 | 理由 |
|---|---|---|
| 频率 | 20 kHz | 高于人耳听觉上限，电机无啸叫 |
| 计数级数 | 3600（PSC=0，ARR=3599） | 占空比步进 **0.028%**；若用 ARR=49 则步进 2%，会造成 ±0.1 rps 的极限环 |

```c
/* permille: 0~1000 ↔ 0~100.0% */
__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3,
                      (uint32_t)permille * (htim4.Init.Period + 1) / 1000);
```

映射与 ARR 解耦：改 PWM 分辨率不需要改 PID 或 UI 代码。

### 5.2 方向控制

| AIN1 | AIN2 | 电机 |
|---|---|---|
| 1 | 0 | 正转 |
| 0 | 1 | 反转 |
| 0 | 0 | 滑行停止（coast） |
| 1 | 1 | 刹车（short brake） |

本项目单向运行（`Motor_SetDir(+1)`），速度由 PWMA 占空比决定。

---

## 6. PID 控制器设计

### 6.1 位置式 PID

```
u(k) = Kp·e(k) + Ki·Σ[e(j)·Δt] + Kd·(y(k) − y(k−1))/Δt
e(k) = r(k) − y(k)        r：设定 rps    y：实测 rps
```

**为什么选位置式而不是增量式**：

- 输出本身就是占空比，便于**直接限幅**（0~1000‰）；
- 便于实现**无扰切换**（只需把积分项预置成当前输出）；
- 增量式虽然天然抗饱和，但输出是累加结果，切模式时不好接续。

### 6.2 三项的物理作用（本项目的取值）

| 项 | 参数 | 作用 | 本项目取值 |
|---|---|---|---|
| P | `Kp = 120` | 误差 1 rps → 输出 120‰，决定“反应快慢” | 主导响应速度 |
| I | `Ki = 600` | 误差 1 rps 持续 1s → 贡献 600‰，消除静差 | 消除稳态误差 |
| D | `Kd = 0` | 抑制超调，但对测速噪声敏感 | 关闭（量化噪声大） |

### 6.3 抗积分饱和（重点）

饱和场景：设定值远高于电机能力，或堵转时输出长期顶在 100%，积分会一直累积；等误差反向时积分“卸不下来”，造成大幅超调和迟滞。

**双保险**：

1. **条件积分**：输出已饱和且误差还在往饱和方向推时，停止积分；

```c
if (!((p->out >= p->out_max && p->err > 0.0f) ||
      (p->out <= p->out_min && p->err < 0.0f))) {
    p->integral += p->err * dt;
}
```

2. **积分限幅**：`i_max = out_max / Ki`，保证积分项的最大贡献恰好是满输出：

```
Ki · i_max = out_max   ⟹   i_max = 1000 / 600 ≈ 1.667 (rps·s)
```

### 6.4 微分项对“测量值”求导

标准形式对误差求导，设定值阶跃时 `de/dt` 会出现尖峰，输出瞬间猛冲（derivative kick）。改为对测量值求导：

```c
d = (fdb - p->fdb_last) / dt;
p->out -= p->kd * d;
```

设定值怎么跳都不影响微分项。首次调用时用 `inited` 标志把 `fdb_last` 初始化为当前测量值，避免第一次计算出巨大导数。

### 6.5 积分死区

测速分辨率为 0.0152 rps，误差在 ±0.05 rps 内已属量化噪声。若继续积分，输出会在台阶上反复横跳，表现为 `ACT` 与 `OUT` 持续抖动。

```c
#define PID_DB 0.05f
if (fabsf(p->err) > PID_DB) { /* 才积分 */ }
```

死区远小于任务要求的精度（0.05/5.5 ≈ 0.9%），但能显著压住抖动。

### 6.6 无扰切换（重点）

从手动模式切入 PID 时，若直接 `PID_Reset`，误差≈0 → 输出 0 → **电机瞬间停转**，再慢慢爬回。解决方法是预置积分项，使切换瞬间 PID 输出等于当前占空比：

```
切换时令 r = 当前转速 ⟹ e ≈ 0
要求：Ki · I = out   ⟹   I = out / Ki
```

```c
void PID_Preset(PID_t *p, float out)
{
    p->integral = (p->ki > 0.001f) ? (out / p->ki) : 0.0f;
    p->out      = out;
    p->inited   = 0;      /* 重新抓 fdb_last，避免微分冲击 */
}
```

反向切换（PID → 手动）则由 `Page_Enter` 把 `g_duty` 设为当前输出，同样无跳变。

### 6.7 输出限幅

最终输出钳在 `[0, 1000]`，并四舍五入后交给 `Motor_WriteDuty`：

```c
Motor_WriteDuty((uint16_t)(g_out + 0.5f));
```

---

## 7. 控制流程与时序

### 7.1 上电后的完整流程

```
① HAL_Init / SystemClock_Config        → 72MHz（HSE 8MHz × 9）
② MX_GPIO_Init / TIM4 / TIM2 / TIM3 / I2C1
③ HAL_Delay(50) → OLED_Init()          → 屏点亮并清屏
④ Motor_Init()：PWM 启动、AIN 清零、STBY 拉高
⑤ Motor_SetDir(+1)
⑥ PID_Init(&g_pid, 120, 600, 0, 0, 1000)
⑦ HAL_TIM_Encoder_Start(&htim2, ALL)   → 编码器开始计数
⑧ HAL_TIM_Base_Start_IT(&htim3)        → 1kHz 时基开始
⑨ 进入主循环
```

### 7.2 三层时序

| 层 | 触发源 | 周期 | 职责 |
|---|---|---|---|
| 控制层 | TIM3 更新中断 | 1ms 计数 / 10ms 结算 | 测速、PID、写 PWM |
| 应用层 | 主循环 | 10ms 轮询 / 100ms 刷屏 | 按键处理、页面渲染 |
| 事件层 | EXTI（KEY1/2、EC11） | 异步 | 只置标志/计数，不做业务 |

**为什么不在中断里刷屏**：OLED 一帧 1KB ≈ 25ms（400kHz I²C），若放进 1kHz 中断会直接堵死控制环。UI 固定在主循环里以 10Hz 刷新。

### 7.3 并发与共享变量

| 变量 | 写入方 | 读取方 | 保护手段 |
|---|---|---|---|
| `g_speed` | TIM3 中断 | 主循环、PID | `volatile float`，Cortex-M3 上 32 位对齐写为原子 |
| `g_out` | TIM3 中断 | 主循环 | 同上 |
| `g_target` | 主循环 | TIM3 中断 | 同上（单向写、单向读，无竞争） |
| `g_mode` | 主循环 | TIM3 中断 | 同上 |
| `g_key_step` | EXTI | 主循环 | `volatile int8_t`，单字节读写原子 |

### 7.4 主循环伪代码

```c
while (1) {
    if (HAL_GetTick() - t_ui >= 100) { t_ui = HAL_GetTick(); UI_Show(); }

    if (g_btn_flag) { g_btn_flag = 0; Page_Enter((g_page + 1) % PAGE_NUM); }

    step = Key_GetDelta();
    if (step) {
        if (g_page == PAGE_SET)  { g_duty   ±= 10%，限幅 0~100 }
        else if (g_page == PAGE_PID) { g_target ±= 0.5 rps，限幅 0~5.5 }
    }
    HAL_Delay(10);
}
```

### 7.5 中断服务程序

```c
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)   /* TIM3, 1kHz */
{
    cnt = __HAL_TIM_GET_COUNTER(&htim2);
    acc += (int16_t)(cnt - last_cnt);
    last_cnt = cnt;

    if (++div < 10) return;      /* 10ms → 100Hz */
    div = 0;

    /* 50ms 滑动平均测速 */
    ...

    if (g_mode == MODE_PID) g_out = PID_Calc(&g_pid, g_target, g_speed, 0.01f);
    else                    g_out = (float)g_duty * 10.0f;

    Motor_WriteDuty((uint16_t)(g_out + 0.5f));
}
```

---

## 8. 人机界面

| 页 | 标题 | 内容 | 按键行为 | 进入动作 |
|---|---|---|---|---|
| 1 | SET DUTY | 设定占空比 + 进度条 + 实际 rps | ±10% 占空比 | `g_mode = MANUAL`，`g_duty = g_out/10`（无扰） |
| 2 | SPEED | 24×12 大字号转速 + 占空比 | 无（事件被取走丢弃） | 保持当前模式 |
| 3 | PID RUN | SET / ACT / DUTY 三行 | ±0.5 rps 设定值 | `g_target = g_speed`，`PID_Preset`，`g_mode = PID` |

**设计要点**：

- 切页统一走 `Page_Enter()`，禁止直接改 `g_page`，否则模式标志与显示不一致；
- 非活动页的按键事件必须“取走丢弃”，否则会累积，切回时一次性跳变；
- 右上角固定显示页码 `n/3`。

---

## 9. 参数整定方法

### 9.1 步骤

| 步骤 | 设置 | 操作 | 判据 |
|---|---|---|---|
| 1 | `Ki=0, Kd=0` | Kp 从 50 起，每次 +50 | 找到阶跃时等幅振荡的临界 Kp，取一半 |
| 2 | `Kd=0`，加 Ki | 从 200 起，每次 +200 | 静差在 0.5s 内消除，超调 < 10% |
| 3 | 加 Kd | 一般保持 0；超调 > 20% 才给 5~20 | 抑制超调，但会放大噪声 |

### 9.2 本机最终参数

```c
#define PID_KP   120.0f
#define PID_KI   600.0f
#define PID_KD   0.0f
#define PID_DB   0.05f      /* 积分死区，rps */
```

### 9.3 现象 → 原因对照

| 现象 | 原因 | 处理 |
|---|---|---|
| 稳态值总比设定低一截，且 OUT 顶在 100% | 电机能力不足 / 供电跌落 / 设定超过 5.5 rps | 降低设定或提高供电，不是 PID 问题 |
| ACT 持续小幅跳动 | 测速或 PWM 量化台阶 | 加大测速窗口、提高 PWM 分辨率 |
| 阶跃后大幅超调再回落 | 积分过强 / 无抗饱和 | 降 Ki，检查 `i_max` |
| 进入 PID 页转速骤降 | 未做无扰切换 | 用 `PID_Preset` |
| 低速（<0.5 rps）原地抖 | 静摩擦死区 | 正常现象，演示避免过低设定 |
| 输出方向反、越调越快 | 编码器方向与电机方向相反 | A/B 对调，或转速取负 |

---

## 10. 实测性能

| 指标 | 数值 | 备注 |
|---|---|---|
| 稳态误差 | ≤ 0.01 rps（约 0.18%） | 已小于测速分辨率 0.0152 rps |
| 抖动幅度 | ±0.05 rps | 受量化限制，属硬件极限 |
| 阶跃响应（2.5 → 4.5 rps） | 0.4 ~ 0.8 s | 满足 < 1 s 要求 |
| 调速范围 | 0 ~ 5.5 rps（0 ~ 333 rpm） | 12V 空载 |

---

## 11. 关键设计取舍

| 取舍 | 选择 | 理由 |
|---|---|---|
| 控制环频率 | 100Hz（而非 1kHz） | 电机机械时间常数 ~100ms 量级，100Hz 足够；1kHz 会放大量化噪声 |
| 测速窗口 | 50ms 滑动平均 | 与 100Hz 控制同频更新，量化误差降 5 倍，延迟仅 25ms |
| 单级 vs 串级 | 单级 | 任务只要求转速环；串级（电流环）需要电流采样，硬件不具备 |
| 位置式 vs 增量式 | 位置式 | 便于限幅与无扰切换，调试直观 |
| 浮点运算 | 允许（软浮点） | 100Hz × 十余次浮点运算，CPU 占用 < 5% |
| UI 刷新 | 10Hz | 一帧 25ms，20Hz 会占掉一半主循环时间 |

---

## 12. 故障排查

| 现象 | 排查顺序 |
|---|---|
| 电机不转 | STBY 是否高 → VM 是否有 12V → AIN1/AIN2 电平 → PWMA 是否有波形 |
| 只有一个方向 | AIN2 接线（PB2/BOOT1 的坑）→ PA12 是否配置为输出 |
| 屏幕黑屏 | I²C1 是否初始化 → `HAL_Delay(20)` → 地址 0x7A |
| 转速一直 0 | `HAL_TIM_Encoder_Start` 是否执行 → 编码器 Vcc 3.3V → A/B 是否接 PA0/PA1 |
| 转速是实际的 4 倍/1/4 | 编码器模式 TI1 与 TI12 不匹配，或 `ENC_CPR` 写错 |
| PID 页不动 | `Page_Enter` 是否被调用 → `g_mode` 是否真的变成 PID |
| 编译报 `expected declaration at end of input` | 某处少了一个 `}`（通常是 main 或 while 的闭合） |

---

## 13. 可扩展方向

1. **前馈补偿**：`out = Kff·set + PID`，`Kff ≈ 180‰/rps`，可进一步压缩阶跃响应与静差；
2. **在线调参页**：EC11 旋钮（PA8/PA9，TIM1 编码器模式）现场改 Kp/Ki/Kd；
3. **双向运行**：`out_min = -1000`，由输出符号决定 AIN1/AIN2；
4. **堵转/超速保护**：占空比 100% 且转速 < 阈值持续 200ms 则停机报警；
5. **串级 PID**：增加电流采样后做电流内环 + 转速外环。

---

## 14. 文件与常量清单

| 文件 | 职责 |
|---|---|
| `Core/Src/main.c` | 初始化、UI、按键、中断回调、主循环 |
| `Core/Src/pid.c` / `Core/Inc/pid.h` | PID 算法（初始化/复位/无扰预置/计算） |
| `Core/Src/tim.c` | TIM2 编码器、TIM3 时基、TIM4 PWM |
| `Core/Src/gpio.c` | 方向/使能引脚、EXTI 按键 |
| `Core/Src/i2c.c` | I²C1 400kHz |
| `Core/Src/oled.c`、`font.c` | CH1116 驱动与字库 |

**关键常量**

| 常量 | 值 | 含义 |
|---|---|---|
| `ENC_CPR` | 1320.0f | 输出轴一圈计数（11×4×30） |
| `CTRL_DT` | 0.01f | 控制周期（100Hz） |
| `CTRL_DIV` | 10 | 1kHz → 100Hz 分频 |
| `SPD_WIN` | 5 | 测速滑动窗口（50ms） |
| `SPEED_MAX` | 5.5f | 设定上限（rps） |
| `PID_KP / KI / KD` | 120 / 600 / 0 | PID 增益 |
| `PID_DB` | 0.05f | 积分死区（rps） |

---

## 附录：PID 核心代码

```c
float PID_Calc(PID_t *p, float set, float fdb, float dt)
{
    float d;

    if (!p->inited) { p->fdb_last = fdb; p->inited = 1; }  /* 防微分冲击 */
    p->fdb = fdb;
    p->err = set - fdb;

    p->out = p->kp * p->err;                                /* ① 比例 */

    if (p->ki > 0.001f) {                                   /* ② 积分 */
        if (fabsf(p->err) > PID_DB) {                       /*    死区 */
            if (!((p->out >= p->out_max && p->err > 0.0f) ||
                  (p->out <= p->out_min && p->err < 0.0f))) {
                p->integral += p->err * dt;                 /*    条件积分 */
            }
        }
        if (p->integral >  p->i_max) p->integral =  p->i_max;
        if (p->integral < -p->i_max) p->integral = -p->i_max;
        p->out += p->ki * p->integral;
    }

    d = (fdb - p->fdb_last) / dt;                           /* ③ 微分 */
    p->out -= p->kd * d;
    p->fdb_last = fdb;

    if (p->out > p->out_max) p->out = p->out_max;           /* ④ 限幅 */
    if (p->out < p->out_min) p->out = p->out_min;

    return p->out;
}
```
