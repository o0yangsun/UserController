/**
 * @file buzzer.c
 * @brief 板载蜂鸣器（TIM12_CH2 / PB15）非阻塞音型驱动 —— 实现
 * @date 2026-10-18
 *
 * 设计要点
 * --------
 * ① **绝不 HAL_Delay**：本模块由 AlgorithmTask 的 3 ms 主循环驱动（那里同时在做
 *    舵机总线事务），阻塞会把采样节拍拖垮。所有时序都用 HAL_GetTick() 比较。
 * ② **PSC/ARR 运行期算**：H723 的 APB1 定时器时钟是 275 MHz，`275e6/4000 = 68750`
 *    已经超过 16 位 ARR 上限（65535）。写死 PSC 的话，将来一动时钟树就会变成
 *    2 kHz 或者干脆不响。这里按实际 PCLK1 + APB1 分频推，取最小 PSC 让 ARR 落进 16 位。
 * ③ **两种驱动都实现**：有源蜂鸣器用恒定高、无源用 4 kHz 方波，未测出极性前不赌。
 * ④ **重复播放有上限**：`repeat=0xFF` 是"循环直到收到停"，但总时长封顶
 *    BUZZER_MAX_TOTAL_MS（默认 30 s）—— PC 掉线不会留下一个永远在叫的板子。
 */

#include "buzzer.h"
#include "main.h"      /* HAL + GPIO_PIN_x / GPIO_AF2_TIM12 / HAL_GetTick */

/* ---------------- 引脚/频率 ---------------- */
#define BUZZER_GPIO_PORT     GPIOB
#define BUZZER_GPIO_PIN      GPIO_PIN_15
#define BUZZER_FREQ_HZ       4000u
#define BUZZER_TIM_CHANNEL   TIM_CHANNEL_2

/* ---------------- 音型表 ---------------- */
typedef struct
{
    uint16_t on_ms;    /* 响多久 */
    uint16_t off_ms;   /* 停多久（最后一步通常给 0） */
    uint8_t  drive;    /* 0 = 用本次播放指定的驱动；BUZZER_DRIVE_PWM / _DC = 强制 */
} buzzer_step_t;

typedef struct
{
    const buzzer_step_t *steps;
    uint8_t              n;
} buzzer_pat_t;

#define BUZZER_PAT_DEF(pname, ...)                                      \
    static const buzzer_step_t pname##_steps[] = { __VA_ARGS__ };       \
    static const buzzer_pat_t  pname = {                                \
        pname##_steps,                                                  \
        (uint8_t)(sizeof(pname##_steps) / sizeof(pname##_steps[0]))     \
    }

/* 1 短：第 N 条开录，可以动手了 */
BUZZER_PAT_DEF(PAT_START,
    { 80, 0, 0 }
);
/* 2 短：本条结束 */
BUZZER_PAT_DEF(PAT_END,
    { 80, 120, 0 },
    { 80,   0, 0 }
);
/* 3 短：回到巢位了，等你按 PA15 */
BUZZER_PAT_DEF(PAT_ATTENTION,
    { 80, 120, 0 },
    { 80, 120, 0 },
    { 80,   0, 0 }
);
/* 1 长：全部结束，可以收工 */
BUZZER_PAT_DEF(PAT_DONE,
    { 500, 0, 0 }
);
/* 5 连急：出错（回巢失败 / 超时） */
BUZZER_PAT_DEF(PAT_FAULT,
    { 60, 60, 0 },
    { 60, 60, 0 },
    { 60, 60, 0 },
    { 60, 60, 0 },
    { 60,  0, 0 }
);
/* 单音 1 s：极性判定用（驱动方式由 0x64 的 drive 字节给） */
BUZZER_PAT_DEF(PAT_TONE,
    { 1000, 0, 0 }
);
/* 2 中短："叮咚"—— 正在存盘（这段时间有几十秒，别以为卡住了） */
BUZZER_PAT_DEF(PAT_SAVING,
    { 250, 150, 0 },
    { 250,   0, 0 }
);
/* "起-起-长"：开始自动回巢，手离开主臂 */
BUZZER_PAT_DEF(PAT_HOMING,
    { 120, 80, 0 },
    { 120, 80, 0 },
    { 350,  0, 0 }
);
/* 自检：DC 1 s → 停 0.5 s → PWM 1 s → 停 0.5 s（一步一轮，配合 repeat 多轮） */
BUZZER_PAT_DEF(PAT_SELFTEST,
    { 1000, 500, BUZZER_DRIVE_DC  },
    { 1000, 500, BUZZER_DRIVE_PWM }
);

#undef BUZZER_PAT_DEF

/* ---------------- 状态 ---------------- */
static TIM_HandleTypeDef htim12;
static uint32_t s_arr       = 0;
static uint32_t s_ccr_half  = 0;
static uint8_t  s_inited    = 0;
static uint8_t  s_pin_gpio  = 0;   /* 当前 PB15 是不是普通 GPIO 输出模式（DC 用） */

static const buzzer_pat_t *s_pat  = 0;
static uint8_t  s_step      = 0;
static uint8_t  s_on        = 0;   /* 当前这一步处在"响"还是"停" */
static uint32_t s_tick      = 0;   /* 本阶段起始时刻 */
static uint32_t s_start     = 0;   /* 本次播放起始时刻（兜底用） */
static uint8_t  s_repeat    = 0;   /* 剩余额外重复次数；0xFF = 无限 */
static uint8_t  s_drive     = BUZZER_DEFAULT_DRIVE;
static uint8_t  s_active    = 0;

/* 调试镜像（GDB / PC 侧可读） */
volatile uint8_t buzzer_dbg_code  = 0;
volatile uint8_t buzzer_dbg_step  = 0;
volatile uint8_t buzzer_dbg_drive = 0;
volatile uint8_t buzzer_dbg_plays = 0;   /* 已完整播放的轮数 */

/* 开机自检：1 = 上电后自动播一次 SELFTEST（用于判定有源/无源）。
 * ★ 测完把这里改成 0（或用 -DBUZZER_SELFTEST_ON_BOOT=0 覆盖）。 */
#ifndef BUZZER_SELFTEST_ON_BOOT
#define BUZZER_SELFTEST_ON_BOOT 0
#endif
static uint8_t s_boot_pending = (uint8_t)BUZZER_SELFTEST_ON_BOOT;

/* ---------------- 硬件 ---------------- */
static void buzzer_pin_mode(uint8_t as_gpio)
{
    GPIO_InitTypeDef g = {0};

    if (s_pin_gpio == as_gpio)
    {
        return;   /* 已经是这个模式，别反复改（改一次会有一瞬间的毛刺） */
    }

    g.Pin   = BUZZER_GPIO_PIN;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;

    if (as_gpio)
    {
        /* 先确立低电平，再切成普通输出 —— 避免切模式瞬间按旧 ODR 抽一下 */
        HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_RESET);
        g.Mode = GPIO_MODE_OUTPUT_PP;
    }
    else
    {
        g.Mode      = GPIO_MODE_AF_PP;
        g.Alternate = GPIO_AF2_TIM12;
    }

    HAL_GPIO_Init(BUZZER_GPIO_PORT, &g);
    s_pin_gpio = as_gpio;
}

static void buzzer_hw_off(void)
{
    if (!s_inited)
    {
        return;
    }
    HAL_TIM_PWM_Stop(&htim12, BUZZER_TIM_CHANNEL);
    __HAL_TIM_SET_COMPARE(&htim12, BUZZER_TIM_CHANNEL, 0);                /* AF 模式靠 CCR=0 */
    HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_RESET); /* GPIO 模式靠 ODR */
}

static void buzzer_hw_on(uint8_t drive)
{
    if (!s_inited)
    {
        return;
    }

    if (drive == BUZZER_DRIVE_DC)
    {
        /* 有源蜂鸣器：恒定高电平，内部振荡器自己发声 */
        HAL_TIM_PWM_Stop(&htim12, BUZZER_TIM_CHANNEL);
        buzzer_pin_mode(1);
        HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_SET);
    }
    else
    {
        /* 无源蜂鸣器：4 kHz 50% 方波 */
        buzzer_pin_mode(0);
        __HAL_TIM_SET_COMPARE(&htim12, BUZZER_TIM_CHANNEL, s_ccr_half);
        HAL_TIM_PWM_Start(&htim12, BUZZER_TIM_CHANNEL);
    }
    buzzer_dbg_drive = drive;
}

void buzzer_init(void)
{
    uint32_t pclk1;
    uint32_t timclk;
    uint32_t psc;
    uint32_t arr = 0;
    TIM_OC_InitTypeDef oc = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM12_CLK_ENABLE();

    /* 定时器时钟：APB1 分频 = 1 时等于 PCLK1，否则是 PCLK1 的 2 倍（H7 的 D2PPRE1） */
    pclk1  = HAL_RCC_GetPCLK1Freq();
    timclk = ((RCC->D2CFGR & RCC_D2CFGR_D2PPRE1) == RCC_D2CFGR_D2PPRE1_DIV1)
             ? pclk1 : (pclk1 * 2u);

    /* 取最小 PSC，使 ARR 落在 16 位范围内 */
    for (psc = 0; psc < 0xFFFFu; psc++)
    {
        const uint32_t div = (psc + 1u) * BUZZER_FREQ_HZ;
        if (div == 0u)
        {
            continue;
        }
        arr = (timclk / div);
        if (arr > 0u && arr <= 0x10000u)
        {
            break;
        }
    }
    if (arr == 0u || arr > 0x10000u)
    {
        /* 频率/时钟算不出来：不初始化，退化成"永远不响"，绝不让它卡死主循环 */
        s_inited = 0;
        return;
    }
    arr -= 1u;                 /* 寄存器里的 Period 是 ARR，计数值到 ARR 归零 */

    htim12.Instance               = TIM12;
    htim12.Init.Prescaler         = psc;
    htim12.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim12.Init.Period            = arr;
    htim12.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim12.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_PWM_Init(&htim12) != HAL_OK)
    {
        s_inited = 0;
        return;
    }

    s_arr      = arr;
    s_ccr_half = (arr + 1u) / 2u;      /* 50% 占空比 */

    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = s_ccr_half;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim12, &oc, BUZZER_TIM_CHANNEL) != HAL_OK)
    {
        s_inited = 0;
        return;
    }

    /* 初始：引脚配成 AF 但 CCR=0、定时器不启动 ⇒ 输出低、不响 */
    s_pin_gpio = 1;            /* 故意置成"已是 GPIO 态"，让下面 pin_mode(0) 真的执行一次 */
    buzzer_pin_mode(0);
    __HAL_TIM_SET_COMPARE(&htim12, BUZZER_TIM_CHANNEL, 0);

    buzzer_dbg_drive = BUZZER_DEFAULT_DRIVE;
    s_inited = 1;
}

uint8_t buzzer_drive_now(void)
{
    return buzzer_dbg_drive;
}

uint8_t buzzer_busy(void)
{
    return s_active;
}

void buzzer_stop(void)
{
    s_active = 0;
    s_pat    = 0;
    s_step   = 0;
    s_on     = 0;
    buzzer_dbg_code = 0;
    buzzer_dbg_step = 0;
    buzzer_hw_off();
}

void buzzer_play(uint8_t code, uint8_t repeat, uint8_t drive)
{
    const buzzer_pat_t *p = 0;

    /* code → 音型（code 就是语义编号，见 buzzer.h） */
    switch (code)
    {
    case BUZZER_CODE_START:     p = &PAT_START;     break;
    case BUZZER_CODE_END:       p = &PAT_END;       break;
    case BUZZER_CODE_ATTENTION: p = &PAT_ATTENTION; break;
    case BUZZER_CODE_DONE:      p = &PAT_DONE;      break;
    case BUZZER_CODE_FAULT:     p = &PAT_FAULT;     break;
    case BUZZER_CODE_TONE:      p = &PAT_TONE;      break;
    case BUZZER_CODE_SAVING:    p = &PAT_SAVING;    break;
    case BUZZER_CODE_HOMING:    p = &PAT_HOMING;    break;
    case BUZZER_CODE_SELFTEST:  p = &PAT_SELFTEST;  break;
    default:                    p = 0;              break;
    }

    if (code == BUZZER_CODE_STOP || p == 0 || !s_inited || p->n == 0u)
    {
        buzzer_stop();
        return;
    }

    /* 本次播放的驱动：0 = 用默认，其余按 PC 指定（极性实测用） */
    s_drive = (drive == BUZZER_DRIVE_PWM || drive == BUZZER_DRIVE_DC)
              ? drive : (uint8_t)BUZZER_DEFAULT_DRIVE;

    buzzer_hw_off();          /* 先归零，避免上一段没停干净 */
    s_pat    = p;
    s_step   = 0;
    s_repeat = repeat;
    s_start  = HAL_GetTick();
    s_active = 1;
    buzzer_dbg_code = code;

    /* 立刻进入第一步的"响"阶段 */
    {
        const buzzer_step_t *st = &s_pat->steps[0];
        const uint8_t drv = st->drive ? st->drive : s_drive;
        buzzer_hw_on(drv);
        s_on   = 1;
        s_tick = HAL_GetTick();
        buzzer_dbg_step = 0;
    }
}

void buzzer_task(void)
{
    const buzzer_step_t *st;
    uint32_t now;
    uint32_t el;

    /* 开机自检：等主循环真的跑起来再放，避免在 main() 里启动时计时器已经走完一段 */
    if (s_boot_pending)
    {
        s_boot_pending = 0;
        buzzer_play(BUZZER_CODE_SELFTEST, 2u, BUZZER_DRIVE_DEFAULT);
    }

    if (!s_active || s_pat == 0)
    {
        return;
    }

    now = HAL_GetTick();

    /* 总时长兜底：循环播放最多 BUZZER_MAX_TOTAL_MS */
    if ((now - s_start) > BUZZER_MAX_TOTAL_MS)
    {
        buzzer_stop();
        return;
    }

    st = &s_pat->steps[s_step];
    el = now - s_tick;

    if (s_on)
    {
        if (el >= (uint32_t)st->on_ms)
        {
            buzzer_hw_off();
            s_on   = 0;
            s_tick = now;
        }
        return;
    }

    if (el >= (uint32_t)st->off_ms)
    {
        uint8_t next = (uint8_t)(s_step + 1u);

        if (next >= s_pat->n)
        {
            next = 0;
            buzzer_dbg_plays++;
            if (s_repeat != 0xFFu)
            {
                if (s_repeat == 0u)
                {
                    buzzer_stop();
                    return;
                }
                s_repeat--;
            }
        }

        s_step = next;
        buzzer_dbg_step = s_step;
        {
            const buzzer_step_t *ns = &s_pat->steps[s_step];
            const uint8_t drv = ns->drive ? ns->drive : s_drive;
            buzzer_hw_on(drv);
            s_on   = 1;
            s_tick = now;
        }
    }
}
