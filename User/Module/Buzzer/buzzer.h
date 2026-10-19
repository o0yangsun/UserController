/**
 * @file buzzer.h
 * @brief 板载蜂鸣器（buzzer 4kHz → TIM12_CH2 / PB15）的非阻塞音型驱动
 * @date 2026-10-18
 *
 * 背景
 * ----
 * 采集时所有提示都在小电脑屏幕上（`lerobot-record` 的日志），而小电脑既没有蜂鸣器
 * 也没有显示屏 —— 操作手戴着手套握着主臂，根本不知道"现在开始录了 / 这条结束了 /
 * 该按 PA15 了"。主臂板就在手边，用板载蜂鸣器提示是最省事、最不会看漏的方案。
 *
 * 硬件事实（2026-10-18 核对）
 * --------------------------
 *   · 原理图：`buzzer 4kHz` 接 **TIM12_CH2 / PB15**；
 *   · 但本工程 `.ioc` 只配了 13 个 pin（PA9/PA10/PA13/PA14/PE2/PE3/PC14/PC15/PH0/PH1），
 *     **PB15 与 TIM12 从未初始化**，固件里也没有任何蜂鸣器代码 ⇒ 本模块是全新写的；
 *   · PB15 同时是 SPI2_MOSI，但本工程**没启用 SPI2**（全工程 grep 无命中）⇒ 复用安全。
 *
 * 有源 / 无源未定论
 * ----------------
 * 有源（自带振荡）用**恒定高电平**就响；无源（无振荡）必须给 **4 kHz 方波**。
 * 因此本模块把两种驱动都实现，由 0x64 帧的 `drive` 字节在线选：
 *   drive=0 → 用编译期默认（BUZZER_DEFAULT_DRIVE）
 *   drive=1 → 强制 4 kHz PWM
 *   drive=2 → 强制恒定高（DC）
 * 这样烧一次固件就能在 PC 侧把两种都试一遍，靠录音频谱判定，不用反复改固件。
 *
 * 用法
 * ----
 *   ① `buzzer_init()`  —— 在 main.c 里 `sts3215_key_init()` 旁边调一次；
 *   ② `buzzer_task()`  —— 在 AlgorithmTask 的 3 ms 主循环里调（**不要用 HAL_Delay**）；
 *   ③ `buzzer_play(code, repeat, drive)` —— 由 0x64 BEEP 帧触发。
 */

#ifndef __BUZZER_H__
#define __BUZZER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ---------------- 音型编码（0x64 BEEP 帧的 code 字节） ----------------
 * 设计成"动作语义"而不是"频率/时长"：PC 侧只说「这条开录了」，
 * 具体响几声由固件决定 —— 换音型不用改 PC，也不会因为丢一帧就留下半个音。 */
#define BUZZER_CODE_STOP        0u   /* 立即停 */
#define BUZZER_CODE_START       1u   /* 1 短：第 N 条开录，可以动手了 */
#define BUZZER_CODE_END         2u   /* 2 短：本条结束（正在存盘） */
#define BUZZER_CODE_ATTENTION   3u   /* 3 短：回巢完成，等你按 PA15 失能 */
#define BUZZER_CODE_DONE        4u   /* 1 长：全部结束，可以收工 */
#define BUZZER_CODE_FAULT       5u   /* 5 连急：出错了 */
#define BUZZER_CODE_TONE        6u   /* 单音 1 s（drive 字节选 PWM/DC）—— 极性判定用 */
#define BUZZER_CODE_SAVING      7u   /* 2 中短：正在存盘（这段时间有几十秒，别以为卡住了） */
#define BUZZER_CODE_HOMING      8u   /* "起-起-长"：开始自动回巢，手离开主臂 */
#define BUZZER_CODE_SELFTEST    9u   /* 自检：DC 1s / 停 0.5s / PWM 1s / 停 0.5s */

/* ---------------- 驱动方式（0x64 BEEP 帧的 drive 字节） ---------------- */
#define BUZZER_DRIVE_DEFAULT    0u   /* 用编译期默认 BUZZER_DEFAULT_DRIVE */
#define BUZZER_DRIVE_PWM        1u   /* 4 kHz 50% 方波 —— 无源蜂鸣器 */
#define BUZZER_DRIVE_DC         2u   /* 恒定高电平 —— 有源蜂鸣器 */

/* 编译期默认驱动。极性实测出来后改这里（或用 --D 覆盖）即可。 */
#ifndef BUZZER_DEFAULT_DRIVE
#define BUZZER_DEFAULT_DRIVE    BUZZER_DRIVE_PWM
#endif

/* 单次播放的总时长兜底：即使 repeat=0xFF（循环），到点也强制停 ——
 * 防止 PC 掉线 / 收到"开始循环"却收不到"停"时蜂鸣器一直叫。 */
#ifndef BUZZER_MAX_TOTAL_MS
#define BUZZER_MAX_TOTAL_MS     30000u
#endif

/* ---------------- API ---------------- */
void    buzzer_init(void);
void    buzzer_task(void);
void    buzzer_play(uint8_t code, uint8_t repeat, uint8_t drive);
void    buzzer_stop(void);
uint8_t buzzer_busy(void);
uint8_t buzzer_drive_now(void);      /* 当前实际生效的驱动方式（调试用） */

#ifdef __cplusplus
}
#endif

#endif /* __BUZZER_H__ */
