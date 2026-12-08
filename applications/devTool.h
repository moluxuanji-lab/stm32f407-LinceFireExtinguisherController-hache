/*
 * Copyright (c) 2024 Winner Lince Co., Ltd.
 *
 * Change Logs:
 * Date           Author       	Version		Notes
 * 2024-12-20     moluxuanji   	1.0.0			first version
 */

#ifndef __DEV_TOOL_H
#define __DEV_TOOL_H

#include <rtthread.h>
#include <stdbool.h>

typedef struct{
    bool IN;            // 输入信号
    uint32_t PT;        // 预设时间（毫秒）
    uint32_t ET;        // 经过时间（毫秒）
    bool Q;             // 输出信号
    uint32_t startTime; // 开始时间
}tim;

typedef struct{
    bool IN;            // 输入信号
    bool last;          // 上次使能
    uint32_t PT;        // 脉冲宽度（毫秒）
    bool Q;             // 输出信号
    uint32_t startTime; // 开始时间
}tp;

typedef struct{
    bool IN;            // 输入信号
    bool prevIN;        // 上一次的输入信号
    bool Q;             // 输出信号
}trig;

enum in_select{
    IN_SINGLE_0 = 0,
    IN_SINGLE_1 = 1,
    IN_DOUBLE,
};

struct alarm{
    uint8_t err_0;
    uint8_t err_1;
    uint16_t err;
    tim timer;
};
typedef struct alarm * alarm_t;

void TON(bool IN, tim *ton, uint32_t currentTime, uint32_t presetTime);
void TOF(bool IN, tim *tof, uint32_t currentTime, uint32_t presetTime);
void TP(bool IN, tp *tp, uint32_t currentTime, uint32_t presetTime);
void R_TRIG(bool IN, trig *r_trig);
void F_TRIG(bool IN, trig *f_trig);

void checkAlarm(alarm_t alarm,
                uint32_t currentTime,
                uint8_t select,
                uint8_t in_0,
                uint8_t in_1,
                uint32_t timeout_0,
                uint32_t timeout_1,
                uint8_t out);

uint8_t log_export_is_enabled(void);

#endif
