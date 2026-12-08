/*
 * Copyright (c) 2024 Winner Lince Co., Ltd.
 *
 * Change Logs:
 * Date           Author       	Version		Notes
 * 2024-12-06     moluxuanji   	1.0.0			first version
 */
 
#include "devTool.h"
#include "board.h"

static void TIM_Init(tim *tim, uint32_t presetTime){
    tim->IN = true;
    tim->PT = presetTime;
    tim->ET = 0;
    tim->Q = false;
    tim->startTime = 0;
}

void TON(bool EN, tim *ton, uint32_t currentTime, uint32_t presetTime){
    if(!ton->IN){
        TIM_Init(ton, presetTime);
    }
    ton->PT = presetTime;
    if(EN){
        if(ton->ET < ton->PT) {
            ton->ET = currentTime - ton->startTime;
            ton->Q = false;
        }else{
            ton->Q = true;
        }
    }else{
        ton->startTime = currentTime;
        ton->ET = 0;
        ton->Q = false;
    }
}

void TOF(bool EN, tim *tof, uint32_t currentTime, uint32_t presetTime){
    if(!tof->IN){
        TIM_Init(tof, presetTime);
    }
    tof->PT = presetTime;
    if(EN) {
        tof->Q = true;
        tof->startTime = currentTime;
        tof->ET = 0;
    }else{
        if(tof->Q){
            tof->ET = currentTime - tof->startTime;
            if(tof->ET >= tof->PT){
                tof->Q = false;
            }
        }
    }
}

static void TP_Init(tp *tp, uint32_t presetTime){
    tp->IN = true;
    tp->PT = presetTime;
    tp->Q = false;
    tp->startTime = 0;
}

void TP(bool EN, tp *tp, uint32_t currentTime, uint32_t presetTime){
    if(!tp->IN){
        TP_Init(tp, presetTime);
    }
    if(EN && !tp->last){
        tp->startTime = currentTime;
        tp->PT = presetTime;
        tp->Q = true;
    }
    
    tp->last = EN;
    
    if(tp->Q && (currentTime - tp->startTime >= tp->PT)){
        tp->Q = false;
    }
}

static void TRIG_Init(trig *trig){
    trig->IN = true;
    trig->prevIN = false;
    trig->Q = false;
}

void R_TRIG(bool EN, trig *r_trig){
    if(!r_trig->IN){
        TRIG_Init(r_trig);
    }
    r_trig->Q = EN && !r_trig->prevIN;
    r_trig->prevIN = EN;
}

void F_TRIG(bool EN, trig *f_trig){
    if(!f_trig->IN){
        TRIG_Init(f_trig);
    }
    f_trig->Q = !EN && f_trig->prevIN;
    f_trig->prevIN = EN;
}

void checkAlarm(alarm_t alarm, 
                uint32_t currentTime,
                uint8_t select,
                uint8_t in_0,
                uint8_t in_1,
                uint32_t timeout_0,
                uint32_t timeout_1,
                uint8_t out){
    if(IN_SINGLE_0==select){
        if(out && in_0){
            TON(SET,&alarm->timer, currentTime, timeout_1);
            if(alarm->timer.Q){
                alarm->err_1 = SET;
                alarm->err = SET;
            }
        }else if(!out && !in_0){
            TON(SET,&alarm->timer, currentTime, timeout_0);
            if(alarm->timer.Q){
                alarm->err_0 = SET;
                alarm->err = SET;
            }
        }
        else{
            TON(RESET,&alarm->timer, currentTime, 0);
            alarm->err_0 = RESET;
            alarm->err_1 = RESET;
            alarm->err = RESET;
        }
    }
    else if(IN_SINGLE_1==select){
        if(out && !in_1){
            TON(RESET,&alarm->timer, currentTime, timeout_1);
            if(alarm->timer.Q){
                alarm->err_1 = SET;
                alarm->err = SET;
            }
        }else if(!out && in_1){
            TON(SET,&alarm->timer, currentTime, timeout_0);
            if(alarm->timer.Q){
                alarm->err_0 = SET;
                alarm->err = SET;
            }
        }
        else{
            if(alarm->timer.Q){
                TON(RESET,&alarm->timer, currentTime, 0);
                alarm->err_0 = RESET;
                alarm->err_1 = RESET;
                alarm->err = RESET;
            }
        }
    }
    else if(IN_DOUBLE==select){
        if(out && (in_0 || !in_1)){
            TON(RESET,&alarm->timer, currentTime, timeout_1);
            if(alarm->timer.Q){
                alarm->err_1 = SET;
                alarm->err = SET;
            }
        }else if(!out && (!in_0 || in_1)){
            TON(SET,&alarm->timer, currentTime, timeout_0);
            if(alarm->timer.Q){
                alarm->err_0 = SET;
                alarm->err = SET;
            }
        }
        else{
            TON(RESET,&alarm->timer, currentTime, 0);
            alarm->err_0 = RESET;
            alarm->err_1 = RESET;
            alarm->err = RESET;
        }
    }
}
