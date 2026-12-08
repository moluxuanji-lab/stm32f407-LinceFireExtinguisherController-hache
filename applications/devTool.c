/*
 * Copyright (c) 2024 Winner Lince Co., Ltd.
 *
 * Change Logs:
 * Date           Author       	Version		Notes
 * 2024-12-06     moluxuanji   	1.0.0			first version
 */
 
#include "devTool.h"
#include "board.h"
#include "devFEController.h"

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








/* 调试区 */
typedef struct
{
    uint8_t log_export_enable;   /* 日志导出使能 */
    uint8_t wrp_cmd_cnt;         /* 写保护相关 cmd 失败次数 */
    uint8_t log_cmd_cnt;         /* 日志相关 cmd 失败次数 */
    uint8_t wrp_cmd_locked_flag;      /* 写保护 cmd 是否锁死 */
	uint8_t log_cmd_locked_flag;    
} security_ctrl_t;

static security_ctrl_t g_sec = {
    .log_export_enable = 0,
    .wrp_cmd_cnt       = 0,
    .log_cmd_cnt       = 0,
    .wrp_cmd_locked_flag = 0,  
	.log_cmd_locked_flag = 0
};


#define LOG_KEY         "lince-637621"
#define DOWNLOAD_KEY	LOG_KEY
#define CMD_MAX_CNT   10 // 输入秘钥最大次数
#define TARGET_WRP_SECTORS   (OB_WRP_SECTOR_All )
//								OB_WRP_SECTOR_1 | \
//								OB_WRP_SECTOR_2 | \
//								OB_WRP_SECTOR_3)

/**
 * @brief  检查并开启 Flash 写保护（如有必要）
 * @note   仅在上电早期调用，禁止在 cmd / 线程中调用
 * @note   STM32F407 WRP规则：0=未保护，1=受保护；配置后必触发复位
 */
void flash_enable_wrp_if_needed(void)
{
    FLASH_OBProgramInitTypeDef ob = {0};

    HAL_FLASHEx_OBGetConfig(&ob);

    /* 如果已经被保护，直接返回 */
    if ((~ob.WRPSector & TARGET_WRP_SECTORS) == TARGET_WRP_SECTORS)
    {
        return;
    }

    HAL_FLASH_Unlock();
    HAL_FLASH_OB_Unlock();

    ob.OptionType = OPTIONBYTE_WRP;
    ob.WRPState  = OB_WRPSTATE_ENABLE;     // 关键
    ob.Banks     = FLASH_BANK_1;
    ob.WRPSector = TARGET_WRP_SECTORS;

    if (HAL_FLASHEx_OBProgram(&ob) != HAL_OK)
    {
        HAL_FLASH_OB_Lock();
        HAL_FLASH_Lock();
        return;
    }

    HAL_FLASH_OB_Launch();
}


/**
 * @brief  检查并解除 Flash 写保护（WRP）
 * @note   仅允许在上电早期调用，会触发复位
 * @note   STM32F407 WRP规则：0=未保护，1=受保护；解除保护需置WRPState为DISABLE
 */
void flash_disable_wrp_if_needed(void)
{
    FLASH_OBProgramInitTypeDef ob = {0};

    /* 1. 读取 OB */
    HAL_FLASHEx_OBGetConfig(&ob);

    /* 如果目标 sector 已经是“未保护”，直接返回 */
    if (ob.WRPSector & TARGET_WRP_SECTORS)
    {
        return;
    }

    /* 2. 解锁 */
    HAL_FLASH_Unlock();
    HAL_FLASH_OB_Unlock();

    /* 3. 配置解除 WRP */
    ob.OptionType = OPTIONBYTE_WRP;
    ob.WRPState  = OB_WRPSTATE_DISABLE;   // 关键
    ob.Banks     = FLASH_BANK_1;           // STM32F407 必须
    ob.WRPSector = TARGET_WRP_SECTORS;

    if (HAL_FLASHEx_OBProgram(&ob) != HAL_OK)
    {
        HAL_FLASH_OB_Lock();
        HAL_FLASH_Lock();
        return;
    }
	 HAL_FLASH_OB_Launch();
}




/* 调试区 */
static void cmd_download_close(int argc, char **argv)
{
    /* 开启写保护 */
    flash_enable_wrp_if_needed();
    rt_kprintf("Download disabled, system will reboot\r\n");
    char log[128] = "";
    rt_sprintf(log, "Download disabled, system will reboot\r\n");
    devControllerLog(log);
}

//开启软件下载
static void cmd_download_enable(int argc, char **argv)
{
	if (argc != 2)
    {
        rt_kprintf("Usage: download_enable <key>\r\n");
        return;
    }

    if (g_sec.wrp_cmd_cnt >= CMD_MAX_CNT)
    {
        rt_kprintf("Command locked, power cycle required\r\n");
        char log[128] = "";
        rt_sprintf(log, "Command locked, power cycle required\r\n");
        devControllerLog(log);
        return;
    }
	 if (strcmp(argv[1], DOWNLOAD_KEY) == 0 && !g_sec.wrp_cmd_locked_flag)
    {

        /* 关闭写保护（必然触发复位） */
        flash_disable_wrp_if_needed();
        rt_kprintf("Download enabled\r\n");
        char log[128] = "";
        rt_sprintf(log, "Download enabled\r\n");
        devControllerLog(log);
    }
	else
	{
		g_sec.wrp_cmd_cnt++;
		if (g_sec.wrp_cmd_cnt >= CMD_MAX_CNT) {
		    g_sec.wrp_cmd_locked_flag = 1;
		    rt_kprintf("Command locked, power cycle required\r\n");
            char log[128] = "";
            rt_sprintf(log, "Command locked, power cycle required\r\n");
            devControllerLog(log);
		    return;
		}

        rt_kprintf("Invalid key, remaining attempts: %d\r\n", CMD_MAX_CNT - g_sec.wrp_cmd_cnt);
        char log[128] = "";
        rt_sprintf(log, "Invalid key, remaining attempts: %d\r\n", CMD_MAX_CNT - g_sec.wrp_cmd_cnt);
        devControllerLog(log);
	}
	rt_kprintf("software download enabled\n");
    char log[128] = "";
    rt_sprintf(log, "software download enabled\n");
    devControllerLog(log);
}

//开启日志导出
static void cmd_log_enable(int argc, char **argv)
{
    if (argc != 2)
    {
        rt_kprintf("Usage: log_enable <key>\n");
        return;
    }

    if (strcmp(argv[1], LOG_KEY) == 0 && !g_sec.log_cmd_locked_flag)
    {
        g_sec.log_export_enable = 1;
        rt_kprintf("Log export enabled\n");
        char log[128] = "";
        rt_sprintf(log, "Log export enabled\n");
        devControllerLog(log);
    }
    else
	{
		g_sec.log_cmd_cnt++;

		if (g_sec.log_cmd_cnt >= CMD_MAX_CNT) {
		    g_sec.log_cmd_locked_flag = 1;
		    rt_kprintf("Command locked, power cycle required\r\n");
            char log[128] = "";
            rt_sprintf(log, "Command locked, power cycle required\r\n");
            devControllerLog(log);
		    return;
		}

		rt_kprintf("Invalid key, remaining attempts: %d\r\n", CMD_MAX_CNT - g_sec.log_cmd_cnt);
        char log[128] = "";
        rt_sprintf(log, "Invalid key, remaining attempts: %d\r\n", CMD_MAX_CNT - g_sec.log_cmd_cnt);
        devControllerLog(log);
	}
}

//关闭日志导出
static void cmd_log_close(int argc, char **argv)
{
	g_sec.log_export_enable = 0;
	rt_kprintf("log export is close");

}

MSH_CMD_EXPORT(cmd_download_enable, enable software download );
MSH_CMD_EXPORT(cmd_download_close, disable software download );
MSH_CMD_EXPORT(cmd_log_enable, enable log export with key);
MSH_CMD_EXPORT(cmd_log_close, disable log export with key);

uint8_t log_export_is_enabled(void)
{
    return g_sec.log_export_enable;
}
