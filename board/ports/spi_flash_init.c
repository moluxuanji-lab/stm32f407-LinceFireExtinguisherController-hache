/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2018-11-27     SummerGift   add spi flash port file
 */

#include <rtthread.h>
#include "spi_flash.h"
#include "spi_flash_sfud.h"
#include "drv_spi.h"

#if defined(BSP_USING_SPI_FLASH)
static int rt_hw_spi_flash_init(void)
{
    __HAL_RCC_GPIOE_CLK_ENABLE();
    if(RT_EOK != rt_hw_spi_device_attach("spi2", FLASH_SPI_NUM, GPIOE, GPIO_PIN_10)){
        LOG_E("Failed to attach the spi2 device.");
        return -RT_ERROR;
    }
    
    if (RT_NULL == rt_sfud_flash_probe("W25Q256FV", FLASH_SPI_NUM)){
        return -RT_ERROR;
    }

    return RT_EOK;
}
INIT_COMPONENT_EXPORT(rt_hw_spi_flash_init);
#endif

