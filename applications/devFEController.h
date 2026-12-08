
#ifndef __DEV_FE_CONTROLLER_H
#define __DEV_FE_CONTROLLER_H
//$PROJ_DIR$\rt-thread\components\libc\compilers\armlibc\sys
/**
LED --------------------------------
SYSRUN-LED      PB6
SYSERR_LED      PE2
JiChe-DataLed   PE3
USBDataLed      PE4
FIRE_led        PE5
ACT_led         PE6

SPI1/W5500--------------------------------
SPI1_CS0        PA0
SPI1_SCK        PB3
SPI1_MISO       PB4
SPI1_MOSI       PB5
ETH_RST         PE12    //NC 74
ETH_INT         PE11    //NC 75

SPI3/UART--------------------------------
MCU-RSTN1       PD8
MCU_IRQ1        PD9
MCU-RSTN2       PB14
MCU_IRQ2        PB15
SPI2-CLK        PC10
SPI2_MISO       PC11
SPI2_MOSI       PC12
SPI2_CS0        PD10
SPI2_CS1        PD11

SPI2/w25Q256--------------------------------
SPI2_CLK        PB10
SPI2_MISO       PC2
SPI2_MOSI       PC3
SPI2_CS0        PE10     //飞线

ENET--------------------------------
RMII_REF_CLK    PA1
ETH_MDIO        PA2
RMII_CRS_DV     PA7
RMII_TX_EN      PB11
RMII_TXD0       PB12
RMII_TXD1       PB13
ETH_MDC         PC1
RMII_RXD0       PC4
RMII_RXD1       PC5
ETH_RESET       PE8

USB --------------------------------
OTG_FS_DM       PA11
OTS_FS_DP       PA12

RELAY--------------------------------
DO6             PD15
DO5             PC6
DO4             PC7
DO3             PC8
DO2             PC9
DO1             PA8

DIn--------------------------------
A_OR_B          PA15     A/B carriage
RST-FIRE        PC13
MCU_KEY1-1      PD2
MCU_KEY1-2      PD3
MCU_KEY2        PD4

ADC--------------------------------
AD0             PA3
BTEMP           PD14

miehuoping--------------------------------
ACT1            PE1
YALI1           PD13
DCF1/DO1
ACT2            PB9
YALI2           PD7
DCF2/DO2
ACT3            PB7
YALI3           PB8
DCF3/DO3
ACT4            PD12
YALI4           PE0          
DCF4/DO4

CAN--------------------------------
CANRX           PD0
CANTX           PD1

USART--------------------------------
USART2_TX       PD5
USART2_RX       PD6
**/

void devInit(void);
rt_int8_t devControllerLog(char* log );
rt_uint32_t buffCheck(void*buf, rt_uint16_t len);

#endif
