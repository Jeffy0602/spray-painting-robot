/************************************************ 
* WKS GD32F470ZIT6核心板
* SPI 驱动代码	   
* 版本：V1.0								  
************************************************/	

#ifndef __SPI_H
#define __SPI_H

#include "./SYSTEM/sys/sys.h"


/* SPI总线速度设置 */
#define SPI_SPEED_2         0
#define SPI_SPEED_4         1
#define SPI_SPEED_8         2
#define SPI_SPEED_16        3
#define SPI_SPEED_32        4
#define SPI_SPEED_64        5
#define SPI_SPEED_128       6
#define SPI_SPEED_256       7


#define SPI_N    SPI1    // 可以改成 SPI0、SPI2、SPI3、SPI4 或 SPI5
#define SPI_CLK_pin    GPIO_PIN_13   // PB13
#define SPI_CS_pin     GPIO_PIN_12  // PB12
#define SPI_MOSI_pin   GPIO_PIN_15   // PB15
#define SPI_MISO_pin   GPIO_PIN_14   // PB14
#define SPI_RCU_gpio   RCU_GPIOB
#define SPI_RCU        RCU_SPI1
#define SPI_GPIO_AF    GPIO_AF_5
#define SPI_PORT       GPIOB

void SPI2_init(void);                            /* SPI4初始化 */               
void SPI2_set_speed(uint8_t speed);               /* 设置SPI4速度 */
uint8_t SPI2_read_write_byte(uint8_t txdata);     /* SPI4读写一个字节 */

#endif
























