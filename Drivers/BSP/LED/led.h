/************************************************ 
* WKS GD32F470ZIT6核心板
* LED驱动代码	   
* 版本：V1.0								  
************************************************/	

#ifndef _LED_H
#define _LED_H

#include "./SYSTEM/sys/sys.h"


/* LED端口定义 */
#define LED1(x)   do{ x ? \
                      gpio_bit_write(GPIOA, GPIO_PIN_1, SET) : \
                      gpio_bit_write(GPIOA, GPIO_PIN_1, RESET); \
                  }while(0)      

#define LED2(x)   do{ x ? \
                      gpio_bit_write(GPIOA, GPIO_PIN_2, SET) : \
                      gpio_bit_write(GPIOA, GPIO_PIN_2, RESET); \
                  }while(0)     
                  
/* LED取反定义 */
#define LED1_TOGGLE()   do{gpio_bit_toggle (GPIOA, GPIO_PIN_1); }while(0)       /* 翻转LED1 */
#define LED2_TOGGLE()   do{gpio_bit_toggle (GPIOA, GPIO_PIN_2); }while(0)       /* 翻转LED2 */

void led_init(void);                                                            /* 初始化LED */

#endif
