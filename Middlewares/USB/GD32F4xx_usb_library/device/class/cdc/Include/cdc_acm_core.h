/*!
    \file    cdc_acm_core.h
    \brief   the header file of cdc acm driver

    \version 2023-06-25, V3.1.0, firmware for GD32F4xx
*/

/*
    Copyright (c) 2023, GigaDevice Semiconductor Inc.

    Redistribution and use in source and binary forms, with or without modification, 
are permitted provided that the following conditions are met:

    1. Redistributions of source code must retain the above copyright notice, this 
       list of conditions and the following disclaimer.
    2. Redistributions in binary form must reproduce the above copyright notice, 
       this list of conditions and the following disclaimer in the documentation 
       and/or other materials provided with the distribution.
    3. Neither the name of the copyright holder nor the names of its contributors 
       may be used to endorse or promote products derived from this software without 
       specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" 
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED 
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. 
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, 
INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT 
NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR 
PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, 
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) 
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY 
OF SUCH DAMAGE.
*/

#ifndef __CDC_ACM_CORE_H
#define __CDC_ACM_CORE_H

#include "usbd_enum.h"
#include "usb_cdc.h"
#include "norflash.h"
#define USB_CDC_RX_LEN      USB_CDC_DATA_PACKET_SIZE

#define USB_USART_REC_LEN       1024     /* USB串口接收缓冲区最大字节数 */

extern uint8_t  g_usb_rx_buffer[USB_USART_REC_LEN];         /* 接收缓冲,最大USB_USART_REC_LEN个字节.末字节为换行符 */
extern uint8_t  g_usb_usart_rx_buffer[USB_USART_REC_LEN];   /* 接收缓冲,最大USB_USART_REC_LEN个字节 */
extern uint16_t g_usb_usart_rx_sta;                         /* 接收状态标记 */

typedef struct {
    uint8_t data[USB_CDC_RX_LEN];
    uint8_t cmd[USB_CDC_CMD_PACKET_SIZE];

    uint8_t packet_sent;
    uint8_t packet_receive;
    uint32_t receive_length;

    acm_line line_coding;
} usb_cdc_handler;

extern usb_desc cdc_desc;
extern usb_class_core cdc_class;

/* ==== XMODEM 常量 ==== */
#define SOH 0x01
#define STX 0x02
#define EOT 0x04
#define ACK 0x06
#define NAK 0x15
#define CAN 0x18

/* ==== XMODEM 运行时状态 ==== */
static uint8_t x_started = 0;
static uint8_t x_expected = 1;  // 1..255
static uint32_t x_addr = FLASH_BASE_ADDR;
static uint8_t  frame[1030];    // 1K帧 + 头尾冗余
static uint32_t flash_erased_to = 0; // 按需擦除进度
/* ==== 环形缓冲，CDC 回调只做入队 ==== */
#define RB_SIZE 4096
static volatile uint8_t rb[RB_SIZE];
static volatile uint32_t rb_w = 0, rb_r = 0;

#define LED1(x)   do{ x ? \
                      gpio_bit_write(GPIOG, GPIO_PIN_9, SET) : \
                      gpio_bit_write(GPIOG, GPIO_PIN_9, RESET); \
                  }while(0)      
                  
/* function declarations */
/* check CDC ACM is ready for data transfer */
uint8_t cdc_acm_check_ready(usb_dev *udev);
/* send CDC ACM data */
void cdc_acm_data_send(usb_dev *udev);
/* receive CDC ACM data */
void cdc_acm_data_receive(usb_dev *udev);

void cdc_vcp_data_tx(uint8_t *buf,uint32_t len);
void cdc_vcp_data_rx(uint8_t *buf, uint32_t len);
void flash_write_process(void);
void usb_printf(char* fmt,...); 
void xmodem_process(void);
static void xm_send_ctrl(uint8_t c);
#endif /* __CDC_ACM_CORE_H */
