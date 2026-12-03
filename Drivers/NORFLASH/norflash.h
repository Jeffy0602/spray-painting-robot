/************************************************ 
* WKS GD32F470ZIT6 核心板
* NOR FLASH (25QXX) 驱动头文件
* 版本：V1.0
* 功能：提供SPI NOR FLASH的初始化、读写、擦除等操作
************************************************/	

#ifndef __NORFLASH_H
#define __NORFLASH_H

#include "./SYSTEM/sys/sys.h"

/* FLASH 写入起始地址和大小设置，根据芯片容量修改 */
#define FLASH_BASE_ADDR    0x000000   // Flash写入起始地址
#define FLASH_MAX_SIZE     0x1000000  // Flash最大容量：16MB
#define FLASH_SECTOR_SIZE  4096       // 扇区大小：4KB
#define USB_BUF_LEN        1024        // USB接收缓冲区大小，用于CDC接收数据
#define RX_RING_SIZE      4096   // 环形缓冲区大小，可根据实际调整

/* 当前写入地址、文件总长度和已接收长度，用于管理Flash写入 */
static uint32_t flash_addr = FLASH_BASE_ADDR;   // 当前Flash写入地址
static uint32_t total_len = 0;                  // 文件总长度
static uint32_t received_len = 0;               // 已接收的长度
extern uint32_t file_crc; // 只声明，不分配内存   // USB 接收文件的 CRC32 校验值

/* NORFLASH片选控制宏 */
#define NORFLASH_CS(x)      do{ x ? \
                                gpio_bit_write(GPIOF, GPIO_PIN_6, SET) : \
                                gpio_bit_write(GPIOF, GPIO_PIN_6, RESET); \
                            }while(0)    

/* NORFLASH芯片类型定义 */
#define W25Q80      0XEF13  // W25Q80 芯片ID
#define W25Q16      0XEF14  // W25Q16 芯片ID
#define W25Q32      0XEF15  // W25Q32 芯片ID
#define W25Q64      0XEF16  // W25Q64 芯片ID
#define W25Q128     0XEF17  // W25Q128 芯片ID
#define W25Q256     0XEF18  // W25Q256 芯片ID
#define BY25Q64     0X6816  // BY25Q64 芯片ID
#define BY25Q128    0X6817  // BY25Q128 芯片ID
#define NM25Q64     0X5216  // NM25Q64 芯片ID
#define NM25Q128    0X5217  // NM25Q128 芯片ID

extern uint16_t g_norflash_type;    /* 当前Flash类型 */

/* Flash指令集 */
#define FLASH_WriteEnable           0x06  // 写使能命令，使能对 Flash 的写操作
#define FLASH_WriteDisable          0x04  // 写禁止命令，禁止对 Flash 的写操作
#define FLASH_ReadStatusReg1        0x05  // 读取状态寄存器 1（状态标志：忙标志、写保护等）
#define FLASH_ReadStatusReg2        0x35  // 读取状态寄存器 2（QSPI/IO配置、块保护等）
#define FLASH_ReadStatusReg3        0x15  // 读取状态寄存器 3（附加功能，如4字节地址模式）
#define FLASH_WriteStatusReg1       0x01  // 写状态寄存器 1
#define FLASH_WriteStatusReg2       0x31  // 写状态寄存器 2
#define FLASH_WriteStatusReg3       0x11  // 写状态寄存器 3
#define FLASH_ReadData              0x03  // 读取数据命令（普通 SPI 读）
#define FLASH_FastReadData          0x0B  // 快速读取数据命令，需要发送一个额外时钟周期
#define FLASH_FastReadDual          0x3B  // 双线快速读取（Dual SPI 模式）
#define FLASH_FastReadQuad          0xEB  // 四线快速读取（Quad SPI 模式）
#define FLASH_PageProgram           0x02  // 页写命令（一次写入一个页，通常 256 字节）
#define FLASH_PageProgramQuad       0x32  // 四线页写命令（Quad SPI）
#define FLASH_BlockErase            0xD8  // 块擦除命令（通常 64KB 块）
#define FLASH_SectorErase           0x20  // 扇区擦除命令（通常 4KB 扇区）
#define FLASH_ChipErase             0xC7  // 整片擦除命令
#define FLASH_PowerDown             0xB9  // 进入掉电模式（节省功耗）
#define FLASH_ReleasePowerDown      0xAB  // 退出掉电模式
#define FLASH_DeviceID              0xAB  // 读取设备 ID（Device ID）
#define FLASH_ManufactDeviceID      0x90  // 读取厂商 ID + 设备 ID（Manufacture & Device ID）
#define FLASH_JedecDeviceID         0x9F  // 读取 JEDEC ID（厂商 ID + 设备 ID）
#define FLASH_Enable4ByteAddr       0xB7  // 使能 4 字节地址模式（扩展大容量 Flash）
#define FLASH_Exit4ByteAddr         0xE9  // 退出 4 字节地址模式
#define FLASH_SetReadParam          0xC0  // 设置读取参数寄存器（如读取速度、模式等）
#define FLASH_EnterQPIMode          0x38  // 进入 QPI 模式（四线高速模式）
#define FLASH_ExitQPIMode           0xFF  // 退出 QPI 模式，回到标准 SPI 模式


/* 内部函数声明（仅在本文件或驱动中使用） */
static void norflash_wait_busy(void);               /* 等待Flash空闲（BUSY位清零） */
static void norflash_send_address(uint32_t address);/* 发送Flash地址，支持24/32位 */

static void norflash_write_nocheck(uint8_t *pbuf, uint32_t addr, uint16_t datalen); /* 无校验写入Flash */

/* 外部函数声明（提供给应用层调用） */
void norflash_init(void);                   /* 初始化SPI NOR FLASH，读取ID并配置4字节地址 */
uint16_t norflash_read_id(void);            /* 读取Flash芯片ID */
void norflash_write_enable(void);           /* 写使能 */
uint8_t norflash_read_sr(uint8_t regno);    /* 读取状态寄存器1~3 */
void norflash_write_sr(uint8_t regno,uint8_t sr);   /* 写状态寄存器1~3 */
void norflash_erase_chip(void);             /* 擦除整个Flash芯片 */
void norflash_erase_sector(uint32_t saddr); /* 擦除指定扇区，saddr为扇区号 */
void norflash_read(uint8_t *pbuf, uint32_t addr, uint16_t datalen);     /* 读取Flash数据 */
void norflash_read_u32(uint32_t *pbuf, uint32_t addr, uint16_t datalen);
void norflash_write(uint8_t *pbuf, uint32_t addr, uint16_t datalen);    /* 写入Flash数据，带自动扇区擦除 */
uint32_t crc32_update(uint32_t crc, uint8_t data);
extern void norflash_write_page(uint8_t *pbuf, uint32_t addr, uint16_t datalen); /* 页写入函数 */
#endif
