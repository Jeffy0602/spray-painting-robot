#ifndef __FMC_PARALLEL_H
#define __FMC_PARALLEL_H

#include "gd32f4xx.h"

#ifdef __cplusplus
extern "C" {
#endif

/* FMC并行总线基地址定义
 * 使用 EXMC Bank0 NOR/SRAM Region1，对应片选 NE1 = PG9
 * 16位数据总线：逻辑寄存器索引 addr 需左移1转换为字节地址
 */
#define FMC_BASE_ADDR           0x64000000  /* EXMC Bank0 NOR/SRAM Region1 (NE1=PG9) 基地址 */
#define FMC_SECTOR_SIZE         0x10000     /* 64KB扇区大小 */

/* FPGA寄存器地址定义 */
#define FPGA_STATUS_REG         0x0000      /* FPGA状态寄存器 */
#define FPGA_CONTROL_REG        0x0001      /* FPGA控制寄存器 */
#define FPGA_DATA_REG           0x0002      /* FPGA数据寄存器 */
#define FPGA_VERSION_REG        0x0003      /* FPGA版本寄存器 */

/* FPGA控制位定义 */
#define FPGA_CTRL_RESET         (1 << 0)    /* FPGA复位位 */
#define FPGA_CTRL_ENABLE        (1 << 1)    /* FPGA使能位 */
#define FPGA_CTRL_START         (1 << 2)    /* FPGA开始位 */

/* FPGA状态位定义 */
#define FPGA_STATUS_READY       (1 << 0)    /* FPGA就绪状态 */
#define FPGA_STATUS_BUSY        (1 << 1)    /* FPGA忙状态 */
#define FPGA_STATUS_ERROR       (1 << 2)    /* FPGA错误状态 */

/* 函数声明 */
void fmc_parallel_init(void);
void fmc_write_halfword(uint32_t addr, uint16_t data);
uint16_t fmc_read_halfword(uint32_t addr);
void fmc_write_buffer(uint32_t addr, uint16_t *buffer, uint32_t length);
void fmc_read_buffer(uint32_t addr, uint16_t *buffer, uint32_t length);

/* FPGA操作函数 */
void fpga_reset(void);
void fpga_enable(void);
void fpga_disable(void);
uint16_t fpga_get_status(void);
uint16_t fpga_get_version(void);
uint8_t fpga_is_ready(void);
uint8_t fpga_is_busy(void);
void fpga_write_data(uint16_t data);
uint16_t fpga_read_data(void);

/* 测试函数 */
uint8_t fmc_test(void);

#ifdef __cplusplus
}
#endif

#endif /* __FMC_PARALLEL_H */
