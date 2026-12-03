#include "spi.h"


/**
 * @brief       SPI4初始化代码
 *   @note      主机模式,8位数据,禁止硬件片选
 * @param       无
 * @retval      无
 */
void SPI2_init(void)
{
	  spi_parameter_struct spi_init_struct;
	
    rcu_periph_clock_enable(SPI_RCU_gpio);    /* GPIOE时钟使能 */
	  rcu_periph_clock_enable(SPI_RCU);     /* SPI2时钟使能 */
	   
    /* 设置PE2,5,6  复用推挽输出 */
	// SCK: PE2, MOSI: PE6 → 输出
	gpio_af_set(SPI_PORT, SPI_GPIO_AF, SPI_CLK_pin | SPI_MISO_pin);
	gpio_mode_set(SPI_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, SPI_CLK_pin | SPI_MISO_pin);
	gpio_output_options_set(SPI_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_MAX, SPI_CLK_pin | SPI_MISO_pin);

	// MISO: PE5 → 输入
	gpio_af_set(SPI_PORT, SPI_GPIO_AF, SPI_MOSI_pin);
	gpio_mode_set(SPI_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, SPI_MOSI_pin);
	
	spi_init_struct.trans_mode         = SPI_TRANSMODE_FULLDUPLEX;   /* 全双工模式 */
    spi_init_struct.device_mode          = SPI_MASTER;                 /* 主机模式 */
    spi_init_struct.frame_size           = SPI_FRAMESIZE_8BIT;         /* 8位数据帧格式 */ 
    spi_init_struct.clock_polarity_phase = SPI_CK_PL_HIGH_PH_2EDGE;    /* 空闲状态下,CLK保持高电平,在第二个时钟跳变沿采集第一个数据 */
    spi_init_struct.nss                  = SPI_NSS_SOFT;               /* NSS软件模式,NSS电平取决于SWNSS位 */
    spi_init_struct.prescale             = SPI_PSC_256;                /* 默认使用256分频, 速度最低 */
    spi_init_struct.endian               = SPI_ENDIAN_MSB;             /* MSB先传输 */
    spi_init(SPI_N, &spi_init_struct);
	  
    spi_enable(SPI_N);	                                                 /* 使能SPI2 */	
}
/**
 * @brief       SPI4速度设置函数
 *   @note      SPI4时钟选择来自APB2, 即PCLK2, 为120Mhz
 *              SPI速度 = PCLK2 / 2^(speed + 1)
 * @param       speed   : SPI4时钟分频系数
 * @retval      无
 */
void SPI2_set_speed(uint8_t speed)
{
	  speed &= 0X07;                  /* 限制范围 */
	  spi_disable(SPI_N);	            /* SPI_N失能 */
	  SPI_CTL0(SPI_N) &= ~(7 << 3);    /* 先清零 */
	  SPI_CTL0(SPI_N) |= speed << 3;   /* 设置分频系数 */
	  spi_enable(SPI_N);	              /* SPI_N使能 */
}

/**
 * @brief       SPI4读写一个字节数据
 * @param       txdata  : 要发送的数据(1字节)
 * @retval      接收到的数据(1字节)
 */
uint8_t SPI2_read_write_byte(uint8_t txdata)
{   
	  while(RESET == spi_i2s_flag_get(SPI_N, SPI_FLAG_TBE));    /* 等待发送缓冲区空 */
	
	  spi_i2s_data_transmit(SPI_N, txdata);                     /* 发送一个字节 */
	
	  while(RESET == spi_i2s_flag_get(SPI_N, SPI_FLAG_RBNE));   /* 等待接收缓冲区非空 */
	
	  return spi_i2s_data_receive(SPI_N);                       /* 返回收到的数据 */
}





