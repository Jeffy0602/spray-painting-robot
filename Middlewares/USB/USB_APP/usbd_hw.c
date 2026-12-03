/************************************************ 
* WKS GD32F470ZIT6核心板
* usbd_hw 驱动代码  
* 版本：V1.0								  
************************************************/	

#include "drv_usb_hw.h"
#include "./SYSTEM/delay/delay.h"


/**
 * @brief       配置USB时钟
 * @param       无
 * @retval      无
 */
void usb_rcu_config(void)
{

    /* configure the PLLSAIP = 48MHz, PLLSAI_N = 288, PLLSAI_P = 6, PLLSAI_R = 2 */
    rcu_pllsai_config(288U, 6U, 2U);
    /* enable PLLSAI */
    RCU_CTL |= RCU_CTL_PLLSAIEN;
    /* wait until PLLSAI is stable */
    while(0U == (RCU_CTL & RCU_CTL_PLLSAISTB)){
    }

    rcu_pll48m_clock_config(RCU_PLL48MSRC_PLLSAIP);
    rcu_ck48m_clock_config(RCU_CK48MSRC_PLL48M);

    rcu_periph_clock_enable(RCU_USBFS);
}

/**
 * @brief       配置USB数据传输线的IO口
 * @param       无
 * @retval      无
 */
void usb_gpio_config(void)
{
    rcu_periph_clock_enable(RCU_GPIOA);   /* 使能GPIOA时钟 */

    /* USBFS_DM引脚(PA11)，USBFS_DP引脚(PA12)模式配置 复用推挽输出*/
    /* 注意：USB Full Speed需要在DP(PA12)上有1.5k上拉电阻 */
    gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_11 | GPIO_PIN_12);
    gpio_output_options_set(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_MAX, GPIO_PIN_11 | GPIO_PIN_12);

    gpio_af_set(GPIOA, GPIO_AF_10, GPIO_PIN_11 | GPIO_PIN_12);
    
    /* 延迟确保GPIO配置生效 */
    delay_us(10);
}

/**
 * @brief       配置USB中断
 * @param       无
 * @retval      无
 */
void usb_intr_config(void)
{
    nvic_priority_group_set(NVIC_PRIGROUP_PRE2_SUB2);

    nvic_irq_enable(USBFS_IRQn, 3U, 0U);
}
/**
 * @brief       USBD 延时函数(以us为单位)
 * @param       usec   : 延时的us数
 * @retval      无
 */
void usb_udelay (const uint32_t usec)
{
    delay_us(usec);
}

/**
 * @brief       USBD 延时函数(以ms为单位)
 * @param       msec   : 延时的ms数
 * @retval      无
 */
void usb_mdelay (const uint32_t msec)
{
    delay_ms(msec);
}

