#include "./SYSTEM/sys/sys.h"
#include "./SYSTEM/delay/delay.h"
#include "./BSP/LED/led.h"
#include "fmc_parallel.h"
#include "drv_usb_hw.h"
#include "cdc_acm_core.h"
#include "pull_wire_position.h"

usb_core_driver cdc_acm;
static uint8_t g_calibrated = 0;

int main(void)
{
    uint8_t usbstatus = 0;

    delay_init(240);
    usb_gpio_config();
    usb_rcu_config();
    norflash_init();
    fmc_parallel_init();
    EXMC_Init();
    Timer_200Hz_Init();
	
  //传感器基准值（手册：线未拉出时 X=1000）

    g_sensor[0].code_base = 10;
    g_sensor[1].code_base = 10;
    g_sensor[2].code_base = 10;
	
    usbd_init(&cdc_acm, USB_CORE_ENUM_FS, &cdc_desc, &cdc_class);
    usb_intr_config();
    delay_ms(2000);

    while (1)
    {
        /* USB 状态变化处理 */
        if (usbstatus != cdc_acm.dev.cur_status)
        {
            usbstatus = cdc_acm.dev.cur_status;

            if (USBD_CONFIGURED == usbstatus)
            {
                usbd_ep_recev(&cdc_acm, CDC_DATA_OUT_EP, g_usb_rx_buffer, USB_USART_REC_LEN);
                LED2(0);  /* USB 已连接 */

                if (Sensor_CalibrateBase() == 0) {
                    g_calibrated = 1;
                } else {
                    g_calibrated = 0;
                }
            }
            else
            {
                LED2(1);  /* USB 已断开 */
                g_calibrated = 0;
            }
        }

        xmodem_process();
        flash_write_process();

        delay_ms(100);
    }
}
