

#include "string.h"
#include "stdarg.h"
#include "stdio.h"
#include "cdc_acm_core.h"
#include "./SYSTEM/usart/usart.h"
#include "./SYSTEM/delay/delay.h"
#include "norflash.h"

#define USBD_VID                          0x28E9U
#define USBD_PID                          0x018AU

extern usb_core_driver cdc_acm;

/* usb_printf发送缓冲区, 用于vsprintf */
uint8_t g_usb_usart_printf_buffer[USB_USART_REC_LEN];

/* USB接收的数据缓冲区,最大USART_REC_LEN个字节 */
uint8_t g_usb_rx_buffer[USB_USART_REC_LEN];

/* 用类似串口0接收数据的方法,来处理USB虚拟串口接收到的数据 */
uint8_t g_usb_usart_rx_buffer[USB_USART_REC_LEN];       /* 接收缓冲,最大USART_REC_LEN个字节 */


/* 接收状态
 * bit15   , 接收完成标志
 * bit14   , 接收到0x0d
 * bit13~0 , 接收到的有效字节数目
 */
uint16_t g_usb_usart_rx_sta=0;  /* 接收状态标记 */


/* note:it should use the C99 standard when compiling the below codes */
/* USB standard device descriptor */
__ALIGN_BEGIN const usb_desc_dev cdc_dev_desc __ALIGN_END =
{
    .header = 
     {
         .bLength          = USB_DEV_DESC_LEN, 
         .bDescriptorType  = USB_DESCTYPE_DEV,
     },
    .bcdUSB                = 0x0200U,
    .bDeviceClass          = USB_CLASS_CDC,
    .bDeviceSubClass       = 0x00U,
    .bDeviceProtocol       = 0x00U,
    .bMaxPacketSize0       = USB_FS_EP0_MAX_LEN,
    .idVendor              = USBD_VID,
    .idProduct             = USBD_PID,
    .bcdDevice             = 0x0100U,
    .iManufacturer         = STR_IDX_MFC,
    .iProduct              = STR_IDX_PRODUCT,
    .iSerialNumber         = STR_IDX_SERIAL,
    .bNumberConfigurations = USBD_CFG_MAX_NUM,
};

/* USB device configuration descriptor */
__ALIGN_BEGIN const usb_cdc_desc_config_set cdc_config_desc __ALIGN_END = 
{
    .config = 
    {
        .header =
        {
            .bLength         = sizeof(usb_desc_config),
            .bDescriptorType = USB_DESCTYPE_CONFIG,
        },
        .wTotalLength         = USB_CDC_ACM_CONFIG_DESC_SIZE,
        .bNumInterfaces       = 0x02U,
        .bConfigurationValue  = 0x01U,
        .iConfiguration       = 0x00U,
        .bmAttributes         = 0x80U,
        .bMaxPower            = 0x32U
    },

    .cmd_itf = 
    {
        .header =
        {
            .bLength         = sizeof(usb_desc_itf),
            .bDescriptorType = USB_DESCTYPE_ITF
        },
        .bInterfaceNumber     = 0x00U,
        .bAlternateSetting    = 0x00U,
        .bNumEndpoints        = 0x01U,
        .bInterfaceClass      = USB_CLASS_CDC,
        .bInterfaceSubClass   = USB_CDC_SUBCLASS_ACM,
        .bInterfaceProtocol   = USB_CDC_PROTOCOL_AT,
        .iInterface           = 0x00U
    },

    .cdc_header =
    {
        .header =
        {
            .bLength         = sizeof(usb_desc_header_func),
            .bDescriptorType = USB_DESCTYPE_CS_INTERFACE
        },
        .bDescriptorSubtype  = 0x00U,
        .bcdCDC              = 0x0110U
    },

    .cdc_call_managment =
    {
        .header =
        {
            .bLength         = sizeof(usb_desc_call_managment_func),
            .bDescriptorType = USB_DESCTYPE_CS_INTERFACE
        },
        .bDescriptorSubtype  = 0x01U,
        .bmCapabilities      = 0x00U,
        .bDataInterface      = 0x01U
    },

    .cdc_acm =
    {
        .header =
        {
            .bLength         = sizeof(usb_desc_acm_func),
            .bDescriptorType = USB_DESCTYPE_CS_INTERFACE
        },
        .bDescriptorSubtype  = 0x02U,
        .bmCapabilities      = 0x02U,
    },

    .cdc_union =
    {
        .header =
        {
            .bLength         = sizeof(usb_desc_union_func),
            .bDescriptorType = USB_DESCTYPE_CS_INTERFACE
        },
        .bDescriptorSubtype  = 0x06U,
        .bMasterInterface    = 0x00U,
        .bSlaveInterface0    = 0x01U,
    },

    .cdc_cmd_endpoint =
    {
        .header =
        {
            .bLength         = sizeof(usb_desc_ep),
            .bDescriptorType = USB_DESCTYPE_EP,
        },
        .bEndpointAddress    = CDC_CMD_EP,
        .bmAttributes        = USB_EP_ATTR_INT,
        .wMaxPacketSize      = USB_CDC_CMD_PACKET_SIZE,
        .bInterval           = 0x0AU
    },

    .cdc_data_interface =
    {
        .header =
        {
            .bLength         = sizeof(usb_desc_itf),
            .bDescriptorType = USB_DESCTYPE_ITF,
        },
        .bInterfaceNumber    = 0x01U,
        .bAlternateSetting   = 0x00U,
        .bNumEndpoints       = 0x02U,
        .bInterfaceClass     = USB_CLASS_DATA,
        .bInterfaceSubClass  = 0x00U,
        .bInterfaceProtocol  = USB_CDC_PROTOCOL_NONE,
        .iInterface          = 0x00U
    },

    .cdc_out_endpoint =
    {
        .header =
        {
            .bLength         = sizeof(usb_desc_ep),
            .bDescriptorType = USB_DESCTYPE_EP,
        },
        .bEndpointAddress     = CDC_DATA_OUT_EP,
        .bmAttributes         = USB_EP_ATTR_BULK,
        .wMaxPacketSize       = USB_CDC_DATA_PACKET_SIZE,
        .bInterval            = 0x00U
    },

    .cdc_in_endpoint =
    {
        .header =
        {
            .bLength         = sizeof(usb_desc_ep),
            .bDescriptorType = USB_DESCTYPE_EP
        },
        .bEndpointAddress     = CDC_DATA_IN_EP,
        .bmAttributes         = USB_EP_ATTR_BULK,
        .wMaxPacketSize       = USB_CDC_DATA_PACKET_SIZE,
        .bInterval            = 0x00U
    }
};

/* USB language ID Descriptor */
static __ALIGN_BEGIN const usb_desc_LANGID usbd_language_id_desc __ALIGN_END = 
{
    .header =
    {
        .bLength         = sizeof(usb_desc_LANGID),
        .bDescriptorType = USB_DESCTYPE_STR,
    },
    .wLANGID              = ENG_LANGID
};

/* USB manufacture string */
static __ALIGN_BEGIN const usb_desc_str manufacturer_string __ALIGN_END = 
{
    .header =
    {
        .bLength         = USB_STRING_LEN(10),
        .bDescriptorType = USB_DESCTYPE_STR,
    },
    .unicode_string = {'G', 'i', 'g', 'a', 'D', 'e', 'v', 'i', 'c', 'e'}
};

/* USB product string */
static __ALIGN_BEGIN const usb_desc_str product_string __ALIGN_END = 
{
    .header =
    {
        .bLength         = USB_STRING_LEN(12),
        .bDescriptorType = USB_DESCTYPE_STR,
    },
    .unicode_string = {'G', 'D', '3', '2', '-', 'C', 'D', 'C', '_', 'A', 'C', 'M'}
};

/* USBD serial string */
static __ALIGN_BEGIN usb_desc_str serial_string __ALIGN_END = 
{
    .header =
    {
        .bLength         = USB_STRING_LEN(12),
        .bDescriptorType = USB_DESCTYPE_STR,
    }
};

/* USB string descriptor set */
void *const usbd_cdc_strings[] = 
{
    [STR_IDX_LANGID]  = (uint8_t *) &usbd_language_id_desc,
    [STR_IDX_MFC]     = (uint8_t *) &manufacturer_string,
    [STR_IDX_PRODUCT] = (uint8_t *) &product_string,
    [STR_IDX_SERIAL]  = (uint8_t *) &serial_string
};

usb_desc cdc_desc = 
{
    .dev_desc    = (uint8_t *) &cdc_dev_desc,
    .config_desc = (uint8_t *) &cdc_config_desc,
    .strings     = usbd_cdc_strings
};

/* local function prototypes ('static') */
static uint8_t cdc_acm_init     (usb_dev *udev, uint8_t config_index);
static uint8_t cdc_acm_deinit   (usb_dev *udev, uint8_t config_index);
static uint8_t cdc_acm_req      (usb_dev *udev, usb_req *req);
static uint8_t cdc_acm_ctlx_out (usb_dev *udev);
static uint8_t cdc_acm_in       (usb_dev *udev, uint8_t ep_num);
static uint8_t cdc_acm_out      (usb_dev *udev, uint8_t ep_num);

/* USB CDC device class callbacks structure */
usb_class_core cdc_class =
{
    .command   = NO_CMD,
    .alter_set = 0U,

    .init      = cdc_acm_init,
    .deinit    = cdc_acm_deinit,
    .req_proc  = cdc_acm_req,
    .ctlx_out  = cdc_acm_ctlx_out,
    .data_in   = cdc_acm_in,
    .data_out  = cdc_acm_out
};

/*!
    \brief      check CDC ACM is ready for data transfer
    \param[in]  udev: pointer to USB device instance
    \param[out] none
    \retval     0 if CDC is ready, 5 else
*/
uint8_t cdc_acm_check_ready(usb_dev *udev)
{
    if (udev->dev.class_data[CDC_COM_INTERFACE] != NULL) {
        usb_cdc_handler *cdc = (usb_cdc_handler *)udev->dev.class_data[CDC_COM_INTERFACE];

        if ((1U == cdc->packet_receive) && (1U == cdc->packet_sent)) {
            return 0U;
        }
    }

    return 1U;
}

/*!
    \brief      send CDC ACM data
    \param[in]  udev: pointer to USB device instance
    \param[out] none
    \retval     USB device operation status
*/
void cdc_acm_data_send (usb_dev *udev)
{
    usb_cdc_handler *cdc = (usb_cdc_handler *)udev->dev.class_data[CDC_COM_INTERFACE];

    if (0U != cdc->receive_length) {
        cdc->packet_sent = 0U;

        usbd_ep_send (udev, CDC_DATA_IN_EP, (uint8_t*)(cdc->data), cdc->receive_length);

        cdc->receive_length = 0U;
    }
}

/*!
    \brief      receive CDC ACM data
    \param[in]  udev: pointer to USB device instance
    \param[out] none
    \retval     USB device operation status
*/
void cdc_acm_data_receive (usb_dev *udev)
{
    usb_cdc_handler *cdc = (usb_cdc_handler *)udev->dev.class_data[CDC_COM_INTERFACE];

    cdc->packet_receive = 0U;
    cdc->packet_sent = 0U;

    usbd_ep_recev (udev, CDC_DATA_OUT_EP, (uint8_t*)(cdc->data), USB_CDC_DATA_PACKET_SIZE);
}

/*!
    \brief      initialize the CDC ACM device
    \param[in]  udev: pointer to USB device instance
    \param[in]  config_index: configuration index
    \param[out] none
    \retval     USB device operation status
*/
static uint8_t cdc_acm_init (usb_dev *udev, uint8_t config_index)
{
    static __ALIGN_BEGIN usb_cdc_handler cdc_handler __ALIGN_END;

    /* initialize the data Tx endpoint */
    usbd_ep_setup (udev, &(cdc_config_desc.cdc_in_endpoint));

    /* initialize the data Rx endpoint */
    usbd_ep_setup (udev, &(cdc_config_desc.cdc_out_endpoint));

    /* initialize the command Tx endpoint */
    usbd_ep_setup (udev, &(cdc_config_desc.cdc_cmd_endpoint));

    /* initialize CDC handler structure */
    cdc_handler.packet_receive = 1U;
    cdc_handler.packet_sent = 1U;
    cdc_handler.receive_length = 0U;

    cdc_handler.line_coding = (acm_line){
        .dwDTERate   = 115200U,            /* 波特率 */
        .bCharFormat = 0U,                 /* 停止位,默认1位 */
        .bParityType = 0U,                 /* 校验位,默认无 */
        .bDataBits   = 0x08U               /* 数据位,默认8位 */
    };

    udev->dev.class_data[CDC_COM_INTERFACE] = (void *)&cdc_handler;

    return USBD_OK;
}

/*!
    \brief      deinitialize the CDC ACM device
    \param[in]  udev: pointer to USB device instance
    \param[in]  config_index: configuration index
    \param[out] none
    \retval     USB device operation status
*/
static uint8_t cdc_acm_deinit (usb_dev *udev, uint8_t config_index)
{
    /* deinitialize the data Tx/Rx endpoint */
    usbd_ep_clear (udev, CDC_DATA_IN_EP);
    usbd_ep_clear (udev, CDC_DATA_OUT_EP);

    /* deinitialize the command Tx endpoint */
    usbd_ep_clear (udev, CDC_CMD_EP);

    return USBD_OK;
}

/*!
    \brief      handle the CDC ACM class-specific requests
    \param[in]  udev: pointer to USB device instance
    \param[in]  req: device class-specific request
    \param[out] none
    \retval     USB device operation status
*/
static uint8_t cdc_acm_req (usb_dev *udev, usb_req *req)
{
    usb_cdc_handler *cdc = (usb_cdc_handler *)udev->dev.class_data[CDC_COM_INTERFACE];

    usb_transc *transc = NULL;

    switch (req->bRequest) {
    case SEND_ENCAPSULATED_COMMAND:
        /* no operation for this driver */
        break;

    case GET_ENCAPSULATED_RESPONSE:
        /* no operation for this driver */
        break;

    case SET_COMM_FEATURE:
        /* no operation for this driver */
        break;

    case GET_COMM_FEATURE:
        /* no operation for this driver */
        break;

    case CLEAR_COMM_FEATURE:
        /* no operation for this driver */
        break;

    case SET_LINE_CODING:
        transc = &udev->dev.transc_out[0];

        /* set the value of the current command to be processed */
        udev->dev.class_core->alter_set = req->bRequest;

        /* enable EP0 prepare to receive command data packet */
        transc->remain_len = req->wLength;
        transc->xfer_buf = cdc->cmd;
        break;

    case GET_LINE_CODING:
        transc = &udev->dev.transc_in[0];

        cdc->cmd[0] = (uint8_t)(cdc->line_coding.dwDTERate);
        cdc->cmd[1] = (uint8_t)(cdc->line_coding.dwDTERate >> 8);
        cdc->cmd[2] = (uint8_t)(cdc->line_coding.dwDTERate >> 16);
        cdc->cmd[3] = (uint8_t)(cdc->line_coding.dwDTERate >> 24);
        cdc->cmd[4] = cdc->line_coding.bCharFormat;
        cdc->cmd[5] = cdc->line_coding.bParityType;
        cdc->cmd[6] = cdc->line_coding.bDataBits;

        transc->xfer_buf = cdc->cmd;
        transc->remain_len = 7U;
        break;

    case SET_CONTROL_LINE_STATE:
        /* no operation for this driver */
        break;

    case SEND_BREAK:
        /* no operation for this driver */
        break;

    default:
        break;
    }

    return USBD_OK;
}

/*!
    \brief 在控制端点上收到的命令数据
    \param[in] udev：指向 USB 设备实例的指针
    \param[out] 无
    \retval USB 设备运行状态
*/
static uint8_t cdc_acm_ctlx_out (usb_dev *udev)
{
    usb_cdc_handler *cdc = (usb_cdc_handler *)udev->dev.class_data[CDC_COM_INTERFACE];

    if (udev->dev.class_core->alter_set != NO_CMD) {
        /* process the command data */
        cdc->line_coding.dwDTERate = (uint32_t)((uint32_t)cdc->cmd[0] | 
                                               ((uint32_t)cdc->cmd[1] << 8U) | 
                                               ((uint32_t)cdc->cmd[2] << 16U) | 
                                               ((uint32_t)cdc->cmd[3] << 24U));

        cdc->line_coding.bCharFormat = cdc->cmd[4];
        cdc->line_coding.bParityType = cdc->cmd[5];
        cdc->line_coding.bDataBits = cdc->cmd[6];

        udev->dev.class_core->alter_set = NO_CMD;
    }

    return USBD_OK;
}

/*!
    \brief 处理 CDC ACM 数据
    \param[in] udev：指向 USB 设备实例的指针
    \param[in] ep_num：端点标识符
    \param[out] 无
    \retval USB 设备运行状态
*/
static uint8_t cdc_acm_in (usb_dev *udev, uint8_t ep_num)
{
    usb_transc *transc = &udev->dev.transc_in[EP_ID(ep_num)];

    usb_cdc_handler *cdc = (usb_cdc_handler *)udev->dev.class_data[CDC_COM_INTERFACE];
  
    if ((0U == transc->xfer_len % transc->max_len) && (0U != transc->xfer_len)) {
        usbd_ep_send (udev, ep_num, NULL, 0U);
    } else {
        cdc->packet_sent = 1U;
    }

    return USBD_OK;
}

/*!
    \brief      handle CDC ACM data out
    \param[in]  udev: pointer to USB device instance
    \param[in]  ep_num: endpoint identifier
    \param[out] none
    \retval     USB device operation status
*/
static uint8_t cdc_acm_out (usb_dev *udev, uint8_t ep_num)
{
    usb_cdc_handler *cdc = (usb_cdc_handler *)udev->dev.class_data[CDC_COM_INTERFACE];
  
    cdc->packet_receive = 1U;
    cdc->receive_length = ((usb_core_driver *)udev)->dev.transc_out[ep_num].xfer_count;

    usbd_ep_recev (udev, CDC_DATA_OUT_EP, g_usb_rx_buffer, USB_USART_REC_LEN);

    cdc_vcp_data_rx(g_usb_rx_buffer, cdc->receive_length);
   
    return USBD_OK;
}


/**
 * @brief       处理从 USB 虚拟串口接收到的数据
 * @param       buf     : 接收数据缓冲区
 * @param       Len     : 接收到的数据长度
 * @retval      无
 */
/**
 * @brief USB CDC 接收回调（接收 FPGA 比特流数据）
 * @param buf  : 接收到的数据缓冲区
 * @param Len  : 数据长度
 */
// uint8_t rx_buf[512]; // 根据 Len 或实际情况选择大小，避免过大栈空间
// #define FLASH_BASE_ADDR    0x000000   // Flash写入起始地址
// #define FLASH_MAX_SIZE     0x1000000  // Flash最大容量：16MB
// #define FLASH_SECTOR_SIZE  4096       // 扇区大小：4KB
// #define USB_BUF_LEN        1024       // USB接收缓冲区大小

// static uint32_t flash_addr = FLASH_BASE_ADDR; // 当前Flash写入地址
// static uint32_t received_len = 0;             // 已接收总长度
// static uint32_t file_crc = 0;                 // CRC32校验值
static uint8_t rx_buf[USB_BUF_LEN];           // 临时读取缓冲
#define LED1_TOGGLE()   do{gpio_bit_toggle (GPIOA, GPIO_PIN_1); }while(0)       /* 翻转LED1 */


//.....................................................................
static inline uint32_t rb_count(void){ return (rb_w - rb_r) & (RB_SIZE-1); }
static inline int rb_push(const uint8_t* p, uint32_t n){
    for(uint32_t i=0;i<n;i++){
        uint32_t next = (rb_w + 1) & (RB_SIZE-1);
        if(next == rb_r) return -1; // full
        rb[rb_w] = p[i];
        rb_w = next;
    }
    return 0;
}
static inline int rb_pop(uint8_t* out){
    if(rb_r == rb_w) return -1;
    *out = rb[rb_r];
    rb_r = (rb_r + 1) & (RB_SIZE-1);
    return 0;
}
static inline int rb_peek(uint8_t* out, uint32_t idx){
    if(idx >= rb_count()) return -1;
    uint32_t pos = (rb_r + idx) & (RB_SIZE-1);
    *out = rb[pos];
    return 0;
}

/* XMODEM-CRC (多见的 0x1021，多项式，初值 0x0000) */
static uint16_t x_crc16(const uint8_t* data, uint32_t len){
    uint16_t crc = 0x0000;
    for(uint32_t i=0;i<len;i++){
        crc ^= ((uint16_t)data[i]) << 8;
        for(int b=0;b<8;b++){
            if(crc & 0x8000) crc = (crc<<1) ^ 0x1021;
            else             crc <<= 1;
        }
    }
    return crc;
}

/* 按需擦除（避免一次性全片擦）*/
static void ensure_erased(uint32_t addr, uint32_t len){
    uint32_t need_to = addr + len;
    while(flash_erased_to < need_to){
        uint32_t sec = flash_erased_to / FLASH_SECTOR_SIZE;
        norflash_erase_sector(sec);
        flash_erased_to = (sec + 1) * FLASH_SECTOR_SIZE;
    }
}
uint8_t verify_buf[1024]; // 最大 1K 包

uint32_t times = 0;
void xmodem_process(void)
{
    //读取出FLASH数据出来进行验证
    // norflash_read(verify_buf, x_addr, 1024);
    // 尚未开始：向对端发送 'C' 触发 CRC 模式
    if(!x_started){
        times++;
        if (times == 1000000)
        {
            times = 0;
            //xm_send_ctrl('C');   // 0x43
        }
        return;              // 下次再来
    }

    // 尝试解析一帧
    if(rb_count() == 0) return;

    uint8_t ch;
    // 处理 EOT（结束）
    rb_peek(&ch, 0);
    if(ch == EOT){
        rb_pop(&ch);        // 拿掉 EOT
        xm_send_ctrl(ACK);  // 确认结束
        // 这里可以写入最终校验/长度信息到头部
        return;
    }

    // 帧起始必须是 SOH/STX
    if(ch != SOH && ch != STX){
        rb_pop(&ch); // 丢弃杂字节
        return;
    }

    uint32_t need = (ch==SOH) ? (3 + 128 + 2) : (3 + 1024 + 2); // [SOH|STX][blk][~blk] + data + CRC
    if(rb_count() < need) return; // 数据还不够

    // 复制整帧出来便于校验
    for(uint32_t i=0;i<need;i++){
        rb_peek(&frame[i], i);
    }

    uint8_t blk     = frame[1];
    uint8_t blk_inv = frame[2];
    if((uint8_t)(blk ^ blk_inv) != 0xFF){
        // 头部坏了，丢 1 字节重同步
        rb_pop(&ch);
        xm_send_ctrl(NAK);
        return;
    }

    uint32_t paylen = (ch==SOH) ? 128 : 1024;
    uint8_t* payload = &frame[3];
    uint16_t crc_rx = ((uint16_t)frame[3+paylen] << 8) | frame[3+paylen+1];
    uint16_t crc_ok = x_crc16(payload, paylen);

    if(crc_rx != crc_ok){
        // CRC 错误，丢整帧并请求重发
        for(uint32_t i=0;i<need;i++) rb_pop(&ch);
        xm_send_ctrl(NAK);
        return;
    }

    // 通过 CRC：处理块号
    if(blk == x_expected){
        // 写入前确保已擦除
        ensure_erased(x_addr, paylen);
        norflash_write(payload, x_addr, paylen);

        // ====== 写入后验证 ======
        
        norflash_read(verify_buf, x_addr, paylen);
        uint16_t crc_verify = x_crc16(verify_buf, paylen);

        if(crc_verify != crc_ok){
            // Flash 回读校验失败，请求重发
            xm_send_ctrl(NAK);
            return; // 不更新 x_addr，不丢掉 frame，让对端重发
        }

        x_addr += paylen;
        x_expected++;  // 自然溢出保持 1..255
        xm_send_ctrl(ACK);
    }else if(blk == (uint8_t)(x_expected-1)){
        // 这是重发的上一帧，丢弃数据但 ACK 让发送端继续
        xm_send_ctrl(ACK);
    }else{
        // 块序错乱，请求重发当前帧
        xm_send_ctrl(NAK);
    }

    // 丢掉已处理的整帧
    for(uint32_t i=0;i<need;i++) rb_pop(&ch);
}
uint8_t res[USB_BUF_LEN];
/* 发送单字节控制码到 CDC（禁止任何 printf 混入） */
static void xm_send_ctrl(uint8_t c){ usb_printf(&c, 1); }
/* ==== CDC 回调：只入队，千万不要 printf/echo ==== */
void cdc_vcp_data_rx(uint8_t *buf, uint32_t Len)
{
    x_started = 1;
    if(Len == 0) return;

    for (size_t i = 0; i < Len; i++)
    {
        res[i] = buf[i];
    }

    // 特殊命令：0x55 全片擦 + 复位状态（可选）
    if(Len == 1 && buf[0] == 0x55){
        norflash_erase_chip();
        cdc_vcp_data_tx((uint8_t *)"Erase successful", 16);
        x_started = 0;
        x_expected = 1;
        x_addr = FLASH_BASE_ADDR;
        flash_erased_to = 0;
        // 不要在同 CDC 打印，避免扰动协议
        
        return;
    }

    // 把 CDC 收到的数据塞进环形缓冲
    //（满了可以丢弃或统计，视需求）
    if(rb_push(buf, Len) != 0){
        // 缓冲满：可以考虑发 CAN 终止，或丢弃
        // uint8_t can[2] = {CAN, CAN}; cdc_vcp_data_tx(can,2);
    }

    // 继续投递下一次 OUT
    usbd_ep_recev(&cdc_acm, CDC_DATA_OUT_EP, g_usb_rx_buffer, USB_BUF_LEN);
    //LED1_TOGGLE();  /* LED1闪烁,提示系统正在 */
    g_usb_usart_rx_sta = 1;//接收到数据
}

//.....................................................................

#define FLASH_TASK_QUEUE_LEN  8 // 最多缓存 8 块数据

typedef struct {
    uint8_t buffer[USB_BUF_LEN];
    uint32_t len;
    uint32_t addr;   // Flash 写入地址
    uint8_t valid;   // 是否有效，0=空闲, 1=待写
} flash_task_t;

flash_task_t flash_queue[FLASH_TASK_QUEUE_LEN];
volatile uint8_t queue_head = 0; // 写入队列头
volatile uint8_t queue_tail = 0; // 写入队列尾

uint8_t res[USB_BUF_LEN];

// 后台任务，每次循环处理队列中的一块数据
uint32_t time2;
void flash_write_process(void)
{
    if(queue_head == queue_tail){
        time2++;
        if (time2 == 1000000)
        {
            x_started = 0;
			time2 = 0;
        }
        
        return; // 队列空
    }


    flash_task_t *task = &flash_queue[queue_head];
    if(task->valid) {
        // 擦除对应扇区（按需）
        uint32_t sector_start = task->addr / FLASH_SECTOR_SIZE;
        uint32_t sector_end   = (task->addr + task->len - 1) / FLASH_SECTOR_SIZE;
        for(uint32_t s = sector_start; s <= sector_end; s++) {
            norflash_erase_sector(s);
        }

        // 写入 Flash
        norflash_write(task->buffer, task->addr, task->len);
        while (flash_busy_write_status()); // 确保写入完成
        task->valid = 0; // 标记完成

        // 可选：发送 ACK 或回传数据
        // cdc_vcp_data_tx(task->buffer, task->len);
    }

    queue_head = (queue_head + 1) % FLASH_TASK_QUEUE_LEN;
}
/**
 * @brief       通过 USB 发送数据
 * @param       data     : 要发送的数据缓冲区
 * @param       Len      : 数据长度
 * @retval      无
 */
void cdc_vcp_data_tx(uint8_t *data, uint32_t Len)
{
    usbd_ep_send (&cdc_acm, CDC_DATA_IN_EP, data, Len);
    delay_ms(10);   /* 等待一定时间再进行下一次发送 */
}


/**
 * @brief       USB虚拟串口的printf函数
 *   @note      通过USB VCP实现printf输出
 *              确保一次发送数据长度不超过USB_USART_REC_LEN字节
 * @param       格式化输出
 * @retval      无
 */
void usb_printf(char *fmt, ...)
{
    uint16_t i;
    va_list ap;
    va_start(ap, fmt);
    vsprintf((char *)g_usb_usart_printf_buffer, fmt, ap);
    va_end(ap);
    i = strlen((const char *)g_usb_usart_printf_buffer);    /* 此次发送数据的长度 */
    cdc_vcp_data_tx(g_usb_usart_printf_buffer, i);          /* 发送数据 */          
}
