//#include "pose_calc_exmc.h"
//#include "gd32f4xx_timer.h"
//#include "gd32f4xx.h"  
//#include "gd32f4xx_misc.h"  

//#define TIMER0_IRQn 28
//// 定时器0初始化
//void timer0_init(void) {
//    rcu_periph_clock_enable(RCU_TIMER0);
//    timer_parameter_struct timer_initpara;
//    
//    // 初始化定时器参数结构体
//    timer_struct_para_init(&timer_initpara);
//    timer_initpara.prescaler = 16799;  // 168MHz / 16800 = 10kHz
//    timer_initpara.period = 99;        // 10kHz / 100 = 100Hz
//    timer_initpara.counterdirection = TIMER_COUNTER_UP;
//    timer_initpara.clockdivision = TIMER_CKDIV_DIV1;  // 时钟分频
//    timer_initpara.repetitioncounter = 0;
//    
//    // 调用库函数初始化定时器
//    timer_init(TIMER0, &timer_initpara);
//    
//    // 使能更新中断
//    timer_interrupt_enable(TIMER0, TIMER_INT_UP);
//    // 配置中断优先级（参数1：IRQn_Type类型，与库函数匹配）
//    nvic_irq_enable(TIMER0_IRQn, 1, 0);
//    
//    // 使能定时器
//    timer_enable(TIMER0);
//}

//// 定时器0中断服务函数
//void TIMER0_IRQHandler(void) {
//    if(timer_interrupt_flag_get(TIMER0, TIMER_INT_FLAG_UP) != RESET) {
//        task_100hz();  // 执行100Hz任务
//        timer_interrupt_flag_clear(TIMER0, TIMER_INT_FLAG_UP);  // 清除中断标志
//    }
//}

//int main(void) {
//    exmc_init();    // 初始化EXMC并行总线
//    usart5_init();  // 初始化USART5（Type-C连接电脑）

//    // 启动提示
//    usart5_send_string("=== GD32-FPGA并行总线测试（USART5） ===\r\n");
//    usart5_send_string("测试地址对应预期数据：\r\n");
//    usart5_send_string("0x20 → 0x01\r\n");
//    usart5_send_string("0x21 → 0x02\r\n");
//    usart5_send_string("0x22 → 0x03\r\n");
//    usart5_send_string("请输入指令（如READ 0x20）测试：\r\n");

//    while(1) {}
//}
#include "gd32f4xx.h"
#include "pull_wire_position.h"
#include <stdint.h>

/**************************函数声明**************************/
uint8_t system_clock_init(void);
void main_loop_process(void);

/**************************主函数**************************/
int main(void) {
    // 初始化系统时钟（168MHz HCLK，必须优先执行）
    if (system_clock_init() != 0) {
        // 时钟初始化失败，进入死循环
        while (1);
    }

    // 初始化核心外设
    EXMC_Init();         // 初始化EXMC，用于与FPGA通信
    Timer_100Hz_Init();  // 初始化100Hz定时器，触发周期数据处理

    // 传感器基准值校准（拉线未拉出时执行，失败则持续重试）
    while (Sensor_CalibrateBase() != 0);

    // 主循环（仅监控核心状态，无冗余逻辑）
    while (1) {
        main_loop_process();
    }
}

/**************************系统时钟初始化（HCLK=168MHz)**************************/
uint8_t system_clock_init(void) {
    ErrStatus pll_status;

    /**********使能外部高速晶振HXTAL并等待稳定 **********/
    rcu_osci_on(RCU_HXTAL);
    if (rcu_osci_stab_wait(RCU_HXTAL) != SUCCESS) {
        return 1; // HXTAL启动失败
    }

    /**********配置PLL参数（HXTAL=8MHz → PLLP=168MHz）**********/
    // 参数说明：
    // pll_src:  PLL时钟源 → RCU_PLLSRC_HXTAL（外部8MHz晶振）
    // pll_psc:  PLL输入分频 → 2（8MHz/2=4MHz）
    // pll_n:    PLL倍频 → 336（4MHz*336=1344MHz）
    // pll_p:    PLLP输出分频 → 8（1344MHz/8=168MHz，HCLK）
    // pll_q:    PLLQ输出分频 → 7（1344MHz/7=192MHz，备用）
    pll_status = rcu_pll_config(RCU_PLLSRC_HXTAL, 2, 336, 8, 7);
    if (pll_status != SUCCESS) {
        return 2; // PLL参数配置失败
    }

    /********** 使能PLL并等待稳定 **********/
    rcu_osci_on(RCU_PLL_CK);
    if (rcu_osci_stab_wait(RCU_PLL_CK) != SUCCESS) {
        return 3; // PLL启动失败
    }

    /**********配置系统时钟树分频**********/
    rcu_ahb_clock_config(RCU_AHB_CKSYS_DIV1);    // AHB分频: 1 → HCLK=168MHz
    rcu_apb1_clock_config(RCU_APB1_CKAHB_DIV4); // APB1分频: 4 → PCLK1=42MHz（≤42MHz）
    rcu_apb2_clock_config(RCU_APB2_CKAHB_DIV2); // APB2分频: 2 → PCLK2=84MHz（≤84MHz）

    /**********切换系统时钟源为PLLP并等待切换完成**********/
    rcu_system_clock_source_config(RCU_CKSYSSRC_PLLP);
    while (rcu_system_clock_source_get() != RCU_SCSS_PLLP) {
        // 等待时钟源切换完成
    }

    return 0; // 时钟初始化成功
}

/**************************循环处理函数**************************/
void main_loop_process(void) {
    // 仅保留空函数，核心数据处理（读取/计算/回传）在TIMER2中断中执行
    // 可在此添加非实时性调试逻辑（如串口打印坐标），不影响核心功能
}


