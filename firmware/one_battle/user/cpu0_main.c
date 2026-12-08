/*********************************************************************************************************************
* TC264 Opensourec Library 即（TC264 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 TC264 开源库的一部分
*
* TC264 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          cpu0_main
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          ADS v1.10.2
* 适用平台          TC264D
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2022-09-15       pudding            first version
********************************************************************************************************************/
#include "zf_common_headfile.h"
#include "cpu0_main.h"
#include "isr_config.h"
#include "image.h"
#include "ImageMain.h"
#include "motor_control.h"
#include "servo.h"
#include "car_ui.h"
#include "param_store.h"
#include <stdio.h>
#pragma section all "cpu0_dsram"

// 将本语句与#pragma section all restore语句之间的全局变量都放在CPU0的RAM中
#define LED1 (P23_1)

#define DIP_SW1 (P11_3)
#define DIP_SW2 (P13_3)
#define DIP_SW3 (P11_2)
#define DIP_SW4 (P13_2)


uint32_t change_mode_num=0;//菜单参数挡位
uint32_t current_set_mode;//当前设置的挡位

float data[10]={0,1,2};
volatile uint32_t set_car_to_go=0;
uint32_t out_course=0;
int image_tag=0;
extern SYSTEM_PARAMETER sys_para;
extern PID_parameter SERVO;
extern PID_parameter* MOTOR_L;
extern PID_parameter* MOTOR_R;
extern int target_speed_r;
extern int target_speed_l;
extern uint8_t threshold;
int32_t pwm=SERVO_CENTER_DUTY;//调整差速时使用，平时作为气氛组

// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设
// **************************** 代码区域 ****************************
int core0_main(void)
{
    clock_init();                   // 获取时钟频率<务必保留>
    debug_init();                   // 初始化默认调试串口
    // 此处编写用户代码 例如外设初始化代码等

    //按键检测变量
    gpio_pin_enum DIP_SW[]={DIP_SW1,DIP_SW2,DIP_SW3,DIP_SW4};
    gpio_pin_enum BUTTON[]={BUTTON_LF,BUTTON_DN,BUTTON_RT,BUTTON_OK,BUTTON_UP};


    //菜单显示
    // 此处编写用户代码 例如外设初始化代码等
    //摄像头初始化
     sys_para.forward=3;
     sys_para.MidLine=94;
     mt9v03x_init();
    //电机初始化
    //占空比百分之（第三个参数）/PWM_DUTY_MAX*100,PWM_DUTY_MAX宏定义在zf_driver_pwm.h  默认为10000
          pwm_init(R_A, 20000, 0);
          pwm_init(R_B, 20000, 0);
          pwm_init(L_A, 20000, 0);
          pwm_init(L_B, 20000, 0);
          motor_L_init(MOTOR_L);
          motor_R_init(MOTOR_R);

          //编码器初始化
          encoder_dir_init(TIM6_ENCODER,TIM6_ENCODER_CH1_P20_3,TIM6_ENCODER_CH2_P20_0);
          encoder_dir_init(TIM2_ENCODER,TIM2_ENCODER_CH1_P33_7, TIM2_ENCODER_CH2_P33_6);
       //舵机初始化
          pwm_init(servo, 50, SERVO_CENTER_DUTY);
          servo_init(&SERVO);
    //按键检测初始化
    for(int i=0;i<4;i++)
      {
      gpio_init(DIP_SW[i],GPI,1,GPI_FLOATING_IN);
      }
     for(int i=0;i<5;i++)
      {
      gpio_init(BUTTON[i],GPI,1,GPI_PULL_UP);
       }
     //OLED初始化
        oled_init();
        car_ui_init();
     //菜单初始化
        sys_para.forward=3;
//        menu_init();
         param_boot_load(); /* After all defaults; before the control PIT. */


//串口初始化
       uart_init(UART_3,115200,UART3_TX_P15_6,UART3_RX_P15_7); // 沿用本车双ESP接法
        //中断初始化
    pit_init(CCU60_CH0, 5000);//控制率中断
    cpu_wait_event_ready();         // 等待所有核心初始化完毕
    while (TRUE)
    {
        car_ui_poll();
        scope_upload();
        system_delay_ms(1);
    }
}
#pragma section all restore

