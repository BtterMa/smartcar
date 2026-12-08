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
* 文件名称          cpu1_main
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
#include "image.h"
#include "motor_control.h"

#pragma section all "cpu1_dsram"
/* Single owner: DMA -> CPU1 -> CPU0. No raw frame is overwritten while busy. */
enum { FRAME_IDLE, FRAME_READY, FRAME_DONE, FRAME_DISPLAY };
/* Snapshot lives at global DSPR0 address; the existing mailbox owns it.
 * CPU0 writes only IDLE, CPU1 reads only READY; no extra frame allocation. */
#pragma section all restore
#pragma section all "cpu0_dsram"
#pragma section all restore
#pragma section all "cpu1_dsram"
uint8_t frame_threshold=200, frame_running=0;
uint32_t frame_insight=65,frame_preview_rows=12;
float frame_preview_mix=0.25f;
float frame_out_ratio=0.65f;
volatile uint32 image_process_us;
uint32 image_latency_ms; /* Capture to CPU0 consumption, 5ms resolution. */

/* CPU0 DMA callback, only after the camera driver's second/full-frame segment. */


void core1_main(void)
{
    disable_Watchdog();
    interrupt_global_enable(0);
    cpu_wait_event_ready();
    while(TRUE)
    {

    }
}
#pragma section all restore
