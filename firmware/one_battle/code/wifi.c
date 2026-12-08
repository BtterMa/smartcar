/*
 * WiFi.c
 *
 *  Created on: 2025年10月13日
 *      Author: 17714
 */

#include "zf_common_headfile.h"

void Wifi_send(uint8 a)
{
    uart_write_byte(UART_3, a);
}

void Wifi_receive(void)
{
    uint8 a;
    //读取串口接收的信息
    uart_query_byte (UART_3, &a);
    oled_show_uint (0,0,a,8);

}


//采图（数组型数据波形）
//波特率为115200
//参数：串口号 数组 元素个数（控制在10个内）
//示例：float data[10]={数据1,数据2,数据3};SendDataToScope(UART_3, data, 3)
void SendDataToScope(uart_index_enum uart_n,float* test,int number)
    {
        uint8 var_num=(char)number;
        uint8 cmdf[7] ={ 0x55, 0xaa, 0x11, 0x55, 0xaa, 0xff, 0x01 };
        uint8 cmdr = 0x01;
        uint8 begin_cmd[3] ={ 0x55, 0xaa, 0x11 };
        /*! 帧头 */
        uart_write_buffer(uart_n, begin_cmd, sizeof(begin_cmd));
        /*! 数据个数 */
        uart_write_buffer(uart_n, cmdf, sizeof(cmdf));
        uart_write_buffer(uart_n, &var_num, 1);
        /*! 发送数据 */
        uart_write_buffer(uart_n, (uint8*)(test), var_num * 4U);
        /*! 帧尾 */
        uart_write_buffer(uart_n, &cmdr, 1);
    }

//采图(摄像头)
//波特率为1152000
//图像宽度和高度来自文件zf_device_mt9v03x.h配置 row(高度):120 col(宽度):188;
//示例：MyImgUpload(UART_3，&mt9v03x_image[0][0], 120, 188);
void MyImgUpload(uart_index_enum uart_n,uint8 *upload_img, uint8 row, uint8 col)
{
    //更改波特率115200
    uart_init(UART_3,1152000,UART3_TX_P15_6,UART3_RX_P15_7);
    uint8 cmd = 3, icmd = ~3;
    uint8 cmdf[2] = { cmd, icmd };
    uint8 cmdr[2] ={ icmd, cmd };
/*! 发送帧头 */
    uart_write_buffer(uart_n, cmdf, sizeof(cmdf));
/*! 发送数据 */
    uart_write_buffer(uart_n, upload_img, row * col);
/*! 发送帧尾 */
    uart_write_buffer(uart_n, cmdf, sizeof(cmdr));
}

