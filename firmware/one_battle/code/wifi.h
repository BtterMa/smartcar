/*
 * WiFi.h
 *
 *  Created on: 2025��10��13��
 *      Author: 17714
 */

#ifndef CODE_WIFI_H_
#define CODE_WIFI_H_
#include "zf_common_headfile.h"
void Wifi_send(uint8 a);
void Wifi_receive(void);
void MyImgUpload(uart_index_enum uart_n,uint8 *upload_img, uint8 row, uint8 col);
void SendDataToScope(uart_index_enum uart_n,float* test,int number);
#endif /* CODE_WIFI_H_ */
