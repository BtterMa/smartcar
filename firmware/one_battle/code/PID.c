/*
 * PID.c
 *
 *  Created on: 2025年10月16日
 *      Author: 25984
 */
#include "PID.h"
//增量式
void ZPID(PID_parameter* Pidparameter)
{
//保存上一次偏差
(*Pidparameter).PrOut=(*Pidparameter).Out;
(*Pidparameter).Bias_2=(*Pidparameter).Bias_1;
(*Pidparameter).Bias_1=(*Pidparameter).Bias_0;
//计算偏差
(*Pidparameter).Bias_0 = (*Pidparameter).Target - (*Pidparameter).Current;
//计算PID
(*Pidparameter).P = (*Pidparameter).KP * ( (*Pidparameter).Bias_0 -
(*Pidparameter).Bias_1);
(*Pidparameter).I = (*Pidparameter).KI * (*Pidparameter).Bias_0;
(*Pidparameter).D = (*Pidparameter).KD * ( (*Pidparameter).Bias_0 - 2 *
(*Pidparameter).Bias_1 + (*Pidparameter).Bias_2) ;
(*Pidparameter).Out += (*Pidparameter).P+(*Pidparameter).I+
(*Pidparameter).D;
}

//位置式
void WPID(PID_parameter *Pidparameter)
{
// 每张有效新图更新P；D保留原两帧差分尺度，I折半以保持名义累计速率。
(*Pidparameter).Bias_2=(*Pidparameter).Bias_1;
//保存上一次偏差
(*Pidparameter).PrOut=(*Pidparameter).Out;
(*Pidparameter).Bias_1=(*Pidparameter).Bias_0;
//计算偏差
(*Pidparameter).Bias_0 = (*Pidparameter).Target - (*Pidparameter).Current;
//(*Pidparameter).Bias_I +=(*Pidparameter).Bias_0;
//计算PID
(*Pidparameter).P = (*Pidparameter).KP * (*Pidparameter).Bias_0;
(*Pidparameter).I += 0.5f * (*Pidparameter).KI * (*Pidparameter).Bias_0;
(*Pidparameter).D = (*Pidparameter).KD * ( (*Pidparameter).Bias_0 -
(*Pidparameter).Bias_2 );
(*Pidparameter).Out = (*Pidparameter).P+(*Pidparameter).I+(*Pidparameter).D;
}


