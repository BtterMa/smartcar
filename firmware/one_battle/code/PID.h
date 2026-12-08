/*
 * PID.h
 *
 *  Created on: 2025年10月16日
 *      Author: 25984
 */

#ifndef CODE_PID_H_
#define CODE_PID_H_
#include "zf_common_headfile.h"
//电机结构体
typedef struct
{
float Current;
float Target;
float Out;
float Bias_0;
float Bias_1;
float Bias_2;
float Bias_I;
float KP;
float KI;
float KD;
float P;
float I;
float D;
float PrOut;
float StepTarget;
}PID_parameter;

/* 两种PID均接收同一参数结构，调用前提供完整函数声明。 */
void ZPID(PID_parameter *Pidparameter);
void WPID(PID_parameter *Pidparameter);



#endif /* CODE_PID_H_ */
