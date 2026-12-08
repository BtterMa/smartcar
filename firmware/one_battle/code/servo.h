/*
 * servo.h
 *
 *  Created on: 2026年10月31日
 *      Author: pc
 */

#ifndef CODE_SERVO_H_
#define CODE_SERVO_H_
#include "PID.h"
#include "ImageMain.h"
extern volatile uint32 servo_duty;
extern float servo_error_raw, servo_error_filtered;
/* Per new CURRENT frame: 0.7 current error + 0.3 previous filtered error.
 * 1.0 disables smoothing; valid range is (0,1]. Smaller values add more lag. */
#ifndef SERVO_ERROR_ALPHA
#define SERVO_ERROR_ALPHA 0.7f
#endif
/* 内部alpha是当前权重；菜单HIST按历史成数显示：3=历史30%/当前70%。 */
extern float servo_error_alpha;
void servo_filter_reset(void);
/* 直行零点85为待实测初值；只改误差参考，不移动中线。 */
#define SERVO_REFERENCE_X 85
extern int target_posnum;


extern SYSTEM_PARAMETER sys_para;
#define servo (ATOM3_CH1_P33_5)
#define SERVO_CENTER_DUTY 823
/* 50Hz / 10000: 2us per count. User-selected +/-150us about 1646us.
 * Left 1496us extends the previously reported 1546us endpoint by 50us. */
#define SERVO_MIN_DUTY 748
#define SERVO_MAX_DUTY 898

void servo_init(PID_parameter* SERVO);
void servo_control(PID_parameter* SERVO);

#endif /* CODE_SERVO_H_ */
