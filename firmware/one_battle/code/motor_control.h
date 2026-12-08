/*
 * motor_control.h
 *
 *  Created on: 2025年10月13日
 *      Author: 25984
 */

#ifndef CODE_MOTOR_CONTROL_H_
#define CODE_MOTOR_CONTROL_H_
#include "zf_common_headfile.h"
#include "zf_driver_pwm.h"
#include "cpu0_main.h"
#include "zf_device_oled.h"
#include "PID.h"
#include "ImageMain.h"

extern PID_parameter SERVO;
void moto_r(int speed);
void moto_l(int speed);
void motor_L_init(PID_parameter* motor);
void motor_R_init(PID_parameter* motor);
void moto_control(void);
void CtrlMain(void);
extern uint8 diff_enabled; /* Default OFF. RAM-only menu switch. */
extern float diff_gain,diff_max_cut,diff_dead_duty;
extern int diff_direction; /* +1: positive servo offset reduces right target. */
extern volatile uint8 diff_active;
extern volatile float diff_cut;
void motor_targets_update(uint8 current_steering);
void scope_upload(void); // 主循环发送最新无线曲线，电机中断不发串口
extern int pwm_target_l,pwm_target_r;
extern int target_speed_l,target_speed_r,motor_pwm_limit;
extern float current_speed_l;
extern int current_speed_r;
extern volatile uint8 encoder_ready,motor_fault;
extern int encoder_left_sign,encoder_right_sign;
uint8 car_start(void);
void motor_fault_clear(void);
void car_stop(void);
extern volatile int32 l_motor_addup;
extern volatile int32 r_motor_addup;
void encoder_count_set(uint8 enabled); /* 1：测量/清零；0：退出，保持停车。 */
#endif /* CODE_MOTOR_CONTROL_H_ */
