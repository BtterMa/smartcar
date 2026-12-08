/*
 * motor_control.c
 *
 *  Created on: 2025年10月13日
 *      Author: 25984
 */
#include  "motor_control.h"
#include "image.h"
#include "wifi.h"
#include "servo.h"
#include <stdint.h>
#include <math.h>
extern volatile uint32_t set_car_to_go;//控制发车的参数
extern uint32_t out_course;
int max_speed=15000/68*16/60*(3.14*64);// 15000为空载转速，mm/s
//目标速度及当前
int pwm_target_l=1500,pwm_target_r=1500;
int target_speed_l=120;
int target_speed_r=120;
float current_speed_l=0;
int pre_current_speed_l=0;
int pre_current_speed_r=0;

int current_speed_r=0;
/* 手转测量：累加方向修正后的原始计数，不累加滤波值。 */
volatile int32 l_motor_addup=0;
volatile int32 r_motor_addup=0;
static volatile uint8 encoder_measuring=0;
volatile uint8 encoder_ready=0,motor_fault=0; /* 没接编码器时禁止进入RUN。 */
int encoder_left_sign=-1,encoder_right_sign=1,motor_pwm_limit=5000;
static uint16 no_feedback_l,no_feedback_r;
/* Optional inner-wheel reduction. Targets are forward PWM duty counts in the active open-loop drive.
 * Positive final servo offset turns right with this car's reported wiring.
 * The inherited polynomial is empirical, not calibrated wheel-angle geometry. */
uint8 diff_enabled=0;
float diff_gain=.5f,diff_max_cut=.20f,diff_dead_duty=5.0f;
int diff_direction=1;
volatile uint8 diff_active=0;
volatile float diff_cut=0.0f;
//左电机PID
PID_parameter motor_l;
PID_parameter* MOTOR_L=&motor_l;
//右电机PID
PID_parameter motor_r;
PID_parameter* MOTOR_R=&motor_r;

extern int image_tag;
/* 无线曲线每4次5ms控制更新一次；只保留最新快照，不在中断里等待串口。 */
static volatile uint8 scope_pending = 0U;
static volatile float scope_sample[6];
void motor_L_init(PID_parameter* motor)
{
    motor->Target=0;
    motor->KP=35;//8.6
    motor->KI=1.9;//0.004
    motor->KD=0;
    motor->Out=0;
}
void motor_R_init(PID_parameter* motor)
{
    motor->Target=0;
    motor->KP=35;
    motor->KI=1.9;
    motor->KD=0;
    motor->Out=0;
}
void moto_l(int speed)
{
    if(speed>0)
    {
        pwm_set_duty(L_A,speed);
        pwm_set_duty(L_B,0);
    }
    else
    {
        pwm_set_duty(L_A,0);
        pwm_set_duty(L_B,(-speed));
    }
}
void moto_r(int speed)
{
    if(speed>0)
    {
        pwm_set_duty(R_A,speed);
        pwm_set_duty(R_B,0);
    }
    else
    {
        pwm_set_duty(R_A,0);
        pwm_set_duty(R_B,(-speed));
    }
}
static void motor_clear(PID_parameter *p)
{
    p->Target=p->Out=p->Bias_0=p->Bias_1=p->Bias_2=0;
    p->P=p->I=p->D=p->PrOut=0;
}
static int32 add_count(int32 total,int delta)
{
    if(delta>0 && total>INT32_MAX-delta)return INT32_MAX;
    if(delta<0 && total<INT32_MIN-delta)return INT32_MIN;
    return total+delta;
}
void moto_control(void)
{
    /* Encoder observation is optional and NEVER feeds the active drive. */
    if(encoder_measuring){
        int left=(int)encoder_get_count(TIM2_ENCODER)*encoder_left_sign;
        int right=(int)encoder_get_count(TIM6_ENCODER)*encoder_right_sign;
        encoder_clear_count(TIM2_ENCODER);encoder_clear_count(TIM6_ENCODER);
        pre_current_speed_l=(int)current_speed_l;pre_current_speed_r=current_speed_r;
        current_speed_l=(float)left;current_speed_r=right;
        l_motor_addup=add_count(l_motor_addup,left);r_motor_addup=add_count(r_motor_addup,right);
        MOTOR_L->Current=.8f*(float)left+.2f*(float)pre_current_speed_l;
        MOTOR_R->Current=.8f*(float)right+.2f*(float)pre_current_speed_r;
    }
    if(!set_car_to_go || out_course || encoder_measuring || motor_fault){
        motor_clear(MOTOR_L);motor_clear(MOTOR_R);moto_l(0);moto_r(0);return;
    }
    /* Forward open-loop duty. No ZPID and no feedback timeout. */
    float left=MOTOR_L->Target,right=MOTOR_R->Target;
    int limit=motor_pwm_limit;if(limit<0)limit=0;if(limit>5000)limit=5000;
    if(!isfinite(left)||left<0)left=0;if(left>limit)left=(float)limit;
    if(!isfinite(right)||right<0)right=0;if(right>limit)right=(float)limit;
    MOTOR_L->Out=left;MOTOR_R->Out=right;
    moto_l((int)left);moto_r((int)right);
}
/* 只从主循环调用：短暂关中断复制6通道，恢复中断后再发送。 */
void scope_upload(void)
{
    float sample[6];
    uint32 interrupt_state = interrupt_global_disable();
    uint8 pending = scope_pending;
    if (pending)
    {
        for (uint8 i = 0U; i < 6U; ++i)
            sample[i] = scope_sample[i];
        scope_pending = 0U;
    }
    interrupt_global_enable(interrupt_state);
    if (pending && image_tag == 0)
        SendDataToScope(UART_3, sample, 6);
}

void car_stop(void)
{
    uint32 state=interrupt_global_disable();
    set_car_to_go=0;steer_enabled=0;diff_active=0;diff_cut=0.0f;
    motor_clear(MOTOR_L);motor_clear(MOTOR_R);moto_l(0);moto_r(0);
    servo_filter_reset();servo_duty=SERVO_CENTER_DUTY;pwm_set_duty(servo,SERVO_CENTER_DUTY);
    interrupt_global_enable(state);
}
uint8 car_start(void)
{
    uint32 irq=interrupt_global_disable();
    if(encoder_measuring || motor_fault || out_course ||
       !image_mid_valid || control_ticks-image_tick>50U ||
       (pwm_target_l<=0 && pwm_target_r<=0)){
        interrupt_global_enable(irq);return 0;
    }
    motor_clear(MOTOR_L);motor_clear(MOTOR_R);no_feedback_l=no_feedback_r=0;
    servo_filter_reset();steer_enabled=1;set_car_to_go=1;
    interrupt_global_enable(irq);return 1;
}
void motor_fault_clear(void)
{
    uint32 irq=interrupt_global_disable();car_stop();motor_fault=0;out_course=0;
    no_feedback_l=no_feedback_r=0;interrupt_global_enable(irq);
}
/* 进入/清零/退出测量均原子执行；只清运行状态，保留用户PID增益。 */
void encoder_count_set(uint8 enabled)
{
    uint32 state=interrupt_global_disable();
    PID_parameter *motors[2]={MOTOR_L,MOTOR_R};
    car_stop();
    encoder_measuring=enabled;
    l_motor_addup=0; r_motor_addup=0;
    encoder_clear_count(TIM2_ENCODER); encoder_clear_count(TIM6_ENCODER);
    current_speed_l=0; current_speed_r=0;
    pre_current_speed_l=0; pre_current_speed_r=0;
    for(uint8 i=0;i<2;i++) {
        PID_parameter clean={0};
        clean.KP=motors[i]->KP; clean.KI=motors[i]->KI; clean.KD=motors[i]->KD;
        *motors[i]=clean;
    }
    moto_l(0); moto_r(0);
    scope_pending=0;
    interrupt_global_enable(state);
}

/* Always rebuild from the individual base targets: never accumulate a cut.
 * Ineligible image/steering withdraws differential only; existing stop logic
 * still owns permission to drive. stale/invalid observations stop in CtrlMain. */
void motor_targets_update(uint8 current_steering)
{
    float turn,u,p,ratio,cut,cap,dead,gain;
    diff_active=0;diff_cut=0.0f;
    MOTOR_L->Target=MOTOR_R->Target=0.0f;
    if(!set_car_to_go || out_course || encoder_measuring || motor_fault)return;
    MOTOR_L->Target=(float)pwm_target_l;MOTOR_R->Target=(float)pwm_target_r;
    if(!diff_enabled || !current_steering || !steer_enabled || !image_mid_valid ||
       image_mid_state!=IMAGE_MID_CURRENT || control_ticks-image_tick>50U)return;
    gain=diff_gain;cap=diff_max_cut;dead=diff_dead_duty;
    if(!isfinite(gain)||!isfinite(cap)||!isfinite(dead)||gain<=0.0f||cap<=0.0f ||
       (diff_direction!=1 && diff_direction!=-1) ||
       servo_duty<SERVO_MIN_DUTY || servo_duty>SERVO_MAX_DUTY)return;
    if(gain>1.0f)gain=1.0f;
    if(cap>.50f)cap=.50f;
    if(dead<0.0f)dead=0.0f;
    if(dead>60.0f)dead=60.0f;
    turn=((float)servo_duty-(float)SERVO_CENTER_DUTY)*(float)diff_direction;
    if(turn>dead)turn-=dead;else if(turn< -dead)turn+=dead;else return;
    u=-turn;if(u>65.0f)u=65.0f;if(u< -65.0f)u=-65.0f;
    p=2.8179e-05f*u*u+.0065f*u+.9952f;
    ratio=u>0.0f?.9952f/p:p/.9952f;
    cut=gain*(1.0f-ratio);
    if(cut<0.0f)cut=0.0f;if(cut>cap)cut=cap;
    if(cut<=0.0f)return;
    if(turn>0.0f)MOTOR_R->Target*=1.0f-cut;
    else MOTOR_L->Target*=1.0f-cut;
    diff_cut=cut;diff_active=1;
}

void CtrlMain(void)
{
    uint32 sequence;
    ++control_ticks;
    if(set_car_to_go && (!image_mid_valid || control_ticks-image_tick>50U)){
        motor_fault=3;out_course=1;car_stop();
    }
    /* Allocate from this tick's final limited steering command, before PI.
     * If image publication changed during steering consumption, skip the cut. */
    sequence=image_sequence;
    servo_control(&SERVO);
    motor_targets_update((uint8)(sequence==image_sequence));
    moto_control();
}
