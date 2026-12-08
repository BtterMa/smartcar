#include "zf_common_headfile.h"
#include "PID.h"
#include "servo.h"
#include "ImageMain.h"
#include <math.h>

PID_parameter SERVO;
float servo_pwm=0.0f;
float servo_error_raw=0.0f, servo_error_filtered=0.0f;
float servo_error_alpha=SERVO_ERROR_ALPHA;
int target_posnum=SERVO_REFERENCE_X;
volatile uint32 servo_duty=SERVO_CENTER_DUTY;
static uint32 consumed_sequence, consumed_tick;
static uint32 previous_interval_ticks;
static uint8 have_consumed, filter_ready, previous_current;
static float last_target;

void servo_filter_reset(void)
{
    have_consumed=filter_ready=previous_current=0;previous_interval_ticks=0;
}

void servo_init(PID_parameter* pid)
{
    memset(pid,0,sizeof(*pid));
    pid->Target=(float)target_posnum;
    pid->Current=pid->Target;
    pid->KP=3.3f; pid->KI=0; pid->KD=0.4f;
    consumed_sequence=0; consumed_tick=0;
    previous_interval_ticks=0;
    have_consumed=0; filter_ready=0; previous_current=0;
    last_target=pid->Target;
    servo_error_raw=0.0f; servo_error_filtered=0.0f;
}

void servo_control(PID_parameter* pid)
{
    uint32 sequence, tick, interval_ticks;
    uint8 state, valid, target_changed, sequence_reset, reset_history;
    float mid, target, error, alpha;
    /* 与ImageMain使用同一CPU0中断锁，取得同一帧输入。 */
    uint32 irq=interrupt_global_disable();
    sequence=image_sequence; tick=image_tick;
    state=image_mid_state; valid=image_mid_valid;
    mid=sys_para.MidLine; target=(float)target_posnum;
    interrupt_global_enable(irq);

    if(!steer_enabled || control_ticks-tick>50U){servo_filter_reset();return;}
    target_changed=(uint8)(target!=last_target);
    if(have_consumed && sequence==consumed_sequence && tick==consumed_tick && !target_changed) return;
    sequence_reset=(uint8)(have_consumed && sequence<=consumed_sequence);
    interval_ticks=have_consumed?tick-consumed_tick:0;
    consumed_sequence=sequence; consumed_tick=tick; have_consumed=1;
    last_target=target;
    /* 无观测不把默认94当作新测量，也不写入新舵机命令。 */
    if(!isfinite(mid) || mid<0.0f || mid>=(float)CAMERA_W ||
       !((state==IMAGE_MID_CURRENT && valid) || (state==IMAGE_MID_HELD && !valid))) {
        filter_ready=0; previous_current=0; previous_interval_ticks=0;
        return;
    }

    error=target-mid;
    servo_error_raw=error;
    alpha=servo_error_alpha;
    if(!(alpha>0.0f && alpha<=1.0f)) alpha=1.0f;
    reset_history=(uint8)(!filter_ready || (state==IMAGE_MID_CURRENT && !previous_current) || target_changed || sequence_reset);
    if(reset_history) {
        /* 首次、历史恢复及目标改变：重新建立误差与D历史。 */
        servo_error_filtered=error;
        pid->Bias_0=pid->Bias_1=pid->Bias_2=servo_error_filtered;
        previous_interval_ticks=0;
    } else if(state==IMAGE_MID_CURRENT) {
        servo_error_filtered+=alpha*(error-servo_error_filtered);
    }
    pid->Target=target;
    pid->Current=target-servo_error_filtered;
    if(state==IMAGE_MID_CURRENT) {
        WPID(pid);
        /* 保持原5ms控制的两步差分基准：10ms / 实际两图间隔。
         * tick单位5ms。间隔尚未建立、为零或时钟回退时不用D。 */
        if(!reset_history && interval_ticks>0 && interval_ticks<0x80000000U &&
           previous_interval_ticks>0 && previous_interval_ticks<0x80000000U) {
            pid->D*=2.0f/((float)interval_ticks+(float)previous_interval_ticks);
        } else pid->D=0.0f;
        previous_interval_ticks=(!reset_history && interval_ticks<0x80000000U)?interval_ticks:0;
        pid->Out=pid->P+pid->I+pid->D;
        previous_current=1;
    } else {
        /* 历史帧保留已滤波P，不重复计算D。 */
        pid->PrOut=pid->Out;
        pid->Bias_0=pid->Bias_1=pid->Bias_2=servo_error_filtered;
        pid->P=pid->KP*servo_error_filtered;
        pid->D=0.0f;
        pid->Out=pid->P+pid->I;
        previous_current=0;
        previous_interval_ticks=0;
    }
    filter_ready=1;
    float offset=pid->P+pid->D;
    /* Final duty clamp below owns the full configured steering envelope. */
    servo_pwm=offset;
    float duty=SERVO_CENTER_DUTY+servo_pwm;
    if(duty<SERVO_MIN_DUTY)duty=SERVO_MIN_DUTY;
    if(duty>SERVO_MAX_DUTY)duty=SERVO_MAX_DUTY;
    servo_duty=(uint32)duty;
    pwm_set_duty(servo,servo_duty);
}
