/* Five-way OLED menu. Explicit SAVE PARAMS persists all adjustable values. */
#include "zf_common_headfile.h"
#include "car_ui.h"
#include "ImageMain.h"
#include "motor_control.h"
#include "servo.h"
#include "param_store.h"
#include <stdio.h>
#include <math.h>

extern volatile uint32_t set_car_to_go;
extern uint32_t out_course;
extern int image_tag;
extern PID_parameter *MOTOR_L,*MOTOR_R;
extern int target_speed_l,target_speed_r;
enum { HOME,PREVIEW,SERVO_PAGE,MOTOR_PAGE,POINT_PAGE,ENC_MON,ENC_SET,DIFF_PAGE };
enum { K_NONE,K_UP,K_DN,K_LF,K_RT,K_OK };
static uint8 page,selected,previous,candidate;
static uint32 key_tick,draw_tick;
static uint8 screen[40][128];
static char notice[22];
static void draw(void);

static void line(unsigned y,const char *text)
{
    char padded[22];snprintf(padded,sizeof padded,"%-21.21s",text);
    oled_show_string(0,(uint16)y,padded);
}
static int count(void)
{
    switch(page){case HOME:return 10;case SERVO_PAGE:return 5;case MOTOR_PAGE:return 5;
    case DIFF_PAGE:return 6;case POINT_PAGE:return 3;case ENC_SET:return 4;default:return 1;}
}
static void enter(uint8 next)
{
    car_stop();page=next;selected=0;image_tag=(next==PREVIEW);
    notice[0]=0;draw_tick=control_ticks-20U;
}
void car_ui_init(void)
{
    page=HOME;selected=previous=candidate=0;key_tick=control_ticks;
    draw_tick=control_ticks-20U;notice[0]=0;image_tag=0;car_stop();
}
/* HIST表示历史滤后误差占几成；内部alpha仍表示当前误差权重。 */
static int history_tenths(void)
{
    float a=servo_error_alpha;
    if(!(a>0.0f && a<=1.0f))a=SERVO_ERROR_ALPHA;
    return (int)((1.0f-a)*10.0f+0.5f);
}
static void adjust(int sign)
{
    float *value=0,step=0,low=0,high=0;
    uint32 irq=interrupt_global_disable();
    if(page==SERVO_PAGE){
        if(selected==0){value=&SERVO.KP;step=.1f;high=20;}
        if(selected==1){value=&SERVO.KD;step=.01f;high=10;}
        if(selected==2){target_posnum+=sign;if(target_posnum<0)target_posnum=0;if(target_posnum>187)target_posnum=187;}
        if(selected==3){
            int past=history_tenths()+sign;
            if(past<0)past=0;
            if(past>9)past=9; /* 至少保留10%当前误差，避免历史完全冻结。 */
            servo_error_alpha=(float)(10-past)/10.0f;
        }
    }else if(page==MOTOR_PAGE){
        if(selected<=2){
            if(selected!=2){pwm_target_l+=sign*100;if(pwm_target_l<0)pwm_target_l=0;if(pwm_target_l>5000)pwm_target_l=5000;}
            if(selected!=1){pwm_target_r+=sign*100;if(pwm_target_r<0)pwm_target_r=0;if(pwm_target_r>5000)pwm_target_r=5000;}
        }
        if(selected==3){motor_pwm_limit+=sign*100;if(motor_pwm_limit<100)motor_pwm_limit=100;if(motor_pwm_limit>5000)motor_pwm_limit=5000;}
    }else if(page==POINT_PAGE){
        if(selected==0){int row=(int)image_control_row+sign;if(row<FAR_LINE)row=FAR_LINE;if(row>NEAR_LINE)row=NEAR_LINE;image_control_row=(uint8)row;}
        if(selected==1)sys_para.forward+=(float)sign;
        if(sys_para.forward<1)sys_para.forward=1;
        if(sys_para.forward>(float)((int)image_control_row-FAR_LINE+1))sys_para.forward=(float)((int)image_control_row-FAR_LINE+1);
        if(selected<2){image_control_reset();servo_filter_reset();}
    }else if(page==DIFF_PAGE){
        if(selected==0)diff_enabled=(uint8)(sign>0);
        if(selected==1){value=&diff_gain;step=.05f;high=1;}
        if(selected==2){value=&diff_max_cut;step=.05f;high=.5f;}
        if(selected==3){value=&diff_dead_duty;step=1;high=30;}
        if(selected==4)diff_direction=sign>0?1:-1;
    }else if(page==ENC_SET){
        /* Encoder READY is not an active drive gate. */
        if(selected==1)encoder_left_sign=sign>0?1:-1;
        if(selected==2)encoder_right_sign=sign>0?1:-1;
    }
    if(value){if(!isfinite(*value))*value=low;*value+=(float)sign*step;if(*value<low)*value=low;if(*value>high)*value=high;}
    if(page==SERVO_PAGE)servo_filter_reset();
    interrupt_global_enable(irq);
}
static void key_action(uint8 key)
{
    if(set_car_to_go){if(key==K_DN||key==K_OK){car_stop();snprintf(notice,sizeof notice,"STOPPED");}return;}
    if(page==PREVIEW){
        if(key==K_DN||key==K_OK){enter(HOME);return;}
        if(key==K_UP){steer_enabled=(uint8)!steer_enabled;servo_filter_reset();if(!steer_enabled)pwm_set_duty(servo,SERVO_CENTER_DUTY);}
        if(key==K_LF||key==K_RT){uint8 old=page;page=POINT_PAGE;selected=0;adjust(key==K_RT?1:-1);page=old;}
        return;
    }
    if(page==ENC_MON){if(key==K_UP)encoder_count_set(1);if(key==K_DN||key==K_OK){encoder_count_set(0);enter(HOME);}return;}
    if(key==K_UP)selected=(uint8)((selected+count()-1)%count());
    if(key==K_DN)selected=(uint8)((selected+1)%count());
    if(key==K_LF||key==K_RT)adjust(key==K_RT?1:-1);
    if(key!=K_OK)return;
    if(page!=HOME){if(selected==(uint8)(count()-1))enter(HOME);return;}
    switch(selected){
    case 0:enter(PREVIEW);break;case 1:enter(SERVO_PAGE);break;case 2:enter(MOTOR_PAGE);break;
    case 3:enter(POINT_PAGE);break;case 4:enter(ENC_MON);encoder_count_set(1);break;
    case 5:enter(ENC_SET);break;
    case 6:snprintf(notice,sizeof notice,"%s",car_start()?"RUN: DN/OK STOP":"CHECK LINE/FAULT/PWM");break;
    case 8:enter(DIFF_PAGE);break;
    case 9:
        snprintf(notice,sizeof notice,"SAVING PARAMS...");draw();
        (void)param_save_current();
        snprintf(notice,sizeof notice,"%s",param_store_message());draw();break;
    case 7:motor_fault_clear();snprintf(notice,sizeof notice,"FAULT CLEARED");break;
    }
}
static void label(unsigned item,char *s,size_t n)
{
    static const char *home[]={"PREVIEW","SERVO PD","MOTOR PWM","CONTROL POINT","ENCODER MONITOR","ENCODER SETUP","RUN / DN:STOP","CLEAR FAULT","DIFFERENTIAL","SAVE PARAMS"};
    if(page==HOME){snprintf(s,n,"%s",home[item]);return;}
    if(item==(unsigned)count()-1){snprintf(s,n,"BACK");return;}
    if(page==SERVO_PAGE){switch(item){case 0:snprintf(s,n,"P %.2f",(double)SERVO.KP);break;case 1:snprintf(s,n,"D %.2f",(double)SERVO.KD);break;case 2:snprintf(s,n,"CENTER %d",target_posnum);break;default:snprintf(s,n,"HIST %d",history_tenths());break;}}
    if(page==MOTOR_PAGE){switch(item){case 0:snprintf(s,n,"PWM BOTH %d/%d",pwm_target_l,pwm_target_r);break;case 1:snprintf(s,n,"PWM L %d",pwm_target_l);break;case 2:snprintf(s,n,"PWM R %d",pwm_target_r);break;default:snprintf(s,n,"PWM MAX %d",motor_pwm_limit);break;}}
    if(page==POINT_PAGE){if(item==0)snprintf(s,n,"NEAR ROW %u",(unsigned)image_control_row);else snprintf(s,n,"ROWS %u",(unsigned)sys_para.forward);}
    if(page==DIFF_PAGE){switch(item){
    case 0:snprintf(s,n,"DIFF %s",diff_enabled?"ON":"OFF");break;
    case 1:snprintf(s,n,"GAIN %.2f",(double)diff_gain);break;
    case 2:snprintf(s,n,"MAX CUT %.0f%%",(double)(diff_max_cut*100));break;
    case 3:snprintf(s,n,"DEAD DUTY %.0f",(double)diff_dead_duty);break;
    default:snprintf(s,n,"DIR %+d",diff_direction);break;}}
    if(page==ENC_SET){if(item==0)snprintf(s,n,"RUN: ENCODER UNUSED");if(item==1)snprintf(s,n,"L SIGN %+d",encoder_left_sign);if(item==2)snprintf(s,n,"R SIGN %+d",encoder_right_sign);}
}
static void draw(void)
{
    char s[32],name[26];oled_set_font(OLED_6X8_FONT);
    if(page==PREVIEW){
        uint32 irq=interrupt_global_disable();uint8 near=image_used_near_row,far=image_used_far_row,used=image_mid_count;
        for(int y=0;y<40;y++){
            int sy=y*CAMERA_H/40;
            for(int x=0;x<128;x++)screen[y][x]=IMG[sy][x*CAMERA_W/128]?255:0;
            if(mid_line[sy]<CAMERA_W&&image_sequence){int x=mid_line[sy]*128/CAMERA_W;if(x>0)screen[y][x-1]=255;if(x<127)screen[y][x+1]=255;screen[y][x]=0;}
        }
        interrupt_global_enable(irq);
        const char *state=control_ticks-image_tick>50U?"OLD":image_mid_state==IMAGE_MID_CURRENT?"CUR":image_mid_state==IMAGE_MID_HELD?"HELD":"NONE";
        snprintf(s,sizeof s,"VIEW %s STEER:%s",state,steer_enabled?"ON":"OFF");line(0,s);
        if(used)snprintf(s,sizeof s,"Q%u/%u U%u-%u N%u",(unsigned)image_control_row,(unsigned)sys_para.forward,(unsigned)far,(unsigned)near,(unsigned)used);
        else snprintf(s,sizeof s,"Q%u/%u U--- N0",(unsigned)image_control_row,(unsigned)sys_para.forward);
        line(1,s);
        if(image_mid_state!=IMAGE_MID_NONE)snprintf(s,sizeof s,"E%+.1f U%u UP:STEER",(double)((float)target_posnum-sys_para.MidLine),(unsigned)servo_duty);
        else snprintf(s,sizeof s,"E--- U%u UP:STEER",(unsigned)servo_duty);
        line(2,s);
        oled_show_gray_image(0,3,&screen[0][0],128,40,128,40,127);return;
    }
    if(page==ENC_MON){
        line(0,"ENC count/5ms STOP");snprintf(s,sizeof s,"RAW L%+d R%+d",(int)current_speed_l,current_speed_r);line(1,s);
        snprintf(s,sizeof s,"FB %.1f/%.1f",(double)MOTOR_L->Current,(double)MOTOR_R->Current);line(2,s);
        snprintf(s,sizeof s,"SET PWM %d/%d",pwm_target_l,pwm_target_r);line(3,s);
        snprintf(s,sizeof s,"PWM %d/%d",(int)MOTOR_L->Out,(int)MOTOR_R->Out);line(4,s);
        snprintf(s,sizeof s,"SUM L %ld",(long)l_motor_addup);line(5,s);snprintf(s,sizeof s,"SUM R %ld",(long)r_motor_addup);line(6,s);line(7,"UP:ZERO DN/OK:BACK");return;
    }
    snprintf(s,sizeof s,"%s %s F:%u",page==HOME?"MENU F4":page==SERVO_PAGE?"SERVO":page==MOTOR_PAGE?"MOTOR":page==POINT_PAGE?"POINT":page==DIFF_PAGE?"DIFF":"ENC SET",set_car_to_go?"RUN":"STOP",(unsigned)motor_fault);line(0,page==MOTOR_PAGE?"MOTOR PWM":s);
    if(page==POINT_PAGE){if(image_mid_count)snprintf(s,sizeof s,"USE %u-%u N%u",(unsigned)image_used_far_row,(unsigned)image_used_near_row,(unsigned)image_mid_count);else snprintf(s,sizeof s,"USE --- N0");}
    else if(page==MOTOR_PAGE)snprintf(s,sizeof s,"OUT %.0f/%.0f",(double)MOTOR_L->Out,(double)MOTOR_R->Out);
    else if(page==DIFF_PAGE || (page==HOME && set_car_to_go))snprintf(s,sizeof s,"%s T%.0f/%.0f %u%%",diff_enabled?"D1":"D0",(double)MOTOR_L->Target,(double)MOTOR_R->Target,(unsigned)(diff_cut*100.0f+.5f));
    else snprintf(s,sizeof s,"PWM %d/%d",pwm_target_l,pwm_target_r);
    line(1,s);
    unsigned start=selected>=5?(unsigned)selected-4U:0U;
    for(unsigned i=0;i<5;i++){unsigned item=start+i;if(item>=(unsigned)count())line(i+2,"");else{label(item,name,sizeof name);snprintf(s,sizeof s,"%c%.20s",item==selected?'>':' ',name);line(i+2,s);}}
    line(7,notice[0]?notice:page==HOME?param_store_message():"UD:SEL LR:EDIT OK:GO");
}
void car_ui_poll(void)
{
    uint8 key=!gpio_get_level(BUTTON_DN)?K_DN:!gpio_get_level(BUTTON_OK)?K_OK:
              !gpio_get_level(BUTTON_UP)?K_UP:!gpio_get_level(BUTTON_LF)?K_LF:!gpio_get_level(BUTTON_RT)?K_RT:K_NONE;
    if(key!=candidate){candidate=key;key_tick=control_ticks;}
    if(key!=previous&&control_ticks-key_tick>=4U){previous=key;if(key){notice[0]=0;key_action(key);}}
    if(control_ticks-draw_tick>=20U){draw_tick=control_ticks;draw();}
}
