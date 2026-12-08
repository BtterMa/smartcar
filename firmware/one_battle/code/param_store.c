/* Main-loop-only persistence. Explicit words, not raw structs or PID history.
 * Scan user DFLASH, retain latest valid record, update a verified safe other slot. */
#include "param_store.h"
#include "motor_control.h"
#include "servo.h"
#include <math.h>
#include <string.h>
#define MAGIC UINT32_C(0x4f425031) /* OBP1, distinct from old CRP1 units. */
#define OLD_MAGIC UINT32_C(0x43525031)
#define SCAN_WORDS 80U /* Includes the physically read CRP1 v11 (77 words). */
enum {BLANK,VALID,TORN,OLD,OLD_TORN,FOREIGN};
typedef struct {uint32_t w[SCAN_WORDS];unsigned state;} Slot;
/* Fixed workspace avoids large Flash buffers on the embedded main stack.
 * Only boot / stopped main-loop SAVE may enter; no ISR calls these functions. */
typedef struct {unsigned state;uint32_t sequence;} SlotInfo;
static SlotInfo slots[PARAM_FLASH_SECTORS];
static Slot checked;
static uint32_t record[PARAM_RECORD_WORDS];
static ParamResult last_result=PARAM_EMPTY;
static uint8_t last_was_save;
volatile uint8_t param_discard_frame=0;
extern volatile uint32_t set_car_to_go;
extern PID_parameter *MOTOR_L,*MOTOR_R;

static uint32_t crc(const uint32_t *w,unsigned count)
{
    uint32_t c=UINT32_C(0xffffffff);unsigned i,j,k;
    for(i=0;i<count;++i)for(j=0;j<4U;++j){c^=(w[i]>>(j*8U))&255U;
        for(k=0;k<8U;++k)c=(c>>1U)^((c&1U)?UINT32_C(0xedb88320):0U);}
    return ~c;
}
static uint32_t pack(float f){uint32_t w;memcpy(&w,&f,sizeof w);return w;}
static float unpack(uint32_t w){float f;memcpy(&f,&w,sizeof f);return f;}
typedef char ParamFloat32[(sizeof(float)==sizeof(uint32_t) && PARAM_RECORD_WORDS%4U==0U)?1:-1];
static int bounded(uint32_t w,float low,float high)
{float v=unpack(w);return isfinite(v)&&v>=low&&v<=high;}
static int values_valid(const ParamValues *p)
{
    const uint32_t *v=p->w;
    return bounded(v[0],0,20)&&bounded(v[1],0,10)&&v[2]<CAMERA_W&&bounded(v[3],.1f,1)&&
        v[4]<=300U&&v[5]<=300U&&bounded(v[6],0,100)&&bounded(v[7],0,10)&&
        bounded(v[8],0,100)&&bounded(v[9],0,10)&&v[10]>=100U&&v[10]<=5000U&&
        v[11]>=FAR_LINE&&v[11]<=NEAR_LINE&&v[12]>=1U&&v[12]<=v[11]-FAR_LINE+1U&&
        v[13]<=1U&&v[14]<=1U&&v[15]<=1U&&v[16]<=1U&&bounded(v[17],0,1)&&
        bounded(v[18],0,.5f)&&bounded(v[19],0,30)&&v[20]<=1U&&v[21]<=5000U&&v[22]<=5000U;
}
static int capture(ParamValues *p)
{
    uint32_t *v=p->w;
    if(!isfinite(sys_para.forward)||sys_para.forward<1.0f||sys_para.forward>(float)NEAR_LINE||
       sys_para.forward!=(float)(uint32_t)sys_para.forward ||
       (encoder_left_sign!=-1&&encoder_left_sign!=1)||
       (encoder_right_sign!=-1&&encoder_right_sign!=1)||
       (diff_direction!=-1&&diff_direction!=1))return 0;
    v[0]=pack(SERVO.KP);v[1]=pack(SERVO.KD);v[2]=(uint32_t)target_posnum;v[3]=pack(servo_error_alpha);
    v[4]=(uint32_t)target_speed_l;v[5]=(uint32_t)target_speed_r;
    v[6]=pack(MOTOR_L->KP);v[7]=pack(MOTOR_L->KI);v[8]=pack(MOTOR_R->KP);v[9]=pack(MOTOR_R->KI);
    v[10]=(uint32_t)motor_pwm_limit;v[11]=image_control_row;v[12]=(uint32_t)sys_para.forward;
    v[13]=encoder_ready;v[14]=encoder_left_sign==1?1U:0U;v[15]=encoder_right_sign==1?1U:0U;
    v[16]=diff_enabled;v[17]=pack(diff_gain);v[18]=pack(diff_max_cut);v[19]=pack(diff_dead_duty);v[20]=diff_direction==1?1U:0U;
    v[21]=(uint32_t)pwm_target_l;v[22]=(uint32_t)pwm_target_r;
    return values_valid(p);
}
static void apply(const ParamValues *p)
{
    const uint32_t *v=p->w;
    SERVO.KP=unpack(v[0]);SERVO.KD=unpack(v[1]);target_posnum=(int)v[2];servo_error_alpha=unpack(v[3]);
    target_speed_l=(int)v[4];target_speed_r=(int)v[5];
    MOTOR_L->KP=unpack(v[6]);MOTOR_L->KI=unpack(v[7]);MOTOR_R->KP=unpack(v[8]);MOTOR_R->KI=unpack(v[9]);
    motor_pwm_limit=(int)v[10];image_control_row=(uint8)v[11];sys_para.forward=(float)v[12];
    encoder_ready=(uint8)v[13];encoder_left_sign=v[14]?1:-1;encoder_right_sign=v[15]?1:-1;
    diff_enabled=(uint8)v[16];diff_gain=unpack(v[17]);diff_max_cut=unpack(v[18]);diff_dead_duty=unpack(v[19]);diff_direction=v[20]?1:-1;
    pwm_target_l=(int)v[21];pwm_target_r=(int)v[22];
    image_control_reset();servo_filter_reset();
}
static int zero(const uint32_t *w,unsigned first,unsigned end)
{unsigned i;for(i=first;i<end;++i)if(w[i])return 0;return 1;}
static unsigned old_length(unsigned version)
{
    switch(version){case 1:return 12;case 2:return 36;case 4:return 41;case 5:case 6:return 46;case 7:return 56;case 8:return 60;case 11:return 77;default:return 0;}
}
static int scan(const ParamFlashIO *io,unsigned slot,Slot *s)
{
    unsigned i,used=0,foreign=0,prefix,words,old;uint32_t lo,hi,header[4];ParamValues values;
    memset(s,0,sizeof(*s));
    for(i=0;i<PARAM_SECTOR_WORDS;++i){
        if(!io->read(slot,i,&lo,&hi))return 0;
        if(lo||hi)used=1;
        if(hi || (i>=SCAN_WORDS && lo))foreign=1;
        if(i<SCAN_WORDS)s->w[i]=lo;
    }
    if(!used){s->state=BLANK;return 1;}
    s->state=FOREIGN;if(foreign)return 1;
    header[0]=MAGIC;header[1]=~MAGIC;header[2]=(s->w[2]==1U)?1U:2U;header[3]=PARAM_RECORD_WORDS;
    for(prefix=1;prefix<4;++prefix)
        if(!memcmp(s->w,header,prefix*sizeof(uint32_t)) && zero(s->w,prefix,SCAN_WORDS)){s->state=TORN;return 1;}
    if(!memcmp(s->w,header,sizeof header) && zero(s->w,PARAM_RECORD_WORDS,SCAN_WORDS)){
        s->state=TORN;memcpy(values.w,s->w+5,sizeof values.w);
        if(s->w[2]==1U){values.w[21]=1500U;values.w[22]=1500U;}
        if(zero(s->w,s->w[2]==1U?26U:5U+PARAM_VALUE_COUNT,PARAM_RECORD_WORDS-2U) &&
           s->w[30]==crc(s->w,30)&&s->w[31]==~s->w[30]&&values_valid(&values))s->state=VALID;
        return 1;
    }
    /* Old CRP1 records are recognized for explicit replacement, NEVER applied
     * to this count/5ms controller. Units and parameter meanings differ. */
    if(s->w[0]!=OLD_MAGIC)return 1;
    header[0]=OLD_MAGIC;header[1]=~OLD_MAGIC;
    for(old=1;old<=11;++old){
        words=old_length(old);if(!words)continue;header[2]=old;header[3]=words;
        for(prefix=1;prefix<4;++prefix)
            if(!memcmp(s->w,header,prefix*sizeof(uint32_t)) && zero(s->w,prefix,SCAN_WORDS)){s->state=OLD_TORN;return 1;}
        if(!memcmp(s->w,header,sizeof header)&&zero(s->w,words,SCAN_WORDS)){
            s->state=OLD_TORN;
            if(s->w[words-2]==crc(s->w,words-2)&&s->w[words-1]==~s->w[words-2])s->state=OLD;
            return 1;
        }
    }return 1;
}
static int newer(uint32_t a,uint32_t b){uint32_t d=a-b;return d && d<UINT32_C(0x80000000);}
/* Scan all user sectors, never UCB/program Flash. Only OBP1 owned records
 * may be recycled. All legacy/unknown records remain untouched. */
static int scan_bank(const ParamFlashIO *io,int *latest)
{
    unsigned i;*latest=-1;
    for(i=0;i<PARAM_FLASH_SECTORS;++i){
        if(!scan(io,i,&checked))return 0;
        slots[i].state=checked.state;slots[i].sequence=checked.w[4];
        if(checked.state==VALID && (*latest<0 || newer(checked.w[4],slots[*latest].sequence)))*latest=(int)i;
    }return 1;
}
static int safe_count(void)
{
    unsigned i;int count=0;
    for(i=0;i<PARAM_FLASH_SECTORS;++i)if(slots[i].state==BLANK||slots[i].state==TORN)++count;
    return count;
}
static int choose_target(int latest)
{
    static const unsigned order[PARAM_FLASH_SECTORS]={5,6,9,10,0,1,2,3,4,7,8,11};
    unsigned i,sector;
    /* Reuse our existing partner before claiming another blank sector. */
    for(i=0;i<PARAM_FLASH_SECTORS;++i){sector=order[i];
        if((int)sector!=latest && (slots[sector].state==VALID||slots[sector].state==TORN))return (int)sector;
    }
    for(i=0;i<PARAM_FLASH_SECTORS;++i){sector=order[i];
        if(slots[sector].state==BLANK)return (int)sector;
    }return -1;
}
static int ready(const ParamFlashIO *io){return io&&io->read&&io->erase&&io->write;}
ParamResult param_store_read(const ParamFlashIO *io,ParamValues *p)
{
    int n;unsigned i,old=0,torn=0;
    if(!p||!ready(io))return PARAM_INVALID;
    if(!scan_bank(io,&n))return PARAM_IO;
    if(n>=0){
        if(!scan(io,(unsigned)n,&checked)||checked.state!=VALID)return PARAM_IO;
        memcpy(p->w,checked.w+5,sizeof p->w);
        if(checked.w[2]==1U){p->w[21]=1500U;p->w[22]=1500U;}
        return PARAM_OK;
    }
    for(i=0;i<PARAM_FLASH_SECTORS;++i){if(slots[i].state==OLD)old=1;if(slots[i].state==TORN)torn=1;}
    if(torn)return PARAM_IO;
    if(old)return PARAM_LEGACY;
    return safe_count()>=2?PARAM_EMPTY:PARAM_RESERVED;
}
ParamResult param_store_write(const ParamFlashIO *io,const ParamValues *p)
{
    int n,target;
    if(!p||!ready(io)||!values_valid(p))return PARAM_INVALID;
    if(!scan_bank(io,&n))return PARAM_IO;
    if(n>=0){
        if(!scan(io,(unsigned)n,&checked)||checked.state!=VALID)return PARAM_IO;
        if(checked.w[2]==2U && !memcmp(checked.w+5,p->w,sizeof p->w))return PARAM_OK;
    }else if(safe_count()<2)return PARAM_RESERVED; /* Keep room for a safe next save. */
    target=choose_target(n);
    if(target<0)return PARAM_RESERVED;
    memset(record,0,sizeof record);
    record[0]=MAGIC;record[1]=~MAGIC;record[2]=2;record[3]=PARAM_RECORD_WORDS;
    record[4]=n>=0?slots[n].sequence+1U:1U;
    memcpy(record+5,p->w,sizeof p->w);record[30]=crc(record,30);record[31]=~record[30];
    if(!io->erase((unsigned)target)||!scan(io,(unsigned)target,&checked)||checked.state!=BLANK)return PARAM_IO;
    if(!io->write((unsigned)target,record,PARAM_RECORD_WORDS)||!scan(io,(unsigned)target,&checked)||
       checked.state!=VALID||memcmp(checked.w,record,sizeof record))return PARAM_IO;
    return PARAM_OK;
}
void param_boot_load(void)
{
    ParamValues values;uint32 irq=interrupt_global_disable();
    last_was_save=0;last_result=param_store_read(param_flash_port(),&values);
    if(last_result==PARAM_OK)apply(&values);
    /* Empty/legacy/invalid retains the current source defaults and hand edits.
     * A stored READY/DIFF flag never starts motors or static steering. */
    car_stop();interrupt_global_enable(irq);
}
ParamResult param_save_current(void)
{
    ParamValues values;uint32 irq=interrupt_global_disable();
    last_was_save=1;
    if(set_car_to_go){last_result=PARAM_BUSY;interrupt_global_enable(irq);return last_result;}
    car_stop();
    if(!capture(&values)){last_result=PARAM_INVALID;interrupt_global_enable(irq);return last_result;}
    param_flash_pause();
    last_result=param_store_write(param_flash_port(),&values);
    image_control_reset();servo_filter_reset();param_discard_frame=1;
    param_flash_resume();interrupt_global_enable(irq);return last_result;
}
uint8_t param_capture_accept(void)
{if(param_discard_frame){param_discard_frame=0;return 0;}return 1;}
const char *param_store_message(void)
{
    if(last_was_save){
        switch(last_result){case PARAM_OK:return "PARAMS SAVED";
        case PARAM_RESERVED:return "SAVE FAIL:NO SPACE";
        case PARAM_IO:return "SAVE FAIL:FLASH IO";
        case PARAM_BUSY:return "STOP BEFORE SAVE";default:return "SAVE FAIL:BAD PARAM";}
    }
    switch(last_result){case PARAM_OK:return "SAVED PARAMS LOADED";
    case PARAM_EMPTY:return "NO RECORD: DEFAULTS";case PARAM_LEGACY:return "OLD PARAMS: DEFAULTS";
    case PARAM_RESERVED:return "FLASH FULL: DEFAULTS";case PARAM_IO:return "BAD RECORD: DEFAULTS";
    default:return "PARAM RANGE ERROR";}
}
