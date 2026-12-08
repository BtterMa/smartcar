#ifndef IMAGE_EVENTS_H
#define IMAGE_EVENTS_H

/* 识别与保护只读取原始二值图和既有巡线结果，不改写道路、边界或中线。
 * 计数单位为新采集的帧；显示刷新不得重复调用 image_main。
 * 保护默认锁存，控制层必须逐周期读取停车请求并将电机目标设为零。 */
#define IMAGE_ZEBRA_CONFIRM_FRAMES 3
#define IMAGE_ZEBRA_CLEAR_FRAMES 6
#define IMAGE_PROTECT_LOSS_FRAMES 5
#define IMAGE_PROTECT_BLANK_FRAMES 3
#define IMAGE_PROTECT_RECOVER_FRAMES 5

static int event_zebra_state, event_zebra_votes, event_zebra_missing;
static int event_zebra_count, event_zebra_first=-1, event_zebra_last=-1;
static int event_protect_state, event_protect_reason, event_loss_frames;
static int event_blank_frames, event_good_frames, event_near_rows;

/* 重置识别和保护历史；仅供开始新录像或明确重新启动使用。 */
static void image_events_reset(void)
{
    event_zebra_state=IMAGE_ZEBRA_NONE;
    event_zebra_votes=event_zebra_missing=event_zebra_count=0;
    event_zebra_first=event_zebra_last=-1;
    event_protect_state=IMAGE_PROTECT_OK;
    event_protect_reason=IMAGE_STOP_NONE;
    event_loss_frames=event_blank_frames=event_good_frames=event_near_rows=0;
}

/* 检查一行道路中的重复黑条，要求黑白宽度、周期和整体跨度合理。 */
static int image_zebra_row(int row, int *first, int *last)
{
    int x, l=CAMERA_W, r=-1, starts[CAMERA_W/2], ends[CAMERA_W/2], n=0;
    int i, count=0, best=0, begin=0, best_l=0, best_r=0;
    float expected=image_expected_width(row);
    /* 只统计画面内部被白色包围的黑条，排除路外大片黑背景。 */
    for(x=2;x<CAMERA_W-2;) {
        int a,b;
        if(binary_image[row][x]!=black){++x;continue;}
        a=x;while(x<CAMERA_W-2 && binary_image[row][x]==black)++x;b=x-1;
        if(a<=2 || x>=CAMERA_W-2 || b-a+1<2 || b-a+1>18)continue;
        starts[n]=a;ends[n++]=b;
    }
    for(i=0;i<n;++i) {
        int width=ends[i]-starts[i]+1;
        int gap=i?starts[i]-ends[i-1]-1:0;
        int previous=i?ends[i-1]-starts[i-1]+1:width;
        if(!count || gap<2 || gap>18 || width>previous*2+2 || previous>width*2+2) {
            count=1;begin=i;
        } else ++count;
        if(count>=4 && count>best) {
            int span=ends[i]-starts[begin]+1;
            int center=(ends[i]+starts[begin])/2;
            /* 近端车道中心可有偏移，但不能把画面边缘的栏杆当成斑马线。 */
            if(span>=expected*0.55f && span<=expected*1.30f &&
               center>=35 && center<=CAMERA_W-36) {
                best=count;best_l=starts[begin];best_r=ends[i];
            }
        }
    }
    if(best<4)return 0;
    l=best_l;r=best_r;
    /* 条纹左右必须有连续白色侧带，且附近能找到正常车道支持。 */
    if(l<4 || r>CAMERA_W-5 || !binary_image[row][l-2] || !binary_image[row][r+2])return 0;
    *first=l;*last=r;return 1;
}

/* 用多行一致条纹及近处道路支持识别斑马线，排除单行噪声和远景纹理。 */
static int image_detect_zebra(void)
{
    int row, run=0, best=0, previous_l=0, previous_r=0, start=0, support=0;
    event_zebra_first=event_zebra_last=-1;
    for(row=80;row<=NEAR_LINE;++row)
        if(mid_line[row]!=MISS && mid_line[row]>=20 && mid_line[row]<CAMERA_W-20 &&
           binary_image[row][mid_line[row]])++support;
    if(support<5)return 0;
    for(row=50;row<=92;++row) {
        int l,r;
        if(image_zebra_row(row,&l,&r)) {
            if(!run || image_abs((float)(l-previous_l))>5 || image_abs((float)(r-previous_r))>5) {
                run=1;start=row;
            } else ++run;
            previous_l=l;previous_r=r;
            if(run>best){best=run;event_zebra_first=start;event_zebra_last=row;}
        } else run=0;
    }
    if(best<6){event_zebra_first=event_zebra_last=-1;return 0;}
    return 1;
}

/* 累计连续斑马线证据，同一片条纹只计一次，离开后才允许再次计数。 */
static void image_update_zebra(int usable)
{
    int found=usable?image_detect_zebra():0;
    if(found) {
        event_zebra_missing=0;
        if(event_zebra_votes<IMAGE_ZEBRA_CONFIRM_FRAMES)++event_zebra_votes;
        if(event_zebra_votes>=IMAGE_ZEBRA_CONFIRM_FRAMES) {
            if(event_zebra_state!=IMAGE_ZEBRA_CONFIRMED && event_zebra_count<65535)++event_zebra_count;
            event_zebra_state=IMAGE_ZEBRA_CONFIRMED;
        } else event_zebra_state=IMAGE_ZEBRA_CANDIDATE;
    } else {
        event_zebra_first=event_zebra_last=-1;
        if(event_zebra_state==IMAGE_ZEBRA_CONFIRMED) {
            if(++event_zebra_missing>=IMAGE_ZEBRA_CLEAR_FRAMES) {
                event_zebra_state=IMAGE_ZEBRA_NONE;event_zebra_votes=0;
            }
        } else {event_zebra_state=IMAGE_ZEBRA_NONE;event_zebra_votes=0;}
    }
}

/* 根据当前近端路径与白路面支持判断丢道，不以单侧丢边或十字变宽判出界。 */
static void image_events_update(int input_kind)
{
    int row, good=0, supported=0, anchored=0;
    image_update_zebra(input_kind==0);
    for(row=75;row<=NEAR_LINE;++row) {
        int x=mid_line[row];
        if(x==MISS || x<2 || x>=CAMERA_W-2)continue;
        if(binary_image[row][x]) {
            ++good;
            if(road_mask[row][x])++supported;
        }
    }
    event_near_rows=good;
    /* 急弯可能只留下几行有效中线，但车前仍有宽阔连通路面。
     * 检查车前中央小窗，避免将中线行数减少直接误判成驶出赛道。 */
    for(row=85;row<=NEAR_LINE;++row) {
        int x, count=0;
        for(x=81;x<=106;++x)
            if(binary_image[row][x] && road_mask[row][x])++count;
        if(count>=18)++anchored;
    }
    if(input_kind==2) {
        if(event_protect_state!=IMAGE_PROTECT_STOP) {
            event_protect_state=IMAGE_PROTECT_STOP;event_protect_reason=IMAGE_STOP_NO_INPUT;
        }
        event_good_frames=0;return;
    }
    if(input_kind==1) {
        if(event_blank_frames<IMAGE_PROTECT_BLANK_FRAMES)++event_blank_frames;
    } else event_blank_frames=0;
    /* 当前多行条纹本身也提供路面证据，避免黑条经过车前时误判丢道。
     * 仅接受本帧确实观测到的条纹，不用确认状态的短暂保持期豁免丢道。 */
    if(input_kind==0 && ((good>=12 && supported>=10 &&
        anchored>=5) || (anchored>=10 && supported>=3) ||
        (event_zebra_first>=0 && supported>=5))) {
        event_loss_frames=0;
        if(event_good_frames<IMAGE_PROTECT_RECOVER_FRAMES)++event_good_frames;
        if(event_protect_state!=IMAGE_PROTECT_STOP) {
            event_protect_state=IMAGE_PROTECT_OK;event_protect_reason=IMAGE_STOP_NONE;
        }
        return;
    }
    event_good_frames=0;
    if(event_loss_frames<IMAGE_PROTECT_LOSS_FRAMES)++event_loss_frames;
    if(event_protect_state==IMAGE_PROTECT_STOP)return;
    event_protect_state=IMAGE_PROTECT_SUSPECT;
    if(event_blank_frames>=IMAGE_PROTECT_BLANK_FRAMES) {
        event_protect_state=IMAGE_PROTECT_STOP;event_protect_reason=IMAGE_STOP_BLANK;
    } else if(event_loss_frames>=IMAGE_PROTECT_LOSS_FRAMES) {
        event_protect_state=IMAGE_PROTECT_STOP;event_protect_reason=IMAGE_STOP_LOST_TRACK;
    }
}

/* 返回斑马线状态：无、候选或连续确认。 */
int image_get_zebra_state(void){return event_zebra_state;}
/* 返回本次运行中确认经过的斑马线次数。 */
int image_get_zebra_count(void){return event_zebra_count;}
/* 返回当前条纹区域的首行，无当前证据时返回负一。 */
int image_get_zebra_first_row(void){return event_zebra_first;}
/* 返回当前条纹区域的末行，无当前证据时返回负一。 */
int image_get_zebra_last_row(void){return event_zebra_last;}
/* 返回保护状态：正常、疑似丢道或锁存停车。 */
int image_get_protection_state(void){return event_protect_state;}
/* 返回已锁存的停车原因。 */
int image_get_stop_reason(void){return event_protect_reason;}
/* 返回控制层必须执行的停车请求；本模块不直接访问电机硬件。 */
int image_should_stop(void){return event_protect_state==IMAGE_PROTECT_STOP;}
/* 仅在连续恢复可靠道路后响应显式解锁，失败返回零。 */
int image_clear_protection(void)
{
    if(event_good_frames<IMAGE_PROTECT_RECOVER_FRAMES)return 0;
    event_protect_state=IMAGE_PROTECT_OK;event_protect_reason=IMAGE_STOP_NONE;
    event_loss_frames=event_blank_frames=0;return 1;
}

#endif
