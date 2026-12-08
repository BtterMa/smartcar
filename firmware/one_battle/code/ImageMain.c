/*
 * ImageMain.c
 *
 * Image2 顶层入口。
 *
 * 主体保持 Image 原流程：
 *   THRE -> head_clear -> image_main（含斑马线统计、元素状态机、中线）
 *   -> 绘制 -> 近端中线平均 -> sys_para.MidLine
 *
 * 与 Image 原版的区别：
 *   1. 首次调用做一次 image2_init()，初始化 mid_line_last / 状态机；
 *   2. 斑马线统计移入 image_main()，在 white_range 更新之后执行；
 *   3. 十字/弯道由元素状态机专门补线。
 */

#include "zf_common_headfile.h"
#include "ImageMain.h"
#include "image.h"
#include "system.h"

static uint8_t image2_inited = 0;
uint8 image_control_row=IMAGE_CONTROL_ROW_DEFAULT;
volatile uint8 image_used_near_row=MISS,image_used_far_row=MISS,image_requested_rows=3;

void ImageMain(void)
{
    int i;

    if (!image2_inited)
    {
        image_control_reset();
        image2_init();
        image2_inited = 1;
    }

    /* 1. 二值化 + 清车头 */
    THRE();
    head_clear();

    /* 2. 赛道提取、元素状态机、补线、中线 */
    image_main();

    /* 3. 绘制左右边界、中线 */
    for (i = NEAR_LINE; i >= FAR_LINE; i--)
    {
        if (mid_line[i] != MISS)
        {
            if (left_line[i] < CAMERA_W)
            {
                IMG[i][left_line[i]] = blue;
            }
            if (right_line[i] < CAMERA_W)
            {
                IMG[i][right_line[i]] = green;
            }
            if (mid_line[i] < CAMERA_W)
            {
                IMG[i][mid_line[i]] = red;
            }
        }
    }

    /* Publish exactly once per actual ImageMain invocation. */
    image_select_midline();
}
/* 从菜单主控行向远处取forward行；只平均当前有效点。 */
static uint8 image_mid_have_history = 0;
static float image_mid_last = CAMERA_W / 2.0f;

/* Control-history reset only; no motor, PID, image geometry or clock reset. */
void image_control_reset(void)
{
    uint32 irq=interrupt_global_disable();
    image_mid_have_history=0;
    image_mid_last=CAMERA_W/2.0f;
    sys_para.MidLine=image_mid_last;
    image_mid_valid=0;
    image_mid_state=IMAGE_MID_NONE;
    image_mid_count=0;
    image_used_near_row=image_used_far_row=MISS;
    image_sequence=0;
    image_tick=control_ticks;
    interrupt_global_enable(irq);
}

void image_control_bounds(uint8 *far_row,uint8 *near_row)
{
    int row=(int)image_control_row,rows;
    if(row<FAR_LINE)row=FAR_LINE;
    if(row>NEAR_LINE)row=NEAR_LINE;
    const int max_rows=row-FAR_LINE+1;
    const float requested=sys_para.forward;
    if(!(requested>=1.0f))rows=1;
    else if(requested>=(float)max_rows)rows=max_rows;
    else rows=(int)requested;
    *near_row=(uint8)row;
    *far_row=(uint8)(row-rows+1);
}

void image_select_midline(void)
{
    float sum=0.0f;
    unsigned count=0;
    uint8 far_row,near_row;
    image_control_bounds(&far_row,&near_row);
    int rows=(int)near_row-(int)far_row+1;
    uint8 used_near=MISS,used_far=MISS;
    for(int y=near_row;y>=far_row;--y) {
        if(mid_line[y]<CAMERA_W) {sum+=mid_line[y];++count;if(used_near==MISS)used_near=(uint8)y;used_far=(uint8)y;}
    }
    uint32 irq=interrupt_global_disable();
    if(count) {
        image_mid_last=sum/(float)count;
        image_mid_have_history=1;
        image_mid_state=IMAGE_MID_CURRENT;
    } else {
        image_mid_state=image_mid_have_history?IMAGE_MID_HELD:IMAGE_MID_NONE;
    }
    sys_para.MidLine=image_mid_last;
    image_mid_valid=(count!=0); /* CURRENT only: HELD does not authorize start. */
    image_mid_count=(uint8)count;
    image_used_near_row=used_near;image_used_far_row=used_far;image_requested_rows=(uint8)rows;
    image_tick=control_ticks;
    ++image_sequence;
    interrupt_global_enable(irq);
}

volatile uint8 image_frame_ready=0, image_frame_hold=0;
volatile uint8 image_mid_valid=0, steer_enabled=0;
volatile uint32 image_sequence=0, control_ticks=0, image_tick=0;

volatile uint8 image_mid_state=IMAGE_MID_NONE, image_mid_count=0;
