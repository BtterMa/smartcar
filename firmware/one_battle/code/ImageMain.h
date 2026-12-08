#ifndef CODE_IMAGEMAIN_H_
#define CODE_IMAGEMAIN_H_
#include "system.h"
#include "image.h"
extern SYSTEM_PARAMETER sys_para;
/* 完整帧DMA中断调用ImageMain；旧主循环握手变量仅保留兼容。 */
extern volatile uint8 image_frame_ready, image_frame_hold;
extern volatile uint8 image_mid_valid, steer_enabled;
extern volatile uint32 image_sequence, control_ticks, image_tick;
/* Explicit provenance of sys_para.MidLine; neutral 94 is never CURRENT. */
#define IMAGE_MID_NONE    0
#define IMAGE_MID_CURRENT 1
#define IMAGE_MID_HELD    2
extern volatile uint8 image_mid_state, image_mid_count;
/* 主控近端行：默认74；ROWS=3时实际平均72、73、74行。 */
#define IMAGE_CONTROL_ROW_DEFAULT 74
extern uint8 image_control_row;
/* 道路支持检查与最终取点共用当前菜单范围（含边界钳位）。 */
void image_control_bounds(uint8 *far_row,uint8 *near_row);
extern volatile uint8 image_used_near_row,image_used_far_row,image_requested_rows;
void image_control_reset(void);
void ImageMain(void);
void image_select_midline(void);
void car_ui_poll(void);
#endif
