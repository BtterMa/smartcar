/*
 * image.h
 *
 * Image2：直接在 Image 原工程上改进十字与弯道。
 * 不新增状态机模块，所有修复都放在 image.c 的普通函数里。
 *
 * 编码：GBK（与 Image 原工程一致）
 */

#ifndef CODE_IMAGE_IMAGE_H_
#define CODE_IMAGE_IMAGE_H_

#include "zf_common_headfile.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

/*==================== 原 Image 宏定义 ====================*/
#define MISS              255
#define black             0
#define white             1
#define blue              2
#define green             3
#define red               4

#define NORMAL_WIDTH_MIN  40
#define NORMAL_WIDTH_MAX  100
#define CROSSROAD_WIDTH   150

/* 二值化：大津法为主；固定上下限防止阈值过低/过高。0恢复固定模式。 */
#define IMAGE_OTSU_ENABLE 1
#define IMAGE_THRESHOLD_MIN 160
#define IMAGE_THRESHOLD_MAX 210
#define IMAGE_THRESHOLD_FIXED 200

#define FAR_LINE          1      /* 图像处理上边界（远） */
#define NEAR_LINE         99 /* bottom 20 rows (100..119) excluded; control stays 80..82 */     /* 图像处理下边界（近） */
#define LEFT_SIDE         0
#define RIGHT_SIDE        187
#define white_num_MAX     10     /* 每行最大白条数 */

#define CAMERA_H          120    /* 图片高度 */
#define CAMERA_W          188    /* 图片宽度 */

#define MAX(a, b)         (((a) > (b)) ? (a) : (b))
#define MIN(a, b)         (((a) < (b)) ? (a) : (b))
#define ABS(a)            (((a) < 0) ? -(a) : (a))

/*==================== 十字/弯道修复参数 ====================*/
/* model 的十字代码按 160 宽调试，这里换算到 188 宽 */
#define CROSS_X(v)              (((v) * 188 + 80) / 160)

/* 十字/弯道修复开关（1 开，0 关，便于对比原 Image 效果） */
#define IMAGE2_CROSS_ENABLE     1
#define IMAGE2_BEND_ENABLE      1

/* 弯道斜率阈值（model 0.3 / 0.2 按 188/160 放大） */
#define BEND_K_DETECT           0.35f
#define BEND_K_DELTA            0.235f

/* 中线单边丢线时的初始半宽（188 宽赛道约 78 像素，半宽 39） */
#define IMAGE2_MID_HALF_DEFAULT 39

/*==================== 数据结构（原 Image） ====================*/
typedef struct
{
    uint8_t left;
    uint8_t right;
    int     connect_num;
} range;

typedef struct
{
    uint8_t num;
    range   area[white_num_MAX];
} all_range;

typedef struct
{
    uint8_t left;
    uint8_t right;
    uint8_t width;
} road_range;

typedef struct
{
    uint8_t   white_num;
    road_range connected[white_num_MAX];
} road;

/* 斑马线结果（沿用原 Image 定义） */
typedef struct
{
    uint8_t detected;
    uint8_t start_row;
    uint8_t end_row;
    uint8_t feature_rows;
} ZebraResult;

/* 特殊场景结构（沿用原 Image 定义，image.c 中有对应全局量） */
typedef enum
{
    SCENE_NORMAL = 0,
    SCENE_ZEBRA,
    SCENE_CROSSROAD,
    SCENE_ROUNDABOUT,
    SCENE_LTURN,
    SCENE_CURVE_LEFT,
    SCENE_CURVE_RIGHT
} SceneType;

typedef struct
{
    uint8_t detected;
    uint8_t center_x;
    uint8_t center_y;
    uint8_t width;
    uint8_t height;
    uint8_t direction;
} CrossroadInfo;

typedef struct
{
    uint8_t detected;
    uint8_t center_x;
    uint8_t center_y;
    uint8_t radius;
    uint8_t entry_point;
    uint8_t rotation_direction;
} RoundaboutInfo;

typedef struct
{
    uint8_t detected;
    uint8_t turn_direction;
    uint8_t turn_degree;
    uint8_t lost_boundary;
} LTurnInfo;

/*==================== 全局数据 ====================*/
extern uint8_t IMG[CAMERA_H][CAMERA_W];
extern uint8_t image_Buffer_0[CAMERA_H][CAMERA_W];
extern uint8_t* fullBuffer;

extern uint8_t mid_line[CAMERA_H];
extern uint8_t mid_line_last[CAMERA_H];      /* 上一帧中线，选道用 */
extern uint8_t left_line[CAMERA_H];
extern uint8_t right_line[CAMERA_H];
extern uint8_t top_road;
extern uint8_t true_top_road;

extern uint8_t left_lost_time;
extern uint8_t right_lost_time;
extern uint8_t Left_lost_pos;
extern uint8_t Right_lost_pos;

/*==================== 原 Image 接口 ====================*/
void THRE(void);
void head_clear(void);
int  find_f(int node);
void search_white_range(void);
void find_all_connect(void);
void find_road(void);
uint8_t find_continue(uint8_t i_start, uint8_t j_start);
void ordinary_two_line(void);
void my_memset(uint8_t* ptr, uint8_t num, uint8_t size);

uint8_t is_zebra_line(uint8_t row);
uint8_t check_zebra_pattern(uint8_t row);
uint8_t detect_zebra_crossing(void);
void erase_zebra_crossing(void);

uint8_t measure_current_width(void);
uint8_t check_repair_needed(void);
void smart_straight_repair(uint8_t repair_type);
void ensure_boundary_continuity(void);
void improved_get_mid_line(void);

/* 原头文件声明但原 image.c 未实现的兼容接口 */
void symmetry_correction(void);
void fusion_midline(void);
uint8_t extract_valid_segment(int* start, int* end);
void smart_repair(void);
void detect_scene(void);

/*==================== Image2 新增 ====================*/
void image2_init(void);
void image_main(void);

/* 十字补线：识别十字开口，用主赛道边界桥接 */
void cross_repair(void);
uint8_t cross_phase_get(void);
uint8_t cross_repair_active(void);
uint8_t cross_feature_get(uint8_t id);

/* 弯道补线：检测到单边丢线时，用外侧边线的二次曲线跟随出内侧 */
void bend_repair(void);

#endif /* CODE_IMAGE_IMAGE_H_ */
