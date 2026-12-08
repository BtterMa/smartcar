#ifndef IMAGE_H
#define IMAGE_H

#ifndef ADS
#define ADS 0
#endif

#if ADS
#include "zf_common_headfile.h"
#else
#include <stdint.h>
#endif

#define CAMERA_H 120
#define CAMERA_W 188
/* 有效图像区域：上方舍弃远景，下方避开车头。坐标均为原图像素。 */
#define FAR_LINE 18
#define NEAR_LINE 99
#define LEFT_SIDE 0
#define RIGHT_SIDE 187
#define MISS 255
#define white_num_MAX 24

#define black 0
#define white 1
#define blue 2
#define green 3
#define red 4
#define gray 5
#define purple 6

enum {
    IMAGE_CROSS_NORMAL, IMAGE_CROSS_CANDIDATE, IMAGE_CROSS_ENTRY,
    IMAGE_CROSS_INSIDE, IMAGE_CROSS_EXIT
};

/* 斑马线连续确认后计数，不自动决定起跑或停车。 */
enum { IMAGE_ZEBRA_NONE, IMAGE_ZEBRA_CANDIDATE, IMAGE_ZEBRA_CONFIRMED };
/* 停车状态锁存；控制程序必须主动读取并执行停车。 */
enum { IMAGE_PROTECT_OK, IMAGE_PROTECT_SUSPECT, IMAGE_PROTECT_STOP };
enum { IMAGE_STOP_NONE, IMAGE_STOP_NO_INPUT, IMAGE_STOP_BLANK, IMAGE_STOP_LOST_TRACK };

#ifdef __cplusplus
extern "C" {
#endif

extern uint8_t IMG[CAMERA_H][CAMERA_W];
/* 独立二值快照和入口连通域，用于显示；不会把背景白物体涂成道路。 */
extern uint8_t binary_image[CAMERA_H][CAMERA_W];
extern uint8_t road_mask[CAMERA_H][CAMERA_W];
extern uint8_t image_Buffer_0[CAMERA_H][CAMERA_W];
extern uint8_t *fullBuffer;
extern uint8_t threshold;
extern uint8_t left_line[CAMERA_H];
extern uint8_t right_line[CAMERA_H];
extern uint8_t mid_line[CAMERA_H];

/* 将当前灰度帧转换为二值图像。 */
void THRE(void);
/* 清空当前帧的白色区间记录。 */
void head_clear(void);
/* 返回指定白区间所属的连通域根节点。 */
int find_f(int node);
/* 逐行提取白色区间并按位置编号。 */
void search_white_range(void);
/* 合并相邻行相互连接的白色区间。 */
void find_all_connect(void);
/* 从车前入口选出连通道路区域。 */
void find_road(void);
/* 在相邻行寻找当前白区间的连续道路。 */
uint8_t find_continue(uint8_t row, uint8_t run);
/* 由近及远跟踪入口道路并生成初步中线。 */
void ordinary_two_line(void);
/* 保留已完成的弯道或十字中线，否则执行普通巡线。 */
void get_mid_line(void);
/* fullBuffer 指向连续的 188*120 灰度图；每帧调用一次。
 * mid_line[y] 为中线横坐标，MISS 表示无可靠结果，不可参与控制计算。
 * left_line/right_line 包含从入口跟踪的真实交界和开口处的虚拟补边；
 * 无有效轮廓或补边时为 MISS，补边点不能用作实测边界真值。
 * 左右点可能属于不同法向截面，不能再用同一行的左右平均替代 mid_line。 */
void image_main(void);
/* 开始新序列时调用；会清除巡线历史、斑马线计数和停车锁存。 */
void image_reset(void);
/* 返回当前十字识别状态。 */
int image_get_cross_state(void);
/* 统计当前帧有效中线的行数。 */
int image_get_valid_rows(void);
/* 获取斑马线状态、累计次数和当前检测区域；无区域时行号为 -1。 */
int image_get_zebra_state(void);
/* 返回当前序列累计确认的斑马线次数。 */
int image_get_zebra_count(void);
/* 返回当前条纹首行，无检测时返回负一。 */
int image_get_zebra_first_row(void);
/* 返回当前条纹末行，无检测时返回负一。 */
int image_get_zebra_last_row(void);
/* 每帧处理后由控制层读取停车请求和原因，并立即关闭电机输出。 */
int image_get_protection_state(void);
/* 返回当前锁存的停车原因。 */
int image_get_stop_reason(void);
/* 返回控制层必须执行的停车请求。 */
int image_should_stop(void);
/* 可靠道路连续恢复 5 帧后，人工确认并调用此函数才能解除锁存。 */
int image_clear_protection(void);
/* 按指定长度填充字节数组。 */
void my_memset(uint8_t *ptr, uint8_t value, uint8_t size);

#ifdef __cplusplus
}
#endif

#endif
