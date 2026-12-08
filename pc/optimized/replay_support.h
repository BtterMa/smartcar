#pragma once
#include "cv.h"
#include <stdint.h>

/* 初始化数据目录、连续片段和命令行回放功能。 */
int replay_init(int argc, char **argv);
/* 返回已发现的采图帧总数。 */
int replay_frame_count(void);
/* 按时间顺序处理新帧，跳转时重放必要历史。 */
bool replay_load(int index, IplImage **original, uint8_t *pixels);
/* 返回当前显示模式下的像素颜色。 */
uint8_t replay_pixel(int row, int x, int lines);
/* 绘制帧号、识别状态、保护状态与操作提示。 */
void replay_status(IplImage *canvas, int playing);
/* 设置窗口大小、位置、标题和输入方式。 */
void replay_setup_windows(void);
/* 检查两个回放窗口是否仍然打开。 */
bool replay_windows_open(void);
/* 进入帧号输入模式。 */
void replay_begin_jump(void);
/* 处理帧号输入并返回有效跳转目标。 */
int replay_jump_key(int key, int current);
/* 返回当前是否正在输入跳转帧号。 */
bool replay_is_jumping(void);
/* 切换入口连通道路的填色显示。 */
void replay_toggle_fill(void);
/* 保存当前原图和处理结果。 */
void replay_save(IplImage *original, IplImage *current);
/* 记录待显示灰度值的像素位置。 */
void replay_probe(int x, int y);

