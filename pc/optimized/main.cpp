#ifndef _CRT_SECURE_NO_WARNINGS
#define _CRT_SECURE_NO_WARNINGS
#endif
#include <stdio.h>
#include <stdlib.h>
#include "cv.h"
#include "highgui.h"
#include <math.h>
#include "image.h"
#include "replay_support.h"

//各种颜色 用于显示和调试///////////////////////////////////////////////////////////
#define black 0
#define white 1
#define blue  2
#define green 3
#define red   4
#define gray  5
#define purple 6
CvScalar col_white, col_black, col_blue, col_red, col_green, col_gray, col_purple;
////////////////////////////////////////////////////////////////////////////////////
#define change_speed 2								//图片切换速度
#define NUMOFSTART 0								//起始图片标号
#define NUMOFEND (replay_frame_count()-1)								//结束图片标号
IplImage* pImg_1 = NULL;							//原图图像指针
IplImage* pImg_2 = NULL;							//当前图图像指针
char path[1000];									//保存路径的字符数组
int have_paint_midline = 0, pic_num = 0;
int start_flag = 0;
extern int midline_flag;
uint8_t image_Buffer_0[CAMERA_H][CAMERA_W];
uint8_t* fullBuffer;


/* 初始化可视化使用的颜色。 */
void col_init(void);
/* 创建原图与处理结果窗口。 */
void create_window(void);
/* 创建结果画布和操作按钮背景。 */
void create_pic_now_background(void);
/* 读取指定帧并更新原图窗口。 */
void load_pic(void);
/* 绘制当前道路、边界、中线和运行状态。 */
void show_pic(void);
/* 处理播放按钮、跳帧和像素查看等鼠标操作。 */
void on_mouse(int event, int x, int y, int flag, void* param);
/* 在图像指定位置绘制文字。 */
void cvText(IplImage* image, const char* text, int x, int y, double h, double v, int line_width);
/* 调用图像处理入口计算当前帧。 */
void find_midline(void);

/* 初始化可视化使用的颜色。 */
void col_init(void)
{
	col_white.val[0] = 255; col_white.val[1] = 255; col_white.val[2] = 255;
	col_black.val[0] = 0;   col_black.val[1] = 0;   col_black.val[2] = 0;
	col_blue.val[0] = 255;  col_blue.val[1] = 0;    col_blue.val[2] = 0;
	col_green.val[0] = 0;   col_green.val[1] = 255; col_green.val[2] = 0;
	col_purple.val[0] = 255;  col_purple.val[1] = 0; col_purple.val[2] = 255;
	col_red.val[0] = 0;     col_red.val[1] = 0;     col_red.val[2] = 255;
	col_gray.val[0] = 100;     col_gray.val[1] = 100;     col_gray.val[2] = 100;
}

/* 创建原图与处理结果窗口。 */
void create_window(void)
{
	cvNamedWindow("Original", 0);//创建窗口
	cvNamedWindow("Current", 0);//创建窗口
}

/* 创建结果画布和操作按钮背景。 */
void create_pic_now_background(void)
{
	int width = 0;
	int height = 0;
	int i, j;
	CvScalar s;
	width = CAMERA_W + 80;
	height = CAMERA_H + 80;
	pImg_2 = cvCreateImage(cvSize(width, height), 8, 3);
	for (i = 0; i < height; i++)//全屏涂白
	{
		for (j = 0; j < width; j++)
		{
			cvSet2D(pImg_2, i, j, col_white);
		}
	}

	for (i = 5; i < 20; i++)//开始按钮
	{
		for (j = CAMERA_W + 10; j < CAMERA_W + 60; j++)
		{
			cvSet2D(pImg_2, i, j, col_black);
		}
	}
	cvText(pImg_2, "start", CAMERA_W + 10, 15, 0.4, 0.4, 1);

	for (i = 25; i < 40; i++)//中线按钮
	{
		for (j = CAMERA_W + 10; j < CAMERA_W + 60; j++)
		{
			cvSet2D(pImg_2, i, j, col_black);
		}
	}
	cvText(pImg_2, "midline", CAMERA_W + 10, 35, 0.4, 0.4, 1);

	for (i = 45; i < 60; i++)//跳转按钮
	{
		for (j = CAMERA_W + 10; j < CAMERA_W + 60; j++)
		{
			cvSet2D(pImg_2, i, j, col_black);
		}
	}
	cvText(pImg_2, "turn_to", CAMERA_W + 10, 55, 0.4, 0.4, 1);

	for (i = 65; i < 80; i++)//查看与标记按钮
	{
		for (j = CAMERA_W + 10; j < CAMERA_W + 60; j++)
		{
			cvSet2D(pImg_2, i, j, col_black);
		}
	}
	cvText(pImg_2, "draw", CAMERA_W + 10, 75, 0.4, 0.4, 1);

	for (i = 85; i < 100; i++)//重新开始按钮
	{
		for (j = CAMERA_W + 10; j < CAMERA_W + 60; j++)
		{
			cvSet2D(pImg_2, i, j, col_black);
		}
	}
	cvText(pImg_2, "restart", CAMERA_W + 10, 95, 0.4, 0.4, 1);

}


/* 读取指定帧并更新原图窗口。 */
void load_pic(void)
{
    if (!replay_load(pic_num, &pImg_1, &image_Buffer_0[0][0])) {
        start_flag = 0;
        if (pImg_1) cvShowImage("Original", pImg_1);
        return;
    }
    fullBuffer = &image_Buffer_0[0][0];
    have_paint_midline = 1; // 每个新帧仅由回放加载函数处理一次。
    cvShowImage("Original", pImg_1);
}


/* 绘制当前道路、边界、中线和运行状态。 */
void show_pic(void)
{
	int i, j;
	CvScalar s;
	char my_text[60];
	//显示当前图
	for (i = 0; i < CAMERA_H; i++)
	{
		uint8_t* map = NULL;
		map = &IMG[i][0];
		for (j = 0; j < CAMERA_W; j++)
		{
			const uint8_t value = replay_pixel(i, j, midline_flag);
			if (j < LEFT_SIDE || j > RIGHT_SIDE)
			{
				s = col_gray;
			}
			else
			{
				s = col_black;
				if (value == white) s = col_white;
				if (value == black) s = col_black;
				if (value == blue)  s = col_blue;
				if (value == green) s = col_green;
				if (value == red)   s = col_red;
				if (value == purple)s = col_purple;
				if (value == gray) s = col_gray;
			}
			cvSet2D(pImg_2, i, j, s);
			map++;
		}
	}
	//以下刷新当前图片编号/////////////////////////////////
	for (i = CAMERA_H + 1; i < CAMERA_H + 21; i++)
	{
		for (j = 0; j < 100; j++)
		{
			s = col_white;
			cvSet2D(pImg_2, i, j, s);
		}
	}
	sprintf(my_text, "picture %d", pic_num);
	cvText(pImg_2, my_text, 5, CAMERA_H + 20, 0.4, 0.4, 1);
	//当前图片编号刷新结束//////////////////////////////////
	replay_status(pImg_2, start_flag);
	cvShowImage("Current", pImg_2);
}

int midline_flag = 1;
/* 处理播放按钮、跳帧和像素查看等鼠标操作。 */
void on_mouse(int event, int x, int y, int flag, void* param)
{
	static int restart_flag = 0;
	static int turnto_flag = 0;
	static int draw_flag = 0;
	static int rightbutton_flag = 0;
	static int fre_num = 0;

	char my_text[60];
	int i, j;
	CvPoint pt;
	CvScalar s;
	pt.x = x;
	pt.y = y;

	if (draw_flag == 1)
	{
		switch (event)
		{
		case CV_EVENT_LBUTTONDOWN:
		{
			if (x > CAMERA_W + 10 && x < CAMERA_W + 60 && y>65 && y < 80)
			{
				draw_flag = 0;
			}
			else    load_pic();
			break;
		}
		case CV_EVENT_RBUTTONUP:
		{
			rightbutton_flag = 0;
			break;
		}
		case CV_EVENT_RBUTTONDOWN:
		{
			rightbutton_flag = 1;
			break;
		}
		case CV_EVENT_MOUSEMOVE:
		{
			char location[15];//*********************************************************坐标显示
			for (i = CAMERA_H + 22; i < CAMERA_H + 50; i++)
			{
				for (j = 0; j < 130; j++)
				{
					s = col_white;
					cvSet2D(pImg_2, i, j, s);
				}
			}
			sprintf(location, "x = %d y= %d", x, y);
			replay_probe(x, y);
			cvText(pImg_2, location, 10, CAMERA_H + 40, 0.4, 0.4, 1);
			//***************************************************************************************
			if (x < 0 || y < 0 || x >= CAMERA_W || y >= CAMERA_H)
			{
				break;
			}
			if (rightbutton_flag == 1)
			{
				IMG[y][x] = blue;
			}
			break;
		}
		}
	}

	else if (start_flag == 0)
	{
		switch (event)
		{
		case CV_EVENT_LBUTTONDOWN:
		{
			if (x > CAMERA_W + 10 && x < CAMERA_W + 60 && y>5 && y < 20)
			{
				start_flag = 1;
			}
			else if (x > CAMERA_W + 10 && x < CAMERA_W + 60 && y>25 && y < 40)
			{
				if (midline_flag == 0)
				{
					midline_flag = 1;
				}
				else
				{
					midline_flag = 0;
				}

			}
			else if (x > CAMERA_W + 10 && x < CAMERA_W + 60 && y>45 && y < 60)
			{
				replay_begin_jump();
			}
			else if (x > CAMERA_W + 10 && x < CAMERA_W + 60 && y>65 && y < 80)
			{
				draw_flag = 1;
			}
			else if (x > CAMERA_W + 10 && x < CAMERA_W + 60 && y>85 && y < 100)
			{
				pic_num = NUMOFSTART;
				load_pic();
			}
			else
			{
				pic_num++;
				if (pic_num > NUMOFEND)   pic_num = NUMOFSTART;
				load_pic();
			}
			break;
		}
		case CV_EVENT_RBUTTONDOWN:
		{
			if (pic_num <= NUMOFSTART)     pic_num = NUMOFEND + 1;
			pic_num--;
			load_pic();
			break;
		}
		case CV_EVENT_MBUTTONDOWN:
		{
			printf("pt.x = %d,pt.y = %d\n", x, y);
			replay_probe(x, y);
			sprintf(my_text, "(%d,%d)", x, y);
			for (i = CAMERA_H + 20; i < CAMERA_H + 40; i++)
			{
				for (j = 0; j < 80; j++)
				{
					s.val[0] = 255;
					s.val[1] = 255;
					s.val[2] = 255;
					cvSet2D(pImg_2, i, j, s);
				}
			}
			cvText(pImg_2, my_text, 0, CAMERA_H + 40, 0.4, 0.4, 1);
			if (x >= 0 && x < CAMERA_W && y >= 0 && y < CAMERA_H) IMG[y][x] = blue;
			break;
		}
		}
	}

    else if (start_flag == 1 && event == CV_EVENT_LBUTTONDOWN &&
             x > CAMERA_W+10 && x < CAMERA_W+60 && y > 5 && y < 20)
        start_flag = 0;

	if (midline_flag == 1)
	{
		if (!have_paint_midline)
		{
			have_paint_midline = 1;
			find_midline();
		}
	}
	show_pic();
}

/* 在图像指定位置绘制文字。 */
void cvText(IplImage* image, const char* text, int x, int y, double h, double v, int line_width)
{
	CvFont font;
	double hscale = h;
	double vscale = v;
	int linewidth = line_width;
	cvInitFont(&font, CV_FONT_HERSHEY_SIMPLEX, hscale, vscale, 0, 1, linewidth);
	CvScalar textColor;
	textColor.val[0] = 255;
	textColor.val[1] = 0;
	textColor.val[2] = 0;
	CvPoint textPos = cvPoint(x, y);
	cvPutText(image, text, textPos, &font, textColor);
}

/* 调用图像处理入口计算当前帧。 */
void find_midline(void)
{
	// 点击中线按钮时，在此处开始图像处理
	image_main();
}
/* 初始化回放并处理窗口与键盘事件。 */
int main(int argc, char **argv)
{
    const int batch = replay_init(argc, argv);
    if (batch >= 0) return batch;
    col_init();
    create_window();
    replay_setup_windows();
    create_pic_now_background();
    load_pic();
    show_pic();
    cvSetMouseCallback("Current", on_mouse, 0);

    // 按固定时间推进回放，鼠标移动不改变帧号。
    while (replay_windows_open()) {
        int key = cvWaitKey(33);
        if (!replay_windows_open()) break;
        if (key == 27 && !replay_is_jumping()) break;
        const int jump = replay_jump_key(key, pic_num);
        if (jump >= 0) { start_flag = 0; pic_num = jump; load_pic(); }
        else if (jump == -2) { show_pic(); continue; }
        else if (key == ' ' || key == 's') start_flag = !start_flag;
        else if (key == 'm') midline_flag = !midline_flag;
        else if (key == 'f') replay_toggle_fill();
        else if (key == 'r') { start_flag = 0; pic_num = NUMOFSTART; load_pic(); }
        else if (key == 'p') replay_save(pImg_1, pImg_2);
        else if (key == 'a' || key == 'd') {
            start_flag = 0;
            pic_num = (pic_num + (key == 'a' ? NUMOFEND : 1)) % (NUMOFEND+1);
            load_pic();
        } else if (start_flag && !replay_is_jumping()) {
            if (pic_num < NUMOFEND) { ++pic_num; load_pic(); }
            else start_flag = 0;
        }
        show_pic();
    }
    cvReleaseImage(&pImg_1);
    cvReleaseImage(&pImg_2);
    cvDestroyAllWindows();
    return 0;
}
