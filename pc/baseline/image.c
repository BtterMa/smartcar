#include "image.h"

uint8_t threshold = 128;
uint8_t IMG[CAMERA_H][CAMERA_W];
uint8_t binary_image[CAMERA_H][CAMERA_W];
uint8_t road_mask[CAMERA_H][CAMERA_W];
uint8_t left_line[CAMERA_H];
uint8_t right_line[CAMERA_H];
uint8_t mid_line[CAMERA_H];

#if ADS
uint8_t *fullBuffer = &mt9v03x_image[0][0];
#endif

#include "image_core.h"
