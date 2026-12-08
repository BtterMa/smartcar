#include <stdio.h>
#include <string.h>
#include "image.h"

uint8_t image_Buffer_0[CAMERA_H][CAMERA_W];
uint8_t *fullBuffer = &image_Buffer_0[0][0];

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #condition); return 1; \
} } while (0)

static void make_straight(int center)
{
    int y, x;
    for (y = 0; y < CAMERA_H; ++y) {
        int width = (int)(1.60f * (y - 15));
        if (width < 24) width = 24;
        if (width > 150) width = 150;
        for (x = 0; x < CAMERA_W; ++x)
            image_Buffer_0[y][x] = x >= center - width / 2 && x <= center + width / 2 ? 220 : 20;
    }
}

static int empty_output(void)
{
    int y;
    if (image_get_valid_rows() != 0 || image_get_cross_state() != IMAGE_CROSS_NORMAL) return 0;
    for (y = 0; y < CAMERA_H; ++y)
        if (mid_line[y] != MISS || left_line[y] != MISS || right_line[y] != MISS) return 0;
    return 1;
}

int main(void)
{
    int y, x;
    image_reset();
    CHECK(empty_output());

    /* Synthetic cross: two candidate frames, then confirmation. */
    make_straight(94);
    for (y = 55; y <= 80; ++y)
        for (x = 0; x < CAMERA_W; ++x) image_Buffer_0[y][x] = 220;
    image_main();
    CHECK(image_get_cross_state() == IMAGE_CROSS_CANDIDATE);
    image_main();
    CHECK(image_get_cross_state() == IMAGE_CROSS_CANDIDATE);
    image_main();
    CHECK(image_get_cross_state() == IMAGE_CROSS_ENTRY);
    for (y = 81; y <= NEAR_LINE; ++y)
        for (x = 0; x < CAMERA_W; ++x) image_Buffer_0[y][x] = 220;
    image_main();
    CHECK(image_get_cross_state() == IMAGE_CROSS_INSIDE);
    make_straight(94);
    image_main();
    CHECK(image_get_cross_state() == IMAGE_CROSS_EXIT);
    image_main();
    image_main();
    CHECK(image_get_cross_state() == IMAGE_CROSS_NORMAL);
    image_reset();
    make_straight(94);
    image_main();
    CHECK(image_get_valid_rows() >= 75);
    CHECK(image_get_cross_state() == IMAGE_CROSS_NORMAL);
    for (y = 25; y <= 95; y += 10)
        CHECK(mid_line[y] >= 92 && mid_line[y] <= 96);
    for (y = 0; y < CAMERA_H; ++y) {
        if (y < FAR_LINE || y > NEAR_LINE) CHECK(mid_line[y] == MISS);
        if (mid_line[y] != MISS) {
            CHECK(mid_line[y] < CAMERA_W);
            CHECK(IMG[y][mid_line[y]] == red);
        }
    }

    /* 背景与车头曝光改变，不应改变 ROI 阈值和直道中心。 */
    {
        uint8_t saved_threshold = threshold;
        for (y = 0; y < CAMERA_H; ++y)
            if (y < FAR_LINE || y > NEAR_LINE)
                memset(image_Buffer_0[y], 255, CAMERA_W);
        image_main();
        CHECK(threshold == saved_threshold);
        CHECK(mid_line[70] >= 92 && mid_line[70] <= 96);
    }
    memset(image_Buffer_0, 0, sizeof(image_Buffer_0));
    image_main();
    CHECK(empty_output());
    for (y = 0; y < CAMERA_H; ++y)
        for (x = 0; x < CAMERA_W; ++x) CHECK(road_mask[y][x] == 0);
    memset(image_Buffer_0, 255, sizeof(image_Buffer_0));
    image_main();
    CHECK(empty_output());

    make_straight(110);
    image_main();
    CHECK(image_get_valid_rows() >= 60);
    CHECK(mid_line[70] >= 108 && mid_line[70] <= 112);
    image_reset();
    CHECK(empty_output());

    make_straight(94);
    image_main();
    CHECK(find_continue(255, 1) == MISS);
    CHECK(find_continue(NEAR_LINE, 0) == MISS);
    /* More runs than the per-row capacity: keep bounded, sorted ranges. */
    for (y = 0; y < CAMERA_H; ++y)
        for (x = 0; x < CAMERA_W; ++x)
            image_Buffer_0[y][x] = (x / 2) % 2 ? 220 : 20;
    image_reset();
    image_main();
    for (y = 0; y < CAMERA_H; ++y) {
        CHECK(mid_line[y] == MISS || mid_line[y] < CAMERA_W);
        CHECK(left_line[y] == MISS || left_line[y] < CAMERA_W);
        CHECK(right_line[y] == MISS || right_line[y] < CAMERA_W);
    }
    fullBuffer = NULL;
    image_main();
    CHECK(empty_output());
    for (y = 0; y < CAMERA_H; ++y)
        for (x = 0; x < CAMERA_W; ++x) CHECK(IMG[y][x] == black);
    puts("Image boundary tests passed.");
    return 0;
}
