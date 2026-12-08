#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "image.h"

uint8_t image_Buffer_0[CAMERA_H][CAMERA_W];
uint8_t *fullBuffer = &image_Buffer_0[0][0];

/* 独立圆环真值：用圆到像素的几何关系检验法向中心，而非逐行白区中点。 */
static void make_curve(float radius, float offset, float heading, int direction)
{
    int x, y;
    for (y = 0; y < CAMERA_H; ++y)
        for (x = 0; x < CAMERA_W; ++x) {
            float z = y > 15 ? 72.0f/(y-15) : 1000.0f;
            float gx = y > 15 ? (x-93.5f)/(1.6f*(y-15)) : 1000.0f;
            float dx = gx-offset-direction*radius*(float)cos(heading);
            float dz = z-0.85f+direction*radius*(float)sin(heading);
            float distance = (float)sqrt(dx*dx+dz*dz);
            image_Buffer_0[y][x] = fabs(distance-radius) <= 0.5f ? 220 : 20;
        }
}

int main(void)
{
    const float radii[] = {1.5f,2.5f,4.0f,1.5f,1.0f,0.85f};
    uint8_t mirror[CAMERA_H] = {0};
    int c, side, y, failures = 0;
    for (c = 0; c < 6; ++c)
        for (side = -1; side <= 1; side += 2) {
            float radius = radii[c], offset = c == 3 ? side*0.45f : c == 4 ? side*0.25f : 0.0f;
            float heading = c >= 4 ? side*0.25f : 0.0f;
            float sum = 0, worst = 0;
            int count = 0, eligible = 0, mirror_error = 0;
            image_reset(); make_curve(radius,offset,heading,side); image_main();
            for (y = 35; y <= 90; ++y) {
                float z = 72.0f/(y-15), dz = z-0.85f+side*radius*(float)sin(heading);
                float gx, expected, error;
                if (dz > radius*0.88f) continue;
                gx = offset+side*(radius*(float)cos(heading)-(float)sqrt(radius*radius-dz*dz));
                expected = 93.5f+1.6f*(y-15)*gx;
                if (expected < 8 || expected > 179) continue;
                ++eligible;
                if (side == -1) mirror[y] = mid_line[y];
                if (mid_line[y] == MISS) continue;
                error = (float)fabs(mid_line[y]-expected);
                sum += error; if (error > worst) worst = error; ++count;
                if (side == 1 && mirror[y] != MISS && abs((int)mid_line[y]+mirror[y]-187) > 3) ++mirror_error;
                if (image_Buffer_0[y][mid_line[y]] != 220) ++failures;
            }
            printf("radius %.2f offset %.2f heading %.2f side %d: rows %d/%d mean %.2f max %.2f mirror failures %d\n",radius,offset,heading,side,count,eligible,count ? sum/count : 999,worst,mirror_error);
            if (count < 20 || count*10 < eligible*7 || sum/count > 3.0f || worst > 7.0f || mirror_error) ++failures;
        }
    return failures ? 1 : 0;
}
