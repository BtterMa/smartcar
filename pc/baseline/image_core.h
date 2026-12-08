#ifndef IMAGE_CORE_H
#define IMAGE_CORE_H

#include "image.h"
#include <math.h>

#define IMAGE_MAX_NODES (CAMERA_H * white_num_MAX + 1)
/* 按本次采图的直道估计；移动摄像头后需重新测量路宽随行号的变化。 */
#define ROAD_WIDTH_SCALE 1.60f
#define ROAD_HORIZON 15.0f
#define ROAD_WIDTH_DEPTH 72.0f

typedef struct {
    uint8_t left;
    uint8_t right;
    int connect_num;
} image_range;

typedef struct {
    uint8_t num;
    image_range area[white_num_MAX + 1];
} image_ranges;

typedef struct {
    uint8_t left;
    uint8_t right;
    uint8_t width;
} image_road_range;

typedef struct {
    uint8_t white_num;
    image_road_range connected[white_num_MAX + 1];
} image_road;

static int image_parent[IMAGE_MAX_NODES];
static image_ranges white_range[CAMERA_H];
static image_road my_road[CAMERA_H];
static uint8_t image_trusted[CAMERA_H];
static uint8_t image_wide[CAMERA_H];
static uint8_t image_seed_row;
static int image_node_count;
static int image_road_root;
static int image_cross_state;
static int image_cross_votes;
static int image_exit_votes;
static int image_cross_fit_valid;
static int image_cross_age;
static int image_cross_gap;
static float image_entry_a;
static float image_entry_b = (CAMERA_W - 1) * 0.5f;
static int image_entry_valid;

/* 返回浮点数的绝对值。 */
static float image_abs(float value)
{
    return value < 0.0f ? -value : value;
}

/* 查找并压缩白区间并查集的根节点。 */
static int image_find_root(int node)
{
    int root;
    if (node <= 0 || node > image_node_count) return 0;
    root = node;
    while (image_parent[root] != root) root = image_parent[root];
    while (image_parent[node] != node) {
        int next = image_parent[node];
        image_parent[node] = root;
        node = next;
    }
    return root;
}

/* 根据行号估计当前相机视角下的车道路宽。 */
static float image_expected_width(int row)
{
    float width = ROAD_WIDTH_SCALE * (row - ROAD_HORIZON);
    if (width < 24.0f) width = 24.0f;
    if (width > 150.0f) width = 150.0f;
    return width;
}

/* 在有效赛道区域计算大津二值化阈值。 */
static int image_otsu(const uint8_t *pixels)
{
    unsigned long histogram[256] = {0};
    unsigned long total = (NEAR_LINE - FAR_LINE + 1) * CAMERA_W;
    unsigned long background = 0;
    unsigned long sum = 0;
    unsigned long background_sum = 0;
    double best_score = -1.0;
    int best = 128;
    int value;
    int i;

    /* 只用赛道有效区域统计阈值，避免车头、远处灯光改变直方图。 */
    for (i = FAR_LINE * CAMERA_W; i < (NEAR_LINE + 1) * CAMERA_W; ++i) {
        ++histogram[pixels[i]];
        sum += pixels[i];
    }
    for (value = 0; value < 255; ++value) {
        unsigned long foreground;
        double mean_background;
        double mean_foreground;
        double difference;
        double score;
        background += histogram[value];
        background_sum += (unsigned long)value * histogram[value];
        foreground = total - background;
        if (background == 0 || foreground == 0) continue;
        mean_background = (double)background_sum / background;
        mean_foreground = (double)(sum - background_sum) / foreground;
        difference = mean_background - mean_foreground;
        score = (double)background * foreground * difference * difference;
        if (score > best_score) {
            best_score = score;
            best = value;
        }
    }
    if (best < 24) best = 24;
    if (best > 235) best = 235;
    return best;
}

//二值化后的滤波
static void image_clean_binary(void)
{
    int row, x;
    uint8_t source[CAMERA_W];
    for (row = FAR_LINE; row <= NEAR_LINE; ++row) {
        for (x = 0; x < CAMERA_W; ++x) source[x] = IMG[row][x];
        for (x = 1; x < CAMERA_W - 1; ++x) {
            if (source[x - 1] == white && source[x + 1] == white)
                IMG[row][x] = white;
            else if (source[x - 1] == black && source[x + 1] == black)
                IMG[row][x] = black;
        }
    }
}

/* 计算白色区间的像素宽度。 */
static int image_range_width(const image_range *run)
{
    return (int)run->right - (int)run->left + 1;
}

//保留每行较宽的白区
static void image_insert_range(image_range *list, int *count, int left, int right)
{
    int i, smallest;
    image_range run;
    run.left = (uint8_t)left;
    run.right = (uint8_t)right;
    run.connect_num = 0;
    if (*count < white_num_MAX) {
        list[(*count)++] = run;
        return;
    }
    smallest = 0;
    for (i = 1; i < *count; ++i)
        if (image_range_width(&list[i]) < image_range_width(&list[smallest]))
            smallest = i;
    if (image_range_width(&run) > image_range_width(&list[smallest]))
        list[smallest] = run;
}

/* 对可信中线作稳健直线拟合并计算残差。 */
static int image_fit_line(float *slope, float *intercept, float *rms, int *samples)
{
    /* 稳健迭代加权：离群点影响变小，仅对可信双边中点拟合。 */
    float weight[CAMERA_H];
    float x[CAMERA_H], y[CAMERA_H];
    float delta = 3.0f;
    int row, count = 0, iteration;
    int first = CAMERA_H, last = -1;

    for (row = FAR_LINE; row <= NEAR_LINE; ++row) {
        if (mid_line[row] == MISS || !image_trusted[row]) continue;
        x[count] = mid_line[row];
        y[count] = (float)row;
        weight[count] = 1.0f;
        if (row < first) first = row;
        if (row > last) last = row;
        ++count;
    }
    *samples = count;
    if (count < 18 || last - first < 20) return 0;

    for (iteration = 0; iteration < 4; ++iteration) {
        float sw = 0.0f, sx = 0.0f, sy = 0.0f, sxx = 0.0f, sxy = 0.0f;
        float denominator;
        int i;
        for (i = 0; i < count; ++i) {
            sw += weight[i];
            sx += weight[i] * x[i];
            sy += weight[i] * y[i];
            sxx += weight[i] * y[i] * y[i];
            sxy += weight[i] * y[i] * x[i];
        }
        denominator = sw * sxx - sy * sy;
        if (image_abs(denominator) < 0.001f) return 0;
        *slope = (sw * sxy - sy * sx) / denominator;
        *intercept = (sx * sxx - sy * sxy) / denominator;
        for (i = 0; i < count; ++i) {
            float error;
            error = image_abs(x[i] - (*slope * y[i] + *intercept));
            weight[i] = error <= delta ? 1.0f : delta / error;
        }
    }

    {
        float error_sum = 0.0f;
        int i;
        for (i = 0; i < count; ++i) {
            float error = x[i] - (*slope * y[i] + *intercept);
            error_sum += error * error;
        }
        *rms = (float)sqrt(error_sum / count);
    }
    return 1;
}

/* 将当前灰度帧转换为二值图像。 */
void THRE(void)
{
    int row, x;
    if (fullBuffer == 0) return;
    threshold = (uint8_t)image_otsu(fullBuffer);
    for (row = 0; row < CAMERA_H; ++row)
        for (x = 0; x < CAMERA_W; ++x)
            IMG[row][x] = fullBuffer[row * CAMERA_W + x] > threshold ? white : black;
}

/* 清空当前帧的白色区间记录。 */
void head_clear(void)
{
    /* 有效处理区域已在扫描阶段限制，此处无需重复清除。 */
}

/* 返回指定白区间所属的连通域根节点。 */
int find_f(int node)
{
    return image_find_root(node);
}

/* 逐行提取白色区间并按位置编号。 */
void search_white_range(void)
{
    int row, x;
    image_node_count = 0;
    for (row = 0; row < CAMERA_H; ++row) white_range[row].num = 0;
    for (row = FAR_LINE; row <= NEAR_LINE; ++row) {
        image_range candidates[CAMERA_W / 2];
        int count = 0;
        x = 0;
        while (x < CAMERA_W) {
            int left, right;
            while (x < CAMERA_W && IMG[row][x] != white) ++x;
            if (x >= CAMERA_W) break;
            left = x;
            while (x < CAMERA_W && IMG[row][x] == white) ++x;
            right = x - 1;
            if (right - left + 1 >= 2)
                image_insert_range(candidates, &count, left, right);
        }
        for (x = 0; x < count; ++x) {
            int j = x;
            while (j > 0 && candidates[j - 1].left > candidates[j].left) {
                image_range temp = candidates[j - 1];
                candidates[j - 1] = candidates[j];
                candidates[j] = temp;
                --j;
            }
        }
        /* 先完成排序，再编号；噪点很多、替换小区间时也不会复制旧顺序。 */
        for (x = 0; x < count; ++x) {
            candidates[x].connect_num = ++image_node_count;
            white_range[row].area[x + 1] = candidates[x];
        }
        white_range[row].num = (uint8_t)count;
    }
}

/* 合并相邻行相互连接的白色区间。 */
void find_all_connect(void)
{
    int row, i, j;
    for (i = 1; i <= image_node_count; ++i) image_parent[i] = i;
    for (row = FAR_LINE + 1; row <= NEAR_LINE; ++row) {
        image_ranges *upper = &white_range[row - 1];
        image_ranges *lower = &white_range[row];
        for (i = 1; i <= lower->num; ++i) {
            for (j = 1; j <= upper->num; ++j) {
                image_range *a = &lower->area[i];
                image_range *b = &upper->area[j];
                if ((int)a->left <= (int)b->right + 1 &&
                    (int)a->right + 1 >= (int)b->left) {
                    int root_a = image_find_root(a->connect_num);
                    int root_b = image_find_root(b->connect_num);
                    if (root_a && root_b && root_a != root_b)
                        image_parent[root_b] = root_a;
                }
            }
        }
    }
}

/* 从车前入口选出连通道路区域。 */
void find_road(void)
{
    int row, run, best_row = -1, best_run = -1;
    float best_score = 1000000.0f;
    const float reference = (CAMERA_W - 1) * 0.5f;
    image_road_root = 0;
    image_seed_row = NEAR_LINE;
    for (row = 0; row < CAMERA_H; ++row) my_road[row].white_num = 0;
    for (row = NEAR_LINE; row >= NEAR_LINE - 12 && row >= FAR_LINE; --row) {
        int span_left = CAMERA_W, span_right = -1, coverage = 0;
        for (run = 1; run <= white_range[row].num; ++run) {
            image_range *candidate = &white_range[row].area[run];
            if (candidate->left < span_left) span_left = candidate->left;
            if (candidate->right > span_right) span_right = candidate->right;
            coverage += image_range_width(candidate);
        }

        if (white_range[row].num >= 2 && span_right >= span_left) {
            float center = (span_left + span_right) * 0.5f;
            float width = (float)(span_right - span_left + 1);
            float expected = image_expected_width(row);
            if (width >= expected * 0.75f && coverage >= expected * 0.3f &&
                image_abs(center - reference) <= 58.0f) {
                float best_distance = 1000000.0f;
                for (run = 1; run <= white_range[row].num; ++run) {
                    image_range *candidate = &white_range[row].area[run];
                    float candidate_center = (candidate->left + candidate->right) * 0.5f;
                    float distance = image_abs(candidate_center - reference);
                    if (distance < best_distance) {
                        best_distance = distance;
                        best_row = row;
                        best_run = run;
                    }
                }
                if (best_run >= 0) break;
            }
        }

        best_score = 1000000.0f;
        for (run = 1; run <= white_range[row].num; ++run) {
            image_range *candidate = &white_range[row].area[run];
            float center = (candidate->left + candidate->right) * 0.5f;
            float distance = image_abs(center - reference);
            float width = (float)image_range_width(candidate);
            float expected = image_expected_width(row);
            float score = distance * 2.0f + image_abs(width - expected) * 0.12f;
            if (candidate->left <= reference && candidate->right >= reference)
                score -= 12.0f;
            if (width < 14.0f || distance > 58.0f) continue;
            if (score < best_score) {
                best_score = score;
                best_row = row;
                best_run = run;
            }
        }
        if (best_run >= 0) break;
    }
    if (best_run < 0) return;

    image_seed_row = (uint8_t)best_row;
    image_road_root = image_find_root(white_range[best_row].area[best_run].connect_num);
    for (row = FAR_LINE; row <= NEAR_LINE; ++row) {
        int index;
        for (index = 1; index <= white_range[row].num; ++index) {
            image_range *range = &white_range[row].area[index];
            if (image_find_root(range->connect_num) != image_road_root) continue;
            if (my_road[row].white_num >= white_num_MAX) break;
            ++my_road[row].white_num;
            my_road[row].connected[my_road[row].white_num].left = range->left;
            my_road[row].connected[my_road[row].white_num].right = range->right;
            my_road[row].connected[my_road[row].white_num].width =
                (uint8_t)image_range_width(range);
        }
    }
}

//白条续接
uint8_t find_continue(uint8_t row, uint8_t run)
{
    int j, best = 0, best_overlap = 0;
    image_road_range *lower;
    if (row >= CAMERA_H || row <= FAR_LINE || run == 0 || run > my_road[row].white_num)
        return MISS;
    lower = &my_road[row].connected[run];
    for (j = 1; j <= my_road[row - 1].white_num; ++j) {
        image_road_range *upper = &my_road[row - 1].connected[j];
        int left = lower->left > upper->left ? lower->left : upper->left;
        int right = lower->right < upper->right ? lower->right : upper->right;
        int overlap = right - left + 1;
        if (overlap > best_overlap) {
            best_overlap = overlap;
            best = j;
        }
    }
    return best ? (uint8_t)best : MISS;
}

/* 只跟踪近端入口连通域；弯道丢线后不从画面中心重新搜索。 */
void ordinary_two_line(void)
{
    int row, last_row = -1, missing = 0, trusted_count = 0;
    float last_center = 93.5f, slope = 0.0f;
    int previous_left = 0, previous_right = CAMERA_W - 1;
    int previous_width = 0;
    for (row = 0; row < CAMERA_H; ++row) {
        left_line[row] = right_line[row] = mid_line[row] = MISS;
        image_trusted[row] = image_wide[row] = 0;
    }
    if (!image_road_root) return;
    if (image_cross_state >= IMAGE_CROSS_ENTRY && image_entry_valid && image_cross_age<=8)
        slope = image_entry_a;

    for (row = image_seed_row; row >= FAR_LINE; --row) {
        float width = image_expected_width(row);
        float predicted = last_row < 0 ? 93.5f :
            last_center + slope * (row - last_row);
        float best_score = 1e6f;
        int best = 0, j;
        if (last_row < 0 && image_cross_state >= IMAGE_CROSS_ENTRY && image_entry_valid && image_cross_age<=8)
            predicted = image_entry_a * row + image_entry_b;
        if (predicted < 0.0f || predicted > CAMERA_W - 1) break;

        /* 小黑条可能把车道分成多个白区间；仅在间隙短且总路宽合理时合并。 */
        if (my_road[row].white_num >= 3) {
            int first = my_road[row].connected[1].left;
            int last = first, gaps_ok = 1;
            for (j = 1; j <= my_road[row].white_num; ++j) {
                image_road_range *run = &my_road[row].connected[j];
                if (j > 1 && run->left - last > 10) gaps_ok = 0;
                last = run->right;
            }
            if (gaps_ok && last - first >= width * 0.7f &&
                last - first <= width * 1.3f &&
                predicted >= first && predicted <= last) {
                float center = (first + last) * 0.5f;
                if (last_row >= 0 && image_abs(center - predicted) > 6.0f) center = predicted;
                left_line[row] = (uint8_t)first;
                right_line[row] = (uint8_t)last;
                mid_line[row] = (uint8_t)(center + 0.5f);
                last_center = center; last_row = row; missing = 0;
                previous_left = first; previous_right = last;
                previous_width = last - first + 1;
                continue;
            }
        }
        for (j = 1; j <= my_road[row].white_num; ++j) {
            image_road_range *run = &my_road[row].connected[j];
            float distance = predicted < run->left ? run->left - predicted :
                (predicted > run->right ? predicted - run->right : 0.0f);
            int l = run->left > previous_left ? run->left : previous_left;
            int r = run->right < previous_right ? run->right : previous_right;
            int overlap = r >= l ? r - l + 1 : 0;
            float score = 3.0f * distance + image_abs(run->width - width) * 0.1f;
            if (last_row >= 0) score -= overlap * 0.12f;
            if (distance > 8.0f || (last_row >= 0 && !overlap)) continue;
            if (score < best_score) { best_score = score; best = j; }
        }
        if (!best) { if (++missing > 4) break; continue; }
        {
            image_road_range *run = &my_road[row].connected[best];
            int clipped_left = run->left <= 1;
            int clipped_right = run->right >= CAMERA_W - 2;
            int broad = run->width > width * 1.25f;
            float center;
            if ((clipped_left || clipped_right) && run->width > width * 1.10f)
                broad = 1;
            if (previous_width && run->width > width * 1.10f &&
                run->width > previous_width + 3) broad = 1;
            if (!clipped_left && !clipped_right && run->width < width * 0.45f) {
                if (++missing > 4) break;
                continue;
            }
            /* 入口太短或被遮挡时，只保留最近入口切向，不沿用旧中线。 */
            if (broad && trusted_count < 10 && image_entry_valid && image_cross_age <= 6 &&
                image_cross_state>=IMAGE_CROSS_ENTRY) {
                slope = image_entry_a;
                predicted = last_row < 0 ? image_entry_a * row + image_entry_b :
                    last_center + slope * (row - last_row);
            }
            if (last_row < 0 && clipped_left && !clipped_right)
                center = run->right - width * 0.5f;
            else if (last_row < 0 && clipped_right && !clipped_left)
                center = run->left + width * 0.5f;
            else if (broad || (clipped_left && clipped_right)) center = predicted;
            else if (clipped_left) center = run->right - width * 0.5f;
            else if (clipped_right) center = run->left + width * 0.5f;
            else center = (run->left + run->right) * 0.5f;
            if (last_row >= 0 && image_abs(center - predicted) > 8.0f) {
                if (predicted >= run->left && predicted <= run->right) {
                    if (!broad && !clipped_left && !clipped_right)
                        center = predicted + (center > predicted ? 4.0f : -4.0f);
                    else center = predicted;
                }
                else { if (++missing > 4) break; continue; }
            }
            if (center < 0.0f || center > CAMERA_W - 1) break;
            if (IMG[row][(int)(center + 0.5f)] != white) {
                if (++missing > 4) break;
                continue;
            }
            left_line[row] = run->left;
            right_line[row] = run->right;
            mid_line[row] = (uint8_t)(center + 0.5f);
            image_wide[row] = (uint8_t)broad;
            image_trusted[row] = !broad && !clipped_left && !clipped_right;
            if (image_trusted[row]) ++trusted_count;
            if (last_row >= 0 && image_trusted[row]) {
                float measured = (center - last_center) / (row - last_row);
                if (measured > 2.0f) measured = 2.0f;
                if (measured < -2.0f) measured = -2.0f;
                slope = 0.7f * slope + 0.3f * measured;
            }
            last_center = center; last_row = row; missing = 0;
            previous_left = run->left; previous_right = run->right;
            previous_width = run->width;
        }
    }
}

/* 保留已完成的弯道或十字中线，否则执行普通巡线。 */
void get_mid_line(void)
{
    int row;
    for (row = FAR_LINE; row <= NEAR_LINE; ++row) {
        /* 保留已经计算出的法向偏移或十字中线结果。 */
        if (mid_line[row] != MISS) continue;
        if (left_line[row] == MISS || right_line[row] == MISS) {
            mid_line[row] = MISS;
        } else {
            mid_line[row] = (uint8_t)((left_line[row] + right_line[row]) / 2);
        }
    }
}

/* 对连续入口或出口短段作直线最小二乘拟合。 */
static int image_short_fit(int first, int last, float *a, float *b)
{
    float sy = 0.0f, sx = 0.0f, syy = 0.0f, syx = 0.0f;
    int row, n = 0;
    for (row = first; row <= last; ++row) {
        if (mid_line[row] == MISS || !image_trusted[row]) continue;
        sy += row; sx += mid_line[row];
        syy += row * row; syx += row * mid_line[row]; ++n;
    }
    if (n < 6 || n * syy - sy * sy < 1.0f) return 0;
    *a = (n * syx - sy * sx) / (n * syy - sy * sy);
    *b = (sx - *a * sy) / n;
    return 1;
}

/* 根据当前道路证据更新十字状态。 */
static void image_update_cross(void);

/* 近似地面坐标以一个路宽为单位；属于图像先验，移动摄像头后需重新标定。 */
static int image_ground_pixel(float x, float z, int *px, int *py)
{
    float y, pixel_x;
    if (z <= 0.05f) return 0;
    y = ROAD_HORIZON + ROAD_WIDTH_DEPTH / z;
    pixel_x = 93.5f + ROAD_WIDTH_SCALE * (y - ROAD_HORIZON) * x;
    if (!(pixel_x >= 0.0f && pixel_x <= CAMERA_W - 1 &&
          y >= FAR_LINE && y <= NEAR_LINE)) return 0;
    *px = (int)(pixel_x + 0.5f);
    *py = (int)(y + 0.5f);
    return *px >= 0 && *px < CAMERA_W && *py >= FAR_LINE && *py <= NEAR_LINE;
}

#include "image_curve.h"
#include "image_events.h"

/* 清除巡线历史，保留安全状态，供当前输入无效时使用。 */
static void image_reset_lane(void)
{
    int row, x;
    junction_reset_exit();
    image_cross_state = IMAGE_CROSS_NORMAL;
    image_cross_votes = image_exit_votes = image_cross_age = image_cross_gap = 0;
    image_cross_fit_valid = image_entry_valid = image_road_root = 0;
    image_entry_a = 0.0f; image_entry_b = 93.5f;
    for (row = 0; row < CAMERA_H; ++row) {
        mid_line[row] = left_line[row] = right_line[row] = MISS;
        image_trusted[row] = image_wide[row] = 0;
        my_road[row].white_num = 0;
        for (x = 0; x < CAMERA_W; ++x) road_mask[row][x] = 0;
    }
}

/* 开始新序列，清除巡线、识别和停车保护历史。 */
void image_reset(void)
{
    image_reset_lane();
    image_events_reset();
}

/* 返回当前十字识别状态。 */
int image_get_cross_state(void) { return image_cross_state; }

/* 统计当前帧有效中线的行数。 */
int image_get_valid_rows(void)
{
    int row, count = 0;
    for (row = FAR_LINE; row <= NEAR_LINE; ++row)
        if (mid_line[row] != MISS) ++count;
    return count;
}

/* 每个新采集帧调用一次，完成巡线、事件识别和保护更新。 */
void image_main(void)
{
    int row, x, white_pixels = 0;
    float slope = 0.0f, intercept = 0.0f, rms = 0.0f;
    int samples = 0;
    if (fullBuffer == 0) {
        image_reset_lane();
        for (row = 0; row < CAMERA_H; ++row)
            for (x = 0; x < CAMERA_W; ++x) IMG[row][x] = binary_image[row][x] = black;
        image_events_update(2);
        return;
    }
    /* 1. Otsu 二值化；空图直接清状态，不沿用上一帧的道路。 */
    THRE();
    for (row = 0; row < CAMERA_H; ++row)
        for (x = 0; x < CAMERA_W; ++x) {
            binary_image[row][x] = IMG[row][x];
            road_mask[row][x] = 0;
        }
    for (row = FAR_LINE; row <= NEAR_LINE; ++row)
        for (x = 0; x < CAMERA_W; ++x)
            if (IMG[row][x] == white) ++white_pixels;
    if (white_pixels < 40 || white_pixels > (NEAR_LINE-FAR_LINE+1)*CAMERA_W-40) {
        image_reset_lane();
        image_events_update(1);
        return;
    }
    head_clear();
    image_clean_binary();
    for (row = 0; row < CAMERA_H; ++row)
        for (x = 0; x < CAMERA_W; ++x) binary_image[row][x] = IMG[row][x];
    /* 2. 白区间并查集选入口连通域，再从近到远逐行跟踪。 */
    search_white_range();
    find_all_connect();
    find_road();
    for (row = FAR_LINE; row <= NEAR_LINE; ++row) {
        int run;
        for (run = 1; run <= my_road[row].white_num; ++run)
            for (x = my_road[row].connected[run].left;
                 x <= my_road[row].connected[run].right; ++x) road_mask[row][x] = 1;
    }
    ordinary_two_line();

    /* 3. 仅在残差较小时修正直道，不把真实弯道拉成直线。 */
    if (image_fit_line(&slope, &intercept, &rms, &samples) && rms < 2.6f) {
        for (row = FAR_LINE; row <= image_seed_row; ++row) {
            int fitted;
            if (mid_line[row] == MISS || !image_trusted[row]) continue;
            fitted = (int)(slope * row + intercept + 0.5f);
            if (fitted < 0 || fitted >= CAMERA_W || IMG[row][fitted] != white ||
                image_abs((float)fitted-mid_line[row]) > 4.0f) continue;
            mid_line[row] = (uint8_t)fitted;
        }
    }

    /* 4. 十字证据与状态机；5. 有序轮廓沿地面法线配对弯道中线。 */
    image_prepare_edges();
    image_update_cross();
    image_follow_curve();
    /* 排除与当前行驶通道不连续的远处碎片。 */
    {
        int previous = -1, stopped = 0;
        for (row = NEAR_LINE; row >= FAR_LINE; --row) {
            /* 十字外推与像素取整也必须落在实际白色路面上。 */
            if (mid_line[row] != MISS && binary_image[row][mid_line[row]] != white)
                mid_line[row] = MISS;
            if (mid_line[row] == MISS) continue;
            if (previous >= 0) {
                /* 不跨越长丢线区连接远端碎片。保留短斑马纹/单像素缺口。 */
                if (previous-row > 4) stopped = 1;
                float difference = (float)mid_line[row]-mid_line[previous];
                float limit = 4.0f*(previous-row)+2.0f;
                if (image_abs(difference) > limit) {
                    int limited_x = mid_line[previous] + (difference > 0.0f ? (int)limit : -(int)limit);
                    if (image_abs(difference) <= limit+12.0f && limited_x >= 0 &&
                        limited_x < CAMERA_W && IMG[row][limited_x] == white) mid_line[row] = (uint8_t)limited_x;
                    else stopped = 1;
                }
            }
            if (stopped) mid_line[row] = left_line[row] = right_line[row] = MISS;
            else previous = row;
        }
    }
    image_events_update(0);
    for (row = FAR_LINE; row <= NEAR_LINE; ++row) {
        if (left_line[row] != MISS) IMG[row][left_line[row]] = blue;
        if (right_line[row] != MISS) IMG[row][right_line[row]] = green;
        if (mid_line[row] != MISS) IMG[row][mid_line[row]] = red;
    }
}

/* 按指定长度填充字节数组。 */
void my_memset(uint8_t *ptr, uint8_t value, uint8_t size)
{
    uint8_t i;
    for (i = 0; i < size; ++i) ptr[i] = value;
}

#endif





