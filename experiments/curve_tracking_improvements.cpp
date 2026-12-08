/*
 * 智能车弯道循迹算法改进实现
 *
 * 基于 one_battle1_curve.cpp 的针对性优化
 * 保持 C99 兼容性，可移植到 TC264
 *
 * 改进点：
 * 1. 增强种子点搜索 - 多候选策略
 * 2. 自适应透视参数学习 - 动态权重
 * 3. 边界速度预测增强 - 加速度模型
 * 4. 多模型中线估计 - 加权融合
 */

#include <math.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

// 假设这些已在原代码中定义
#define CAMERA_H 120
#define CAMERA_W 188
#define NEAR_LINE 99
#define FAR_LINE 1
#define RIGHT_SIDE 187
#define MISS 255

// ==================== 改进1: 增强种子点搜索 ====================

typedef struct {
    int row;
    int left;
    int right;
    float confidence;
} SeedCandidate;

/**
 * 多候选种子点搜索策略
 *
 * 改进点：
 * - 降低连续性要求从3行到2行
 * - 引入置信度评分机制
 * - 使用上一帧中线作为先验
 * - 考虑部分遮挡情况
 */
int find_seed_candidates(
    const uint8_t observed_left[CAMERA_H],
    const uint8_t observed_right[CAMERA_H],
    const uint8_t mid_line_last[CAMERA_H],
    float curve_width_scale,
    float curve_horizon,
    SeedCandidate* candidates,
    int max_candidates)
{
    int n_candidates = 0;

    // 从近到远扫描，优先近处种子点
    for (int y = NEAR_LINE; y >= 75 && n_candidates < max_candidates; --y) {
        int l = observed_left[y];
        int r = observed_right[y];

        // 基本有效性检查
        if (l >= CAMERA_W || r >= CAMERA_W || r - l < 35 || r - l > 180)
            continue;

        // 透视约束检查（放宽到0.45）
        float expected_width = curve_width_scale * (y - curve_horizon);
        if (r - l < expected_width * 0.45f)
            continue;

        // 计算置信度
        float confidence = 0.0f;

        // 1. 宽度合理性 (0-40分)
        float width_ratio = (r - l) / (expected_width * 0.8f);
        if (width_ratio >= 0.6f && width_ratio <= 1.5f) {
            confidence += 40.0f * (1.0f - fabsf(width_ratio - 1.0f));
        }

        // 2. 短期稳定性 (0-30分) - 只需2行
        int stable_count = 0;
        for (int d = 1; d <= 2; ++d) {
            if (y - d < FAR_LINE) break;
            int ll = observed_left[y - d];
            int rr = observed_right[y - d];
            if (ll < CAMERA_W && rr < CAMERA_W) {
                bool left_stable = (l <= 1 || ll <= 1 || abs(l - ll) <= 6 * d);
                bool right_stable = (r >= RIGHT_SIDE - 1 || rr >= RIGHT_SIDE - 1 || abs(r - rr) <= 6 * d);
                if (left_stable && right_stable) {
                    stable_count++;
                }
            }
        }
        confidence += 15.0f * stable_count;

        // 3. 与上一帧中线的一致性 (0-30分)
        if (mid_line_last[y] < CAMERA_W) {
            float center = 0.5f * (l + r);
            float last_center = mid_line_last[y];
            float deviation = fabsf(center - last_center);
            if (deviation < 20.0f) {
                confidence += 30.0f * (1.0f - deviation / 20.0f);
            }
        }

        // 4. 边界对称性 (0-10分)
        if (l > 1 && r < RIGHT_SIDE - 1) {
            confidence += 10.0f;
        }

        // 只保留置信度超过阈值的候选
        if (confidence >= 40.0f) {
            candidates[n_candidates].row = y;
            candidates[n_candidates].left = l;
            candidates[n_candidates].right = r;
            candidates[n_candidates].confidence = confidence;
            n_candidates++;
        }
    }

    // 按置信度降序排序
    for (int i = 0; i < n_candidates - 1; ++i) {
        for (int j = i + 1; j < n_candidates; ++j) {
            if (candidates[j].confidence > candidates[i].confidence) {
                SeedCandidate temp = candidates[i];
                candidates[i] = candidates[j];
                candidates[j] = temp;
            }
        }
    }

    return n_candidates;
}


// ==================== 改进2: 自适应透视参数学习 ====================

/**
 * 根据拟合质量动态调整透视参数学习率
 *
 * 改进点：
 * - 拟合误差小时快速学习
 * - 拟合误差大时保守更新
 * - 初始阶段快速收敛
 */
void adaptive_perspective_learning(
    float horizon,
    float width_scale,
    int n_samples,
    float fit_error,
    float center_error,
    bool* learned,
    float* curve_horizon,
    float* curve_width_scale)
{
    // 归一化误差
    float norm_fit_error = fit_error / (n_samples + 1e-6f);
    float norm_center_error = center_error / (n_samples + 1e-6f);

    // 基础学习率
    float base_weight = *learned ? 0.04f : 1.0f;

    // 根据拟合质量调整
    // 误差小于1.0时：快速学习（最高0.20）
    // 误差大于2.0时：保守更新（回到0.04）
    float quality_factor = 1.0f;
    if (norm_fit_error < 1.0f && norm_center_error < 1.0f) {
        // 高质量：增加学习率
        quality_factor = 1.0f + 4.0f * expf(-norm_fit_error - norm_center_error);
    } else if (norm_fit_error > 2.0f || norm_center_error > 2.0f) {
        // 低质量：降低学习率
        quality_factor = 0.5f;
    }

    float adaptive_weight = base_weight * quality_factor;
    if (adaptive_weight > 0.20f) adaptive_weight = 0.20f;
    if (adaptive_weight < 0.02f) adaptive_weight = 0.02f;

    // 更新参数
    *curve_horizon += adaptive_weight * (horizon - *curve_horizon);
    *curve_width_scale += adaptive_weight * (width_scale - *curve_width_scale);

    *learned = true;
}


// ==================== 改进3: 边界速度预测增强 ====================

typedef struct {
    float position[2];      // 左右边界位置
    float velocity[2];      // 速度
    float acceleration[2];  // 加速度
    int last_y[2];         // 上次观测行
} BoundaryTracker;

/**
 * 使用加速度模型进行边界预测
 *
 * 改进点：
 * - 从一阶（速度）升级到二阶（加速度）模型
 * - 更准确预测急弯边界位置
 * - 平滑滤波减少抖动
 */
void predict_boundary_with_acceleration(
    BoundaryTracker* tracker,
    int side,
    int current_y,
    float* predicted_position)
{
    int delta_y = tracker->last_y[side] - current_y;
    if (delta_y <= 0) {
        *predicted_position = tracker->position[side];
        return;
    }

    // 二阶预测: x = x0 + v*dt + 0.5*a*dt^2
    float dt = (float)delta_y;
    *predicted_position = tracker->position[side] +
                         tracker->velocity[side] * dt +
                         0.5f * tracker->acceleration[side] * dt * dt;
}

/**
 * 更新边界跟踪器状态
 */
void update_boundary_tracker(
    BoundaryTracker* tracker,
    int side,
    int current_y,
    float measured_position)
{
    if (tracker->last_y[side] > 0) {
        int delta_y = tracker->last_y[side] - current_y;
        if (delta_y > 0 && delta_y <= 5) {
            // 计算当前速度和加速度
            float current_velocity = (measured_position - tracker->position[side]) / delta_y;
            float current_acceleration = (current_velocity - tracker->velocity[side]) / delta_y;

            // 平滑滤波 (α=0.3 for velocity, α=0.2 for acceleration)
            tracker->velocity[side] = 0.3f * current_velocity + 0.7f * tracker->velocity[side];
            tracker->acceleration[side] = 0.2f * current_acceleration + 0.8f * tracker->acceleration[side];

            // 限制加速度范围（防止异常值）
            if (tracker->acceleration[side] > 2.0f) tracker->acceleration[side] = 2.0f;
            if (tracker->acceleration[side] < -2.0f) tracker->acceleration[side] = -2.0f;
        }
    }

    tracker->position[side] = measured_position;
    tracker->last_y[side] = current_y;
}


// ==================== 改进4: 多模型中线估计 ====================

typedef struct {
    float x;
    float confidence;
} MidlineEstimate;

/**
 * 模型1: 几何法线模型（当前算法）
 */
float estimate_midline_geometric(
    float left_x,
    float right_x,
    float left_normal_x,
    float right_normal_x,
    bool left_valid,
    bool right_valid,
    float normal_confidence)
{
    if (left_valid && right_valid && normal_confidence > 0.5f) {
        return 0.5f * (left_normal_x + right_normal_x);
    } else if (left_valid && right_valid) {
        return 0.5f * (left_x + right_x);
    } else if (left_valid) {
        return left_normal_x;
    } else if (right_valid) {
        return right_normal_x;
    }
    return 0.5f * (left_x + right_x);  // fallback
}

/**
 * 模型2: 直接边界平均模型
 */
float estimate_midline_direct(
    float left_x,
    float right_x,
    bool left_valid,
    bool right_valid)
{
    if (left_valid && right_valid) {
        return 0.5f * (left_x + right_x);
    } else if (left_valid) {
        return left_x + 39.0f;  // 默认半宽
    } else if (right_valid) {
        return right_x - 39.0f;
    }
    return 93.5f;  // 图像中心
}

/**
 * 模型3: 曲率驱动模型（基于历史曲率外推）
 */
float estimate_midline_curvature(
    const float* mid_history,
    int current_y,
    int history_length)
{
    if (history_length < 3) {
        return mid_history[current_y];
    }

    // 使用二阶差分估计曲率
    int y1 = current_y + 1;
    int y2 = current_y + 2;
    int y3 = current_y + 3;

    if (y3 < CAMERA_H) {
        float d1 = mid_history[y2] - mid_history[y1];
        float d2 = mid_history[y3] - mid_history[y2];
        float curvature = d2 - d1;

        // 基于曲率外推
        return mid_history[y1] - d1 - curvature;
    }

    return mid_history[current_y];
}

/**
 * 多模型融合
 *
 * 根据各模型的置信度进行加权平均
 */
float fuse_midline_models(
    float geo_estimate,
    float direct_estimate,
    float curve_estimate,
    float geo_conf,
    float direct_conf,
    float curve_conf)
{
    // 归一化权重
    float total_conf = geo_conf + direct_conf + curve_conf;
    if (total_conf < 0.01f) {
        // 所有模型都不可信，返回几何估计
        return geo_estimate;
    }

    float w_geo = geo_conf / total_conf;
    float w_direct = direct_conf / total_conf;
    float w_curve = curve_conf / total_conf;

    return w_geo * geo_estimate + w_direct * direct_estimate + w_curve * curve_estimate;
}


// ==================== 改进5: 分段自适应样条拟合（可选）====================

/**
 * 三次B样条基函数
 */
float cubic_bspline_basis(float t, int i)
{
    float u = t - (float)i;
    if (u < 0.0f || u >= 4.0f) return 0.0f;

    if (u < 1.0f) {
        return u * u * u / 6.0f;
    } else if (u < 2.0f) {
        return (-3.0f * u * u * u + 12.0f * u * u - 12.0f * u + 4.0f) / 6.0f;
    } else if (u < 3.0f) {
        return (3.0f * u * u * u - 24.0f * u * u + 60.0f * u - 44.0f) / 6.0f;
    } else {
        float v = 4.0f - u;
        return v * v * v / 6.0f;
    }
}

/**
 * 自适应窗口大小
 *
 * 根据局部曲率决定拟合窗口
 */
int adaptive_fit_window(
    const float* centerline,
    int at_row,
    int top,
    int bottom)
{
    // 计算局部曲率指标
    if (at_row - 5 < top || at_row + 5 > bottom) {
        return 7;  // 边界附近使用默认窗口
    }

    float d1 = centerline[at_row] - centerline[at_row + 1];
    float d2 = centerline[at_row - 1] - centerline[at_row];
    float curvature = fabsf(d2 - d1);

    // 曲率大（急弯）用小窗口，曲率小（直道）用大窗口
    if (curvature > 3.0f) {
        return 5;   // 急弯：小窗口，更灵活
    } else if (curvature < 1.0f) {
        return 10;  // 直道：大窗口，更平滑
    } else {
        return 7;   // 中等曲率：默认窗口
    }
}


// ==================== 集成示例 ====================

/**
 * 集成所有改进的主处理函数示例
 *
 * 这个函数展示了如何将各个改进点整合到现有的 curve_process 流程中
 */
bool improved_curve_process_example(
    const uint8_t observed_left[CAMERA_H],
    const uint8_t observed_right[CAMERA_H],
    const uint8_t mid_line_last[CAMERA_H],
    float* curve_horizon,
    float* curve_width_scale,
    bool* learned,
    uint8_t mid_line_out[CAMERA_H])
{
    // 1. 使用改进的种子点搜索
    SeedCandidate candidates[10];
    int n_candidates = find_seed_candidates(
        observed_left, observed_right, mid_line_last,
        *curve_width_scale, *curve_horizon,
        candidates, 10);

    if (n_candidates == 0) {
        return false;  // 未找到有效种子点
    }

    // 选择最佳候选
    int seed_row = candidates[0].row;
    int seed_l = candidates[0].left;
    int seed_r = candidates[0].right;

    // 2. 边界追踪（使用加速度预测）
    static BoundaryTracker tracker = {{0}, {0}, {0}, {0}};

    // ... 这里进行边界追踪和拟合 ...
    // （保留原算法的 trace 和 fit_wall 逻辑，但在预测时调用 predict_boundary_with_acceleration）

    // 3. 自适应透视学习
    // 假设已经完成了透视参数拟合，得到了 horizon, k, err, cerr, n
    float horizon = 24.0f;  // 示例值
    float k = 1.3f;         // 示例值
    float err = 1.5f;       // 示例值
    float cerr = 1.2f;      // 示例值
    int n = 30;             // 示例值

    if (k > 0.7f && k < 2.0f && horizon > 5.0f && horizon < 35.0f) {
        adaptive_perspective_learning(
            horizon, k, n, err, cerr,
            learned, curve_horizon, curve_width_scale);
    }

    // 4. 多模型中线估计
    for (int y = seed_row; y >= FAR_LINE; --y) {
        float left_x = (float)observed_left[y];
        float right_x = (float)observed_right[y];

        // 假设已经计算了法线投影
        float left_normal_x = left_x + 39.0f;   // 简化示例
        float right_normal_x = right_x - 39.0f;

        float geo_est = estimate_midline_geometric(
            left_x, right_x, left_normal_x, right_normal_x,
            true, true, 0.8f);

        float direct_est = estimate_midline_direct(
            left_x, right_x, true, true);

        float curve_est = estimate_midline_curvature(
            (float*)mid_line_last, y, 5);

        float fused = fuse_midline_models(
            geo_est, direct_est, curve_est,
            0.6f, 0.3f, 0.1f);  // 权重可根据情况调整

        mid_line_out[y] = (uint8_t)(fused + 0.5f);
    }

    return true;
}

