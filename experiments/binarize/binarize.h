#pragma once
#include <array>
#include <cstdint>

// ============================================================================
//  ★★★ 只改这里：所有需要手调的参数都在这一块 ★★★
//  改完按 Ctrl+Shift+B 重新生成，再 Ctrl+F5 运行。
//  运行中也可以临时调一部分：Tab 选参数，↑ / ↓ 加减（不写回源码）。
// ============================================================================
namespace binarylab {
namespace tuning {

// ===================== 0. 上半部分左右两侧固定阈值 =====================
constexpr bool kSideFixedEnable = true;  // 左右两侧改用固定阈值
constexpr int  kSideLeftCols    = 30;    // 左侧列数（x = 0 .. 29）
constexpr int  kSideRightCols   = 50;    // 右侧列数（x = 188-50 .. 187）
constexpr int  kSideLeftThreshold  = 170; // 左侧固定阈值
constexpr int  kSideRightThreshold = 180; // 右侧固定阈值

// ===================== 1. 中间曝光块删除 =====================
constexpr bool kExpEnable    = true;  // 曝光块删除总开关
constexpr int  kExpX0        = 60;    // 曝光搜索矩形：左边界（含）
constexpr int  kExpX1        = 140;   // 曝光搜索矩形：右边界（含）
constexpr int  kExpY0        = 30;    // 曝光搜索矩形：上边界（含）
constexpr int  kExpY1        = 70;    // 曝光搜索矩形：下边界（含）
constexpr int  kExpMinWidth  = 3;     // 只删宽度 >= 它的白块
constexpr int  kExpMaxWidth  = 20;    // 只删宽度 <= 它的白块

// ===================== 2. 行范围 =====================
constexpr int kTopRow         = 30;   // 清除远方：从第几行开始处理
constexpr int kSplitRow       = 70;   // 上/下分界
constexpr int kBottomRow      = 100;  // 清除车头：处理到第几行（含）

// ===================== 3. 阈值 =====================
constexpr int kFixedThreshold = 200;  // 固定阈值；大津失效时兜底
constexpr int kOtsuBias       = 0;    // 下带大津偏移
constexpr int kWhiteFloor     = 165;  // 下带白场下限；255=关闭
constexpr int kFarWhite       = 255;  // 上带白场：已禁用（255），保留测试钩子
constexpr int kFarBlack       = 210;  // 上带黑场下限
constexpr bool kFarBlackAdaptive = true; // 暗场景自动降低黑场
constexpr int  kFarBlackMargin   = 40;   // 自适应余量

// ===================== 4. 上带补洞（阴影/污渍） =====================
constexpr bool  kFarFillHoles   = true;
constexpr int   kFarFillMin     = 90;
constexpr int   kFarFillMaxArea = 100;
constexpr int   kFarFillMaxW    = 10;

// ===================== 5. 孤立小白块 =====================
constexpr int kFarMinBlob = 10; // 长或宽 < 它的孤立白块删除；0=关闭

// ===================== 6. 其它 =====================
constexpr int  kLow         = 0;
constexpr int  kHigh        = 255;
constexpr int  kLocalDelta  = 40;    // 分区大津最大偏离（仅 LocalOtsu 用）
constexpr bool kMedian      = false; // 3×3 中值去噪（M 键）
constexpr bool kOtsuUseBand = true;  // Hybrid 下带：只用下带统计大津

} // namespace tuning

constexpr int Width = 188, Height = 120, Pixels = Width * Height;

// Otsu / LocalOtsu / Fixed / Hybrid
enum class Method { Otsu, LocalOtsu, Fixed, Hybrid };

struct Config {
    Method method = Method::Hybrid;

    // 左右固定阈值
    bool side_fixed = tuning::kSideFixedEnable;
    int side_left_cols = tuning::kSideLeftCols;
    int side_right_cols = tuning::kSideRightCols;
    int side_left_threshold = tuning::kSideLeftThreshold;
    int side_right_threshold = tuning::kSideRightThreshold;

    // 曝光块删除
    bool exp_remove = tuning::kExpEnable;
    int exp_x0 = tuning::kExpX0, exp_x1 = tuning::kExpX1;
    int exp_y0 = tuning::kExpY0, exp_y1 = tuning::kExpY1;
    int exp_min_width = tuning::kExpMinWidth;
    int exp_max_width = tuning::kExpMaxWidth;

    // 行范围
    int top       = tuning::kTopRow;
    int split_row = tuning::kSplitRow;
    int bottom    = tuning::kBottomRow;

    // 阈值
    int fixed = tuning::kFixedThreshold;
    int bias  = tuning::kOtsuBias;
    int white_floor = tuning::kWhiteFloor;
    int far_white = tuning::kFarWhite;
    int far_black = tuning::kFarBlack;
    bool far_black_adaptive = tuning::kFarBlackAdaptive;
    int far_black_margin = tuning::kFarBlackMargin;

    // 补洞 / 小白块
    bool far_fill_holes = tuning::kFarFillHoles;
    int far_fill_min = tuning::kFarFillMin;
    int far_fill_max_area = tuning::kFarFillMaxArea;
    int far_fill_max_width = tuning::kFarFillMaxW;
    int far_min_blob = tuning::kFarMinBlob;

    // 其它
    int low = tuning::kLow, high = tuning::kHigh;
    int local_delta = tuning::kLocalDelta;
    bool median = tuning::kMedian;
    bool otsu_use_band = tuning::kOtsuUseBand;
};

struct Stats {
    std::array<unsigned, 256> hist{};
    int count = 0, p5 = 0, p50 = 0, p95 = 0;
    float full255 = 0, dark0 = 0, contrast = 0, separation = 0, white = 0;
    int otsu = 200;
    int otsu_near = 200;
    int otsu_far = 200;
    int fixed_used = tuning::kFixedThreshold;
    int split_used = tuning::kSplitRow;
    int white_floor_used = tuning::kWhiteFloor;
    int far_white_used = tuning::kFarWhite;
    int far_black_used = tuning::kFarBlack;
    int floor_hits = 0;
    int far_white_hits = 0;
    int far_black_hits = 0;
    int filled_holes = 0;
    int skipped_holes = 0;
    int removed_blobs = 0;
    int removed_blob_px = 0;
    int side_override_px = 0;
    int exp_removed_blocks = 0;
    int exp_removed_px = 0;
    int used_min = 200, used_max = 200, local_nodes = 0;
    bool separable = false;
    bool near_valid = false;
    bool far_valid = false;
};

struct Result {
    std::array<uint8_t, Pixels> binary{};
    std::array<uint8_t, Pixels> threshold{};
    Stats stats;
};

bool process(const uint8_t* gray, int stride, const Config& config, Result& result);
} // namespace binarylab
