#include "binarize.h"
#include <algorithm>
#include <cmath>
#include <vector>

namespace binarylab {
namespace {
struct Split { int level = 200; double contrast = 0, separation = 0, mass = 0; bool valid = false; };
Split split(const std::array<unsigned, 256>& h, int fallback) {
    Split r; r.level = fallback; double sum = 0, sq = 0, part = 0, best = -1; int n = 0, k = 0, first = 0, last = 0;
    for (int v = 0; v < 256; ++v) { n += h[v]; sum += double(v) * h[v]; sq += double(v) * v * h[v]; }
    if (!n) return r;
    for (int v = 0; v < 255; ++v) {
        k += h[v]; part += double(v) * h[v]; if (!k || k == n) continue;
        const double a = part / k, b = (sum - part) / (n - k), score = double(k) * (n - k) * (a - b) * (a - b);
        if (score > best + std::max(1., std::abs(best)) * 1e-10) { best = score; first = last = v; r.contrast = b - a; r.mass = double(std::min(k, n - k)) / n; }
        else if (std::abs(score - best) <= std::max(1., best) * 1e-10) last = v;
    }
    // 无像素的谷底有多个等价最优阈值，取平台中点；避免局部插值靠暗峰。
    if (best >= 0) r.level = (first + last) / 2;
    const double variance = sq - sum * sum / n;
    if (variance > 1e-6 && best > 0) r.separation = best / (n * variance);
    r.valid = r.contrast >= 12 && r.separation >= .5 && r.mass >= .01;
    if (!r.valid) r.level = fallback;
    return r;
}
std::array<unsigned, 256> histogram(const uint8_t* p, int stride, int l, int t, int r, int b) {
    std::array<unsigned, 256> h{};
    for (int y = t; y <= b; ++y) for (int x = l; x <= r; ++x) ++h[p[y * stride + x]];
    return h;
}
int percentile(const std::array<unsigned, 256>& h, int count, int percent) {
    int s = 0;
    for (int v = 0; v < 256; ++v) { s += h[v]; if (s * 100 >= count * percent) return v; }
    return 255;
}
} // namespace

bool process(const uint8_t* gray, int stride, const Config& c, Result& r) {
    r = Result{};
    if (!gray || stride < Width || c.top < 0 || c.bottom >= Height || c.top > c.bottom ||
        c.low < 0 || c.high > 255 || c.low > c.high || c.fixed < 0 || c.fixed > 255 ||
        c.local_delta < 0 || c.local_delta > 255 || c.bias < -255 || c.bias > 255 ||
        c.white_floor < 0 || c.white_floor > 255 ||
        c.far_white < 0 || c.far_white > 255 || c.far_black < 0 || c.far_black > 255 ||
        c.far_black_margin < 0 || c.far_black_margin > 255 ||
        c.far_fill_min < 0 || c.far_fill_min > 255 ||
        c.far_fill_max_area < 0 || c.far_fill_max_width < 0 ||
        c.far_min_blob < 0 || c.far_min_blob > 255 ||
        c.side_left_cols < 0 || c.side_left_cols > Width ||
        c.side_right_cols < 0 || c.side_right_cols > Width ||
        c.side_left_cols + c.side_right_cols > Width ||
        c.side_left_threshold < 0 || c.side_left_threshold > 255 ||
        c.side_right_threshold < 0 || c.side_right_threshold > 255 ||
        c.exp_x0 < 0 || c.exp_x1 >= Width || c.exp_x0 > c.exp_x1 ||
        c.exp_y0 < 0 || c.exp_y1 >= Height || c.exp_y0 > c.exp_y1 ||
        c.exp_min_width < 1 || c.exp_max_width < c.exp_min_width || c.exp_max_width > Width) return false;
    if (c.method != Method::Otsu && c.method != Method::LocalOtsu &&
        c.method != Method::Fixed && c.method != Method::Hybrid) return false;
    // 分界行只对 Hybrid 有意义：必须落在 (top, bottom] 内，保证上下两段都至少一行。
    if (c.method == Method::Hybrid && (c.split_row <= c.top || c.split_row > c.bottom)) return false;

    auto& s = r.stats;
    s.hist = histogram(gray, stride, 1, c.top, Width - 2, c.bottom);
    s.count = (Width - 2) * (c.bottom - c.top + 1);
    s.p5 = percentile(s.hist, s.count, 5); s.p50 = percentile(s.hist, s.count, 50); s.p95 = percentile(s.hist, s.count, 95);
    s.full255 = float(s.hist[255]) / s.count; s.dark0 = float(s.hist[0]) / s.count;

    const int fixed_thr = std::clamp(c.fixed, c.low, c.high);
    const int wf = std::clamp(c.white_floor, c.low, c.high); // 下带白场下限
    const int fw = std::clamp(c.far_white, c.low, c.high);   // 上带白场
    const int fb = std::clamp(c.far_black, c.low, c.high);   // 上带黑场
    if (fw < fb) return false; // 白场必须不低于黑场，否则中间没有大津区间
    s.fixed_used = fixed_thr; s.split_used = c.split_row; s.white_floor_used = wf;
    s.far_white_used = fw; s.far_black_used = fb;

    std::array<uint8_t, Pixels> filtered{}; const uint8_t* work = gray; int step = stride;
    if (c.median) {
        for (int y = 0; y < Height; ++y) for (int x = 0; x < Width; ++x) {
            uint8_t a[9]; int k = 0;
            for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx)
                a[k++] = gray[std::clamp(y + dy, 0, Height - 1) * stride + std::clamp(x + dx, 0, Width - 1)];
            std::nth_element(a, a + 4, a + 9); filtered[y * Width + x] = a[4];
        }
        work = filtered.data(); step = Width;
    }

    // 整段 top..bottom 的全局大津：给 Otsu/LocalOtsu 使用，也作为 Hybrid 的可选统计范围。
    const auto g_all = split(c.median ? histogram(work, step, 1, c.top, Width - 2, c.bottom) : s.hist, fixed_thr);
    const int base = std::clamp(g_all.level, c.low, c.high);

    int near_raw = fixed_thr, near_thr = fixed_thr;
    bool near_valid = false;
    int far_raw = fixed_thr, far_thr = fixed_thr;
    bool far_valid = false;
    int fb_eff = fb;
    if (c.method == Method::Hybrid) {
        // 上带大津：只用 top..split-1 自己的直方图，绝不与下带共用。
        const auto g_far = split(histogram(work, step, 1, c.top, Width - 2, c.split_row - 1), fixed_thr);
        far_raw = g_far.level; far_valid = g_far.valid;
        far_thr = far_valid ? std::clamp(g_far.level, c.low, c.high) : fixed_thr;
        // 暗场景：固定 210 会把 137..209 的赛道全部压黑；让黑场跟随上带大津。
        if (c.far_black_adaptive) {
            fb_eff = std::clamp(std::min(fb, far_thr + c.far_black_margin), 0, 255);
        }
        s.far_black_used = fb_eff;
        s.otsu_far = far_raw; s.far_valid = far_valid;

        if (c.otsu_use_band) {
            const auto g_near = split(histogram(work, step, 1, c.split_row, Width - 2, c.bottom), fixed_thr);
            near_raw = g_near.level; near_valid = g_near.valid;
            near_thr = near_valid ? std::clamp(g_near.level, c.low, c.high) : fixed_thr;
            s.contrast = float(g_near.contrast); s.separation = float(g_near.separation);
        } else {
            near_raw = g_all.level; near_valid = g_all.valid;
            near_thr = near_valid ? std::clamp(g_all.level, c.low, c.high) : fixed_thr;
            s.contrast = float(g_all.contrast); s.separation = float(g_all.separation);
        }
        s.otsu = near_raw; s.otsu_near = near_raw; s.near_valid = near_valid; s.separable = near_valid;
    } else {
        s.otsu = g_all.level; s.otsu_near = g_all.level; s.near_valid = g_all.valid;
        s.otsu_far = g_all.level; s.far_valid = g_all.valid;
        s.separable = g_all.valid; s.contrast = float(g_all.contrast); s.separation = float(g_all.separation);
    }

    // 分区大津：全局基准先限幅，局部只能在其附近变化；只有黑白两类都充分时才用局部大津。
    double grid[3][5];
    for (auto& row : grid) for (auto& v : row) v = double(base);
    if (c.method == Method::LocalOtsu && g_all.valid) {
        for (int iy = 0; iy < 3; ++iy) for (int ix = 0; ix < 5; ++ix) {
            const int x = ix * (Width - 1) / 4, y = c.top + iy * (c.bottom - c.top) / 2;
            const auto local = split(histogram(work, step, std::max(1, x - 40), std::max(c.top, y - 30),
                                               std::min(Width - 2, x + 40), std::min(c.bottom, y + 30)), base);
            // 单色块/弱噪声不能自行决定新阈值，防止白路被切成空心。
            if (local.valid && local.mass >= .15 && local.contrast >= 30 && local.separation >= .65) {
                grid[iy][ix] = double(std::clamp(local.level, std::max(c.low, base - c.local_delta), std::min(c.high, base + c.local_delta))); ++s.local_nodes;
            }
        }
    }

    // 下半带最终阈值：大津有效才加 bias；无效时严格退回固定阈值，避免把兜底值又改掉。
    const int near_apply = near_valid ? std::clamp(near_thr + c.bias, c.low, c.high) : fixed_thr;
    // 白场下限只作用于大津段：threshold = min(阈值, 白场下限)，即灰度 > 下限的像素必为白。
    const int near_eff = std::min(near_apply, wf);

    int white = 0; s.used_min = 255; s.used_max = 0; s.floor_hits = 0;
    if (c.method == Method::Hybrid) {
        const bool use_fw = (fw < 255);
        const bool side = c.side_fixed;
        const int lthr = std::clamp(c.side_left_threshold, c.low, c.high);
        const int rthr = std::clamp(c.side_right_threshold, c.low, c.high);
        const int left_end = c.side_left_cols;
        const int right_start = Width - c.side_right_cols;
        for (int y = c.top; y <= c.bottom; ++y) {
            if (y < c.split_row) {
                for (int x = 0; x < Width; ++x) {
                    const int g = work[y * step + x];
                    int thr;
                    if (side && x < left_end) { thr = lthr; ++s.side_override_px; }
                    else if (side && x >= right_start) { thr = rthr; ++s.side_override_px; }
                    else {
                        thr = far_thr;
                        if (use_fw && g > fw) {
                            if (g <= far_thr) ++s.far_white_hits;
                            thr = std::min(thr, fw);
                        } else if (g < fb_eff) {
                            if (g > far_thr) ++s.far_black_hits;
                            thr = std::max(thr, fb_eff - 1);
                        }
                        thr = std::clamp(thr, 0, 255);
                    }
                    const int i = y * Width + x;
                    r.threshold[i] = uint8_t(thr);
                    r.binary[i] = g > thr ? 255 : 0;
                    if (thr < s.used_min) s.used_min = thr;
                    if (thr > s.used_max) s.used_max = thr;
                    if (x >= 1 && x < Width - 1) white += r.binary[i] != 0;
                }
            } else {
                for (int x = 0; x < Width; ++x) {
                    const int g = work[y * step + x];
                    const int i = y * Width + x;
                    r.threshold[i] = uint8_t(near_eff);
                    r.binary[i] = g > near_eff ? 255 : 0;
                    if (near_eff < s.used_min) s.used_min = near_eff;
                    if (near_eff > s.used_max) s.used_max = near_eff;
                    if (g > near_eff && g <= near_apply) ++s.floor_hits;
                    if (x >= 1 && x < Width - 1) white += r.binary[i] != 0;
                }
            }
        }
    } else {
        for (int y = c.top; y <= c.bottom; ++y) {
            for (int x = 0; x < Width; ++x) {
                double t = double(base);
                if (c.method == Method::LocalOtsu) {
                    const double u = double(x) * 4 / (Width - 1);
                    const double v = std::clamp(double(y - c.top) * 2 / std::max(1, c.bottom - c.top), 0., 2.);
                    const int ix = std::min(3, int(u)), iy = std::min(1, int(v));
                    const double a = u - ix, b = v - iy;
                    t = (grid[iy][ix] * (1 - a) + grid[iy][ix + 1] * a) * (1 - b) +
                        (grid[iy + 1][ix] * (1 - a) + grid[iy + 1][ix + 1] * a) * b;
                }
                const int original = std::clamp(c.method == Method::Fixed ? fixed_thr : int(std::lround(t)) + c.bias, c.low, c.high);
                const int threshold = c.method == Method::Fixed ? original : std::min(original, wf);
                const int i = y * Width + x;
                r.threshold[i] = uint8_t(threshold);
                const int g = work[y * step + x];
                r.binary[i] = g > threshold ? 255 : 0;
                if (threshold < s.used_min) s.used_min = threshold;
                if (threshold > s.used_max) s.used_max = threshold;
                if (threshold != original && g > threshold && g <= original) ++s.floor_hits;
                if (x >= 1 && x < Width - 1) white += r.binary[i] != 0;
            }
        }
    }

    // 最新：中间曝光块删除。
    // 矩形内逐行找“左右都是黑、只有中间一段白”的孤立白块，宽度在 [min,max] 才删。
    if (c.method == Method::Hybrid && c.exp_remove) {
        const int y0 = std::max(c.top, c.exp_y0);
        const int y1 = std::min(c.split_row - 1, c.exp_y1);
        for (int y = y0; y <= y1; ++y) {
            int x = c.exp_x0;
            while (x <= c.exp_x1) {
                while (x <= c.exp_x1 && r.binary[y * Width + x] == 0) ++x;
                if (x > c.exp_x1) break;
                const int L = x;
                while (x <= c.exp_x1 && r.binary[y * Width + x]) ++x;
                const int R = x - 1;
                if (L > c.exp_x0 && R < c.exp_x1 &&
                    r.binary[y * Width + L - 1] == 0 && r.binary[y * Width + R + 1] == 0) {
                    const int w = R - L + 1;
                    if (w >= c.exp_min_width && w <= c.exp_max_width) {
                        for (int xx = L; xx <= R; ++xx) r.binary[y * Width + xx] = 0;
                        ++s.exp_removed_blocks;
                        s.exp_removed_px += w;
                    }
                }
            }
        }
    }

    // 上带孤立小白块：标签法一次标完，再按 bbox 删除；避免每个连通域 vector 分配。
    if (c.method == Method::Hybrid && c.far_min_blob > 0 && c.split_row > c.top) {
        const int y0 = c.top, y1 = c.split_row - 1, hf = y1 - y0 + 1;
        std::vector<uint16_t> label(size_t(hf) * Width, 0);
        std::vector<int> stack;
        stack.reserve(size_t(hf) * Width);
        struct Info { int minx, maxx, miny, maxy, area; };
        std::vector<Info> info;
        info.reserve(64);
        int next = 0;
        for (int y = y0; y <= y1; ++y) for (int x = 0; x < Width; ++x) {
            const int si = (y - y0) * Width + x;
            if (r.binary[y * Width + x] == 0 || label[size_t(si)]) continue;
            const int id = ++next;
            Info in{x, x, y, y, 0};
            stack.clear(); stack.push_back(y * Width + x); label[size_t(si)] = uint16_t(id);
            while (!stack.empty()) {
                const int i = stack.back(); stack.pop_back();
                const int cy = i / Width, cx = i % Width;
                ++in.area;
                if (cx < in.minx) in.minx = cx;
                if (cx > in.maxx) in.maxx = cx;
                if (cy < in.miny) in.miny = cy;
                if (cy > in.maxy) in.maxy = cy;
                for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
                    if (!dy && !dx) continue;
                    const int ny = cy + dy, nx = cx + dx;
                    if (ny < y0 || ny > y1 || nx < 0 || nx >= Width) continue;
                    const int nsi = (ny - y0) * Width + nx;
                    if (r.binary[ny * Width + nx] && !label[size_t(nsi)]) {
                        label[size_t(nsi)] = uint16_t(id);
                        stack.push_back(ny * Width + nx);
                    }
                }
            }
            info.push_back(in);
        }
        int main_id = 0, best_d = 1 << 30;
        for (int k = 0; k < int(info.size()); ++k) {
            const auto& in = info[k];
            if (in.maxy < y1 - 4) continue;
            const int cx = (in.minx + in.maxx) / 2;
            const int d = std::abs(cx - 93);
            if (d < best_d) { best_d = d; main_id = k + 1; }
        }
        if (!main_id) {
            int best_area = 0;
            for (int k = 0; k < int(info.size()); ++k)
                if (info[k].area > best_area) { best_area = info[k].area; main_id = k + 1; }
        }
        std::vector<uint8_t> drop(info.size() + 1, 0);
        for (int k = 0; k < int(info.size()); ++k) {
            const int id = k + 1;
            if (id == main_id) continue;
            const auto& in = info[k];
            const int w = in.maxx - in.minx + 1, h = in.maxy - in.miny + 1;
            if (w < c.far_min_blob || h < c.far_min_blob) {
                drop[id] = 1;
                ++s.removed_blobs;
                s.removed_blob_px += in.area;
            }
        }
        for (int y = y0; y <= y1; ++y) for (int x = 0; x < Width; ++x) {
            const int id = label[size_t((y - y0) * Width + x)];
            if (id && drop[id]) r.binary[y * Width + x] = 0;
        }
    }

    // 上带补洞：从远带上/下/左/右边界灌黑，灌不到的黑块就是被白区包住的阴影/污渍。
    // 只填灰度 > far_fill_min 的洞，避免把真正的黑障碍、黑线填成白。
    if (c.method == Method::Hybrid && c.far_fill_holes && c.split_row > c.top) {
        const int y0 = c.top, y1 = c.split_row - 1, hf = y1 - y0 + 1;
        std::vector<uint8_t> reach(size_t(hf) * Width, 0);
        std::vector<int> stack;
        stack.reserve(size_t(hf) * Width);
        auto push = [&](int yy, int xx) {
            const int i = yy * Width + xx;
            if (r.binary[i] == 0 && !reach[size_t(yy - y0) * Width + xx]) {
                reach[size_t(yy - y0) * Width + xx] = 1;
                stack.push_back(i);
            }
        };
        for (int x = 0; x < Width; ++x) { push(y0, x); push(y1, x); }
        for (int y = y0; y <= y1; ++y) { push(y, 0); push(y, Width - 1); }
        while (!stack.empty()) {
            const int i = stack.back(); stack.pop_back();
            const int y = i / Width, x = i % Width;
            if (y > y0) push(y - 1, x);
            if (y < y1) push(y + 1, x);
            if (x > 0) push(y, x - 1);
            if (x < Width - 1) push(y, x + 1);
        }
        // 逐个封闭黑块判断：只有“小洞”才可能是阴影/污渍；大的封闭黑块通常是弯道内场。
        std::vector<uint8_t> done(size_t(hf) * Width, 0);
        std::vector<int> comp, q;
        for (int y = y0; y <= y1; ++y) for (int x = 0; x < Width; ++x) {
            const int idx = (y - y0) * Width + x;
            const int i = y * Width + x;
            if (r.binary[i] != 0 || reach[size_t(idx)] || done[size_t(idx)]) continue;
            comp.clear(); q.clear(); q.push_back(i); done[size_t(idx)] = 1;
            int minx = x, maxx = x;
            while (!q.empty()) {
                const int ci = q.back(); q.pop_back(); comp.push_back(ci);
                const int cy = ci / Width, cx = ci % Width;
                if (cx < minx) minx = cx;
                if (cx > maxx) maxx = cx;
                const int nb[4] = { cy > y0 ? ci - Width : -1, cy < y1 ? ci + Width : -1,
                                    cx > 0 ? ci - 1 : -1, cx < Width - 1 ? ci + 1 : -1 };
                for (int k = 0; k < 4; ++k) {
                    const int ni = nb[k];
                    if (ni < 0) continue;
                    const int ny = ni / Width, nx = ni % Width;
                    const int nidx = (ny - y0) * Width + nx;
                    if (r.binary[ni] == 0 && !reach[size_t(nidx)] && !done[size_t(nidx)]) {
                        done[size_t(nidx)] = 1; q.push_back(ni);
                    }
                }
            }
            const int hole_w = maxx - minx + 1;
            if (int(comp.size()) <= c.far_fill_max_area && hole_w <= c.far_fill_max_width) {
                for (int ci : comp) {
                    const int cy = ci / Width, cx = ci % Width;
                    if (work[cy * step + cx] > c.far_fill_min) {
                        r.binary[ci] = 255; ++s.filled_holes;
                        if (cx >= 1 && cx < Width - 1) ++white;
                    }
                }
            } else {
                ++s.skipped_holes;
            }
        }
    }

    s.white = float(white) / s.count;
    return true;
}
} // namespace binarylab
