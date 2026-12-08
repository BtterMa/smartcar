#ifndef IMAGE_CURVE_H
#define IMAGE_CURVE_H

#include <string.h>

/* 弯道只使用入口连通域。有序轮廓保留回头弯的内墙，不把同一行最右白点当右墙。 */
#define CURVE_POINTS 640
typedef struct { float x, z, s; } curve_point;
typedef struct { curve_point p[CURVE_POINTS]; int count, clipped, near_clipped; } curve_edge;
typedef struct { float x, z, tx, tz, at, distance; int valid; } curve_hit;
static curve_edge curve_edges[2];
static uint8_t curve_sample_valid[2][CURVE_POINTS];
static float curve_sample_x[2][CURVE_POINTS];
static float curve_sample_z[2][CURVE_POINTS];
static float curve_sample_tx[2][CURVE_POINTS];
static float curve_sample_tz[2][CURVE_POINTS];
/* 修补的是有序边界的开口，不对普通圆弧施加左右偏置。 */
static int curve_repaired[2];
static int curve_open_row[2];

/* 判断像素是否属于入口连通道路。 */
static int curve_region(int x, int y)
{
    if (x < 0 || x >= CAMERA_W || y < FAR_LINE || y > NEAR_LINE) return 0;
    return road_mask[y][x] != 0;
}

/* 网格边沿：方向为右、下、左、上。左右轮廓分别保持白区在右、左手边。 */
static void curve_adjacent(int x, int y, int d, int side, int *wx, int *wy, int *bx, int *by)
{
    static const int rx[4] = {0,-1,-1,0}, ry[4] = {0,0,-1,-1};
    static const int lx[4] = {0,0,-1,-1}, ly[4] = {-1,0,0,-1};
    *wx = x + (side ? lx[d] : rx[d]); *wy = y + (side ? ly[d] : ry[d]);
    *bx = x + (side ? rx[d] : lx[d]); *by = y + (side ? ry[d] : ly[d]);
}

/* 沿黑白交界有序跟踪单侧道路轮廓。 */
static void curve_trace(int side, int pixel, int row)
{
    static const int dx[4] = {1,0,-1,0}, dy[4] = {0,1,0,-1};
    curve_edge *edge = &curve_edges[side];
    int x = pixel + side, y = row + 1, d = 3, step;
    edge->count = edge->clipped = 0;
    memset(curve_sample_valid[side], 0, sizeof(curve_sample_valid[side]));
    if (pixel <= 1 || pixel >= CAMERA_W-2) { edge->clipped = 1; return; }
    for (step = 0; step < CURVE_POINTS; ++step) {
        int wx, wy, bx, by, k, found = 0;
        float u, v;
        curve_point *p;
        curve_adjacent(x,y,d,side,&wx,&wy,&bx,&by);
        if (!curve_region(wx,wy) || curve_region(bx,by)) break;
        if (bx < 1 || bx >= CAMERA_W-1 || by < FAR_LINE || by > NEAR_LINE) { edge->clipped = 1; break; }
        p = &edge->p[edge->count++];
        u = x-0.5f+dx[d]*0.5f; v = y-0.5f+dy[d]*0.5f;
        p->z = ROAD_WIDTH_DEPTH / (v-ROAD_HORIZON);
        p->x = (u-93.5f) / (ROAD_WIDTH_SCALE*(v-ROAD_HORIZON));
        p->s = 0.0f;
        if (edge->count > 1) {
            const curve_point *q = p-1;
            float sx = p->x-q->x, sz = p->z-q->z;
            p->s = q->s+(float)sqrt(sx*sx+sz*sz);
        }
        x += dx[d]; y += dy[d];
        for (k = 0; k < 4; ++k) {
            int turn = k == 0 ? (side ? 3 : 1) : k == 1 ? 0 : k == 2 ? (side ? 1 : 3) : 2;
            int next = (d+turn)%4;
            curve_adjacent(x,y,next,side,&wx,&wy,&bx,&by);
            if (curve_region(wx,wy) && !curve_region(bx,by)) { d = next; found = 1; break; }
        }
        if (!found || (x == pixel+side && y == row+1 && d == 3)) break;
    }
}

/* 以弧长为参数作局部二次拟合，竖直边、水平边都不需要换公式。
 * 每次只解一个 3 行方程；拟合位置和一阶导数给出平滑边界与切向。 */
static void curve_sample(const curve_edge *edge, int index, float *x, float *z, float *tx, float *tz)
{
    float sums[5] = {0}, bx[3] = {0}, bz[3] = {0}, a[3][5], length;
    int first = index, last = index, i, j, k;
    int side = edge == &curve_edges[1];
    if (edge == &curve_edges[side] && index >= 0 && index < edge->count &&
        curve_sample_valid[side][index]) {
        *x = curve_sample_x[side][index];
        *z = curve_sample_z[side][index];
        *tx = curve_sample_tx[side][index];
        *tz = curve_sample_tz[side][index];
        return;
    }
    while (first > 0 && edge->p[index].s-edge->p[first-1].s < 0.30f) --first;
    while (last+1 < edge->count && edge->p[last+1].s-edge->p[index].s < 0.30f) ++last;
    *x = edge->p[index].x; *z = edge->p[index].z;
    *tx = edge->p[last].x-edge->p[first].x; *tz = edge->p[last].z-edge->p[first].z;
    for (i = first; i <= last; ++i) {
        float t = (edge->p[i].s-edge->p[index].s)/0.30f, power = 1.0f;
        for (j = 0; j < 5; ++j) {
            sums[j] += power;
            if (j < 3) { bx[j] += power*edge->p[i].x; bz[j] += power*edge->p[i].z; }
            power *= t;
        }
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) a[i][j] = sums[i+j];
        a[i][3] = bx[i]; a[i][4] = bz[i];
    }
    for (i = 0; i < 3; ++i) {
        int pivot = i;
        for (j = i+1; j < 3; ++j) if (image_abs(a[j][i]) > image_abs(a[pivot][i])) pivot = j;
        if (image_abs(a[pivot][i]) < 0.00001f) break;
        for (k = i; k < 5; ++k) { float v = a[i][k]; a[i][k] = a[pivot][k]; a[pivot][k] = v; }
        { float v = a[i][i]; for (k = i; k < 5; ++k) a[i][k] /= v; }
        for (j = 0; j < 3; ++j) if (j != i) {
            float v = a[j][i]; for (k = i; k < 5; ++k) a[j][k] -= v*a[i][k];
        }
    }
    if (i == 3) { *x = a[0][3]; *z = a[0][4]; *tx = a[1][3]; *tz = a[1][4]; }
    length = (float)sqrt((*tx)*(*tx)+(*tz)*(*tz));
    if (length > 0.0001f) { *tx /= length; *tz /= length; }
    else { *tx = 0.0f; *tz = 0.0f; }
    if (edge == &curve_edges[side] && index >= 0 && index < edge->count) {
        curve_sample_x[side][index] = *x;
        curve_sample_z[side][index] = *z;
        curve_sample_tx[side][index] = *tx;
        curve_sample_tz[side][index] = *tz;
        curve_sample_valid[side][index] = 1;
    }
}

/* 计算指定轮廓点的单位切向。 */
static void curve_tangent(const curve_edge *edge, int index, float *tx, float *tz)
{
    float x, z;
    curve_sample(edge,index,&x,&z,tx,tz);
}

#include "image_junction.h"

/* 沿地面法线搜索另一侧轮廓的有效交点。 */
static curve_hit curve_intersect(int side, float x, float z, float tx, float tz, float progress, float width)
{
    const curve_edge *edge = &curve_edges[side];
    curve_hit hit = {0,0,0,0,0,0,0};
    float best = 10000.0f;
    int first = (int)progress-3, last = (int)progress+90, i;
    if (first < 0) first = 0;
    if (last > edge->count-2) last = edge->count-2;
    for (i = first; i <= last; ++i) {
        float ax = edge->p[i].x, az = edge->p[i].z;
        float dx = edge->p[i+1].x-ax, dz = edge->p[i+1].z-az;
        /* 射线 (x,z)+distance*(tz,-tx) 与轮廓线段相交。 */
        float det = tz*dz+tx*dx, along, distance, inward, ex, ez, cost;
        if (image_abs(det) < 0.000001f) continue;
        distance = ((ax-x)*dz-(az-z)*dx)/det;
        along = ((ax-x)*(-tx)-(az-z)*tz)/det;
        inward = side ? distance : -distance;
        if (along < 0.0f || along > 1.0f || inward < width*0.06f || inward > width*1.05f) continue;
        if (i+along < progress-2.0f) continue;
        curve_tangent(edge,i,&ex,&ez);
        if (ex*tx+ez*tz < 0.45f) continue;
        cost = image_abs(inward-width*0.5f)+0.001f*image_abs(i+along-progress);
        if (cost < best) {
            hit.x = ax+along*dx; hit.z = az+along*dz; hit.tx = ex; hit.tz = ez;
            hit.at = i+along; hit.distance = inward; hit.valid = 1; best = cost;
        }
    }
    return hit;
}

/* 检查地面线段投影后是否始终位于道路内。 */
static int curve_white_segment(float x0, float z0, float x1, float z1)
{
    int i;
    for (i = 0; i <= 8; ++i) {
        float t = i/8.0f; int x, y;
        if (!image_ground_pixel(x0+(x1-x0)*t,z0+(z1-z0)*t,&x,&y) || !curve_region(x,y)) return 0;
    }
    return 1;
}

/* 对边很快出画时，全程使用同一条长边，避免双边/单边切换使中心跳动。
 * 半宽偏移的是地面法线，绝不是图像水平方向。 */
static int curve_single(int side, int seed, uint8_t *result, float *turn)
{
    const curve_edge *edge = &curve_edges[side];
    float sign = side ? -1.0f : 1.0f, first_tx = 0, previous_tx = 0, previous_tz = 1;
    float last_x = 0, last_z = 0, sampled = -1, width = 1.0f, progress = 0;
    int i, count = 0, last_px = 0, last_py = seed, started = 0, row;
    for (i = 0; i < edge->count; ++i) {
        float x, z, tx, tz, cx, cz; int px, py;
        if (sampled >= 0 && edge->p[i].s-sampled < 0.025f) continue;
        sampled = edge->p[i].s;
        curve_sample(edge,i,&x,&z,&tx,&tz);
        cx = x+sign*width*0.5f*tz; cz = z-sign*width*0.5f*tx;
        if (tz < 0.08f) break;
        if (!image_ground_pixel(cx,cz,&px,&py)) { if (started) break; else continue; }
        {
            curve_hit opposite = curve_intersect(1-side,cx,cz,tx,tz,progress,width);
            float measured = opposite.distance+width*0.5f;
            if (opposite.valid && tx*opposite.tx+tz*opposite.tz > 0.8f &&
                measured > 0.8f && measured < 1.2f &&
                curve_white_segment(x+sign*0.1f*tz,z-sign*0.1f*tx,
                                    opposite.x-sign*0.1f*tz,opposite.z+sign*0.1f*tx)) {
                /* 对边只缓慢修正可信路宽，不改变长边提供的方向。 */
                width = width*0.95f+measured*0.05f; progress = opposite.at;
                cx = x+sign*width*0.5f*tz; cz = z-sign*width*0.5f*tx;
                if (!image_ground_pixel(cx,cz,&px,&py)) break;
            }
        }
        if (!curve_white_segment(x+sign*0.10f*tz,z-sign*0.10f*tx,cx,cz)) break;
        if (!started) {
            first_tx = tx; last_px = px; last_py = py; last_x = cx; last_z = cz;
            previous_tx = tx; previous_tz = tz; result[py] = (uint8_t)px; started = 1;
            continue;
        }
        if (py > last_py || tx*previous_tx+tz*previous_tz < 0.8f ||
            !curve_white_segment(last_x,last_z,cx,cz)) break;
        for (row = last_py; row >= py; --row) {
            int ix = last_py == py ? px : last_px+(px-last_px)*(last_py-row)/(last_py-py);
            if (curve_region(ix,row)) result[row] = (uint8_t)ix;
        }
        count += last_py-py;
        if (image_abs(tx-first_tx) > *turn) *turn = image_abs(tx-first_tx);
        last_px = px; last_py = py; last_x = cx; last_z = cz; previous_tx = tx; previous_tz = tz;
    }
    return count;
}

/* 显示有序边界（含开口的虚拟补边）。按近到远的第一次经过写入，
 * 不能用白区最右端覆盖内墙或把绕回的外墙显示成当前边线。 */
static void curve_publish_edges(int seed)
{
    int side, row, i;
    for (row = FAR_LINE; row <= seed; ++row) left_line[row] = right_line[row] = MISS;
    for (side = 0; side < 2; ++side) {
        const curve_edge *edge = &curve_edges[side];
        uint8_t *line = side ? right_line : left_line;
        for (i = 0; i < edge->count; ++i) {
            float tx, tz; int x, y;
            curve_tangent(edge,i,&tx,&tz);
            if (tz < 0.05f) break;
            if (image_ground_pixel(edge->p[i].x,edge->p[i].z,&x,&y) && y <= seed && line[y] == MISS)
                line[y] = (uint8_t)x;
        }
    }
}

/* 提取道路有序边界并修补十字开口。 */
static void image_prepare_edges(void)
{
    int seed=image_seed_row,j;
    for(j=0;j<2;++j) {
        curve_edges[j].count=curve_edges[j].clipped=curve_edges[j].near_clipped=curve_repaired[j]=0;
        curve_open_row[j]=-1;
    }
    /* 近端双边都出画时，从当前帧最近的连续双边段恢复入口，
     * 不把图像中心/上一环岛切向当作当前车道中心。 */
    if(left_line[seed]<=1 && right_line[seed]>=CAMERA_W-2 && mid_line[seed]!=MISS) {
        int last=seed-1;
        while(last>=65) {
            int first;float a,b;
            while(last>=65 && !image_trusted[last])--last;
            first=last;
            while(first>=FAR_LINE && image_trusted[first])--first;
            ++first;
            if(last-first>=9 && image_short_fit(last-9,last,&a,&b) && image_abs(a)<1.5f) {
                int row,ok=1;
                for(row=last+1;row<=seed;++row) {
                    int x=(int)(a*row+b+0.5f);
                    if(x<0 || x>=CAMERA_W || !curve_region(x,row)){ok=0;break;}
                }
                if(ok) {
                    for(row=last+1;row<=seed;++row)mid_line[row]=(uint8_t)(a*row+b+0.5f);
                    seed=last;image_seed_row=(uint8_t)seed;
                }
                break;
            }
            last=first-2;
        }
    }
    if(mid_line[seed]==MISS) return;
    for(j=1;j<=my_road[seed].white_num;++j) {
        image_road_range *run=&my_road[seed].connected[j];
        if(mid_line[seed]<run->left || mid_line[seed]>run->right) continue;
        /* 某一侧近端出画时，仍可在前方重新见到同一条边界。左右分别
         * 找起点，保留实测外圆弧，避免只剩短内圆后又退回竖直预测。 */
        {
            int side;
            for(side=0;side<2;++side) {
                int pixel=side?run->right:run->left;
                int clipped=pixel<=1 || pixel>=CAMERA_W-2;
                curve_trace(side,pixel,seed);
                if(clipped) {
                    int y,found=0;
                    for(y=seed-1;y>=FAR_LINE+8 && !found;--y) {
                        int k;
                        if(mid_line[y]==MISS)continue;
                        for(k=1;k<=my_road[y].white_num;++k) {
                            image_road_range *r=&my_road[y].connected[k];
                            int p=side?r->right:r->left;
                            if(mid_line[y]<r->left || mid_line[y]>r->right ||
                               r->width<image_expected_width(y)*0.55f ||
                               p<=1 || p>=CAMERA_W-2)continue;
                            curve_trace(side,p,y);found=1;break;
                        }
                    }
                }
                curve_edges[side].near_clipped=clipped;
            }
        }
        junction_repair_edge(0);junction_repair_edge(1);break;
    }
}

/* 根据有序边界和地面法线生成连续弯道中线。 */
static void image_follow_curve(void)
{
    uint8_t result[CAMERA_H];
    float progress[2] = {0,0}, x, z, tx = 0, tz = 0, width = 1.0f;
    float last_x, last_z, first_tx, max_turn = 0;
    int seed = image_seed_row, row, side, step, count = 0, last_px, last_py;
    int single = -1;
    if (mid_line[seed] == MISS) return;
    if (image_cross_fit_valid) return;
    for (row = 0; row < CAMERA_H; ++row) result[row] = MISS;
    if(curve_edges[0].near_clipped || curve_edges[1].near_clipped) goto fallback;
    for(side=0;side<2;++side)
        if(curve_edges[side].count>=40 && curve_edges[1-side].clipped &&
           curve_edges[1-side].count*2<curve_edges[side].count)goto fallback;
    for (side = 0; side < 2; ++side) if (curve_edges[side].count >= 12) {
        if (curve_edges[side].count*2 < curve_edges[1-side].count) continue;
        float ex, ez; curve_tangent(&curve_edges[side],10,&ex,&ez); tx += ex; tz += ez;
    }
    { float length = (float)sqrt(tx*tx+tz*tz); if (length < 0.5f) goto fallback; tx /= length; tz /= length; }
    if (tz < 0.25f) goto fallback;
    first_tx = tx;
    z = ROAD_WIDTH_DEPTH/(seed-ROAD_HORIZON);
    x = (mid_line[seed]-93.5f)/(ROAD_WIDTH_SCALE*(seed-ROAD_HORIZON));
    last_x = x; last_z = z; last_px = mid_line[seed]; last_py = seed;
    for (row = 0; row < CAMERA_H; ++row) result[row] = MISS;
    result[seed] = mid_line[seed];
    for (step = 0; step < 320; ++step) {
        /* 第一截面离开底部裁切区，保证倾斜法线的双端都在画面内。 */
        float advance = step == 0 ? 0.15f : 0.035f, nx = tz, nz = -tx, cx, cz, hx, hz, length;
        curve_hit left, right; int px, py, paired;
        x = last_x+advance*tx; z = last_z+advance*tz;
        left = curve_intersect(0,x,z,tx,tz,progress[0],width);
        right = curve_intersect(1,x,z,tx,tz,progress[1],width);
        paired = left.valid && right.valid;
        if (paired) {
            float measured = left.distance+right.distance;
            if (measured < width*0.65f || measured > width*1.4f || measured > 1.65f ||
                left.tx*right.tx+left.tz*right.tz < 0.20f) break;
            if (!curve_white_segment(left.x*0.9f+right.x*0.1f,left.z*0.9f+right.z*0.1f,
                                     left.x*0.1f+right.x*0.9f,left.z*0.1f+right.z*0.9f)) break;
            cx = (left.x+right.x)*0.5f; cz = (left.z+right.z)*0.5f;
            hx = left.tx+right.tx; hz = left.tz+right.tz;
            width = width*0.95f+measured*0.05f;
        } else {
            curve_hit *hit = left.valid ? &left : &right;
            int visible = left.valid ? 0 : 1;
            const curve_edge *missing = &curve_edges[1-visible];
            if (!hit->valid || !missing->clipped ||
                (missing->count > 0 && progress[1-visible] < missing->count-12 &&
                 missing->count*2 >= curve_edges[visible].count)) break;
            cx = hit->x+(visible ? -1 : 1)*width*0.5f*hit->tz;
            cz = hit->z-(visible ? -1 : 1)*width*0.5f*hit->tx;
            hx = hit->tx; hz = hit->tz;
        }
        if (image_abs((cx-x)*nx+(cz-z)*nz) > 0.22f) break;
        length = (float)sqrt(hx*hx+hz*hz); if (length < 0.01f) break;
        hx /= length; hz /= length;
        if (hx*tx+hz*tz < 0.7f) break;
        if (!image_ground_pixel(cx,cz,&px,&py) || py > last_py+1 ||
            !curve_white_segment(last_x,last_z,cx,cz)) break;
        length = (float)sqrt((cx-last_x)*(cx-last_x)+(cz-last_z)*(cz-last_z));
        if (length > 0.20f || length < 0.002f || (cx-last_x)*tx+(cz-last_z)*tz < 0.0f) break;
        for (row = last_py; row >= py; --row) {
            int ix = last_py == py ? px : last_px+(px-last_px)*(last_py-row)/(last_py-py);
            if (curve_region(ix,row)) result[row] = (uint8_t)ix;
        }
        if (py < last_py) count += last_py-py;
        if (left.valid) progress[0] = left.at;
        if (right.valid) progress[1] = right.at;
        tx = tx*0.4f+hx*0.6f; tz = tz*0.4f+hz*0.6f;
        length = (float)sqrt(tx*tx+tz*tz); tx /= length; tz /= length;
        if (image_abs(tx-first_tx) > max_turn) max_turn = image_abs(tx-first_tx);
        last_x = cx; last_z = cz; last_px = px; last_py = py;
        if (tz < 0.05f) break;
    }
fallback:
    /* 双边的法向匹配提前结束，或者内边出画时，用可见长边继续沿弯。
     * 单边也必须逐段通过白路面检查；不把短内圆的终点接成直线。 */
    {
        uint8_t best[CAMERA_H];
        int best_side=-1,best_count=0;
        float best_turn=0;
        for(side=0;side<2;++side) {
            uint8_t candidate[CAMERA_H];
            float turn=0;
            int n,prefer=0;
            /* 出画后重获且又被补直的远边，不能单独证明近端行进方向。 */
            if(curve_edges[side].count<40 ||
               (curve_edges[side].near_clipped && curve_repaired[side]) ||
               (!curve_edges[1-side].clipped && !curve_edges[0].near_clipped &&
                !curve_edges[1].near_clipped))continue;
            for(row=0;row<CAMERA_H;++row)candidate[row]=MISS;
            n=curve_single(side,seed,candidate,&turn);
            if(n<8)continue;
            prefer=best_side<0 || n>best_count;
            /* 两种单边都可行时，优先足够长的实测圆弧。 */
            if(best_side>=0 && best_count>=16 && !curve_repaired[best_side] && curve_repaired[side])prefer=0;
            if(best_side>=0 && n>=16 && curve_repaired[best_side] && !curve_repaired[side])prefer=1;
            if(prefer) {
                for(row=0;row<CAMERA_H;++row)best[row]=candidate[row];
                best_count=n;best_turn=turn;best_side=side;
            }
        }
        if(best_side>=0 && (count<8 || best_count>count+8)) {
            for(row=0;row<CAMERA_H;++row)result[row]=best[row];
            count=best_count;max_turn=best_turn;single=best_side;
        }
    }
    /* 可见圆弧很短时也保留其可靠方向，不退回更长的竖直预测线。 */
    if (count < 8 ||
        (single<0 && max_turn<0.12f && !curve_repaired[0] && !curve_repaired[1])) return;
    curve_publish_edges(seed);
    /* 发布由实测或限距补边得到、并通过白路面检查的前进路径。
     * 停止后不接回旧的直线预测。 */
    for (row = seed; row >= FAR_LINE; --row) {
        if (result[row] != MISS) mid_line[row] = result[row];
        else mid_line[row] = MISS;
    }
}

#endif
