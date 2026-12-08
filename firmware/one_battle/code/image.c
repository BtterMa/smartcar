/*
 * image.c
 *
 *  Created on: 2025年10月28日
 *      Author: Lenovo
 */

#include "zf_common_headfile.h"
#include "system.h"
#include "image.h"
#include "ImageMain.h"
extern  SYSTEM_PARAMETER sys_para;


//斑马线检测变量
int detect_before=0;
int frequency=0;
// 斑马线识别相关定义和变量
#define ZEBRA_MIN_ROWS 8        // 识别为斑马线所需的最小连续特征行数
#define ZEBRA_MIN_STRIPES 4    // 单行最小条纹数
#define ZEBRA_MAX_STRIPES 12     // 单行最大条纹数
#define ZEBRA_WIDTH_TOLERANCE 5 // 条纹宽度容差

int f[10 * CAMERA_H];//考察连通域联通性


ZebraResult zebra_status = { 0 };
all_range white_range[CAMERA_H];//所有白条子
road my_road[CAMERA_H];//赛道
uint8_t IMG[CAMERA_H][CAMERA_W];//二值化后图像数组
uint8_t left_line[CAMERA_H], right_line[CAMERA_H];//赛道的左右边界
uint8_t mid_line[CAMERA_H];
uint8_t mid_line_last[CAMERA_H];//上一帧中线，选道用
int all_connect_num = 0;//所有白条子数
uint8_t top_road;//赛道最高处所在行数
static uint8_t road_seed_row=NEAR_LINE;
uint8_t true_top_road;//选道后赛道最高处所在行数
uint8_t threshold = 200;//阈值
uint8_t* fullBuffer = &mt9v03x_image[0][0];

/* 十字角点跨帧记忆（防止把下一个十字的角点当成当前角点） */
static uint8_t prev_l_d = 0, prev_l_u = 0, prev_r_d = 0, prev_r_u = 0;
static uint8_t prev_l_e = 0, prev_r_e = 0;

/* 丢线统计 */
uint8_t left_lost_time = 0;
uint8_t right_lost_time = 0;
uint8_t Left_lost_pos = 0;
uint8_t Right_lost_pos = 0;

/* 只初始化一次 */
static void cross_reset_state(void);
void image2_init(void)
{
    int i;

    my_memset(mid_line, CAMERA_W / 2, CAMERA_H);
    my_memset(mid_line_last, CAMERA_W / 2, CAMERA_H);
    my_memset(left_line, CAMERA_W / 4, CAMERA_H);
    my_memset(right_line, CAMERA_W * 3 / 4, CAMERA_H);

    top_road = NEAR_LINE;
    true_top_road = NEAR_LINE;

    cross_reset_state();
    prev_l_d = 0; prev_l_u = 0; prev_r_d = 0; prev_r_u = 0;
    prev_l_e = 0; prev_r_e = 0;

    left_lost_time = 0;
    right_lost_time = 0;
    Left_lost_pos = 0;
    Right_lost_pos = 0;

    for (i = 0; i < CAMERA_H; i++)
    {
        white_range[i].num = 0;
        my_road[i].white_num = 0;
    }
}

// 斑马线检测相关变量
uint8_t zebra_detected = 0;                    // 当前帧是否检测到斑马线
uint8_t zebra_start_row = 0;                   // 斑马线起始行
uint8_t zebra_end_row = 0;                     // 斑马线结束行
uint8_t zebra_valid_rows_count = 0;            // 斑马线特征行计数器
//特殊场景识别
CrossroadInfo crossroad_info;//十字路口结构体
RoundaboutInfo roundabout_info;//环岛结构体
LTurnInfo lturn_info;
//虚拟边界
uint8_t virtual_left[81] = {0};  // 1表示十字路口虚拟左边界
uint8_t virtual_right[81] = {0};

////////////////////////////////////////////
//功能：数组初始化
//输入：uint8_t* ptr 数组首地址, uint8_t num初始化的值, uint8_t size数组大小
//输出：
//备注：因为k66库中认为memset函数不安全，所以无法使用；因此需要自己写一个my_memset
///////////////////////////////////////////
void my_memset(uint8_t* ptr, uint8_t num, uint8_t size)
{
    uint8_t* p = ptr;
    uint8_t my_num = num;
    uint8_t Size = size;
    for (int i = 0; i < Size; i++, p++)
    {
        *p = my_num;
    }
}


//动态阈值二值化
void adaptive_THRE(void)
{
    uint8_t* map = fullBuffer;
    uint8_t* my_map = &IMG[0][0];

    for (int i = 0; i < CAMERA_H; i++)
    {
        for (int j = 0; j < CAMERA_W; j++)
        {
            // 计算局部平均亮度
            uint32_t sum = 0;
            int count = 0;
            for (int di = -2; di <= 2; di++)
            {
                for (int dj = -2; dj <= 2; dj++)
                {
                    int ni = i + di;
                    int nj = j + dj;
                    if (ni >= 0 && ni < CAMERA_H && nj >= 0 && nj < CAMERA_W)
                    {
                        sum += fullBuffer[ni * CAMERA_W + nj];
                        count++;
                    }
                }
            }
            // 使用局部平均亮度的1.2倍作为阈值
            uint8_t local_threshold = sum / count;
            if ((*map) > local_threshold * 1.2)
            {
                (*my_map) = 1;  // 白色
            }
            else
            {
                (*my_map) = 0;  // 黑色
            }

            map++;
            my_map++;
        }
    }
}
////////////////////////////////////////////
//功能：二值化
//输入：灰度图片
//输出：二值化图片
//备注：
///////////////////////////////////////////
/* 道路区隔点统计，排除车头和远处墙面；固定上下限约束大津结果。 */
static uint8_t image_otsu_threshold(void)
{
    unsigned hist[256]={0}, n=0, sum=0, count=0, part=0;
    float best=-1.0f; int chosen=IMAGE_THRESHOLD_FIXED;
    for(int y=20;y<=NEAR_LINE;y+=2)
        for(int x=0;x<CAMERA_W;x+=2) {unsigned v=fullBuffer[y*CAMERA_W+x];++hist[v];++n;sum+=v;}
    for(int t=0;t<255;++t) {
        count+=hist[t];part+=hist[t]*t;
        if(count==0 || count==n)continue;
        float d=(float)part*n-(float)sum*count;
        float score=d*d/((float)count*(n-count));
        if(score>best) {best=score;chosen=t;}
    }
    if(chosen<IMAGE_THRESHOLD_MIN)chosen=IMAGE_THRESHOLD_MIN;
    if(chosen>IMAGE_THRESHOLD_MAX)chosen=IMAGE_THRESHOLD_MAX;
    return (uint8_t)chosen;
}
void THRE(void)
{
    threshold=IMAGE_OTSU_ENABLE ? image_otsu_threshold() : IMAGE_THRESHOLD_FIXED;
    uint8_t* map;
    uint8_t* my_map;
    map = fullBuffer;
    for (int i = 0; i < 120; i++)
    {
        my_map = &IMG[i][0];
        for (int j = 0; j < 188; j++)
        {
            if ((*map) > threshold)
                (*my_map) = 1;
            else (*my_map) = 0;
            map++;
            my_map++;
        }
    }
}

////////////////////////////////////////////
//功能：粗犷的清车头
//输入：
//输出：
//备注：要根据自己车头的大小进行修改
///////////////////////////////////////////
/* Only remove the closest 20 rows. No artificial white area above the mask. */
void head_clear(void)
{
    for (int y = 100; y < CAMERA_H; ++y)
        memset(IMG[y], black, CAMERA_W);
}

////////////////////////////////////////////
//功能：查找父节点
//输入：节点编号//
//输出：最老祖先
//备注：含路径压缩
///////////////////////////////////////////
int find_f(int node)
{
    if (f[node] == node)return node;//找到最古老祖先，return
    f[node] = find_f(f[node]);//向上寻找自己的父节点
    return f[node];
}



////////////////////////////////////////////
//功能：提取跳变沿 并对全部白条子标号
//输入：IMG[120][188]
//输出：white_range[120]
//备注：指针提速
///////////////////////////////////////////
void search_white_range()
{
    uint8_t i, j;
    int tnum = 0;//当前行白条数
    all_connect_num = 0;//白条编号初始化
    uint8_t* map = NULL;
    for (i = NEAR_LINE; i >= FAR_LINE; i--)
    {
        map = &IMG[i][LEFT_SIDE];//指针行走加快访问速度
        tnum = 0;
        for (j = LEFT_SIDE; j <= RIGHT_SIDE; j++, map++)
        {
            if ((*map))//遇白条左边界
            {
                if (tnum >= white_num_MAX - 1) break; /* indices 1..9 */
                tnum++;
                uint8_t left=j;
                //开始向后一个一个像素点找这个白条右边界
                while (j <= RIGHT_SIDE && (*map))
                {
                    map++;
                    j++;
                }

                white_range[i].area[tnum].left = left;
                white_range[i].area[tnum].right = j-1;
                white_range[i].area[tnum].connect_num = ++all_connect_num;//白条数加一，给这个白条编号
            }
        }
        white_range[i].num = tnum;
    }
}

////////////////////////////////////////////
//功能：寻找白条子连通性，将全部联通白条子的节点编号刷成最古老祖先的节点编号
//输入：
//输出：
//备注：
///////////////////////////////////////////
void find_all_connect(void)
{
    //f数组初始化
    for (int i = 1; i <= all_connect_num; i++) f[i] = i;

    //u为up d为down 即为当前处理的这两行中的上面那行和下面那行
    //u_num：上面行白条数
    //u_left：上面行当前白条左边界
    //u_right：上面行当前白条右边界
    //i_u：当前处理的这个白条是当前这行（上面行）白条中的第i_u个
    int i_u, u_left, u_right;
    int i_d, d_left, d_right;
    all_range* u_white = NULL;
    all_range* d_white = NULL;
    for (int i = NEAR_LINE; i > FAR_LINE; i--)//因为每两行每两行比较 所以循环到FAR_LINE+1
    {
        u_white = &white_range[i - 1];
        d_white = &white_range[i];
        i_u = 1; i_d = 1;

        //循环到当前行或上面行白条子数耗尽为止
        while (i_u <= white_range[i - 1].num && i_d <=  white_range[i].num)
        {
            //变量先保存，避免下面访问写的冗杂且访问效率低
            u_left = u_white->area[i_u].left;
            u_right = u_white->area[i_u].right;
            d_left = d_white->area[i_d].left;
            d_right = d_white->area[i_d].right;

            if (u_left <= d_right && u_right >= d_left)//如果两个白条联通
                f[find_f(u_white->area[i_u].connect_num)] = find_f(d_white->area[i_d].connect_num);//父节点连起来

            //当前算法规则，手推一下你就知道为啥这样了
            if (d_right > u_right)i_u++;
            if (d_right < u_right)i_d++;
            if (d_right == u_right)
            {
                i_u++; i_d++;
            }
        }
    }
}

////////////////////////////////////////////
//功能：寻找赛道
//输入：
//输出：
//备注：
///////////////////////////////////////////
void find_road(void)
{

    top_road = NEAR_LINE;//赛道最高处所在行数，先初始化话为最低处
    int road_f = -1;//赛道所在连通域父节点编号，先初始化为-1，以判断是否找到赛道
    int while_range_num = 0, roud_while_range_num = 0;
    all_range* twhite_range = NULL;
    road* tmy_road = NULL;

    /* 近端开放后车头亮块可能成为孤立连通域。先从99行选，若不能
     * 连到菜单指定的控制窗口，回到原85行重新找真实赛道；不人工补白。 */
    uint8 support_far,support_near;
    image_control_bounds(&support_far,&support_near);
    road_seed_row=NEAR_LINE;
    for(int attempt=0;attempt<2;++attempt) {
        int best=-1, distance=1000;
        int seed=road_seed_row;
        road_f=-1;
        for(int j=1;j<=white_range[seed].num;++j) {
            int l=white_range[seed].area[j].left, r=white_range[seed].area[j].right;
            int root=find_f(white_range[seed].area[j].connect_num), supported=0;
            for(int y=support_far;y<=support_near && !supported;++y)
                for(int k=1;k<=white_range[y].num;++k)
                    if(find_f(white_range[y].area[k].connect_num)==root) supported=1;
            if(!supported)continue;
            int ref=mid_line_last[seed]<CAMERA_W?mid_line_last[seed]:CAMERA_W/2;
            int d=ref<l?l-ref:(ref>r?ref-r:0);
            if(l<=CAMERA_W/2 && r>=CAMERA_W/2 && r-l>=90)d=-1;
            if(d<distance) {distance=d;best=j;road_f=root;}
        }
        if(best>=0)break;
        road_seed_row=85;
    }
    if(road_f<0) {
        for(int i=NEAR_LINE;i>=FAR_LINE;--i)my_road[i].white_num=0;
        top_road=NEAR_LINE;return;
    }

    //现在我们已经得到了赛道所在连通域父节点编号，接下来把所有父节点编号是road_f的所有白条子扔进赛道数组就行了
    for (int i =NEAR_LINE; i >= FAR_LINE; i--)
    {
        //变量保存，避免之后写的冗杂且低效
        twhite_range = &white_range[i];
        tmy_road = &my_road[i];
        while_range_num = twhite_range->num;
        tmy_road->white_num = 0;
        roud_while_range_num = 0;
        for (int j = 1; j <= while_range_num; j++)
        {
            if (find_f(twhite_range->area[j].connect_num) == road_f)
            {
                top_road = i;
                tmy_road->white_num++; roud_while_range_num++;
                tmy_road->connected[roud_while_range_num].left = twhite_range->area[j].left;
                tmy_road->connected[roud_while_range_num].right = twhite_range->area[j].right;
                tmy_road->connected[roud_while_range_num].width = twhite_range->area[j].right - twhite_range->area[j].left;

            }
        }
    }
}

////////////////////////////////////////////
//功能：返回相连下一行白条子编号
//输入：i_start起始行  j_start白条标号
//输出：白条标号
//备注：认为下一行与本行赛道重叠部分对多的白条为选定赛道
///////////////////////////////////////////
uint8_t find_continue(uint8_t i_start, uint8_t j_start)
{
    uint8_t j;
    uint8_t j_return = MISS;
    uint8_t distance_min = 255;
    uint8_t distance_new = 0;
    uint8_t dleft, dright, uleft, uright;

    if (j_start > my_road[i_start].white_num)
        return MISS;

    /* 优先选择包含上一帧中线的白条，其次选离中线最近的；
       不再单纯按重叠宽度选，避免十字/弯道处跳到旁边的白条 */
    for (j = 1; j <= my_road[i_start - 1].white_num; j++)
    {
        dleft = my_road[i_start].connected[j_start].left;
        dright = my_road[i_start].connected[j_start].right;
        uleft = my_road[i_start - 1].connected[j].left;
        uright = my_road[i_start - 1].connected[j].right;

        if (dleft < uright && dright > uleft && uright >= uleft + 1)
        {
            if (uleft <= mid_line_last[i_start] && uright >= mid_line_last[i_start])
            {
                return j;
            }
            else if (mid_line_last[i_start] < uleft)
            {
                distance_new = uleft - mid_line_last[i_start];
            }
            else if (uright < mid_line_last[i_start])
            {
                distance_new = mid_line_last[i_start] - uright;
            }

            if (distance_new < distance_min)
            {
                distance_min = distance_new;
                j_return = j;
            }
        }
    }
    return j_return;
}

////////////////////////////////////////////
//功能：通用决定双边
//输入：
//输出：
//备注：
///////////////////////////////////////////
void ordinary_two_line(void)
{
    uint8_t i;
    uint8_t j;
    uint8_t j_continue[CAMERA_H];//第一条连通路径
    uint8_t i_start;
    uint8_t i_end;
    uint8_t j_start = MISS;
    int width_max;

    true_top_road = NEAR_LINE;

    //寻找起始行最宽的白条子
    i_start = road_seed_row;
    i_end = FAR_LINE;
    width_max = 0;
    for (j = 1; j <= my_road[i_start].white_num; j++)
    {
        if (my_road[i_start].connected[j].width > width_max)
        {
            width_max = my_road[i_start].connected[j].width;
            j_start = j;
        }
    }
    j_continue[i_start] = j_start;

    //记录连贯区域编号
    for (i = i_start; i > i_end; i--)
    {
        //如果相连编号大于该行白条数，非正常，从此之后都MISS
        if (j_continue[i] > my_road[i].white_num)
        {
            j_continue[i - 1] = MISS;
        }
        else
        {
            j_continue[i - 1] = find_continue(i, j_continue[i]);
        }
    }

    //全部初始化为MISS
    my_memset(left_line, MISS, CAMERA_H);
    my_memset(right_line, MISS, CAMERA_H);

    for (i = i_start; i > i_end; i--)
    {
        if (j_continue[i] <= my_road[i].white_num)
        {
            left_line[i] = my_road[i].connected[j_continue[i]].left;
            right_line[i] = my_road[i].connected[j_continue[i]].right;
            true_top_road = i;
        }
        else
        {
            left_line[i] = MISS;
            right_line[i] = MISS;
        }
    }
}

//斑马线(第一个）
uint8_t check_zebra_pattern(uint8_t row)
{
    if (row < FAR_LINE + 10 || row > NEAR_LINE - 10) return 0;
    int lengths[10], len_cnt = 0;
    int run = 0;
    for (int j = LEFT_SIDE; j < RIGHT_SIDE; j++)
    {
        if (IMG[row][j] == white)
        {
            run++;
        }
        else
        {
            if (run >= 3 && run <= 12)
            {
                lengths[len_cnt++] = run;
            }
            run = 0;
        }
    }
    if (len_cnt < 4) return 0;
    float avg = 0;
    for (int i = 0; i < len_cnt; i++) avg += lengths[i];
    avg /= len_cnt;
    int consistent = 0;
    for (int i = 0; i < len_cnt; i++)
    {
        if (abs(lengths[i] - avg) < 5) consistent++;
    }
    return (consistent >= len_cnt * 0.7) ? 1 : 0;
}

/**
 * @brief 斑马线检测与抹除
 */
void erase_zebra_crossing(void)
{
    int count = 0;
    int detect=0;
    for (int i = FAR_LINE + 15; i < NEAR_LINE - 10; i += 2)
    {
        if (check_zebra_pattern(i)) count++;
    }
    if (count >= 3)
    {
        //斑马线检测开始
        detect=1;
        if (detect==1&&detect_before==0) frequency++;
        detect_before=detect;
        //斑马线检测结束
        for (int i = FAR_LINE + 15; i < NEAR_LINE - 10; i++)
        {
            for (int j = LEFT_SIDE; j < RIGHT_SIDE; j++)
            {
                IMG[i][j] = white;
            }
        }
    }
}

////////////////////////////////////////////
//功能：检查单行是否具有斑马线特征
//输入：行号
//输出：1-是特征行 0-不是
//备注：基于white_range结构体
///////////////////////////////////////////
uint8_t is_zebra_line(uint8_t row)
{
    uint16_t total_width = 0;
    uint8_t width_count = 0;
    uint16_t avg_width;

    if (row < FAR_LINE + 5 || row > NEAR_LINE - 5) return 0;

    /* 斑马线一行内应有多个宽度相近的白条 */
    if (white_range[row].num < ZEBRA_MIN_STRIPES ||
        white_range[row].num > ZEBRA_MAX_STRIPES)
    {
        return 0;
    }

    for (uint8_t i = 1; i <= white_range[row].num; i++)
    {
        uint8_t width = (uint8_t)(white_range[row].area[i].right -
                                  white_range[row].area[i].left);
        total_width += width;
        width_count++;
    }

    if (width_count == 0) return 0;
    avg_width = (uint16_t)(total_width / width_count);

    for (uint8_t i = 1; i <= white_range[row].num; i++)
    {
        uint8_t width = (uint8_t)(white_range[row].area[i].right -
                                  white_range[row].area[i].left);
        if (abs((int)width - (int)avg_width) > ZEBRA_WIDTH_TOLERANCE)
        {
            return 0;
        }
    }

    return 1;
}

uint8_t detect_zebra_crossing(void)
{
    zebra_status.detected = 0;
    uint8_t current_count = 0;
    uint8_t start_row = 0;
    uint8_t end_row = 0;
//
//    // 从近处向远处扫描
    for (uint8_t i = NEAR_LINE; i >= NEAR_LINE-20; i--)
    {
        if (is_zebra_line(i))
        {
            current_count++;
            if (current_count == 1)
            {
                start_row = i;  // 记录连续特征的开始行
            }
            end_row = i;  // 更新结束行（最远的特征行）
        }
        else
        {
            // 检查是否达到最小连续行数要求
            if (current_count >= ZEBRA_MIN_ROWS)
            {
                zebra_status.detected = 1;
                zebra_status.start_row = start_row;  // 最近的开始行
                zebra_status.end_row = end_row;      // 最远的结束行
                zebra_status.feature_rows = current_count;
                break;
            }
        }
    }
    if (current_count>=ZEBRA_MIN_ROWS&&!zebra_status.detected)
    {
        zebra_status.detected = 1;
        zebra_status.start_row = start_row;  // 最近的开始行
        zebra_status.end_row = end_row;      // 最远的结束行
        zebra_status.feature_rows = current_count;
    }
    //斑马线检测开始
    if (zebra_status.detected==1&&detect_before==0)
    {
        frequency++;
    }
    detect_before=zebra_status.detected;
//斑马线检测结束

    return zebra_status.detected;
}
void handle_zebra_crossing(void)
{

    // 1. 确定斑马线区域范围
    int zebra_start = -1;
    int zebra_end = -1;

    // 从下往上找斑马线开始位置
    for (int row = NEAR_LINE; row > MAX(NEAR_LINE-40, FAR_LINE); row--)
    {
        if (is_zebra_line(row))
        { // 假设is_zebra_row是行级斑马线检测
            zebra_start = row;
            break;
        }
    }

    // 从斑马线开始位置往上找结束位置
    if (zebra_start != -1)
    {
        for (int row = zebra_start-1; row > MAX(zebra_start-30, FAR_LINE); row--)
        {
            if (!is_zebra_line(row))
            {
                zebra_end = row+1;
                break;
            }
        }
        if (zebra_end == -1) zebra_end = MAX(zebra_start-25, FAR_LINE);
    }

    if (zebra_start == -1 || zebra_end == -1) return; // 未找到有效斑马线区域

    // 2. 获取斑马线前后的边界参考值
    uint8_t pre_left = 0, pre_right = 0;
    uint8_t post_left = 0, post_right = 0;

    // 斑马线之前的边界（下方）
    for (int row = zebra_start+1; row <= NEAR_LINE && row < CAMERA_H; row++)
    {
        if (left_line[row] != MISS && right_line[row] != MISS)
        {
            pre_left = left_line[row];
            pre_right = right_line[row];
            break;
        }
    }

    // 斑马线之后的边界（上方）
    for (int row = zebra_end-1; row >= FAR_LINE; row--)
    {
        if (left_line[row] != MISS && right_line[row] != MISS)
        {
            post_left = left_line[row];
            post_right = right_line[row];
            break;
        }
    }

    // 3. 如果找不到参考边界，使用默认值
    if (pre_left == 0 || pre_right == 0)
    {
        pre_left = CAMERA_W/4;
        pre_right = CAMERA_W*3/4;
    }
    if (post_left == 0 || post_right == 0)
    {
        post_left = CAMERA_W/4;
        post_right = CAMERA_W*3/4;
    }

    // 4. 修补斑马线区域内的边界
    int zebra_height = zebra_start - zebra_end + 1;

    for (int row = zebra_end; row <= zebra_start; row++)
    {
        float ratio = (float)(row - zebra_end) / zebra_height;

        // 线性插值修补边界
        if (left_line[row] == MISS)
        {
            left_line[row] = (uint8_t)(post_left + (pre_left - post_left) * ratio);
            virtual_left[row] = 2; // 2表示斑马线修补
        }

        if (right_line[row] == MISS)
        {
            right_line[row] = (uint8_t)(post_right + (pre_right - post_right) * ratio);
            virtual_right[row] = 2; // 2表示斑马线修补
        }

        // 确保边界合理
        left_line[row] = MAX(10, MIN(CAMERA_W-50, left_line[row]));
        right_line[row] = MAX(left_line[row]+30, MIN(CAMERA_W-10, right_line[row]));
    }
}

////////////////////////////////////////////
// 功能：测量当前有效赛道的平均宽度
// 输入：无
// 输出：平均宽度（像素）
////////////////////////////////////////////
uint8_t measure_current_width(void)
{
    uint16_t total_width = 0;
    uint8_t valid_count = 0;

    for (int i = NEAR_LINE; i >= NEAR_LINE - 15 && i >= FAR_LINE; i--)
    {
        if (left_line[i] != MISS && right_line[i] != MISS)
        {
            uint8_t width = right_line[i] - left_line[i];
            if (width >= 40 && width <= 150)
            {
                total_width += width;
                valid_count++;
            }
        }
    }

    return (valid_count > 0) ? (total_width / valid_count) : 100;
}

//自己的补线与平滑
//利用最小二乘法估算赛道边界趋势
void calculate_boundary_trend(uint8_t start_row, float* left_slope, float* left_intercept, float* right_slope, float* right_intercept)
{
    // 使用最小二乘法计算边界线的趋势
    uint8_t valid_points = 0;
    float left_x_sum = 0, left_y_sum = 0, left_xy_sum = 0, left_x2_sum = 0;
    float right_x_sum = 0, right_y_sum = 0, right_xy_sum = 0, right_x2_sum = 0;

    // 从start_row开始向上计算
    for (int i = start_row; i >= FAR_LINE; i--)
    {
        if (left_line[i] != MISS)
        {
            left_x_sum += i;
            left_y_sum += left_line[i];
            left_xy_sum += i * left_line[i];
            left_x2_sum += i * i;
            valid_points++;
        }

        if (right_line[i] != MISS)
        {
            right_x_sum += i;
            right_y_sum += right_line[i];
            right_xy_sum += i * right_line[i];
            right_x2_sum += i * i;
            valid_points++;
        }
    }

    // 计算斜率和截距
    if (valid_points > 0)
    {
        *left_slope = (valid_points * left_xy_sum - left_x_sum * left_y_sum) /
                      (valid_points * left_x2_sum - left_x_sum * left_x_sum);
        *left_intercept = (left_y_sum - (*left_slope)* left_x_sum) / valid_points;

        *right_slope = (valid_points * right_xy_sum - right_x_sum * right_y_sum) /
                       (valid_points * right_x2_sum - right_x_sum * right_x_sum);
        *right_intercept = (right_y_sum - (*right_slope) * right_x_sum) / valid_points;
    }
    else
    {
        // 如果没有有效点，使用默认值
        *left_slope = 0;
        *left_intercept = CAMERA_W / 4;
        *right_slope = 0;
        *right_intercept = CAMERA_W * 3 / 4;
    }
}
//基于斜率的赛道边界修复
void curve_based_repair(void)
{
    // 1. 计算道路曲率
    float left_slope = 0;
    float left_intercept = 0;
    float right_slope = 0;
    float right_intercept = 0;

    calculate_boundary_trend(NEAR_LINE, &left_slope, &left_intercept, &right_slope, &right_intercept);

    // 2. 修复边界线
    for (int i = NEAR_LINE; i >= FAR_LINE; i--)
    {
        if (left_line[i] == MISS)
        {
            left_line[i] = (uint8_t)(left_slope * i + left_intercept);
        }

        if (right_line[i] == MISS)
        {
            right_line[i] = (uint8_t)(right_slope * i + right_intercept);
        }
    }
}
////////////////////////////////////////////
// 功能：增强的补线检测
// 输入：无
// 输出：补线类型
////////////////////////////////////////////
uint8_t check_repair_needed(void)
{
    uint8_t lost_left = 0;
    uint8_t lost_right = 0;
    uint8_t unreasonable_width = 0;

    // 检查近端10行
    for (int i = NEAR_LINE; i >= NEAR_LINE - 10 && i >= FAR_LINE; i--)
    {
        if (left_line[i] == MISS) lost_left++;
        if (right_line[i] == MISS) lost_right++;

        // 检查边界宽度合理性
        if (left_line[i] != MISS && right_line[i] != MISS)
        {
            uint8_t width = right_line[i] - left_line[i];
            if (width < 25 || width > 140)
            {
                unreasonable_width++;
            }
        }
    }

    uint8_t threshold = 4; // 需要4行以上问题才补线

    if (unreasonable_width >= 3)
    {
        return 3; // 宽度不合理，需要修正
    }

    if (lost_left >= threshold && lost_right >= threshold)
        return 3;
    if (lost_left >= threshold)
        return 1;
    if (lost_right >= threshold)
        return 2;

    return 0;
}

////////////////////////////////////////////
// 功能：基于历史记忆的智能补线
// 输入：补线类型
// 输出：无
////////////////////////////////////////////
void smart_straight_repair(uint8_t repair_type)
{
    int width = measure_current_width();
    int i, value;
    if (repair_type == 0) return;
    /* Only fill a missing side. A frame-level repair request is not
       permission to replace a measured pair, or invent a whole road. */
    for (i = NEAR_LINE; i >= FAR_LINE; --i)
    {
        if (left_line[i] < CAMERA_W && right_line[i] < CAMERA_W)
        {
            if (right_line[i] > left_line[i]) width = right_line[i] - left_line[i];
            continue;
        }
        if (left_line[i] == MISS && right_line[i] < CAMERA_W)
        {
            value = (int)right_line[i] - width;
            left_line[i] = (uint8_t)(value < LEFT_SIDE ? LEFT_SIDE : value);
        }
        else if (right_line[i] == MISS && left_line[i] < CAMERA_W)
        {
            value = (int)left_line[i] + width;
            right_line[i] = (uint8_t)(value > RIGHT_SIDE ? RIGHT_SIDE : value);
        }
    }
}


//边线平滑
void smooth_boundaries(void)
{
    // 1. 对左右边界线进行平滑处理
    for (int i = NEAR_LINE; i >= FAR_LINE; i--)
    {
        // 仅当边界线有效时才进行平滑
        if (left_line[i] != MISS)
        {
            // 使用简单的移动平均
            uint8_t left_sum = 0;
            uint8_t left_count = 0;

            for (int j = -2; j <= 2; j++)
            {
                if (i + j >= FAR_LINE && i + j <= NEAR_LINE && left_line[i + j] != MISS)
                {
                    left_sum += left_line[i + j];
                    left_count++;
                }
            }

            if (left_count > 0)
            {
                left_line[i] = left_sum / left_count;
            }
        }

        if (right_line[i] != MISS)
        {
            uint8_t right_sum = 0;
            uint8_t right_count = 0;

            for (int j = -2; j <= 2; j++)
            {
                if (i + j >= NEAR_LINE && i + j <= FAR_LINE && right_line[i + j] != MISS)
                {
                    right_sum += right_line[i + j];
                    right_count++;
                }
            }

            if (right_count > 0)
            {
                right_line[i] = right_sum / right_count;
            }
        }
    }
}
////////////////////////////////////////////
// 功能：边界连续性保证
// 输入：无
// 输出：无
////////////////////////////////////////////
void ensure_boundary_continuity(void)
{
    uint8_t last_valid_left = MISS;
    uint8_t last_valid_right = MISS;

    // 从上到下处理，填补小的断裂
    for (int i = NEAR_LINE; i >= FAR_LINE; i--)
    {
        // 更新历史有效值
        if (left_line[i] != MISS) last_valid_left = left_line[i];
        if (right_line[i] != MISS) last_valid_right = right_line[i];

        // 填补小的断裂（1-2行的断裂）
        if (left_line[i] == MISS && last_valid_left != MISS)
        {
            // 检查是否是小的断裂
            if (i > FAR_LINE + 2 && left_line[i - 1] != MISS && left_line[i - 2] != MISS)
            {
                // 小的断裂，进行插值
                left_line[i] = (last_valid_left + left_line[i - 1]) / 2;
            }
        }

        if (right_line[i] == MISS && last_valid_right != MISS)
        {
            if (i > FAR_LINE + 2 && right_line[i - 1] != MISS && right_line[i - 2] != MISS)
            {
                right_line[i] = (last_valid_right + right_line[i - 1]) / 2;
            }
        }

        // 边界合理性检查
        if (left_line[i] != MISS && right_line[i] != MISS)
        {
            uint8_t width = right_line[i] - left_line[i];
            if (width < 20 || width > 150)
            {
                // 不合理的宽度，使用历史值修正
                if (last_valid_left != MISS && last_valid_right != MISS)
                {
                    uint8_t avg_width = (last_valid_right - last_valid_left + width) / 2;
                    left_line[i] = (left_line[i] + last_valid_left) / 2;
                    right_line[i] = left_line[i] + avg_width;
                }
            }
        }
    }
}

////////////////////////////////////////////
//功能：改进的中线合成
//输入：左右边界
//输出：中线
//备注：保证中线连续性
///////////////////////////////////////////
void improved_get_mid_line(void)
{
    int i;
    uint8_t last_valid_mid = CAMERA_W / 2;
    uint8_t last_width = IMAGE2_MID_HALF_DEFAULT * 2;
    uint8_t consecutive_miss = 0;

    my_memset(mid_line, MISS, CAMERA_H);

    /* 先用近端有效行估计赛道宽度，避免固定 35 像素的半宽误差 */
    for (i = NEAR_LINE; i >= FAR_LINE; i--)
    {
        if (left_line[i] != MISS && right_line[i] != MISS && right_line[i] > left_line[i])
        {
            last_width = (uint8_t)(right_line[i] - left_line[i]);
            last_valid_mid = (uint8_t)(left_line[i] / 2 + right_line[i] / 2);
            break;
        }
    }

    for (i = NEAR_LINE; i >= FAR_LINE; i--)
    {
        if (left_line[i] != MISS && right_line[i] != MISS)
        {
            mid_line[i] = (uint8_t)(left_line[i] / 2 + right_line[i] / 2);
            last_valid_mid = mid_line[i];
            if (right_line[i] > left_line[i])
            {
                last_width = (uint8_t)(right_line[i] - left_line[i]);
            }
            consecutive_miss = 0;
        }
        else if (left_line[i] != MISS)
        {
            /* 只有左边界：按最近一次有效赛道宽度估算半宽 */
            uint16_t mid = (uint16_t)left_line[i] + (uint16_t)(last_width / 2);
            if (mid > CAMERA_W - 1) mid = CAMERA_W - 1;
            mid_line[i] = (uint8_t)mid;
            last_valid_mid = mid_line[i];
            consecutive_miss = 0;
        }
        else if (right_line[i] != MISS)
        {
            /* 只有右边界 */
            uint8_t half = (uint8_t)(last_width / 2);
            mid_line[i] = (right_line[i] > half) ? (uint8_t)(right_line[i] - half) : 0;
            last_valid_mid = mid_line[i];
            consecutive_miss = 0;
        }
        else
        {
            /* 双边都丢失：短断裂用历史中线，长断裂标记 MISS */
            consecutive_miss++;
            if (consecutive_miss <= 3 && i >= true_top_road)
            {
                mid_line[i] = last_valid_mid;
            }
            else
            {
                mid_line[i] = MISS;
            }
        }

        /* 轻度平滑，抑制单行跳变 */
        if (i < NEAR_LINE && mid_line[i] != MISS && mid_line[i + 1] != MISS)
        {
            mid_line[i] = (uint8_t)((mid_line[i] + mid_line[i + 1]) / 2);
        }

        if (mid_line[i] != MISS && left_line[i] < CAMERA_W && right_line[i] < CAMERA_W && right_line[i] >= left_line[i])
        {
            if (mid_line[i] < left_line[i]) mid_line[i] = left_line[i];
            if (mid_line[i] > right_line[i]) mid_line[i] = right_line[i];
        }

        /* 选道用的上一帧中线：MISS 行也保持连续值 */
        if (mid_line[i] != MISS)
        {
            mid_line_last[i] = mid_line[i];
        }
        else
        {
            mid_line_last[i] = last_valid_mid;
        }
    }
}

//主函数
//uint8_t detect_zebra_crossing()
//{
//    uint8_t zebra_detected = 0;
//
//    for (int i = NEAR_LINE; i >= FAR_LINE; i--)
//    {
//        if (white_range[i].num >= 6)
//        {
//            // 新增宽度限制：检查白条宽度是否在合理范围内
//            uint8_t valid_stripe_count = 0;
//
//            for (int j = 1; j <= white_range[i].num; j++)
//            {
//                uint8_t stripe_width = white_range[i].area[j].right - white_range[i].area[j].left;
//
//                // 斑马线条纹通常较窄，设置合理的宽度范围
//                if (stripe_width >= 3 && stripe_width <= 12)
//                {
//                    valid_stripe_count++;
//                }
//            }
//
//            // 条件1：白条数量≥8 且 条件2：有效白条数量≥6
//            if (valid_stripe_count >= 3)
//            {
//                zebra_detected = 1;
//                    //斑马线检测开始
//                    if (zebra_status.detected==1&&detect_before==0)
//                    {
//                        frequency++;
//                        if (frequency>=10) frequency=0;
//                    }
//                    detect_before=zebra_status.detected;
//                //斑马线检测结束
//            }
//        }
//    }
//
//    return zebra_detected;
//}


/*==============================================================================
 * Image2 新增：单帧主流程
 *
 * 改进点：
 *   1. 元素识别（十字/弯道）在通用补线之前完成，避免通用补线把角点/曲率抹平；
 *   2. 元素状态下跳过通用补线，由元素状态机专门补线；
 *   3. 斑马线统计移到 search_white_range 之后，使用当前帧白条数据。
 *============================================================================*/
void image_main(void)
{
    uint8_t repairtype;

    search_white_range();

    /* 斑马线统计必须在本帧白条提取之后 */
//    if (sys_para.Gyro_PID.Kp != 10)
    {
        detect_zebra_crossing();
    }

    find_all_connect();
    find_road();
    ordinary_two_line();

    /* 1. 十字/弯道专项补线（在原 Image 通用补线之前） */
#if IMAGE2_CROSS_ENABLE
    cross_repair();
#endif
#if IMAGE2_BEND_ENABLE
    bend_repair();
#endif

    /* 2. 原 Image 通用补线 */
    repairtype = check_repair_needed();
    if (repairtype != 0)
    {
        smart_straight_repair(repairtype);
    }
    ensure_boundary_continuity();

    /* 4. 中线 */
    improved_get_mid_line();
}

/*==============================================================================
 * 原 image.h 中声明、但原 image.c 没有实现的兼容接口
 *============================================================================*/
void symmetry_correction(void)
{
    /* 预留：本版本不做额外对称修正 */
}

void fusion_midline(void)
{
    improved_get_mid_line();
}

uint8_t extract_valid_segment(int* start, int* end)
{
    int i;
    int s = -1;
    int e = -1;

    for (i = NEAR_LINE; i >= FAR_LINE; i--)
    {
        if (mid_line[i] != MISS)
        {
            if (s == -1) s = i;
            e = i;
        }
        else if (s != -1)
        {
            break;
        }
    }

    if (s == -1 || e == -1 || (s - e) < 5)
    {
        return 0;
    }

    if (start != 0) *start = s;
    if (end != 0) *end = e;
    return 1;
}

void smart_repair(void)
{
    uint8_t type = check_repair_needed();
    if (type != 0)
    {
        smart_straight_repair(type);
    }
}

void detect_scene(void)
{
    /* 预留：本版本由 cross_repair / bend_repair 直接补线，不输出场景结构 */
}


/*==============================================================================
 * 以下为 Image2 新增：十字/弯道专项补线
 * 不引入状态机，每帧独立检测并修复。
 *============================================================================*/

/*==================== 最小二乘斜率 ====================*/
static float Caculate_k(uint8_t train_start, uint8_t train_end, uint8_t is_left)
{
    float k = 0.0f;
    int x_sum = 0, y_sum = 0, xx_sum = 0, xy_sum = 0;
    int n = 0;
    int denom;
    int i;

    if (train_start >= CAMERA_H) train_start = CAMERA_H - 1;
    if (train_end > train_start) train_end = 1;

    if (is_left)
    {
        for (i = train_start; i >= (int)train_end; i--)
        {
            if (left_line[i] != MISS)
            {
                x_sum += i;
                y_sum += left_line[i];
                xx_sum += i * i;
                xy_sum += i * left_line[i];
                n++;
            }
        }
    }
    else
    {
        for (i = train_start; i >= (int)train_end; i--)
        {
            if (right_line[i] != MISS)
            {
                x_sum += i;
                y_sum += right_line[i];
                xx_sum += i * i;
                xy_sum += i * right_line[i];
                n++;
            }
        }
    }

    if (n >= 2)
    {
        denom = n * xx_sum - x_sum * x_sum;
        if (denom != 0)
        {
            k = (float)(n * xy_sum - x_sum * y_sum) / (float)denom;
        }
    }
    return k;
}

/*==================== 直线填行 ====================*/
static void line_extension(float k, float b, uint8_t fix_start,
                           uint8_t fix_end, uint8_t is_left)
{
    int i;

    if (fix_start >= CAMERA_H) fix_start = CAMERA_H - 1;
    if (fix_end >= CAMERA_H) fix_end = CAMERA_H - 1;

    for (i = (int)fix_start; i >= (int)fix_end; i--)
    {
        float val = k * (float)i + b;

        if (val >= (float)(CAMERA_W - 1))
        {
            if (is_left) left_line[i] = CAMERA_W - 1;
            else         right_line[i] = CAMERA_W - 1;
        }
        else if (val < 0.0f)
        {
            if (is_left) left_line[i] = 0;
            else         right_line[i] = 0;
        }
        else
        {
            if (is_left) left_line[i] = (uint8_t)val;
            else         right_line[i] = (uint8_t)val;
        }
    }
}

/*==================== 最小二乘拟合补线 ====================*/
static void line_fit_extension(uint8_t train_start, uint8_t train_end,
                               uint8_t fix_start, uint8_t fix_end, uint8_t is_left)
{
    float k = 0.0f;
    float b = 0.0f;
    int x_sum = 0, y_sum = 0, xx_sum = 0, xy_sum = 0;
    int n = 0;
    int denom;
    int i;

    if (train_start >= CAMERA_H) train_start = CAMERA_H - 1;

    if (is_left)
    {
        for (i = train_start; i >= (int)train_end; i--)
        {
            if (left_line[i] != MISS)
            {
                x_sum += i;
                y_sum += left_line[i];
                xx_sum += i * i;
                xy_sum += i * left_line[i];
                n++;
            }
        }
        if (n >= 2)
        {
            denom = n * xx_sum - x_sum * x_sum;
            if (denom != 0)
            {
                k = (float)(n * xy_sum - x_sum * y_sum) / (float)denom;
                b = (float)(y_sum - k * x_sum) / (float)n;
                line_extension(k, b, fix_start, fix_end, 1);
            }
        }
    }
    else
    {
        for (i = train_start; i >= (int)train_end; i--)
        {
            if (right_line[i] != MISS)
            {
                x_sum += i;
                y_sum += right_line[i];
                xx_sum += i * i;
                xy_sum += i * right_line[i];
                n++;
            }
        }
        if (n >= 2)
        {
            denom = n * xx_sum - x_sum * x_sum;
            if (denom != 0)
            {
                k = (float)(n * xy_sum - x_sum * y_sum) / (float)denom;
                b = (float)(y_sum - k * x_sum) / (float)n;
                line_extension(k, b, fix_start, fix_end, 0);
            }
        }
    }
}

/*==================== 角点检测 ====================*/
static uint8_t Find_Left_Down_Point(uint8_t start, uint8_t end)
{
    uint8_t i;
    uint8_t left_down_line = 0;

    if (start > CAMERA_H - 4) start = CAMERA_H - 4;
    if (end <= top_road) end = top_road;
    if (end < 4) end = 4;

    for (i = start; i >= end; i--)
    {
        if (left_line[i - 3] != MISS &&
            abs(left_line[i] - left_line[i + 3]) <= 5 &&
            abs(left_line[i] - left_line[i + 1]) <= 3 &&
            abs(left_line[i + 1] - left_line[i + 2]) <= 3 &&
            abs(left_line[i + 2] - left_line[i + 3]) <= 3 &&
            left_line[i] >= (left_line[i - 2] + 3) &&
            left_line[i] >= (left_line[i - 3] + 6))
        {
            left_down_line = i;
            break;
        }
    }

    if (prev_l_d > FAR_LINE + 30 && left_down_line + 30 <= prev_l_d)
    {
        return 0;
    }
    return left_down_line;
}

static uint8_t Find_Left_Up_Point(uint8_t start, uint8_t end)
{
    uint8_t i;
    uint8_t left_up_line = 0;

    if (start > CAMERA_H - 5) start = CAMERA_H - 5;
    if (end <= top_road) end = top_road;
    if (end < 4) end = 4;

    for (i = start; i >= end; i--)
    {
        if ((left_line[i] >= CROSS_X(15) || i > 40) &&
            left_line[i - 3] != MISS &&
            abs(left_line[i] - left_line[i - 3]) <= 4 &&
            abs(left_line[i] - left_line[i - 1]) <= 3 &&
            abs(left_line[i - 1] - left_line[i - 2]) <= 3 &&
            abs(left_line[i - 2] - left_line[i - 3]) <= 3 &&
            left_line[i] >= (left_line[i + 2] + 3) &&
            left_line[i] >= (left_line[i + 3] + 6) &&
            left_line[i] >= (left_line[i + 4] + 8))
        {
            left_up_line = i;
            break;
        }
    }

    if (prev_l_u > FAR_LINE + 30 && left_up_line + 30 <= prev_l_u)
    {
        return 0;
    }
    return left_up_line;
}

static uint8_t Find_Right_Down_Point(uint8_t start, uint8_t end)
{
    uint8_t i;
    uint8_t right_down_line = 0;

    if (start > CAMERA_H - 4) start = CAMERA_H - 4;
    if (end <= top_road) end = top_road;
    if (end < 4) end = 4;

    for (i = start; i >= end; i--)
    {
        if (right_line[i - 3] != MISS &&
            abs(right_line[i] - right_line[i + 3]) <= 5 &&
            abs(right_line[i] - right_line[i + 1]) <= 3 &&
            abs(right_line[i + 1] - right_line[i + 2]) <= 3 &&
            abs(right_line[i + 2] - right_line[i + 3]) <= 3 &&
            right_line[i - 2] >= (right_line[i] + 3) &&
            right_line[i - 3] >= (right_line[i] + 6))
        {
            right_down_line = i;
            break;
        }
    }

    if (prev_r_d > FAR_LINE + 40 && right_down_line + 30 <= prev_r_d)
    {
        return 0;
    }
    return right_down_line;
}

static uint8_t Find_Right_Up_Point(uint8_t start, uint8_t end)
{
    uint8_t i;
    uint8_t right_up_line = 0;

    if (start > CAMERA_H - 5) start = CAMERA_H - 5;
    if (end <= top_road) end = top_road;
    if (end < 4) end = 4;

    for (i = start; i >= end; i--)
    {
        if ((right_line[i] <= RIGHT_SIDE - CROSS_X(15) || i > 40) &&
            right_line[i - 3] != MISS &&
            abs(right_line[i] - right_line[i - 3]) <= 4 &&
            abs(right_line[i] - right_line[i - 1]) <= 3 &&
            abs(right_line[i - 1] - right_line[i - 2]) <= 3 &&
            abs(right_line[i - 2] - right_line[i - 3]) <= 3 &&
            right_line[i + 2] >= (right_line[i] + 3) &&
            right_line[i + 3] >= (right_line[i] + 6) &&
            right_line[i + 4] >= (right_line[i] + 8))
        {
            right_up_line = i;
            break;
        }
    }

    if (prev_r_u > FAR_LINE + 40 && right_up_line + 30 <= prev_r_u)
    {
        return 0;
    }
    return right_up_line;
}

static uint8_t Find_Extrema_Point(uint8_t start, uint8_t end, uint8_t is_left)
{
    uint8_t i;
    uint8_t e_line = 0;

    if (start > CAMERA_H - 5) start = CAMERA_H - 5;
    if (end <= top_road + 4) end = top_road + 4;
    if (end < 10) end = 10;

    if (is_left)
    {
        for (i = start; i >= end; i--)
        {
            if (left_line[i] > CROSS_X(10) &&
                left_line[i - 5] != MISS &&
                (abs(left_line[i] - left_line[i + 1]) <= 12 ||
                 abs(left_line[i] - left_line[i - 1]) <= 12) &&
                left_line[i + 4] <= left_line[i + 1] &&
                left_line[i + 1] < left_line[i] &&
                left_line[i - 1] <= left_line[i] &&
                (left_line[i - 3] < left_line[i] ||
                 (left_line[i - 3] <= left_line[i] &&
                  left_line[i - 5] <= left_line[i] &&
                  Caculate_k(i, i - 8, 1) >= 0)))
            {
                e_line = i;
                break;
            }
        }
        if (prev_l_e > e_line + 30) return 0;
    }
    else
    {
        for (i = start; i >= end; i--)
        {
            if (right_line[i] < RIGHT_SIDE - CROSS_X(10) &&
                right_line[i - 5] != MISS &&
                (abs(right_line[i + 1] - right_line[i]) <= 12 ||
                 abs(right_line[i - 1] - right_line[i]) <= 12) &&
                right_line[i + 4] >= right_line[i + 1] &&
                right_line[i + 1] > right_line[i] &&
                right_line[i - 1] >= right_line[i] &&
                (right_line[i - 3] > right_line[i] ||
                 (right_line[i - 3] >= right_line[i] &&
                  right_line[i - 5] >= right_line[i] &&
                  Caculate_k(i, i - 8, 0) <= 0)))
            {
                e_line = i;
                break;
            }
        }
        if (prev_r_e > e_line + 30) return 0;
    }

    return e_line;
}

/*==================== 当前帧十字特征 ====================*/
static void Get_cross_feature(uint8_t* l_d, uint8_t* l_u,
                              uint8_t* r_d, uint8_t* r_u)
{
    *l_d = Find_Left_Down_Point(NEAR_LINE - 5, FAR_LINE + 3);
    prev_l_d = *l_d;
    *r_d = Find_Right_Down_Point(NEAR_LINE - 5, FAR_LINE + 3);
    prev_r_d = *r_d;
    *l_u = Find_Left_Up_Point(NEAR_LINE - 7, FAR_LINE + 3);
    prev_l_u = *l_u;
    *r_u = Find_Right_Up_Point(NEAR_LINE - 7, FAR_LINE + 3);
    prev_r_u = *r_u;
}

static void bridge_between(uint8_t lower, uint8_t upper, uint8_t is_left)
{
    float k, b;
    int denom;

    if (lower <= upper) return;
    denom = (int)lower - (int)upper;
    if (denom == 0) return;

    if (is_left)
    {
        if (left_line[lower] == MISS || left_line[upper] == MISS) return;
        k = (float)(left_line[lower] - left_line[upper]) / (float)denom;
        b = (float)left_line[lower] - k * (float)lower;
    }
    else
    {
        if (right_line[lower] == MISS || right_line[upper] == MISS) return;
        k = (float)(right_line[lower] - right_line[upper]) / (float)denom;
        b = (float)right_line[lower] - k * (float)lower;
    }

    line_extension(k, b, lower, upper, is_left);
}

/* 十字：副本二六阶段与LAB007同帧出口重捕；所有补线须通过当前像素支持检查。 */

/* 副本二六阶段：0普通，1双下角，2右斜入，3左斜入，4四角，5出十字，6连续十字。 */
typedef enum { CROSS_NONE=0, IN_2P, SLANTED_R, SLANTED_L, IN_4P, OUT_2P, TWO_CROSS } CrossPhase;
static CrossPhase cross=CROSS_NONE;
static struct {uint8_t l_d,l_u,r_d,r_u,l_e,r_e;} point;
static uint8_t cross_target[2][CAMERA_H], cross_changed[CAMERA_H];
uint8_t cross_phase_get(void) {return (uint8_t)cross;}
uint8_t cross_feature_get(uint8_t id) {
    switch(id){case 0:return point.l_d;case 1:return point.l_u;case 2:return point.r_d;
    case 3:return point.r_u;case 4:return point.l_e;case 5:return point.r_e;default:return 0;}
}
static void cross_reset_state(void) {cross=CROSS_NONE;memset(&point,0,sizeof(point));}
/* 有符号训练区；没有五个实测点或拟合误差过大时拒绝外推。 */
static uint8_t cross_regress(int start,int end,int side,float *k,float *b) {
    const uint8_t *edge=side?left_line:right_line;
    float sx=0,sy=0,sxx=0,sxy=0,err=0; int n=0,y;float d;
    if(start>NEAR_LINE)start=NEAR_LINE;if(end<FAR_LINE)end=FAR_LINE;
    if(start-end<4)return 0;
    for(y=start;y>=end;--y)if(edge[y]<CAMERA_W) {sx+=y;sy+=edge[y];sxx+=y*y;sxy+=y*edge[y];++n;}
    if(n<5)return 0;d=n*sxx-sx*sx;if(d==0)return 0;
    *k=(n*sxy-sx*sy)/d;*b=(sy-*k*sx)/n;
    if(!isfinite(*k)||!isfinite(*b)||fabsf(*k)>4)return 0;
    for(y=start;y>=end;--y)if(edge[y]<CAMERA_W){float e=edge[y]-(*k*y+*b);err+=e*e;}
    return err<=9*n;
}
static float cross_k(int start,int end,int side) {
    float k,b;if(end<=FAR_LINE)return NAN;
    return cross_regress(start,end,side,&k,&b)?k:NAN;
}
static void cross_extend(float k,float b,int start,int end,int side) {
    int y;float v;
    if(!isfinite(k)||!isfinite(b))return;
    if(start>NEAR_LINE)start=NEAR_LINE;if(end<FAR_LINE)end=FAR_LINE;
    for(y=start;y>=end;--y){v=k*y+b;if(v<0)v=0;if(v>RIGHT_SIDE)v=RIGHT_SIDE;
        cross_target[side?0:1][y]=(uint8_t)v;cross_changed[y]=1;}
}
static void cross_fit(int train_start,int train_end,int fix_start,int fix_end,int side) {
    float k,b;if(cross_regress(train_start,train_end,side,&k,&b))cross_extend(k,b,fix_start,fix_end,side);
}
/* 出口优先拟合靠近上角的同向弧段；缩窗不足5点时保留原受检拟合。 */
static void cross_fit_exit(int corner,int side) {
    const uint8_t *edge=side?left_line:right_line;
    int start=corner-2,end=corner-10,y,trend,extreme;
    if(start>NEAR_LINE)start=NEAR_LINE;if(end<FAR_LINE)end=FAR_LINE;
    if(start-4<end || start-4<FAR_LINE)return;
    for(y=start;y>=start-4;--y)if(edge[y]>=CAMERA_W)return;
    trend=(int)edge[start]-(int)edge[start-3];extreme=edge[start];
    for(y=start-1;y>=end;--y) {
        if(edge[y]>=CAMERA_W)break;
        if((trend>0 && edge[y]>extreme) || (trend<0 && edge[y]<extreme))break;
        if(trend>0 && edge[y]<extreme)extreme=edge[y];
        if(trend<0 && edge[y]>extreme)extreme=edge[y];
    }
    if(start-y<5) {cross_fit(start,end,NEAR_LINE,corner-1,side);return;}
    cross_fit(start,y+1,NEAR_LINE,corner-1,side);
}

/* 逐行检查成对补线，禁止把拟合直线越过黑岛；保留未通过检查的原观测。 */
static uint8_t cross_commit(void) {
    int y,x,l,r,m,ok;uint8_t count=0;
    for(y=NEAR_LINE;y>=FAR_LINE;--y)if(cross_changed[y]) {
        l=cross_target[0][y];r=cross_target[1][y];m=(l+r)/2;
        if(l>=r || r>=CAMERA_W || r-l<8)break;
        ok=0;for(x=MAX(0,m-2);x<=MIN(RIGHT_SIDE,m+2);++x)if(IMG[y][x]==white)ok=1;
        if(!ok)break;
        left_line[y]=(uint8_t)l;right_line[y]=(uint8_t)r;++count;
    }
    return count!=0;
}

static uint8_t cross_current_repaired=0;
uint8_t cross_repair_active(void) { return cross != CROSS_NONE || cross_current_repaired; }
/* LAB007: recover the forward outlet after an entrance boundary turns into a
 * transverse intersection edge. All coordinates are native 188x120 pixels. */
static uint8_t cross_outlet_repair(void)
{
    int side, c, y, j, q, z, best, chosen, count, lo, hi;
    int lefts[120], rights[120];
    float slope, predicted, score, best_score;
    for(side=0;side<2;++side) {
        uint8_t *edge=side?right_line:left_line;
        for(c=NEAR_LINE-12;c>=FAR_LINE+12;--c) {
            if(edge[c]>=CAMERA_W || edge[c+8]>=CAMERA_W ||
               edge[c-3]>=CAMERA_W || left_line[c+3]>=CAMERA_W || right_line[c+3]>=CAMERA_W ||
               left_line[c+10]>=CAMERA_W || right_line[c+10]>=CAMERA_W || left_line[c]>=right_line[c]) continue;
            if(!side) {
                if(edge[c]-edge[c+8]<9 || edge[c]-edge[c-3]<6) continue;
            } else {
                if(edge[c+8]-edge[c]<9 || edge[c-3]-edge[c]<6) continue;
            }
            slope=((float)left_line[c+3]+right_line[c+3]-left_line[c+10]-right_line[c+10])/(-14.0f);
            for(y=c-5;y>=c-24 && y>=FAR_LINE+6;--y) {
                predicted=(left_line[c]+right_line[c])*0.5f+slope*(y-c);
                if(my_road[y].white_num<2) continue; chosen=0;best_score=10000.0f;
                for(j=1;j<=my_road[y].white_num;++j) {
                    lo=my_road[y].connected[j].left;hi=my_road[y].connected[j].right;
                    if(hi-lo<8 || hi-lo>right_line[c]-left_line[c] || lo<=1 || hi>=CAMERA_W-2) continue;
                    /* A recovered outlet lies beyond the corner, not on the
                     * transverse branch already followed by ordinary tracing. */
                    if(!side && (lo<edge[c]+4)) continue;
                    if(side && (hi>edge[c]-4)) continue;
                    score=fabsf((lo+hi)*0.5f-predicted);
                    if(score<best_score) {best_score=score;chosen=j;}
                }
                if(!chosen || best_score>24.0f) continue;
                lefts[y]=my_road[y].connected[chosen].left;
                rights[y]=my_road[y].connected[chosen].right;
                count=1;
                for(z=y-1;z>=FAR_LINE;--z) {
                    best=0;best_score=10000.0f;
                    for(q=1;q<=my_road[z].white_num;++q) {
                        lo=my_road[z].connected[q].left;hi=my_road[z].connected[q].right;
                        if(hi-lo<7 || abs(lo-lefts[z+1])>8 || abs(hi-rights[z+1])>8) continue;
                        score=(float)(abs(lo-lefts[z+1])+abs(hi-rights[z+1]));
                        if(score<best_score){best_score=score;best=q;}
                    }
                    if(!best) break;
                    lefts[z]=my_road[z].connected[best].left;
                    rights[z]=my_road[z].connected[best].right;
                    ++count;
                }
                if(count<5) continue;
                /* Reject a bridge whose center cuts across a black island. */
                for(j=c-1;j>y;--j) {
                    lo=left_line[c]+(lefts[y]-left_line[c])*(c-j)/(c-y);
                    hi=right_line[c]+(rights[y]-right_line[c])*(c-j)/(c-y);
                    q=(lo+hi)/2;
                    if(lo>=hi || q<2 || q>CAMERA_W-3 ||
                       !(IMG[j][q] || IMG[j][q-1] || IMG[j][q+1] || IMG[j][q-2] || IMG[j][q+2])) break;
                }
                if(j>y) continue;
                for(j=c-1;j>y;--j) {
                    left_line[j]=(uint8_t)(left_line[c]+(lefts[y]-left_line[c])*(c-j)/(c-y));
                    right_line[j]=(uint8_t)(right_line[c]+(rights[y]-right_line[c])*(c-j)/(c-y));
                }
                for(j=y;j>z;--j) {left_line[j]=(uint8_t)lefts[j];right_line[j]=(uint8_t)rights[j];}
                for(j=z;j>=FAR_LINE;--j) {left_line[j]=MISS;right_line[j]=MISS;}
                return 1;
            }
        }
    }
    return 0;
}

static uint8_t cross_detect_original(void)
{
    int lref, rref;
    point.l_e = Find_Extrema_Point(NEAR_LINE - 10, FAR_LINE + 5, 1);
    point.r_e = Find_Extrema_Point(NEAR_LINE - 10, FAR_LINE + 5, 0);
    lref=point.l_d?point.l_d:point.l_e; rref=point.r_d?point.r_d:point.r_e;

    if (point.l_d && point.r_d && abs(point.l_d - point.r_d) <= 20 &&
        ((!point.l_u || !point.r_u) ||
         left_line[point.l_d] >= left_line[point.l_u] ||
         right_line[point.r_u] >= right_line[point.r_d]) &&
        left_line[lref] + CROSS_X(25) < right_line[rref])
    {
        
        cross = IN_2P;
        return 1;
    }
    else if ((point.l_d || point.l_e) && point.r_d &&
             isfinite(cross_k(lref+10,lref+2,1)) && isfinite(cross_k(point.r_d+10,point.r_d+2,0)) &&
             right_line[point.r_d] + CROSS_X(10) <= right_line[point.r_d - 3] &&
             lref <= point.r_d &&
             left_line[lref] + CROSS_X(25) < right_line[rref] &&
             ((!point.l_u || !point.r_u) ||
              left_line[point.l_d] >= left_line[point.l_u] ||
              right_line[point.r_u] >= right_line[point.r_d] ||
              left_line[point.l_u] + CROSS_X(20) >= right_line[point.r_u]) &&
             !((point.l_e && cross_k((uint8_t)(point.l_e + 10), (uint8_t)(point.l_e + 2), 1) > 0) ||
               (!point.l_e && cross_k((uint8_t)(point.l_d + 10), (uint8_t)(point.l_d + 2), 1) > 0) ||
               cross_k((uint8_t)(point.r_d + 10), (uint8_t)(point.r_d + 2), 0) > 0))
    {
        /* 斜入十字，头向右偏 */
        
        cross = SLANTED_R;
        return 1;
    }
    else if (point.l_d && (point.r_d || point.r_e) &&
             isfinite(cross_k(point.l_d+10,point.l_d+2,1)) && isfinite(cross_k(rref+10,rref+2,0)) &&
             left_line[point.l_d - 3] + CROSS_X(10) <= left_line[point.l_d] &&
             rref <= point.l_d &&
             left_line[lref] + CROSS_X(25) < right_line[rref] &&
             ((!point.l_u || !point.r_u) ||
              left_line[point.l_d] >= left_line[point.l_u] ||
              right_line[point.r_u] >= right_line[point.r_d] ||
              left_line[point.l_u] + CROSS_X(20) >= right_line[point.r_u]) &&
             !((point.r_e && cross_k((uint8_t)(point.r_e + 10), (uint8_t)(point.r_e + 2), 0) < 0) ||
               (!point.r_e && cross_k((uint8_t)(point.r_d + 10), (uint8_t)(point.r_d + 2), 0) < 0) ||
               cross_k((uint8_t)(point.l_d + 10), (uint8_t)(point.l_d + 2), 1) < 0))
    {
        /* 斜入十字，头向左偏 */
        
        cross = SLANTED_L;
        return 1;
    }
    else if (point.l_d && point.r_d && point.l_u && point.r_u &&
             point.l_d >= point.l_u && point.r_d >= point.r_u &&
             left_line[point.l_d] <= left_line[point.l_u] &&
             right_line[point.r_u] <= right_line[point.r_d])
    {
        
        cross = IN_4P;
        return 1;
    }

    return 0;
}
static void cross_update_original(void)
{
    float k, b;
    int denom;



    /* 第一段：子状态迁移 */
    switch (cross)
    {
    case IN_2P:
        if (point.l_d && point.r_d && point.l_u && point.r_u &&
            point.l_d >= point.l_u && point.r_d >= point.r_u &&
            left_line[point.l_d] <= left_line[point.l_u] &&
            right_line[point.r_u] <= right_line[point.r_d])
        {
            cross = IN_4P;
        }
        else if (((!point.l_d || point.l_d > NEAR_LINE - 10) ||
                  (!point.r_d || point.r_d > NEAR_LINE - 10)) &&
                 point.l_u >= 5 && point.r_u >= 5)
        {
            cross = OUT_2P;
        }
        else if (cross_k((int)(point.l_d + 7), (int)(point.l_d + 1), 1) < 0 &&
                 cross_k((int)(point.r_d + 7), (int)(point.r_d + 1), 0) <= 0)
        {
            cross = SLANTED_R;
        }
        else if (cross_k((int)(point.l_d + 7), (int)(point.l_d + 1), 1) >= 0 &&
                 cross_k((int)(point.r_d + 7), (int)(point.r_d + 1), 0) > 0)
        {
            cross = SLANTED_L;
        }
        else if (!point.l_d || !point.r_d ||
                 left_line[point.l_d] + CROSS_X(25) >= right_line[point.r_d])
        {
            cross = CROSS_NONE;
            return;
        }
        break;

    case SLANTED_R:
        if (point.l_d && point.r_d && point.l_u && point.r_u &&
            point.l_d >= point.l_u && point.r_d >= point.r_u &&
            left_line[point.l_d] <= left_line[point.l_u] &&
            right_line[point.r_u] <= right_line[point.r_d] &&
            left_line[point.l_u] + CROSS_X(20) <= right_line[point.r_u])
        {
            cross = IN_4P;
            break;
        }
        else if (point.l_d && point.r_d && abs(point.l_d - point.r_d) <= 20 &&
                 (!point.l_u || !point.r_u) &&
                 left_line[point.l_d] + CROSS_X(25) < right_line[point.r_d] &&
                 cross_k((int)(point.r_d + 7), (int)(point.r_d + 1), 0) > 0)
        {
            cross = IN_2P;
            break;
        }
        else if ((!point.r_d || point.r_d > NEAR_LINE - 10) &&
                 point.l_u >= 5 && point.r_u >= 5)
        {
            cross = OUT_2P;
            break;
        }
        else if (!(point.l_d || point.l_e) || !point.r_d || (point.l_d?point.l_d:point.l_e) >= point.r_d)
        {
            cross = CROSS_NONE;
            return;
        }

        point.l_e = Find_Extrema_Point(NEAR_LINE - 5, FAR_LINE + 5, 1);
        if(!isfinite(cross_k((point.l_e?point.l_e:point.l_d)+10,(point.l_e?point.l_e:point.l_d)+2,1)) || !isfinite(cross_k(point.r_d+10,point.r_d+2,0))) {cross=CROSS_NONE;return;}
        if ((point.l_e && cross_k((int)(point.l_e + 10), (int)(point.l_e + 2), 1) > 0) ||
            (!point.l_e && cross_k((int)(point.l_d + 10), (int)(point.l_d + 2), 1) > 0) ||
            cross_k((int)(point.r_d + 10), (int)(point.r_d + 2), 0) > 0)
        {
            cross = CROSS_NONE;
            return;
        }
        break;

    case SLANTED_L:
        if (point.l_d && point.r_d && point.l_u && point.r_u &&
            point.l_d >= point.l_u && point.r_d >= point.r_u &&
            left_line[point.l_d] <= left_line[point.l_u] &&
            right_line[point.r_u] <= right_line[point.r_d] &&
            left_line[point.l_u] + CROSS_X(20) <= right_line[point.r_u])
        {
            cross = IN_4P;
            break;
        }
        else if (point.l_d && point.r_d && abs(point.l_d - point.r_d) <= 20 &&
                 (!point.l_u || !point.r_u) &&
                 left_line[point.l_d] + CROSS_X(25) < right_line[point.r_d] &&
                 cross_k((int)(point.l_d + 7), (int)(point.l_d + 1), 1) < 0)
        {
            cross = IN_2P;
            break;
        }
        else if (!point.l_d && point.l_u >= 5 && point.r_u >= 5)
        {
            cross = OUT_2P;
            break;
        }
        else if (!point.l_d || !(point.r_d || point.r_e) || point.l_d <= (point.r_d?point.r_d:point.r_e))
        {
            cross = CROSS_NONE;
            return;
        }

        point.r_e = Find_Extrema_Point(NEAR_LINE - 10, FAR_LINE + 5, 0);
        if(!isfinite(cross_k(point.l_d+10,point.l_d+2,1)) || !isfinite(cross_k((point.r_e?point.r_e:point.r_d)+10,(point.r_e?point.r_e:point.r_d)+2,0))) {cross=CROSS_NONE;return;}
        if ((point.r_e && cross_k((int)(point.r_e + 10), (int)(point.r_e + 2), 0) < 0) ||
            (!point.r_e && cross_k((int)(point.r_d + 10), (int)(point.r_d + 2), 0) < 0) ||
            cross_k((int)(point.l_d + 10), (int)(point.l_d + 2), 1) < 0)
        {
            cross = CROSS_NONE;
            return;
        }
        break;

    case IN_4P:
        if ((!point.l_d || !point.r_d ||
             (point.l_u > point.l_d) || (point.r_u > point.r_d)) &&
            point.l_u >= 5 && point.r_u >= 5)
        {
            cross = OUT_2P;
        }
        else if (point.l_d && point.r_d &&
                 ((!point.l_u || !point.r_u) ||
                  left_line[point.l_d] > left_line[point.l_u] ||
                  right_line[point.r_u] > right_line[point.r_d]) &&
                 left_line[point.l_d] + CROSS_X(25) < right_line[point.r_d])
        {
            cross = IN_2P;
        }
        else if (!point.l_u || !point.r_u || !point.l_d || !point.r_d)
        {
            cross = CROSS_NONE;
            return;
        }
        break;

    case OUT_2P:
        /* 当前出口角点仍可见时继续按当前图拟合，不因进入底部10行提前退出。 */
        if (!point.l_u || !point.r_u)
        {
            cross = CROSS_NONE;
            return;
        }
        else if (point.l_d && point.r_d &&
                 point.l_d + 10 <= point.l_u && point.r_d + 10 <= point.r_u &&
                 left_line[point.l_d] + CROSS_X(10) <= right_line[point.r_d] &&
                 left_line[point.l_u] <= left_line[point.l_d] &&
                 right_line[point.r_d] <= right_line[point.r_u] &&
                 abs(point.l_d - point.r_d) <= 20)
        {
            cross = TWO_CROSS;
        }
        break;

    case TWO_CROSS:
        if (!point.l_u || !point.r_u ||
            (point.l_u <= point.l_d || point.r_u <= point.r_d))
        {
            cross = CROSS_NONE;
            return;
        }
        else if (!point.l_d || !point.r_d)
        {
            cross = OUT_2P;
        }
        break;

    default:
        break;
    }

    if((cross==OUT_2P || cross==TWO_CROSS) && abs((int)point.l_u-(int)point.r_u)>12) {cross=CROSS_NONE;return;}
    /* 第二段：按子状态补线 */
    switch (cross)
    {
    case IN_2P:
        cross_fit((int)(point.l_d + 10), (int)(point.l_d + 2),
                           (int)(point.l_d + 1), FAR_LINE, 1);
        cross_fit((int)(point.r_d + 10), (int)(point.r_d + 2),
                           (int)(point.r_d + 1), FAR_LINE, 0);
        break;

    case SLANTED_R:
        if (point.l_e)
        {
            cross_fit((int)(point.l_e + 10), (int)(point.l_e + 2),
                               (int)(point.l_e + 1), FAR_LINE, 1);
        }
        else
        {
            cross_fit((int)(point.l_d + 10), (int)(point.l_d + 2),
                               (int)(point.l_d + 1), FAR_LINE, 1);
        }
        cross_fit((int)(point.r_d + 10), (int)(point.r_d + 2),
                           (int)(point.r_d + 1), FAR_LINE, 0);
        break;

    case SLANTED_L:
        if (point.r_e)
        {
            cross_fit((int)(point.r_e + 10), (int)(point.r_e + 2),
                               (int)(point.r_e + 1), FAR_LINE, 0);
        }
        else
        {
            cross_fit((int)(point.r_d + 10), (int)(point.r_d + 2),
                               (int)(point.r_d + 1), FAR_LINE, 0);
        }
        cross_fit((int)(point.l_d + 10), (int)(point.l_d + 2),
                           (int)(point.l_d + 1), FAR_LINE, 1);
        break;

    case IN_4P:
        denom = (int)point.l_u - (int)point.l_d;
        if (denom != 0)
        {
            k = (float)(left_line[point.l_u] - left_line[point.l_d]) / (float)denom;
            b = (float)left_line[point.l_u] - k * (float)point.l_u;
            cross_extend(k, b, point.l_d, point.l_u, 1);
        }
        denom = (int)point.r_u - (int)point.r_d;
        if (denom != 0)
        {
            k = (float)(right_line[point.r_u] - right_line[point.r_d]) / (float)denom;
            b = (float)right_line[point.r_u] - k * (float)point.r_u;
            cross_extend(k, b, point.r_d, point.r_u, 0);
        }
        break;

    case OUT_2P:
        cross_fit_exit(point.l_u,1);
        cross_fit_exit(point.r_u,0);
        break;

    case TWO_CROSS:
        cross_fit_exit(point.l_u,1);
        cross_fit_exit(point.r_u,0);
        cross_fit((int)(point.l_d + 10), (int)(point.l_d + 2),
                           (int)(point.l_d - 1), FAR_LINE, 1);
        cross_fit((int)(point.r_d + 10), (int)(point.r_d + 2),
                           (int)(point.r_d - 1), FAR_LINE, 0);
        break;

    default:
        break;
    }
}

void cross_repair(void)
{
    cross_current_repaired=0;
    Get_cross_feature(&point.l_d,&point.l_u,&point.r_d,&point.r_u);
    point.l_e=Find_Extrema_Point(NEAR_LINE-10,FAR_LINE+5,1);
    point.r_e=Find_Extrema_Point(NEAR_LINE-10,FAR_LINE+5,0);
    if(cross==CROSS_NONE)cross_detect_original();
    memcpy(cross_target[0],left_line,CAMERA_H);memcpy(cross_target[1],right_line,CAMERA_H);
    memset(cross_changed,0,sizeof(cross_changed));
    if(cross!=CROSS_NONE) {
        cross_update_original();
        /* 连续十字：前一个出口离开后，同帧已有新入口就直接接续，避免空一帧。 */
        if(cross==CROSS_NONE && cross_detect_original())cross_update_original();
    }
    /* 优先使用同帧入口和可见出口；不以历史状态制造缺失出口。 */
    if(cross_outlet_repair()) {cross_current_repaired=1;return;}
    if(cross!=CROSS_NONE) {
        cross_current_repaired=cross_commit();
        if(!cross_current_repaired)cross=CROSS_NONE; /* 无当前支持，不占用十字状态。 */
    }
}

/*==============================================================================
 * 弯道补线
 *
 * 当一侧丢线、外侧边线明显弯曲时：
 *   对外侧边线做二次曲线拟合，再按赛道宽度平移出内侧边线。
 * 这样内侧不会像“直线补线”那样切内角。
 *============================================================================*/

/* 二次曲线最小二乘拟合 y = a*x^2 + b*x + c */
static uint8_t quadratic_fit(uint8_t is_left, float* a, float* b, float* c)
{
    double Sx = 0, Sx2 = 0, Sx3 = 0, Sx4 = 0;
    double Sy = 0, Sxy = 0, Sx2y = 0;
    double D, Da, Db, Dc;
    int n = 0;
    int i;
    uint8_t v;

    for (i = NEAR_LINE; i >= FAR_LINE + 5; i--)
    {
        v = is_left ? left_line[i] : right_line[i];
        if (v != MISS)
        {
            double x = (double)i;
            double y = (double)v;
            Sx += x;
            Sx2 += x * x;
            Sx3 += x * x * x;
            Sx4 += x * x * x * x;
            Sy += y;
            Sxy += x * y;
            Sx2y += x * x * y;
            n++;
        }
    }

    if (n < 6) return 0;

    D = Sx4 * (Sx2 * n - Sx * Sx)
      - Sx3 * (Sx3 * n - Sx * Sx2)
      + Sx2 * (Sx3 * Sx - Sx2 * Sx2);
    if (fabs(D) < 1e-6) return 0;

    Da = Sx2y * (Sx2 * n - Sx * Sx)
       - Sx3 * (Sxy * n - Sy * Sx)
       + Sx2 * (Sxy * Sx - Sy * Sx2);
    Db = Sx4 * (Sxy * n - Sx * Sy)
       - Sx2y * (Sx3 * n - Sx * Sx2)
       + Sx2 * (Sx3 * Sy - Sxy * Sx2);
    Dc = Sx4 * (Sx2 * Sy - Sx * Sxy)
       - Sx3 * (Sx3 * Sy - Sxy * Sx2)
       + Sx2y * (Sx3 * Sx - Sx2 * Sx2);

    *a = (float)(Da / D);
    *b = (float)(Db / D);
    *c = (float)(Dc / D);
    return 1;
}

static void line_lost_check(void)
{
    uint8_t i;

    left_lost_time = 0;
    right_lost_time = 0;
    Left_lost_pos = 0;
    Right_lost_pos = 0;

    if (NEAR_LINE < 8 || true_top_road > NEAR_LINE - 7)
    {
        return;
    }

    for (i = NEAR_LINE - 7; i >= true_top_road; i--)
    {
        if (left_line[i] <= LEFT_SIDE + 10)
        {
            left_lost_time++;
            if (left_lost_time == 1) Left_lost_pos = i;
        }

        if (right_line[i] >= RIGHT_SIDE - 10)
        {
            right_lost_time++;
            if (right_lost_time == 1) Right_lost_pos = i;
        }
    }
}

static void bend_follow(uint8_t left_lost)
{
    float a = 0.0f, b = 0.0f, c = 0.0f;
    uint8_t fit_left = left_lost ? 0 : 1;
    uint8_t width = measure_current_width();
    uint8_t base = MISS;
    int base_row = NEAR_LINE;
    float pred;
    int val;
    int i;
    int found;

    if (width < 30 || width > 150) width = 78;

    if (!quadratic_fit(fit_left, &a, &b, &c))
    {
        /* 点数不够时退化为线性拟合 */
        float k = Caculate_k(NEAR_LINE, FAR_LINE + 5, fit_left);

        found = 0;
        for (i = NEAR_LINE; i >= FAR_LINE + 5; i--)
        {
            uint8_t v = fit_left ? left_line[i] : right_line[i];
            if (v != MISS)
            {
                base = v;
                base_row = i;
                found = 1;
                break;
            }
        }
        if (!found) return;

        a = 0.0f;
        b = k;
        c = (float)base - k * (float)base_row;
    }

    for (i = NEAR_LINE; i >= FAR_LINE; i--)
    {
        /* No extrapolation above the observed connected road. */
        if (i < true_top_road) continue;
        if (left_lost && right_line[i] == MISS) continue;
        if (!left_lost && left_line[i] == MISS) continue;
        pred = a * (float)i * (float)i + b * (float)i + c;

        if (left_lost)
        {
            if (left_line[i] == MISS || left_line[i] <= LEFT_SIDE)
            {
                val = (int)(pred - (float)width);
                if (left_line[i] != MISS && val < left_line[i]) val = left_line[i];
                if (right_line[i] != MISS && val > right_line[i]) val = right_line[i];
                if (val < 0) val = 0;
                if (val >= CAMERA_W) val = CAMERA_W - 1;
                left_line[i] = (uint8_t)val;
            }
        }
        else
        {
            if (right_line[i] == MISS || right_line[i] >= RIGHT_SIDE)
            {
                val = (int)(pred + (float)width);
                if (left_line[i] != MISS && val < left_line[i]) val = left_line[i];
                if (right_line[i] != MISS && val > right_line[i]) val = right_line[i];
                if (val < 0) val = 0;
                if (val >= CAMERA_W) val = CAMERA_W - 1;
                right_line[i] = (uint8_t)val;
            }
        }
    }
}

void bend_repair(void)
{
    if(cross_repair_active()) return;
    float k_left_1, k_left_2, k_right_1, k_right_2;

    line_lost_check();

    k_left_1 = Caculate_k(70, 47, 1);
    k_left_2 = Caculate_k(47, 25, 1);
    k_right_1 = Caculate_k(70, 47, 0);
    k_right_2 = Caculate_k(47, 25, 0);

    /* 左弯：右侧（外侧）持续向右弯，左侧丢线 */
    if (left_lost_time >= 6 &&
        k_right_1 >= BEND_K_DETECT &&
        k_right_2 >= k_right_1 + BEND_K_DELTA)
    {
        bend_follow(1);
    }
    /* 右弯：左侧（外侧）持续向左弯，右侧丢线 */
    else if (right_lost_time >= 6 &&
             k_left_1 <= -BEND_K_DETECT &&
             k_left_2 <= k_left_1 - BEND_K_DELTA)
    {
        bend_follow(0);
    }
}
