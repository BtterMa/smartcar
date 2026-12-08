#ifndef IMAGE_EXIT_H
#define IMAGE_EXIT_H

/* 十字内部没有可见入口时，从出口向近端恢复车道。模型来自当前帧
 * 同一对连续边界；连通白区的外缘不是车道边界，不能取其逐行中点。 */
static int exit_track_valid;
static float exit_track_near, exit_track_far, exit_observed_near, exit_observed_far;
static float exit_track_a, exit_track_b;

/* 清空十字出口方向和平滑历史。 */
static void junction_reset_exit(void)
{
    exit_track_valid=0;
    exit_track_near=exit_track_far=exit_observed_near=exit_observed_far=0;
    exit_track_a=exit_track_b=0;
}

/* 从可见出口恢复十字内部的边界与中线。 */
static int junction_from_exit(void)
{
    float best_score=1e6f,best_a=0,best_b=0,best_width=1,best_horizon=ROAD_HORIZON;
    int end,j,window,best_first=-1;
    /* 出口上缘可能已转弯或连到横向道路。比较多个长度的末段，
     * 不能强迫最靠近开口的有效切向包含远端弯头。 */
    for(end=FAR_LINE+11;end<=72;++end)for(j=1;j<=my_road[end].white_num;++j)
    for(window=8;window<=12;window+=2) {
        const image_road_range *run=&my_road[end].connected[j];
        float sy=0,syy=0,sl=0,sr=0,syl=0,syr=0,al,bl,ar,br,a,b,k,normal_width;
        float residual=0,horizon;
        int y,n=0,last_l=run->left,last_r=run->right,first=end;
        int ls[18],rs[18],lo=0,ro=0,visible=0;
        if(last_l<=1 || last_r>=CAMERA_W-2)continue;
        /* 从最靠近开口的窄段反向跟踪同一对边，拒绝跨岛、跳支路。 */
        for(y=end;y>=FAR_LINE+4 && n<window;--y) {
            int q,found=0,l=0,r=0;float distance=1e6f;
            for(q=1;q<=my_road[y].white_num;++q) {
                const image_road_range *v=&my_road[y].connected[q];
                float width=(v->right-v->left)/(ROAD_WIDTH_SCALE*(y-ROAD_HORIZON));
                float d=image_abs((float)(v->left-last_l))+image_abs((float)(v->right-last_r));
                if(v->left<=1 || v->right>=CAMERA_W-2 || width<0.70f || width>1.45f ||
                   image_abs((float)(v->left-last_l))>4 || image_abs((float)(v->right-last_r))>4)continue;
                if(d<distance){distance=d;l=v->left;r=v->right;found=1;}
            }
            if(!found)break;
            ls[n]=l;rs[n]=r;sy+=y;syy+=y*y;sl+=l;sr+=r;syl+=y*l;syr+=y*r;
            ++n;first=y;last_l=l;last_r=r;
        }
        if(n<8)continue;
        al=(n*syl-sy*sl)/(n*syy-sy*sy);bl=(sl-al*sy)/n;
        ar=(n*syr-sy*sr)/(n*syy-sy*sy);br=(sr-ar*sy)/n;
        a=(al+ar)*0.5f;b=(bl+br)*0.5f;
        k=(b+a*ROAD_HORIZON-93.5f)/(ROAD_WIDTH_SCALE*ROAD_WIDTH_DEPTH);
        normal_width=(ar-al)/ROAD_WIDTH_SCALE/(float)sqrt(1+k*k);
        if(image_abs(k)>0.8f || normal_width<0.70f || normal_width>1.30f ||
           a*NEAR_LINE+b<18 || a*NEAR_LINE+b>CAMERA_W-19)continue;
        /* 相机俯仰会改变消失线。由同一对边的交点估计，只允许在
         * 标定值附近小范围变化，避免固定消失线在颠簸帧切断跟踪。 */
        horizon=(bl-br)/(ar-al);
        if(image_abs(horizon-ROAD_HORIZON)>6)continue;
        for(y=0;y<n;++y) {
            float row=(float)(end-y),l=al*row+bl,r=ar*row+br;
            float dl=image_abs(ls[y]-l),dr=image_abs(rs[y]-r);
            residual+=dl*dl+dr*dr;
            if(dl>2.5f || dr>2.5f)break;
        }
        if(y<n || residual/(2*n)>1.1f)continue;
        /* 两边都须在出口根部突然向外展开。普通圆弧只有一侧内墙，
         * 仅靠远处存在一段窄白区和近处全白，不能启动十字恢复。 */
        for(y=end+1;y<=end+16 && y<=NEAR_LINE;++y) {
            float center=a*y+b,l=al*y+bl,r=ar*y+br;
            int q;
            for(q=1;q<=my_road[y].white_num;++q) {
                const image_road_range *v=&my_road[y].connected[q];
                if(center<v->left || center>v->right)continue;
                if(v->left<l-9)++lo;
                if(v->right>r+9)++ro;
                ++visible;break;
            }
        }
        if(lo<3 || ro<3 || visible<10)continue;
        /* 恢复的整个近端通道中心都必须在当前道路内。 */
        for(y=end+1;y<=NEAR_LINE;++y) {
            int x=(int)(a*y+b+0.5f);
            if(!curve_region(x,y))break;
        }
        if(y<=NEAR_LINE)continue;
        {
            /* 同样残差下，短段外推到车前的不确定性更大。以外推方差
             * 评价拟合，避免选中恰好贴合几个像素的短段后放大斜率噪声。 */
            float dy=NEAR_LINE-sy/n;
            float uncertainty=(residual/(2*n)+0.05f)*(1.0f/n+dy*dy/(syy-sy*sy/n));
            float score=residual/(2*n)+uncertainty*0.10f+
                image_abs(horizon-ROAD_HORIZON)*0.01f+image_abs(normal_width-1)*0.3f;
            /* 同等拟合质量优先靠近开口的段，避免远处弯曲端头污染切向。 */
            score-=end*0.03f;
            if(score<best_score) {
                best_score=score;best_a=a;best_b=b;best_first=first;
                best_width=normal_width*(float)sqrt(1+k*k);
                best_horizon=horizon;
            }
        }
    }
    if(best_first<0){junction_reset_exit();return 0;}
    {
        float near=best_a*NEAR_LINE+best_b,far=best_a*50+best_b;
        float a=best_a,b=best_b;
        int y;
        /* 只在同一个已观测出口内抑制像素量化抖动。大幅运动立即跟随；
         * 完全重复的观测不再次积分，暂停不会不断推移中线。 */
        if(exit_track_valid) {
            float innovation=image_abs(near-exit_track_near),df=image_abs(far-exit_track_far);
            if(df>innovation)innovation=df;
            if(innovation<8) {
                float gain=innovation<3?0.40f:0.8f;
                if(image_abs(near-exit_observed_near)+image_abs(far-exit_observed_far)<0.02f) {
                    near=exit_track_near;far=exit_track_far;
                    a=exit_track_a;b=exit_track_b;
                } else {
                    near=exit_track_near+gain*(near-exit_track_near);
                    far=exit_track_far+gain*(far-exit_track_far);
                    a=(near-far)/(NEAR_LINE-50);b=near-a*NEAR_LINE;
                }
            }
        }
        /* 平滑也不能把结果推离当前路面；失败就使用本帧测量。 */
        for(y=best_first;y<=NEAR_LINE;++y)
            if(!curve_region((int)(a*y+b+0.5f),y))break;
        if(y<=NEAR_LINE){a=best_a;b=best_b;near=a*NEAR_LINE+b;far=a*50+b;}
        exit_track_valid=1;exit_track_near=near;exit_track_far=far;
        exit_track_a=a;exit_track_b=b;
        exit_observed_near=best_a*NEAR_LINE+best_b;exit_observed_far=best_a*50+best_b;
        for(y=FAR_LINE;y<=NEAR_LINE;++y) {
            int x,l,r,step;float half;
            mid_line[y]=left_line[y]=right_line[y]=MISS;
            if(y<best_first)continue;
            x=(int)(a*y+b+0.5f);
            half=best_width*ROAD_WIDTH_SCALE*(y-best_horizon)*0.5f;
            l=(int)floorf(a*y+b-half+0.5f);r=(int)floorf(a*y+b+half+0.5f);
            mid_line[y]=(uint8_t)x;
            /* 拟合/取整可让虚拟边落到实测出口外一两个像素；仅向通道
             * 内侧贴合，避免因此把连续补线切成零碎点。出画仍为 MISS。 */
            if(l>=0 && l<CAMERA_W)for(step=0;step<3 && l<x && !curve_region(l,y);++step)++l;
            if(r>=0 && r<CAMERA_W)for(step=0;step<3 && r>x && !curve_region(r,y);++step)--r;
            if(l>=0 && l<CAMERA_W && curve_region(l,y))left_line[y]=(uint8_t)l;
            if(r>=0 && r<CAMERA_W && curve_region(r,y))right_line[y]=(uint8_t)r;
            image_trusted[y]=0;image_wide[y]=1;
        }
        image_cross_fit_valid=1;image_cross_state=IMAGE_CROSS_INSIDE;
        image_cross_gap=image_cross_age=0;
    }
    return 1;
}

#endif
