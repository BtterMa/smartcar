#ifndef IMAGE_JUNCTION_H
#define IMAGE_JUNCTION_H

#include "image_exit.h"

/* 参考八邻域的“有序方向转折 -> 有效段最小二乘 -> 补边”流程。
 * 在近似地面坐标拟合，左右分开处理，因此斜十字不要求同一行丢边。
 * 不复制参考程序中 uint8 下溢和 i+7 越界的索引方式。 */
static void junction_repair_edge(int side)
{
    curve_edge *edge = &curve_edges[side];
    int i, cut = -1, anchor, first, row;
    float k, b, end_z, end_x, end_k, sx=0, sz=0, szz=0, szx=0;
    int n=0, recovered=0;
    curve_repaired[side]=0; curve_open_row[side]=-1;
    /* 两侧短弦的夹角和方向：只找突然向外的凹角，普通弯道不截断。 */
    for (i=2; i+2<edge->count; ++i) {
        int a=i-1, c=i+1;
        float ax,az,bx,bz,al,bl,turn;
        if (edge->p[i].s<0.18f) continue;
        while(a>0 && edge->p[i].s-edge->p[a].s<0.22f) --a;
        while(c+1<edge->count && edge->p[c].s-edge->p[i].s<0.22f) ++c;
        if(edge->p[i].s-edge->p[a].s<0.16f || edge->p[c].s-edge->p[i].s<0.16f) continue;
        ax=edge->p[i].x-edge->p[a].x; az=edge->p[i].z-edge->p[a].z;
        bx=edge->p[c].x-edge->p[i].x; bz=edge->p[c].z-edge->p[i].z;
        al=(float)sqrt(ax*ax+az*az); bl=(float)sqrt(bx*bx+bz*bz);
        if(al<0.01f || bl<0.01f || az/al<0.55f) continue;
        turn=(az*bx-ax*bz)/(al*bl);
        if ((side ? turn : -turn)>0.65f && (ax*bx+az*bz)/(al*bl)<0.76f) {
            /* 真正开口的转向集中在角点；紧圆弧在长窗口也会转过很大
             * 角度，但短窗口仍连续，不能因此截掉整段内圆并改成直线。 */
            int u=i-1,v=i+1;
            float ux,uz,vx,vz,ul,vl,local;
            while(u>0 && edge->p[i].s-edge->p[u].s<0.08f)--u;
            while(v+1<edge->count && edge->p[v].s-edge->p[i].s<0.08f)++v;
            ux=edge->p[i].x-edge->p[u].x;uz=edge->p[i].z-edge->p[u].z;
            vx=edge->p[v].x-edge->p[i].x;vz=edge->p[v].z-edge->p[i].z;
            ul=(float)sqrt(ux*ux+uz*uz);vl=(float)sqrt(vx*vx+vz*vz);
            if(ul<0.04f || vl<0.04f)continue;
            local=(uz*vx-ux*vz)/(ul*vl);
            if((side?local:-local)>0.45f && image_abs(local)>image_abs(turn)*0.75f){cut=i;break;}
        }
    }
    if(cut<0) return;
    /* 开口的观测和能否拟合虚拟边是两件事：近处角点前的样本可能
     * 不够拟合，但十字仍可由自身的入口、出口和双侧开口确认。 */
    curve_open_row[side]=(int)(ROAD_HORIZON+ROAD_WIDTH_DEPTH/edge->p[cut].z+0.5f);
    anchor=cut;
    while(anchor>0 && edge->p[cut].s-edge->p[anchor].s<0.16f) --anchor;
    first=anchor;
    while(first>0 && edge->p[anchor].s-edge->p[first].s<0.45f) --first;
    for(i=first;i<=anchor;++i) {
        float x=edge->p[i].x,z=edge->p[i].z;
        sx+=x;sz+=z;szz+=z*z;szx+=z*x;++n;
    }
    if(n<6 || n*szz-sz*sz<0.0001f) return;
    k=(n*szx-sz*sx)/(n*szz-sz*sz); b=(sx-k*sz)/n;
    if(image_abs(k)>1.5f) return;
    {
        const curve_point start=edge->p[anchor];
        int corner_y=(int)(ROAD_HORIZON+ROAD_WIDTH_DEPTH/edge->p[cut].z+0.5f);
        float best_x[CAMERA_H],best_z[CAMERA_H];
        int count=0;
        end_z=start.z+2.0f; end_x=k*end_z+b; end_k=k;
        for(row=corner_y-5;row>=FAR_LINE+3;--row) {
            float z=ROAD_WIDTH_DEPTH/(row-ROAD_HORIZON),expected=k*z+b,best=1000;
            int j, found=0;
            float selected=0;
            if(z-start.z>3.0f) break;
            for(j=1;j<=my_road[row].white_num;++j) {
                const image_road_range *r=&my_road[row].connected[j];
                int pixel=side?r->right:r->left;
                float x=(pixel-93.5f)/(ROAD_WIDTH_SCALE*(row-ROAD_HORIZON));
                float distance=image_abs(x-expected);
                if(pixel<=1 || pixel>=CAMERA_W-2 || r->width<image_expected_width(row)*0.55f ||
                   r->width>image_expected_width(row)*1.65f || distance>0.32f) continue;
                if(distance<best){best=distance;selected=x;found=1;}
            }
            if(!found){count=0;continue;}
            if(count && image_abs(selected-best_x[count-1])>0.20f){count=0;}
            best_x[count]=selected;best_z[count]=z;++count;
            if(count>=6) {
                float dz=best_z[count-1]-best_z[0];
                float slope=dz>0.01f?(best_x[count-1]-best_x[0])/dz:k;
                if(image_abs(slope-k)<0.45f) {
                    recovered=1;end_z=best_z[count-1];end_x=best_x[count-1];end_k=slope;break;
                }
                count=0;
            }
        }
        /* 没有出口支持时仅限距延长入口切向；中线仍逐段验证白色路面。 */
        edge->count=anchor+1;
        for(i=1;edge->count<CURVE_POINTS;++i) {
            float z=start.z+i*0.025f, x;
            curve_point *p,*prev;
            if(z>end_z) break;
            if(recovered) {
                float length=end_z-start.z,t=(z-start.z)/length,t2=t*t,t3=t2*t;
                x=(2*t3-3*t2+1)*start.x+(t3-2*t2+t)*k*length+
                  (-2*t3+3*t2)*end_x+(t3-t2)*end_k*length;
            } else x=start.x+k*(z-start.z);
            p=&edge->p[edge->count];prev=p-1;p->x=x;p->z=z;
            p->s=prev->s+(float)sqrt((x-prev->x)*(x-prev->x)+(z-prev->z)*(z-prev->z));
            ++edge->count;
        }
        curve_repaired[side]=1;curve_open_row[side]=corner_y;
    }
}

/* 十字直行：从真实近端入口寻找同方向的远端出口。两侧开口各自累积，
 * 允许斜十字的左右断点不在同一行；没有出口和白路面支持就不补十字。
 * 状态只决定历史的有效期，不以旧状态压制当前帧的真实弯道。 */
static void image_update_cross(void)
{
    uint8_t exit_centers[CAMERA_H];
    int row,j,near_last=image_seed_row,near_first,entry=-1,exit_first=-1,exit_last=-1;
    int group_first=-1,group_count=0,left_open=0,right_open=0,total=0,supported=0;
    int evidence=0,recovered=0,inside_opening=0;
    float a=0,b=93.5f,ea=0,eb=93.5f;
    image_cross_fit_valid=0;
    ++image_cross_age;
    for(row=0;row<CAMERA_H;++row)exit_centers[row]=MISS;
    while(near_last>=87 && !image_trusted[near_last])--near_last;
    near_first=near_last;
    while(near_first>=65 && image_trusted[near_first]) --near_first;
    ++near_first;
    if(near_last>=87 && near_first<=near_last-9) {
        int fit_first=near_first>near_last-18?near_first:near_last-18;
        if(image_short_fit(fit_first,near_last,&a,&b) && image_abs(a)<1.5f) {
            image_entry_a=a;image_entry_b=b;image_entry_valid=1;image_cross_age=0;
            entry=near_first+3;recovered=near_first<=80;
        }
    }
    if(entry<0 && junction_from_exit())return;
    if(entry>=0)junction_reset_exit();
    if(entry<0 && image_entry_valid && image_cross_age<=10 &&
       image_cross_state>=IMAGE_CROSS_ENTRY) {
        entry=NEAR_LINE;a=image_entry_a;b=image_entry_b;
    }
    /* 已由双角点确认的十字，驶入后角点会移出近端画面。此时仅在
     * 入口确实不可见、证据短暂连续时允许沿用开口拓扑；仍需重新验证
     * 当前出口、双侧扩宽和整段白路面，不能仅凭旧状态压制普通弯道。 */
    inside_opening=image_cross_state>=IMAGE_CROSS_ENTRY &&
                   (near_last<87 || near_first>near_last-9) &&
                   image_entry_valid && image_cross_age<=10 && image_cross_gap<=3;
    /* 普通帧须有当前双侧凹角，白区变宽和远处另一段赛道不构成十字。 */
    if(entry>=0 && ((curve_open_row[0]>=0 && curve_open_row[1]>=0) || inside_opening)) {
        int limit=entry-8;
        for(row=FAR_LINE+4;row<=limit;++row) {
            float prediction=a*row+b,best=1e6f;
            int center=-1;
            for(j=1;j<=my_road[row].white_num;++j) {
                const image_road_range *r=&my_road[row].connected[j];
                float c=(r->left+r->right)*0.5f,w=image_expected_width(row),d=image_abs(c-prediction);
                if(r->left<=1 || r->right>=CAMERA_W-2 || r->width<w*0.55f ||
                   r->width>w*1.45f || d>18.0f) continue;
                if(d<best){best=d;center=(int)(c+0.5f);}
            }
            if(center<0 || (group_count && image_abs((float)center-exit_centers[row-1])>4.0f)) {
                group_count=0;group_first=-1;
            }
            if(center<0)continue;
            if(!group_count)group_first=row;
            exit_centers[row]=(uint8_t)center;++group_count;
            if(group_count>=4) {
                float sy=0,sx=0,syy=0,syx=0,xa,xb;
                int y,n=group_count<6?group_count:6,lo=0,ro=0,support=0,ntotal=0;
                for(y=row-n+1;y<=row;++y) {
                    sy+=y;sx+=exit_centers[y];syy+=y*y;syx+=y*exit_centers[y];
                }
                xa=(n*syx-sy*sx)/(n*syy-sy*sy);xb=(sx-xa*sy)/n;
                if(image_abs(xa-a)>0.65f)continue;
                for(y=row+1;y<entry;++y) {
                    float x=a*y+b,half=image_expected_width(y)*0.5f;
                    int ix=(int)(x+0.5f);
                    ++ntotal;
                    if(ix<0 || ix>=CAMERA_W)continue;
                    if(binary_image[y][ix]==white)++support;
                    for(j=1;j<=my_road[y].white_num;++j) {
                        const image_road_range *r=&my_road[y].connected[j];
                        if(x<r->left || x>r->right)continue;
                        if(r->left<x-half-7.0f)++lo;
                        if(r->right>x+half+7.0f)++ro;
                    }
                }
                if(lo>=3 && ro>=3 && ntotal>=6 && support*10>=ntotal*9) {
                    exit_first=group_first;exit_last=row;ea=xa;eb=xb;
                    left_open=lo;right_open=ro;total=ntotal;supported=support;
                }
            }
        }
    }
    evidence=exit_last>=0 && left_open>=3 && right_open>=3 && total>=6 && supported*10>=total*9;
    /* 静止回放也可保持已证实的出口；失去当前出口支持仍会超时退出。 */
    if(evidence && inside_opening)image_cross_age=0;
    if(image_cross_state<=IMAGE_CROSS_CANDIDATE) {
        if(evidence) {
            image_cross_state=IMAGE_CROSS_CANDIDATE;
            if(++image_cross_votes>=3){image_cross_state=IMAGE_CROSS_ENTRY;image_cross_gap=0;}
        } else {image_cross_state=IMAGE_CROSS_NORMAL;image_cross_votes=0;}
    } else {
        if(evidence)image_cross_gap=0;else ++image_cross_gap;
        if(image_cross_state==IMAGE_CROSS_ENTRY && (near_last<87 || near_first>90))image_cross_state=IMAGE_CROSS_INSIDE;
        if(image_cross_state==IMAGE_CROSS_INSIDE && recovered){image_cross_state=IMAGE_CROSS_EXIT;image_exit_votes=0;}
        if(image_cross_state==IMAGE_CROSS_EXIT) {
            if(recovered)++image_exit_votes;else image_exit_votes=0;
            if(image_exit_votes>=3){image_cross_state=IMAGE_CROSS_NORMAL;image_cross_votes=0;}
        }
        if(image_cross_gap>10){image_cross_state=IMAGE_CROSS_NORMAL;image_cross_votes=0;}
    }
    if(image_cross_age>10 && image_cross_state==IMAGE_CROSS_NORMAL)image_entry_valid=0;
    if(evidence) {
        uint8_t repaired[CAMERA_H];
        float length=(float)(entry-exit_last),x0=a*entry+b,x1=ea*exit_last+eb;
        int valid=1;
        /* 原子提交：不能只画出合法的零碎行而保留旧中线的错误折返。 */
        for(row=entry;row>=exit_last;--row) {
            float t=(entry-row)/length,t2=t*t,t3=t2*t;
            float x=(2*t3-3*t2+1)*x0+(t3-2*t2+t)*(-a*length)+
                    (-2*t3+3*t2)*x1+(t3-t2)*(-ea*length);
            int ix=(int)(x+0.5f);
            if(ix<0 || ix>=CAMERA_W || !curve_region(ix,row)) {valid=0;break;}
            repaired[row]=(uint8_t)ix;
        }
        if(valid) {
            int gap=entry-exit_last;
            for(row=entry;row>=exit_first;--row) {
                float half=image_expected_width(row)*0.5f;
                int l,r;
                mid_line[row]=row>=exit_last?repaired[row]:exit_centers[row];
                l=(int)(mid_line[row]-half+0.5f);r=(int)(mid_line[row]+half+0.5f);
                left_line[row]=l>=0?(uint8_t)l:MISS;
                right_line[row]=r<CAMERA_W?(uint8_t)r:MISS;
                image_trusted[row]=0;image_wide[row]=1;
            }
            /* 对端以外不复接旧轮廓：远处环岛、横支路不属于本次补线。 */
            for(row=exit_first-1;row>=FAR_LINE;--row)mid_line[row]=left_line[row]=right_line[row]=MISS;
            image_cross_fit_valid=gap>=6;
        }
    }
}

#endif
