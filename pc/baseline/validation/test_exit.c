/* Independent ground geometry. No stored entrance, frame IDs or replay data. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "image.h"
uint8_t image_Buffer_0[CAMERA_H][CAMERA_W];
uint8_t *fullBuffer=&image_Buffer_0[0][0];
#define CHECK(c) do {if(!(c)){fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#c);return 1;}}while(0)
static float scene_horizon=15;

/* opening: 1 bilateral cross, 2/3 one-sided branch, 0 ordinary lane.
 * The near field has no entrance edges for bilateral crosses. */
static void scene(float offset,float heading,float skew,float width,int opening,int noise)
{
    int x,y;
    for(y=0;y<CAMERA_H;++y)for(x=0;x<CAMERA_W;++x) {
        float z=y>scene_horizon?72.0f/(y-scene_horizon):1000;
        float gx=y>scene_horizon?(x-93.5f)/(1.6f*(y-scene_horizon)):1000;
        float center=offset+heading*(z-.85f);
        float distance=fabsf(gx-center)/sqrtf(1+heading*heading);
        int lane=distance<=width*.5f;
        int branch=z<1.6f+skew*gx;
        if(opening==2 && gx>center)branch=0;
        if(opening==3 && gx<center)branch=0;
        if(opening && branch)lane=1;
        /* Vary grayscale, not the reference geometry. */
        image_Buffer_0[y][x]=(uint8_t)((lane?220:20)+(noise?((x*7+y*3+noise)%11)-5:0));
    }
}

static int assess(float offset,float heading,float width,float *max_error)
{
    int y;float sum=0;*max_error=0;
    for(y=60;y<=95;++y) {
        float z=72.0f/(y-scene_horizon);
        float center=93.5f+1.6f*(y-scene_horizon)*(offset+heading*(z-.85f));
        float half=.8f*(y-scene_horizon)*width*sqrtf(1+heading*heading);
        float error;
        if(mid_line[y]==MISS)return 0;
        error=fabsf(mid_line[y]-center);sum+=error;
        if(error>*max_error)*max_error=error;
        if(center-half>=2 && center+half<=185) {
            if(left_line[y]==MISS || right_line[y]==MISS)return 0;
            if(fabsf(left_line[y]-(center-half))>6 || fabsf(right_line[y]-(center+half))>6)return 0;
            /* At the measured narrow exit, an edge may snap inward <=3 pixels. */
            if(abs(left_line[y]+right_line[y]-2*mid_line[y])>4)return 0;
        }
    }
    return sum/36<2.5f && *max_error<5;
}

int main(void)
{
    int o,h,s,w,p,i,cases=0;float worst=0;
    uint8_t saved[CAMERA_H],left[CAMERA_H],right[CAMERA_H];
    for(p=-1;p<=1;++p)for(o=-1;o<=1;++o)for(h=-1;h<=1;++h)for(s=-1;s<=1;++s)for(w=-1;w<=1;++w) {
        float error,offset=o*.18f,heading=h*.25f,width=1+w*.1f;
        scene_horizon=15+p*4.0f;
        image_reset();scene(offset,heading,s*.25f,width,1,0);image_main();
        CHECK(image_get_cross_state()==IMAGE_CROSS_INSIDE);
        if(!assess(offset,heading,width,&error)) {
            fprintf(stderr,"geometry horizon %.1f offset %.2f heading %.2f skew %.2f width %.2f max %.3f near %u L%u R%u\n",scene_horizon,offset,heading,s*.25f,width,error,mid_line[95],left_line[95],right_line[95]);
            return 1;
        }
        if(error>worst)worst=error;
        memcpy(saved,mid_line,sizeof saved);memcpy(left,left_line,sizeof left);memcpy(right,right_line,sizeof right);
        for(i=0;i<60;++i) {
            image_main();
            CHECK(!memcmp(saved,mid_line,sizeof saved));
            if(memcmp(left,left_line,sizeof left) || memcmp(right,right_line,sizeof right)) {
                int yy;fprintf(stderr,"hold case %d %d %d %d repeat %d state %d\n",o,h,s,w,i,image_get_cross_state());
                for(yy=FAR_LINE;yy<=NEAR_LINE;++yy)if(left[yy]!=left_line[yy] || right[yy]!=right_line[yy])
                    fprintf(stderr,"row%d L%u->%u R%u->%u\n",yy,left[yy],left_line[yy],right[yy],right_line[yy]);
                return 1;
            }
        }
        for(i=1;i<=5;++i) {
            scene(offset,heading,s*.25f,width,1,i);image_main();
            CHECK(assess(offset,heading,width,&error));
        }
        ++cases;
    }
    scene_horizon=15;
    /* Follow actual lateral motion rather than freezing the old center. */
    image_reset();
    for(i=0;i<30;++i) {
        float error,offset=-.2f+i*.014f,heading=.12f;
        scene(offset,heading,.2f,1,1,i);image_main();
        CHECK(image_get_cross_state()==IMAGE_CROSS_INSIDE);
        CHECK(assess(offset,heading,1,&error));
    }
    /* A reset must remove previous recovered direction. */
    scene(-.18f,-.25f,0,1,1,0);image_reset();image_main();memcpy(saved,mid_line,sizeof saved);
    scene(.18f,.25f,0,1,1,0);image_main();
    scene(-.18f,-.25f,0,1,1,0);image_reset();image_main();
    CHECK(!memcmp(saved,mid_line,sizeof saved));
    /* After established recovery, loss of road evidence must clear it. */
    memset(image_Buffer_0,220,sizeof image_Buffer_0);image_main();
    CHECK(image_get_cross_state()==IMAGE_CROSS_NORMAL);
    for(i=FAR_LINE;i<=NEAR_LINE;++i)CHECK(mid_line[i]==MISS);
    for(o=0;o<=3;++o)if(o!=1) {
        scene(0,0,0,1,o,0);image_reset();image_main();
        CHECK(image_get_cross_state()==IMAGE_CROSS_NORMAL);
    }
    printf("Cold-start cross: %d geometry cases, worst center %.3f px; holds, noise, motion, reset and negatives passed.\n",cases,worst);
    return 0;
}
