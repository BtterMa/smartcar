#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "image.h"

uint8_t image_Buffer_0[CAMERA_H][CAMERA_W];
uint8_t *fullBuffer=&image_Buffer_0[0][0];
#define CHECK(c) do { if(!(c)) {fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#c);return 1;} } while(0)

/* Independent ground geometry: a unit-width straight corridor plus a transverse
 * corridor. A tilted transverse corridor opens the two edges at different rows.
 * The one-sided case is an opening on an island approach, not a full cross. */
static void scene(float offset,float heading,float skew,int opening,int near_open)
{
    int x,y;
    for(y=0;y<CAMERA_H;++y)for(x=0;x<CAMERA_W;++x) {
        float z=y>15?72.0f/(y-15):1000.0f;
        float gx=y>15?(x-93.5f)/(1.6f*(y-15)):1000.0f;
        float center=offset+heading*(z-0.85f);
        float distance=fabsf(gx-center)/sqrtf(1+heading*heading);
        int road=distance<=0.5f;
        int branch=fabsf(z-1.65f-skew*gx)<0.26f;
        if(opening==2 && gx>center)branch=0;
        if(opening==3 && gx<center)branch=0;
        if(opening && branch)road=1;
        if(near_open && z<1.5f)road=1;
        image_Buffer_0[y][x]=road?220:20;
    }
}

static int assess(float offset,float heading,int first,int last,float *mean,float *worst)
{
    int y,count=0;float sum=0;*worst=0;
    for(y=first;y<=last;++y) {
        float z=72.0f/(y-15),expected=93.5f+1.6f*(y-15)*(offset+heading*(z-0.85f));
        float error;
        if(expected<5 || expected>182 || mid_line[y]==MISS)continue;
        if(image_Buffer_0[y][mid_line[y]]!=220)return -1;
        error=fabsf(mid_line[y]-expected);sum+=error;
        if(error>*worst)*worst=error;
        if(y>first && mid_line[y-1]!=MISS && abs((int)mid_line[y]-mid_line[y-1])>4)return -1;
        ++count;
    }
    *mean=count?sum/count:999;return count;
}

int main(void)
{
    uint8_t mirror[CAMERA_H];
    int c,side,y,i;
    for(c=0;c<6;++c)for(side=-1;side<=1;side+=2) {
        float offset=side*(c%2?0.12f:0),heading=side*(c>=2?0.18f:0);
        float skew=side*(c%3==0?0:c%3==1?0.22f:0.40f),mean,worst;
        int count,mirror_bad=0;
        image_reset();scene(offset,heading,skew,1,0);
        for(i=0;i<4;++i)image_main();
        count=assess(offset,heading,40,95,&mean,&worst);
        for(y=40;y<=95;++y) {
            if(side==-1)mirror[y]=mid_line[y];
            else if(mirror[y]!=MISS && mid_line[y]!=MISS && abs(mirror[y]+mid_line[y]-187)>3)++mirror_bad;
        }
        printf("cross %d side %d state %d rows %d mean %.2f max %.2f mirror failures %d\n",
               c,side,image_get_cross_state(),count,mean,worst,mirror_bad);
        CHECK(count>=48 && mean<2.0f && worst<5.0f && !mirror_bad);
        CHECK(image_get_cross_state()>=IMAGE_CROSS_ENTRY);
    }
    for(side=-1;side<=1;side+=2) {
        float mean,worst;int count;
        image_reset();scene(side*0.10f,side*0.15f,side*0.25f,side<0?2:3,0);
        for(i=0;i<4;++i)image_main();
        count=assess(side*0.10f,side*0.15f,40,95,&mean,&worst);
        printf("one-sided opening %d rows %d mean %.2f max %.2f\n",side,count,mean,worst);
        CHECK(count>=40 && mean<2.5f && worst<5.0f);
        CHECK(image_get_cross_state()==IMAGE_CROSS_NORMAL);
    }
    /* Circular island with its outer wall interrupted by an opening. The inner
     * island remains black. Check radial center error and that no output enters it. */
    for(side=-1;side<=1;side+=2) {
        float sum=0,worst=0;int count=0;
        int x;image_reset();
        for(y=0;y<CAMERA_H;++y)for(x=0;x<CAMERA_W;++x) {
            float z=y>15?72.0f/(y-15):1000;
            float gx=y>15?(x-93.5f)/(1.6f*(y-15)):1000;
            float distance=hypotf(gx-side*2.5f,z-0.85f);
            int road=fabsf(distance-2.5f)<=0.5f;
            if(z>1.25f && z<1.65f && side*gx<0 && distance>2.5f)road=1;
            image_Buffer_0[y][x]=road?220:20;
        }
        image_main();
        for(y=45;y<=90;++y) {
            float z=72.0f/(y-15),dz=z-0.85f;
            float gx=side*(2.5f-sqrtf(6.25f-dz*dz));
            float expected=93.5f+1.6f*(y-15)*gx,error;
            if(mid_line[y]==MISS)continue;
            CHECK(image_Buffer_0[y][mid_line[y]]==220);
            error=fabsf(mid_line[y]-expected);sum+=error;if(error>worst)worst=error;++count;
        }
        printf("island opening %d rows %d mean %.2f max %.2f\n",side,count,count?sum/count:999,worst);
        CHECK(count>=35 && sum/count<3 && worst<7);
    }
    /* Enter / inside / leave; then steer the opposite way. Stale entry direction
     * must not override current lane geometry after recovery. */
    image_reset();scene(0,0,0,1,0);
    for(i=0;i<3;++i)image_main();
    CHECK(image_get_cross_state()==IMAGE_CROSS_ENTRY);
    scene(0,0,0,1,1);image_main();
    CHECK(image_get_cross_state()==IMAGE_CROSS_INSIDE);
    for(i=0;i<12;++i) {float mean,worst;int count;
        scene(-0.10f,-0.25f,0,0,0);image_main();
        count=assess(-0.10f,-0.25f,40,95,&mean,&worst);
        CHECK(count>=48 && mean<2.0f && worst<5.0f);
    }
    CHECK(image_get_cross_state()==IMAGE_CROSS_NORMAL);
    puts("Junction geometry, mirror and exit-history tests passed.");return 0;
}
