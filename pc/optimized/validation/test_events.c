#include <stdio.h>
#include <string.h>
#include "image.h"
uint8_t image_Buffer_0[CAMERA_H][CAMERA_W];
uint8_t *fullBuffer=&image_Buffer_0[0][0];
#define CHECK(x) do {if(!(x)){fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x);return 1;}}while(0)
/* 构造透视直道，验证新增事件模块的状态边界。 */
static void road(int stripes)
{
    int y,x;
    memset(image_Buffer_0,20,sizeof(image_Buffer_0));
    for(y=18;y<=99;++y) {
        int width=(int)(1.6f*(y-15));
        if(width<24)width=24;if(width>150)width=150;
        for(x=94-width/2;x<=94+width/2;++x)image_Buffer_0[y][x]=220;
    }
    if(stripes)for(y=62;y<75;++y)for(x=58;x<130;x+=11)
        memset(&image_Buffer_0[y][x],20,5);
}
/* 验证连续确认、计数、防抖、停车锁存和显式恢复。 */
int main(void)
{
    int i;
    image_reset();road(1);
    image_main();CHECK(image_get_zebra_state()==IMAGE_ZEBRA_CANDIDATE);
    image_main();CHECK(image_get_zebra_count()==0);
    image_main();CHECK(image_get_zebra_state()==IMAGE_ZEBRA_CONFIRMED);
    CHECK(image_get_zebra_count()==1);CHECK(!image_should_stop());
    for(i=0;i<20;++i)image_main();CHECK(image_get_zebra_count()==1);
    road(0);for(i=0;i<6;++i)image_main();
    CHECK(image_get_zebra_state()==IMAGE_ZEBRA_NONE);
    road(1);for(i=0;i<3;++i)image_main();CHECK(image_get_zebra_count()==2);
    memset(image_Buffer_0,0,sizeof(image_Buffer_0));
    image_main();CHECK(!image_should_stop());image_main();CHECK(!image_should_stop());
    image_main();CHECK(image_should_stop());CHECK(image_get_stop_reason()==IMAGE_STOP_BLANK);
    fullBuffer=0;image_main();CHECK(image_get_stop_reason()==IMAGE_STOP_BLANK);
    fullBuffer=&image_Buffer_0[0][0];
    CHECK(!image_clear_protection());road(0);
    for(i=0;i<4;++i)image_main();CHECK(image_should_stop());CHECK(!image_clear_protection());
    image_main();CHECK(image_should_stop());CHECK(image_clear_protection());
    fullBuffer=0;image_main();CHECK(image_should_stop());CHECK(image_get_stop_reason()==IMAGE_STOP_NO_INPUT);
    fullBuffer=&image_Buffer_0[0][0];image_reset();CHECK(!image_should_stop());
    memset(image_Buffer_0,0,sizeof(image_Buffer_0));
    for(i=25;i<45;++i)memset(&image_Buffer_0[i][70],220,40);
    for(i=0;i<4;++i){image_main();CHECK(!image_should_stop());}
    image_main();CHECK(image_should_stop());CHECK(image_get_stop_reason()==IMAGE_STOP_LOST_TRACK);
    puts("event state tests passed");return 0;
}
