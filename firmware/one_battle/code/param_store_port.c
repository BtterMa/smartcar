/* User DFLASH sectors 0..11; only runtime-verified empty/owned sectors are written.
 * No shared scratch buffer; no reads/writes of program Flash or UCB. */
#include "zf_common_headfile.h"
#include "param_store.h"
#include "ImageMain.h"
extern uint8 mt9v03x_dma_init_flag,mt9v03x_dma_int_num;
typedef char ParamFlashLayout[(EEPROM_PAGE_LENGTH==PARAM_SECTOR_WORDS&&FLASH_DATA_SIZE==8U&&
    PARAM_FLASH_SECTORS==EEPROM_PAGE_NUM)?1:-1];
/* SDK uint32 may be unsigned long while stdint uint32_t is unsigned int.
 * Copy values into the SDK's exact pointer type instead of aliasing/casting. */
static uint32 write_buffer[PARAM_RECORD_WORDS];
static int read_word(unsigned slot,unsigned word,uint32_t *low,uint32_t *high)
{
    volatile const uint32_t *p;
    if(slot>=PARAM_FLASH_SECTORS||word>=PARAM_SECTOR_WORDS)return 0;
    p=(volatile const uint32_t *)(EEPROM_BASE_ADDR+slot*EEPROM_PAGE_SIZE+word*FLASH_DATA_SIZE);
    *low=p[0];*high=p[1];return 1;
}
static int erase(unsigned slot)
{if(slot>=PARAM_FLASH_SECTORS)return 0;flash_erase_page(0,slot);return 1;}
static int write_words(unsigned slot,const uint32_t *w,unsigned count)
{
    unsigned i;
    if(slot>=PARAM_FLASH_SECTORS||count!=PARAM_RECORD_WORDS)return 0;
    for(i=0;i<count;++i)write_buffer[i]=(uint32)w[i];
    flash_write_page(0,slot,write_buffer,(uint16)count);return 1;
}
const ParamFlashIO *param_flash_port(void)
{static const ParamFlashIO io={read_word,erase,write_words};return &io;}
static void reset_capture(void)
{
    dma_disable(MT9V03X_DMA_CH);
    IfxDma_resetChannel(&MODULE_DMA,MT9V03X_DMA_CH);
    clear_dma_flag(MT9V03X_DMA_CH);
    IfxDma_clearChannelTransactionRequestLost(&MODULE_DMA,MT9V03X_DMA_CH);
    IfxSrc_clearRequest(IfxDma_getSrcPointer(&MODULE_DMA,MT9V03X_DMA_CH));
    mt9v03x_finish_flag=0;mt9v03x_dma_int_num=0;mt9v03x_dma_init_flag=1;
    image_frame_ready=0;
}
/* Both called with CPU0 IRQs disabled and motor outputs already zero.
 * Reinitialization waits for the next VSYNC, not a middle-of-frame restart. */
void param_flash_pause(void){image_frame_hold=1;reset_capture();}
void param_flash_resume(void){reset_capture();image_frame_hold=0;}
