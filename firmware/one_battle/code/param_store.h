#ifndef CODE_PARAM_STORE_H_
#define CODE_PARAM_STORE_H_
#include <stdint.h>
#define PARAM_VALUE_COUNT 23U
#define PARAM_RECORD_WORDS 32U
#define PARAM_SECTOR_WORDS 1024U
#define PARAM_FIRST_SECTOR 5U /* Preference only; never assumed empty. */
#define PARAM_FLASH_SECTORS 12U
typedef struct {uint32_t w[PARAM_VALUE_COUNT];} ParamValues;
typedef enum {PARAM_OK,PARAM_EMPTY,PARAM_LEGACY,PARAM_RESERVED,PARAM_IO,PARAM_INVALID,PARAM_BUSY} ParamResult;
typedef struct {
    int (*read)(unsigned slot,unsigned word,uint32_t *low,uint32_t *high);
    int (*erase)(unsigned slot);
    int (*write)(unsigned slot,const uint32_t *words,unsigned count);
} ParamFlashIO;
ParamResult param_store_read(const ParamFlashIO *io,ParamValues *values);
ParamResult param_store_write(const ParamFlashIO *io,const ParamValues *values);
const ParamFlashIO *param_flash_port(void);
void param_flash_pause(void);
void param_flash_resume(void);
void param_boot_load(void);
ParamResult param_save_current(void);
const char *param_store_message(void);
/* First resumed DMA completion is dropped, never published for steering. */
extern volatile uint8_t param_discard_frame;
uint8_t param_capture_accept(void);
#endif
