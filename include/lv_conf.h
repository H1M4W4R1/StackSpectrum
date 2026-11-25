#pragma once
#define LV_CONF_H

#define LV_COLOR_DEPTH 16
#ifndef __ASSEMBLER__
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
void* analyzer_lvgl_alloc(size_t bytes);
#ifdef __cplusplus
}
#endif
#endif
#define LV_MEM_SIZE (256U * 1024U)
#define LV_MEM_POOL_ALLOC analyzer_lvgl_alloc
#define LV_FONT_MONTSERRAT_16 1
#define LV_FONT_MONTSERRAT_20 1
#define LV_FONT_MONTSERRAT_24 1
#define LV_FONT_MONTSERRAT_36 1
#define LV_FONT_MONTSERRAT_48 1
#define LV_FONT_DEFAULT &lv_font_montserrat_16
