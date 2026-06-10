#ifndef _FAL_CFG_H_
#define _FAL_CFG_H_

#include "gd32f30x.h"

extern const struct fal_flash_dev gd32_onchip_flash;

#define FAL_FLASH_DEV_TABLE                          \
{                                                    \
    &gd32_onchip_flash,                              \
}

#define FAL_PART_HAS_TABLE_CFG
#define FAL_PART_TABLE                                                                  \
{                                                                                       \
    {FAL_PART_MAGIC_WORD, "kvdb", "gd32_onchip", 0x0001E000, 8 * 1024, 0},             \
}

#define FAL_PRINTF(...) 

#endif /* _FAL_CFG_H_ */
