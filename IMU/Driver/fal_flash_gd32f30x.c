#include <string.h>
#include "fal.h"
#include "gd32f30x.h"

#define PAGE_SIZE     2048

static int init(void)
{
    return 1;
}

static int read(long offset, uint8_t *buf, size_t size)
{
    size_t i;
    uint32_t addr = gd32_onchip_flash.addr + offset;

    for (i = 0; i < size; i++, addr++, buf++) {
        *buf = *(uint8_t *)addr;
    }
    return size;
}

static int write(long offset, const uint8_t *buf, size_t size)
{
    size_t i;
    uint32_t addr = gd32_onchip_flash.addr + offset;
    uint32_t write_data, read_data;

    fmc_unlock();
    for (i = 0; i < size; i += 4, buf += 4, addr += 4) {
        memcpy(&write_data, buf, 4);
        fmc_word_program(addr, write_data);
        read_data = *(uint32_t *)addr;
        if (read_data != write_data) {
            fmc_lock();
            return -1;
        }
    }
    fmc_lock();

    return size;
}

static int erase(long offset, size_t size)
{
    uint32_t addr = gd32_onchip_flash.addr + offset;
    size_t erase_pages, i;

    erase_pages = size / PAGE_SIZE;
    if (size % PAGE_SIZE != 0) {
        erase_pages++;
    }

    fmc_unlock();
    for (i = 0; i < erase_pages; i++) {
        fmc_page_erase(addr + (PAGE_SIZE * i));
    }
    fmc_lock();

    return size;
}

const struct fal_flash_dev gd32_onchip_flash = {
    .name       = "gd32_onchip",
    .addr       = 0x08000000,
    .len        = 128 * 1024,
    .blk_size   = 2 * 1024,
    .ops        = {init, read, write, erase},
    .write_gran = 32,
};
