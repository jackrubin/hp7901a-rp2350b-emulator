// sd_storage.c
// Gemini - 12/30/26

#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "ff.h"
#include "sd_card.h"
#include "hw_config.h"

#define NUM_CYLINDERS       203
#define NUM_HEADS           2
#define SECTORS_PER_TRACK   24
#define WORDS_PER_SECTOR    128
#define BYTES_PER_CYLINDER  (NUM_HEADS * SECTORS_PER_TRACK * WORDS_PER_SECTOR * 2)

static FATFS fs;
static FIL   disc_file;
static bool  image_mounted = false;

// Waveshare Core2350B (Rev D) microSD Pinout:
// CLK = GPIO34 (Pad 53), CMD = GPIO35 (Pad 56), D0 = GPIO36 (Pad 55)
// D1  = GPIO33 (Pad 54), D2  = GPIO38 (Pad 57), D3 = GPIO40 (Pad 60), CD = GPIO39 (Pad 59)
// Note: Configured for 1-bit SDIO (CMD, D0, CLK) because D1 is on GPIO33 to avoid the Core2350B LED on GPIO37.
static sd_sdio_if_t sdio_if = {
    .CMD_gpio  = 35,
    .D0_gpio   = 36,
    .CLK_gpio  = 34,
    .baud_rate = 25 * 1000 * 1000
};

static sd_card_t sd_card = {
    .type               = SD_IF_SDIO,
    .sdio_if_p          = &sdio_if,
    .use_card_detect    = true,
    .card_detect_gpio   = 39,
    .card_detected_true = 0
};

size_t sd_get_num(void) { return 1; }
sd_card_t *sd_get_by_num(size_t num) { return (num == 0) ? &sd_card : NULL; }

bool sd_storage_mount_image(const char *filename) {
    FRESULT fr = f_mount(&fs, "", 1);
    if (fr != FR_OK) return false;
    fr = f_open(&disc_file, filename, FA_READ | FA_WRITE);
    if (fr != FR_OK) return false;
    image_mounted = true;
    return true;
}

bool sd_storage_read_cylinder(uint8_t cyl, uint16_t cache[NUM_HEADS][SECTORS_PER_TRACK][WORDS_PER_SECTOR]) {
    if (!image_mounted || cyl >= NUM_CYLINDERS) return false;
    if (f_lseek(&disc_file, (FSIZE_t)cyl * BYTES_PER_CYLINDER) != FR_OK) return false;
    UINT bytes_read = 0;
    return (f_read(&disc_file, cache, BYTES_PER_CYLINDER, &bytes_read) == FR_OK && bytes_read == BYTES_PER_CYLINDER);
}

bool sd_storage_write_cylinder(uint8_t cyl, const uint16_t cache[NUM_HEADS][SECTORS_PER_TRACK][WORDS_PER_SECTOR]) {
    if (!image_mounted || cyl >= NUM_CYLINDERS) return false;
    if (f_lseek(&disc_file, (FSIZE_t)cyl * BYTES_PER_CYLINDER) != FR_OK) return false;
    UINT bytes_written = 0;
    if (f_write(&disc_file, cache, BYTES_PER_CYLINDER, &bytes_written) != FR_OK || bytes_written != BYTES_PER_CYLINDER) return false;
    return (f_sync(&disc_file) == FR_OK);
}
