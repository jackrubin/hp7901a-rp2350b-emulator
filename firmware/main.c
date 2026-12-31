// ============================================================================
// main.c - RP2350B Dual-Core Firmware for HP 7901A / 13210A Disc Emulator
// Hardware: 7901_Emulator_RevD (Waveshare Core2350B)
// Gemini - 12/30/26
// ============================================================================

#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hp7901a.pio.h"

#define NUM_CYLINDERS       203
#define NUM_HEADS           2
#define SECTORS_PER_TRACK   24
#define WORDS_PER_SECTOR    128
#define FRAME_WORDS_32BIT   82

// HP Control Inputs (from U2 & U3 74LVC4245A)
#define GPIO_CYL_BASE       0   // GPIO0..7
#define GPIO_HEAD_SEL       8   // Core2350B Pad 9
#define GPIO_UNIT_SEL1      10  // Core2350B Pad 11
#define GPIO_UNIT_SEL0      11  // Core2350B Pad 12
#define GPIO_RTZ            12  // Core2350B Pad 13
#define GPIO_SEEK_STB       13  // Core2350B Pad 14
#define GPIO_WRITE_GATE     14  // Core2350B Pad 15
#define GPIO_READ_GATE      16  // Core2350B Pad 16

// HP Status Outputs (to Q1..Q8 2N7002 inverters)
#define GPIO_ON_CYL         17  // Core2350B Pad 35
#define GPIO_DRV_READY      18  // Core2350B Pad 36
#define GPIO_WRITE_PROT     19  // Core2350B Pad 37
#define GPIO_UNIT_SEL_ACK   20  // Core2350B Pad 38
#define GPIO_INDEX_PLS      21  // Core2350B Pad 39 (PIO0 OUT bit 0)
#define GPIO_SECTOR_PLS     22  // Core2350B Pad 40 (PIO0 OUT bit 1)
#define GPIO_FILE_UNSAFE    23  // Core2350B Pad 41
#define GPIO_SEEK_INC       24  // Core2350B Pad 42

// RS-485 High-Speed Data & Clock (U4..U7 SP3485EN)
#define GPIO_WR_CLK         25  // Core2350B Pad 43 (U5 RX)
#define GPIO_WR_DATA        26  // Core2350B Pad 44 (U4 RX)
#define GPIO_RD_CLK         27  // Core2350B Pad 45 (U7 TX)
#define GPIO_RD_DATA        28  // Core2350B Pad 46 (U6 TX)

extern bool sd_storage_mount_image(const char *filename);
extern bool sd_storage_read_cylinder(uint8_t cyl, uint16_t cache[NUM_HEADS][SECTORS_PER_TRACK][WORDS_PER_SECTOR]);
extern bool sd_storage_write_cylinder(uint8_t cyl, const uint16_t cache[NUM_HEADS][SECTORS_PER_TRACK][WORDS_PER_SECTOR]);

static uint16_t cylinder_cache[NUM_HEADS][SECTORS_PER_TRACK][WORDS_PER_SECTOR];
static uint32_t tx_bitstream_buf[FRAME_WORDS_32BIT];
static uint32_t rx_bitstream_buf[FRAME_WORDS_32BIT];

static volatile uint8_t  current_cyl     = 0;
static volatile uint8_t  current_sector  = 0;
static volatile bool     cache_dirty     = false;
static volatile bool     seek_pending    = false;
static volatile bool     write_ready     = false;
static const    uint8_t  MY_UNIT_ID      = 0;

static int dma_tx_chan = -1;
static int dma_rx_chan = -1;

static uint16_t __not_in_flash_func(compute_hp_crc16)(uint16_t header, const uint16_t *data) {
    uint16_t crc = 0x0000;
    for (int w = -1; w < WORDS_PER_SECTOR; w++) {
        uint16_t word = (w == -1) ? header : data[w];
        for (int b = 15; b >= 0; b--) {
            bool bit = ((word >> b) ^ (crc >> 15)) & 1;
            crc <<= 1;
            if (bit) crc ^= 0x8005;
        }
    }
    return crc;
}

static void __not_in_flash_func(build_sector_frame)(uint8_t cyl, uint8_t head, uint8_t sec) {
    memset(tx_bitstream_buf, 0, sizeof(tx_bitstream_buf));
    uint16_t header = ((uint16_t)cyl << 8) | ((head & 0x01) << 7) | (sec & 0x1F);
    tx_bitstream_buf[9] = (0x0001UL << 16) | header;

    const uint16_t *payload = cylinder_cache[head & 1][sec];
    for (int i = 0; i < 64; i++) {
        tx_bitstream_buf[10 + i] = ((uint32_t)payload[i * 2] << 16) | payload[i * 2 + 1];
    }

    uint16_t crc = compute_hp_crc16(header, payload);
    tx_bitstream_buf[74] = ((uint32_t)crc << 16);
}

static bool __not_in_flash_func(parse_and_commit_write_frame)(void) {
    uint32_t total_bits = FRAME_WORDS_32BIT * 32;
    int sync_bit_idx = -1;

    for (uint32_t bit_pos = 32; bit_pos < 512; bit_pos++) {
        uint32_t w = rx_bitstream_buf[bit_pos >> 5];
        uint32_t b = (w >> (31 - (bit_pos & 31))) & 1;
        if (b == 1) {
            sync_bit_idx = (int)bit_pos;
            break;
        }
    }

    if (sync_bit_idx < 0 || (sync_bit_idx + 1 + (130 * 16)) > (int)total_bits) {
        return false;
    }

    uint32_t cursor = (uint32_t)(sync_bit_idx + 1);
    uint16_t extracted[130];

    for (int w = 0; w < 130; w++) {
        uint16_t val = 0;
        for (int b = 0; b < 16; b++) {
            uint32_t word_idx = cursor >> 5;
            uint32_t bit_off  = 31 - (cursor & 31);
            val = (val << 1) | ((rx_bitstream_buf[word_idx] >> bit_off) & 1);
            cursor++;
        }
        extracted[w] = val;
    }

    uint16_t header       = extracted[0];
    uint16_t received_crc = extracted[129];
    uint16_t calc_crc     = compute_hp_crc16(header, &extracted[1]);

    if (received_crc != calc_crc) {
        return false;
    }

    uint8_t cyl  = (header >> 8) & 0xFF;
    uint8_t head = (header >> 7) & 0x01;
    uint8_t sec  = header & 0x1F;

    if (cyl == current_cyl && sec < SECTORS_PER_TRACK) {
        memcpy(cylinder_cache[head][sec], &extracted[1], WORDS_PER_SECTOR * sizeof(uint16_t));
        cache_dirty = true;
        return true;
    }
    return false;
}

static void __not_in_flash_func(pio2_write_complete_isr)(void) {
    pio_interrupt_clear(pio2, 1);
    dma_channel_abort(dma_rx_chan);
    write_ready = true;
}

static void __not_in_flash_func(hp_control_isr)(uint gpio, uint32_t events) {
    uint32_t all_pins = gpio_get_all();
    uint8_t u0 = (all_pins >> GPIO_UNIT_SEL0) & 1;
    uint8_t u1 = (all_pins >> GPIO_UNIT_SEL1) & 1;
    uint8_t selected_unit = (((u1 << 1) | u0) & 0x03) ^ 0x03;

    if (selected_unit != MY_UNIT_ID) {
        gpio_put(GPIO_UNIT_SEL_ACK, 0);
        return;
    }
    gpio_put(GPIO_UNIT_SEL_ACK, 1);

    if (gpio == GPIO_RTZ && (events & GPIO_IRQ_EDGE_FALL)) {
        gpio_put(GPIO_ON_CYL, 0);
        current_cyl = 0;
        seek_pending = true;
    } else if (gpio == GPIO_SEEK_STB && (events & GPIO_IRQ_EDGE_FALL)) {
        gpio_put(GPIO_ON_CYL, 0);
        uint8_t target_cyl = (~all_pins) & 0xFF;
        if (target_cyl < NUM_CYLINDERS) {
            current_cyl = target_cyl;
            gpio_put(GPIO_SEEK_INC, 0);
        } else {
            gpio_put(GPIO_SEEK_INC, 1);
        }
        seek_pending = true;
    }
}

void __not_in_flash_func(core1_emulation_loop)(void) {
    // PIO0: Rotational Timer (OUT base = GPIO21 [INDEX], GPIO22 [SECTOR])
    pio_gpio_init(pio0, GPIO_INDEX_PLS);
    pio_gpio_init(pio0, GPIO_SECTOR_PLS);
    uint off0 = pio_add_program(pio0, &hp_rotational_timer_program);
    pio_sm_config c0 = hp_rotational_timer_program_get_default_config(off0);
    sm_config_set_out_pins(&c0, GPIO_INDEX_PLS, 2);
    pio_sm_set_consecutive_pindirs(pio0, 0, GPIO_INDEX_PLS, 2, true);
    pio_sm_init(pio0, 0, off0, &c0);

    // PIO1: Read Data/Clock TX (OUT = GPIO28 [RD_DATA], SIDESET = GPIO27 [RD_CLK])
    pio_gpio_init(pio1, GPIO_RD_CLK);
    pio_gpio_init(pio1, GPIO_RD_DATA);
    uint off1 = pio_add_program(pio1, &hp_read_tx_program);
    pio_sm_config c1 = hp_read_tx_program_get_default_config(off1);
    sm_config_set_out_pins(&c1, GPIO_RD_DATA, 1);
    sm_config_set_sideset_pins(&c1, GPIO_RD_CLK);
    sm_config_set_out_shift(&c1, false, true, 32);
    pio_sm_set_consecutive_pindirs(pio1, 0, GPIO_RD_CLK, 2, true);
    pio_sm_init(pio1, 0, off1, &c1);

    // PIO2: Write Data/Clock RX (IN = GPIO26 [WR_DATA], CLK = GPIO25 [WR_CLK], JMP = GPIO14 [WR_GATE])
    pio_gpio_init(pio2, GPIO_WR_CLK);
    pio_gpio_init(pio2, GPIO_WR_DATA);
    uint off2 = pio_add_program(pio2, &hp_write_rx_program);
    pio_sm_config c2 = hp_write_rx_program_get_default_config(off2);
    sm_config_set_in_pins(&c2, GPIO_WR_DATA);
    sm_config_set_jmp_pin(&c2, GPIO_WRITE_GATE);
    sm_config_set_in_shift(&c2, false, true, 32);
    pio_sm_set_consecutive_pindirs(pio2, 0, GPIO_WR_CLK, 2, false);
    pio_sm_init(pio2, 0, off2, &c2);

    dma_tx_chan = dma_claim_unused_channel(true);
    dma_channel_config tx_cfg = dma_channel_get_default_config(dma_tx_chan);
    channel_config_set_transfer_data_size(&tx_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&tx_cfg, true);
    channel_config_set_write_increment(&tx_cfg, false);
    channel_config_set_dreq(&tx_cfg, pio_get_dreq(pio1, 0, true));

    dma_rx_chan = dma_claim_unused_channel(true);
    dma_channel_config rx_cfg = dma_channel_get_default_config(dma_rx_chan);
    channel_config_set_transfer_data_size(&rx_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&rx_cfg, false);
    channel_config_set_write_increment(&rx_cfg, true);
    channel_config_set_dreq(&rx_cfg, pio_get_dreq(pio2, 0, false));

    pio_set_irq0_source_enabled(pio2, pis_interrupt1, true);
    irq_set_exclusive_handler(PIO2_IRQ_0, pio2_write_complete_isr);
    irq_set_enabled(PIO2_IRQ_0, true);

    pio_sm_set_enabled(pio0, 0, true);
    pio_sm_set_enabled(pio1, 0, true);
    pio_sm_set_enabled(pio2, 0, true);

    dma_channel_configure(dma_rx_chan, &rx_cfg, rx_bitstream_buf, &pio2->rxf[0], FRAME_WORDS_32BIT, true);

    gpio_set_irq_enabled_with_callback(GPIO_SEEK_STB, GPIO_IRQ_EDGE_FALL, true, &hp_control_isr);
    gpio_set_irq_enabled(GPIO_RTZ, GPIO_IRQ_EDGE_FALL, true);

    gpio_put(GPIO_DRV_READY, 1);
    gpio_put(GPIO_ON_CYL, 1);

    while (true) {
        if (write_ready) {
            write_ready = false;
            parse_and_commit_write_frame();
            memset(rx_bitstream_buf, 0, sizeof(rx_bitstream_buf));
            pio_sm_clear_fifos(pio2, 0);
            dma_channel_configure(dma_rx_chan, &rx_cfg, rx_bitstream_buf, &pio2->rxf[0], FRAME_WORDS_32BIT, true);
        }

        dma_channel_wait_for_finish_blocking(dma_tx_chan);

        uint8_t head = gpio_get(GPIO_HEAD_SEL) ? 0 : 1;
        build_sector_frame(current_cyl, head, current_sector);

        dma_channel_configure(dma_tx_chan, &tx_cfg, &pio1->txf[0], tx_bitstream_buf, FRAME_WORDS_32BIT, true);

        // Bit 0 = GPIO21 (INDEX_PLS), Bit 1 = GPIO22 (SECTOR_PLS)
        uint32_t pulse_mask = (current_sector == 0) ? 0x03 : 0x02;
        pio_sm_put_blocking(pio0, 0, pulse_mask);
        pio_sm_put_blocking(pio0, 0, 155945);

        current_sector = (current_sector + 1) % SECTORS_PER_TRACK;
    }
}

int main(void) {
    set_sys_clock_khz(150000, true);
    stdio_init_all();

    // Initialize HP Control Inputs (GPIO0..14 and GPIO16)
    for (int g = 0; g <= 14; g++) {
        gpio_init(g);
        gpio_set_dir(g, GPIO_IN);
    }
    gpio_init(GPIO_READ_GATE);
    gpio_set_dir(GPIO_READ_GATE, GPIO_IN);

    // Initialize HP Status Outputs (GPIO17..24)
    for (int g = 17; g <= 24; g++) {
        gpio_init(g);
        gpio_set_dir(g, GPIO_OUT);
        gpio_put(g, 0);
    }

    memset(cylinder_cache, 0, sizeof(cylinder_cache));
    if (sd_storage_mount_image("HP7901A.DSC")) {
        sd_storage_read_cylinder(0, cylinder_cache);
    }

    multicore_launch_core1(core1_emulation_loop);

    uint8_t cached_cyl = 0;
    while (true) {
        if (seek_pending) {
            uint8_t target = current_cyl;
            if (cache_dirty) {
                sd_storage_write_cylinder(cached_cyl, cylinder_cache);
                cache_dirty = false;
            }
            if (target != cached_cyl) {
                sd_storage_read_cylinder(target, cylinder_cache);
                cached_cyl = target;
            }
            seek_pending = false;
            gpio_put(GPIO_ON_CYL, 1);
        }
        tight_loop_contents();
    }
}
