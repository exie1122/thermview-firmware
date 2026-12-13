/* Thermview firmware additions: timing probes and runtime options.
 * Probe values go into the first 160 bytes of each GFRA payload, which the stock
 * firmware leaves zero and viewers ignore. */
#ifndef TV_TIMING_H
#define TV_TIMING_H
#include <stdint.h>
#define TV_TIMING 1
#define TV_DBG_WORDS 40
#define TV_DBG_MAGIC 0x54564442u /* "TVDB" */
#define TV_TAG_WORD 5350           /* unused word of the library frame buffer, holds the capture sequence */
#define TV_MODE_SEND_AFTER_PROCESS 0x01	/* register 0x3E bit 0 */
#define TV_MODE_STOCK_SPI 0x02		/* register 0x3E bit 1: per-word stock pixel reads */
#define TV_MODE_KALMAN_VERIFY 0x04	/* register 0x3E bit 2: run library and float Kalman, count differences */
#define TV_MODE_LIB_KALMAN 0x08		/* register 0x3E bit 3: library Kalman only */
#define TV_RING 16

typedef struct {
    volatile uint32_t isr_frames;     /* frames completed by the DATA_AV interrupt */
    volatile uint32_t isr_last_us;    /* time the last frame completed */
    volatile uint32_t isr_busy_us;    /* total time spent in the interrupt */
    volatile uint32_t start_us[TV_RING];  /* first DATA_AV of each frame, by sequence */
    volatile uint32_t end_us[TV_RING];    /* last DATA_AV of each frame, by sequence */
} tvIsrStats;
extern tvIsrStats tvIsr;

typedef struct {
    volatile uint32_t total_us, stark_us, median_us, kxms_us;   /* last Customer_imageprocessing call */
} tvFilterStats;
extern tvFilterStats tvFilt;

typedef struct {
    uint32_t last_us;                         /* duration of the last updateEstimate */
    uint32_t frames, out_diff, out_max, p_diff, p_max, x_diff, x_max, misc;   /* verify mode */
} tvKalmanStats;
extern tvKalmanStats tvKalman;

/* Register 0x3E: Thermview options, bit 0 reserved for loop experiments */
extern volatile uint8_t tvMode;
/* Writes to customer registers 0x20..0x3F are applied by senxorTask between frames */
void tvQueueCustomerWrite(uint8_t addr, uint8_t val);
uint8_t tvReadCustomer(uint8_t addr);
#endif
