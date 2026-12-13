/*****************************************************************************
 * @file     tvDiag.c
 * @brief    Thermview diagnostics: keeps the last panic in RTC memory across the
 *           reboot and reports it, with the reset reason, through the TVDG command.
 ******************************************************************************/
#include <string.h>
#include <stdio.h>
#include "esp_attr.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_debug_helpers.h"
#include "esp_private/panic_internal.h"
#include "xtensa_context.h"
#include "esp_cpu_utils.h"
#include "util.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_private/freertos_debug.h"

#define TV_PANIC_MAGIC 0x54565041u	/* "TVPA" */
#define TV_BT_DEPTH 8

typedef struct {
	uint32_t magic;
	uint32_t count;
	uint32_t core;
	uint32_t exception;
	uint32_t pc, a0, a1, exccause, excvaddr;
	uint32_t bt[TV_BT_DEPTH];
} tvPanicRec;

static RTC_NOINIT_ATTR tvPanicRec tvPanic;

/* Wedge record: written when a USB command handler blocks for too long, then the chip restarts */
#define TV_WEDGE_MAGIC 0x54565745u	/* "TVWE" */
#define TV_WEDGE_TASKS 3
#define TV_WEDGE_DEPTH 12
typedef struct {
	uint32_t magic;
	uint32_t count;
	uint32_t age_ms;
	uint32_t cmd[4];
	uint32_t reason;					/* 1 command handler blocked, 2 USB transmit stalled */
	uint32_t regs[16];					/* USB OTG registers at the time */
	uint32_t ret[TV_WEDGE_TASKS][TV_WEDGE_DEPTH];
} tvWedgeRec;
static RTC_NOINIT_ATTR tvWedgeRec tvWedge;
static const char *tvWedgeTasks[TV_WEDGE_TASKS] = { "TinyUSB", "senxorTask", "usbSerialTask" };

static volatile uint32_t tvCbEnterUs;
static volatile int tvCbBusy;
static uint32_t tvCbCmd[4];

void tvCbEnter(const uint8_t *data, size_t len)
{
	memset(tvCbCmd, 0, sizeof(tvCbCmd));
	memcpy(tvCbCmd, data, len < sizeof(tvCbCmd) ? len : sizeof(tvCbCmd));
	tvCbEnterUs = (uint32_t)esp_timer_get_time();
	tvCbBusy = 1;
}

void tvCbExit(void)
{
	tvCbBusy = 0;
}

/* Return addresses found on a blocked task's stack (windowed ABI: top two bits hold the call size) */
static void tvScanStack(const char *name, uint32_t *out)
{
	TaskHandle_t h = xTaskGetHandle(name);
	TaskSnapshot_t snap;
	if (!h || !vTaskGetSnapshot(h, &snap))
	{
		return;
	}
	const uint32_t *p = (const uint32_t *)snap.pxTopOfStack;
	const uint32_t *end = (const uint32_t *)snap.pxEndOfStack;
	if (end < p)
	{
		const uint32_t *t = p; p = end; end = t;
	}
	int n = 0;
	for (; p < end && n < TV_WEDGE_DEPTH; p++)
	{
		uint32_t v = *p;
		if ((v >> 30) == 0)
		{
			continue;
		}
		uint32_t pc = (v & 0x3FFFFFFFu) | 0x40000000u;
		if ((pc >= 0x40370000u && pc < 0x403E0000u) || (pc >= 0x42000000u && pc < 0x42800000u))
		{
			out[n++] = pc;
		}
	}
}

#define TV_OTG ((volatile uint32_t *)0x60080000u)	/* DWC2 core registers */
void tvWedgeNow(uint32_t reason, uint32_t age_ms)
{
	if (tvWedge.magic != TV_WEDGE_MAGIC)
	{
		memset(&tvWedge, 0, sizeof(tvWedge));
		tvWedge.magic = TV_WEDGE_MAGIC;
	}
	tvWedge.count++;
	tvWedge.reason = reason;
	tvWedge.age_ms = age_ms;
	memcpy(tvWedge.cmd, tvCbCmd, sizeof(tvWedge.cmd));
	static const uint16_t offs[16] = {
		0x014, 0x018, 0x818, 0x81C, 0x834, 0x810,	/* GINTSTS GINTMSK DAINT DAINTMSK DIEPEMPMSK DIEPMSK */
		0x900, 0x908, 0x910, 0x918,				/* EP0 IN ctl int tsiz txfsts */
		0x940, 0x948, 0x950, 0x958,				/* EP2 IN ctl int tsiz txfsts */
		0xB40, 0xB50								/* EP2 OUT ctl tsiz */
	};
	for (int i = 0; i < 16; i++)
	{
		tvWedge.regs[i] = TV_OTG[offs[i] / 4];
	}
	memset(tvWedge.ret, 0, sizeof(tvWedge.ret));
	for (int i = 0; i < TV_WEDGE_TASKS; i++)
	{
		tvScanStack(tvWedgeTasks[i], tvWedge.ret[i]);
	}
	esp_restart();
}

static void tvMonitorTask(void *arg)
{
	for (;;)
	{
		vTaskDelay(pdMS_TO_TICKS(250));
		uint32_t age = (uint32_t)esp_timer_get_time() - tvCbEnterUs;
		if (tvCbBusy && age > 2000000u)
		{
			tvWedgeNow(1, age / 1000);
		}
	}
}

void tvDiagStart(void)
{
	xTaskCreatePinnedToCore(tvMonitorTask, "tvMonitor", 3072, NULL, 10, NULL, 1);
}

extern void __real_esp_panic_handler(panic_info_t *info);

void IRAM_ATTR __wrap_esp_panic_handler(panic_info_t *info)
{
	if (tvPanic.magic != TV_PANIC_MAGIC)
	{
		memset(&tvPanic, 0, sizeof(tvPanic));
		tvPanic.magic = TV_PANIC_MAGIC;
	}
	tvPanic.count++;
	tvPanic.core = info->core;
	tvPanic.exception = info->exception;
	const XtExcFrame *f = (const XtExcFrame *)info->frame;
	if (f)
	{
		tvPanic.pc = f->pc;
		tvPanic.a0 = f->a0;
		tvPanic.a1 = f->a1;
		tvPanic.exccause = f->exccause;
		tvPanic.excvaddr = f->excvaddr;
		esp_backtrace_frame_t frame = { .pc = f->pc, .sp = f->a1, .next_pc = f->a0, .exc_frame = f };
		for (int i = 0; i < TV_BT_DEPTH; i++)
		{
			tvPanic.bt[i] = esp_cpu_process_stack_pc(frame.pc);
			if (!frame.next_pc || !esp_backtrace_get_next_frame(&frame))
			{
				break;
			}
		}
	}
	__real_esp_panic_handler(info);
}

/* "   #LLLLTVDG" + page data + CRC.
 * page 0: reset reason, uptime ms, free/min internal heap, free PSRAM, panic record
 * page 1: wedge count, age, command bytes; pages 2..4: return addresses of the wedged tasks */
uint8_t tvDiagAck(uint8_t *ack, int page)
{
	uint32_t v[24];
	int n = 0;
	int wvalid = tvWedge.magic == TV_WEDGE_MAGIC;
	if (page == 1)
	{
		v[n++] = wvalid ? tvWedge.count : 0;
		v[n++] = wvalid ? tvWedge.age_ms : 0;
		v[n++] = wvalid ? tvWedge.reason : 0;
		for (int i = 0; i < 4; i++)
		{
			v[n++] = wvalid ? tvWedge.cmd[i] : 0;
		}
		for (int i = 0; i < 16; i++)
		{
			v[n++] = wvalid ? tvWedge.regs[i] : 0;
		}
	}
	else if (page >= 2 && page < 2 + TV_WEDGE_TASKS)
	{
		for (int i = 0; i < TV_WEDGE_DEPTH; i++)
		{
			v[n++] = wvalid ? tvWedge.ret[page - 2][i] : 0;
		}
	}
	if (page != 0)
	{
		goto out;
	}
	int valid = tvPanic.magic == TV_PANIC_MAGIC;
	v[n++] = esp_reset_reason();
	v[n++] = (uint32_t)(esp_timer_get_time() / 1000);
	v[n++] = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
	v[n++] = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
	v[n++] = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
	v[n++] = valid ? tvPanic.count : 0;
	v[n++] = valid ? tvPanic.core : 0;
	v[n++] = valid ? tvPanic.exception : 0;
	v[n++] = valid ? tvPanic.pc : 0;
	v[n++] = valid ? tvPanic.a0 : 0;
	v[n++] = valid ? tvPanic.a1 : 0;
	v[n++] = valid ? tvPanic.exccause : 0;
	v[n++] = valid ? tvPanic.excvaddr : 0;
	for (int i = 0; i < TV_BT_DEPTH; i++)
	{
		v[n++] = valid ? tvPanic.bt[i] : 0;
	}
out:;
	int len = 4 + n * 8 + 4;	/* command + data + crc */
	int p = sprintf((char *)ack, "   #%04XTVDG", len);
	for (int i = 0; i < n; i++)
	{
		p += sprintf((char *)ack + p, "%08lX", (unsigned long)v[i]);
	}
	p += sprintf((char *)ack + p, "%04X", getCRC(ack + 4, p - 4));
	return (uint8_t)p;
}
