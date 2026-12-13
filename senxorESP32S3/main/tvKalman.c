/*
 * Single-precision replacement for SenXorLib's updateEstimate (NoiseFilter.c), linked in with
 * -Wl,--wrap=updateEstimate. The library keeps one scalar Kalman filter per pixel:
 *
 *     K  = P / (P + R)
 *     x' = x + K (z - x)                     (fused multiply-add, as the library)
 *     P' = |x - x'| Q + (1 - K) P            (the library evaluates this in software double)
 *     z  = (uint16_t) x'
 *
 * The double arithmetic cost about 12 ms per frame. Here P' is evaluated in float with fused
 * multiply-adds; everything else matches the library operation for operation, including the
 * state it leaves in the NoiseFilter globals. Register 0x3E bit 2 runs both versions on every
 * frame from the same state and counts the differences (the library's result is kept, so errors
 * do not accumulate); bit 3 uses the library routine only.
 */
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "tvTiming.h"

extern uint8_t MCU_REGISTER[];
extern uint8_t NoiseFilter[];					/* 0xa010 bytes */
extern int32_t nfRow __asm__("i");
extern int32_t nfCol __asm__("j");
extern uint32_t nfCheck __asm__("check");
extern uint16_t l_FrameHeight, l_FrameWidth;
void GetFrameHeigh_FrameWidth(void);
void __real_updateEstimate(uint16_t *frame);

#define NF_BYTES	0xa010
#define NF_STRIDE	64						/* floats per column of P and x */
#define NF_P		((float *)NoiseFilter)
#define NF_X		((float *)(NoiseFilter + 0x5000))
#define NF_R		(*(float *)(NoiseFilter + 0xa000))
#define NF_Q		(*(float *)(NoiseFilter + 0xa004))
#define NF_LAST_X	(*(float *)(NoiseFilter + 0xa008))
#define NF_LAST_K	(*(float *)(NoiseFilter + 0xa00c))

tvKalmanStats tvKalman;

static inline uint32_t fbits(float f)
{
	union { float f; uint32_t u; } v = { .f = f };
	return v.u;
}

static void tvUpdateEstimate(uint16_t *frame)
{
	GetFrameHeigh_FrameWidth();
	const int guard = (MCU_REGISTER[8] & 0x80) != 0;		/* register 0xD0 bit 7 */
	float *P = NF_P, *X = NF_X;
	const float R = NF_R, Q = NF_Q;
	nfRow = 0;
	if (l_FrameHeight == 0)
	{
		return;
	}
	int32_t row = 0, col = 0;
	uint32_t check = nfCheck;
	do
	{
		const uint32_t W = l_FrameWidth;
		col = 0;
		if (W != 0)
		{
			float k = 0, xn = 0;
			uint16_t *z = frame + row * W;
			for (; col < (int32_t)l_FrameWidth; col++)
			{
				float *pp = &P[col * NF_STRIDE + row], *px = &X[col * NF_STRIDE + row];
				const float p = *pp, x = *px;
				k = p / (p + R);
				xn = x + k * ((float)z[col] - x);
				const float d = fabsf(x - xn);
				float pn = fmaf(d, Q, fmaf(-k, p, p));
				if (guard)
				{
					/* the library's overflow guard, kept bit for bit */
					const uint32_t b = fbits(pn);
					check = b;
					if ((b & 0xffff7fffu) == 0x7c00u || b == 0xffffu)
					{
						pn = 1000.0f;
					}
				}
				*pp = pn;
				*px = xn;
				z[col] = (uint16_t)(uint32_t)xn;
			}
			NF_LAST_K = k;
			NF_LAST_X = xn;
		}
		row++;
	} while (row < (int32_t)l_FrameHeight);
	nfRow = row;
	nfCol = col;
	nfCheck = check;
}

static uint8_t *vState, *vRef;			/* verify mode scratch, in PSRAM */
static uint16_t *vFrame, *vFrameRef;

static void tvVerify(uint16_t *frame)
{
	if (!vState)
	{
		vState = heap_caps_malloc(NF_BYTES, MALLOC_CAP_SPIRAM);
		vRef = heap_caps_malloc(NF_BYTES, MALLOC_CAP_SPIRAM);
		vFrame = heap_caps_malloc(64 * 160 * 2, MALLOC_CAP_SPIRAM);
		vFrameRef = heap_caps_malloc(64 * 160 * 2, MALLOC_CAP_SPIRAM);
		if (!vState || !vRef || !vFrame || !vFrameRef)
		{
			__real_updateEstimate(frame);
			return;
		}
	}
	GetFrameHeigh_FrameWidth();
	const uint32_t n = (uint32_t)l_FrameHeight * l_FrameWidth;
	if (n > 64 * 160)
	{
		__real_updateEstimate(frame);
		return;
	}
	memcpy(vState, NoiseFilter, NF_BYTES);
	memcpy(vFrame, frame, n * 2);
	const int32_t r0 = nfRow, c0 = nfCol;
	const uint32_t k0 = nfCheck;

	__real_updateEstimate(frame);
	memcpy(vRef, NoiseFilter, NF_BYTES);
	memcpy(vFrameRef, frame, n * 2);
	const int32_t r1 = nfRow, c1 = nfCol;
	const uint32_t k1 = nfCheck;

	memcpy(NoiseFilter, vState, NF_BYTES);
	memcpy(frame, vFrame, n * 2);
	nfRow = r0; nfCol = c0; nfCheck = k0;
	tvUpdateEstimate(frame);

	uint32_t outDiff = 0, outMax = 0, pDiff = 0, pMax = 0, xDiff = 0, xMax = 0, misc = 0;
	for (uint32_t i = 0; i < n; i++)
	{
		if (frame[i] != vFrameRef[i])
		{
			uint32_t d = frame[i] > vFrameRef[i] ? frame[i] - vFrameRef[i] : vFrameRef[i] - frame[i];
			outDiff++;
			outMax = d > outMax ? d : outMax;
		}
	}
	const uint32_t *a = (const uint32_t *)NoiseFilter, *b = (const uint32_t *)vRef;
	for (uint32_t i = 0; i < 0x2800; i++)
	{
		if (a[i] != b[i])
		{
			uint32_t d = a[i] > b[i] ? a[i] - b[i] : b[i] - a[i];	/* ulps, for same-sign floats */
			if (i < 0x1400) { pDiff++; pMax = d > pMax ? d : pMax; }
			else { xDiff++; xMax = d > xMax ? d : xMax; }
		}
	}
	if (memcmp(NoiseFilter + 0xa000, vRef + 0xa000, 0x10)) misc |= 1;
	if (nfRow != r1) misc |= 2;
	if (nfCol != c1) misc |= 4;
	if (nfCheck != k1) misc |= 8;

	tvKalman.frames++;
	tvKalman.out_diff += outDiff;
	tvKalman.out_max = outMax > tvKalman.out_max ? outMax : tvKalman.out_max;
	tvKalman.p_diff += pDiff;
	tvKalman.p_max = pMax > tvKalman.p_max ? pMax : tvKalman.p_max;
	tvKalman.x_diff += xDiff;
	tvKalman.x_max = xMax > tvKalman.x_max ? xMax : tvKalman.x_max;
	tvKalman.misc |= misc;

	/* continue from the library's result */
	memcpy(NoiseFilter, vRef, NF_BYTES);
	memcpy(frame, vFrameRef, n * 2);
	nfRow = r1; nfCol = c1; nfCheck = k1;
}

void __wrap_updateEstimate(uint16_t *frame)
{
	const uint32_t t0 = (uint32_t)esp_timer_get_time();
	if (tvMode & TV_MODE_KALMAN_VERIFY)
	{
		tvVerify(frame);
	}
	else if (tvMode & TV_MODE_LIB_KALMAN)
	{
		__real_updateEstimate(frame);
	}
	else
	{
		tvUpdateEstimate(frame);
	}
	tvKalman.last_us = (uint32_t)esp_timer_get_time() - t0;
}
