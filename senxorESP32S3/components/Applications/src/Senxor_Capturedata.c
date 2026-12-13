///**************************************************************************//**
// * @file     Senxor_Capturedata.c
// * @version  V1.00
// * @brief    capture IR Frame
// *
// * @copyright (C) 2018 Meridian Innovation
// ******************************************************************************/
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "DrvLED.h"
#include "DrvSPIHost.h"
#include "MCU_Dependent.h"
#include "SenXorLib.h"
#include "Senxor_Flash.h"
#include "Senxor_Capturedata.h"
#include "defines.h"
#include "portmacro.h"


extern void IRAM_ATTR GetReceiveFrameBuffer();
extern void CaptureProcessFrame(uint16_t tmp);

/******************************************************************************
 * @brief       Data_AV_FIFO_Int_Handler
 * @param       none
 * @return      None
 * @details     GPIO Interrupt handler. This function is pre-loaded into instruction
 *  			RAM to speed up the operation.
 *****************************************************************************/
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "../../../main/include/tvTiming.h"
tvIsrStats tvIsr;
extern TaskHandle_t senxorTaskHandle;
static uint32_t tvFrameStart;
#define BURST_MODE 8							//maximum of allowed write to MCU SPI (MCU FIFO Size)
void Data_AV_FIFO_Int_Handler(void* arg)
{

	uint8_t Burstmode = BURST_MODE;
	uint32_t tvT0 = (uint32_t)esp_timer_get_time();

	GetReceiveFrameBuffer();
	if (PixelCnt == 0)
	{
		tvFrameStart = tvT0;
	}
//	Drv_SPI_DMA_Enable();

	if (DATA_AV_Threshold < BURST_MODE)
	{
		Burstmode = 1;	// Check on illegal burst mode.
	}

	
	const uint32_t n = (DATA_AV_Threshold / Burstmode) * Burstmode;		// as many words as the stock loop read
	if (tvMode & TV_MODE_STOCK_SPI)
	{
		for (uint32_t i = 0; i < n; i++)
		{
			ReceiveFrame->TXBuf[PixelCnt++] = Drv_SPI_Transmit();
		}
	}
	else
	{
		Drv_SPI_ReadWords(&ReceiveFrame->TXBuf[PixelCnt], n);
		PixelCnt += n;
	}
#if CONFIG_MI_LED_EN
	Drv_LED_Gpio_En(LED_PIN_G , LED_OFF);
#endif
	if (PixelCnt == FrameSize) // Check if end of frame
	{
#if CONFIG_MI_LED_EN
		Drv_LED_Gpio_En(LED_PIN_G, LED_ON);
#endif	
		Drv_SPI_DMA_Disable();
		CaptureProcessFrame(ReceiveFrame->TXBuf[PixelCnt-1]);
		uint32_t seq = tvIsr.isr_frames + 1;
		uint32_t now = (uint32_t)esp_timer_get_time();
		((uint16_t*)ReceiveFrame)[TV_TAG_WORD] = (uint16_t)seq;
		tvIsr.start_us[seq % TV_RING] = tvFrameStart;
		tvIsr.end_us[seq % TV_RING] = now;
		tvIsr.isr_last_us = now;
		tvIsr.isr_frames = seq;
		if (senxorTaskHandle)
		{
			BaseType_t woken = pdFALSE;
			vTaskNotifyGiveFromISR(senxorTaskHandle, &woken);
			portYIELD_FROM_ISR(woken);
		}
	}//End if
	tvIsr.isr_busy_us += (uint32_t)esp_timer_get_time() - tvT0;

}//Data AV handler (FIFO) END
