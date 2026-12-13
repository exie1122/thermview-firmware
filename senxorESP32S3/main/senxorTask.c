/*****************************************************************************
 * @file     senxorTask.c
 * @version  2.01
 * @brief    FreeRTOS task for interfacing with SenXor
 * @date	 11 Jul 2022
 ******************************************************************************/
#include <esp_log.h>				//ESP logger
#include "Customer_Interface.h"
#include "DrvLED.h"
#include "MCU_Dependent.h"
#include "esp_err.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "msg.h"					//Messages
#include "SenXorLib.h"				//SenXor library
#include "SenXor_Capturedata.h"		//Interrupt handler
#include "senxorTask.h"
#include "tcpServerTask.h"
#include "util.h"
#include "ledCtrlTask.h"
#include "esp_timer.h"
#include "tvTiming.h"			//LED control task

//public:
EXT_RAM_BSS_ATTR uint16_t CalibData_BufferData[CALIBDATA_FLASH_SIZE];			//Array to hold the calibration data
EXT_RAM_BSS_ATTR QueueHandle_t senxorFrameQueue = NULL;

TaskHandle_t senxorTaskHandle = NULL;
//private:
EXT_RAM_BSS_ATTR static senxorFrame mSenxorFrames[THERMAL_FRAME_BUFFER_NO];

/* Library internals used by the probes */
extern uint8_t FrameCapture, FrameProcess, FrameTransmit;
extern uint8_t FrameBufs[];
extern int DataProcessComplete;		// set by DataFrameProcess when it finishes a frame, cleared by DataFrameGetPointer
#define TV_FRAMEBUF_STRIDE 0x29F8
#define TV_FRAMEBUF_START 0x29EE		// u16 word offset of the frame inside TXBuf, as DataFrameGetPointer reads it
static inline uint32_t tvIndexes(void)
{
	return FrameCapture | (FrameProcess << 8) | (FrameTransmit << 16) | ((Capture_Process_Status & 0xFF) << 24);
}

/* Customer registers (filters) written by the host, applied between frames */
volatile uint8_t tvMode = TV_MODE_SEND_AFTER_PROCESS;
static QueueHandle_t tvCustQueue = NULL;
void tvQueueCustomerWrite(uint8_t addr, uint8_t val)
{
	if (addr == 0x3E)
	{
		tvMode = val;
		return;
	}
	uint16_t w = (addr << 8) | val;
	if (tvCustQueue)
	{
		xQueueSend(tvCustQueue, &w, 0);
	}
}
uint8_t tvReadCustomer(uint8_t addr)
{
	return addr == 0x3E ? tvMode : (uint8_t)Customer_Interface_Read_Registers(addr);
}
static void tvApplyCustomerWrites(void)
{
	uint16_t w;
	while (tvCustQueue && xQueueReceive(tvCustQueue, &w, 0))
	{
		Customer_Interface_Write_Registers(w >> 8, w & 0xFF);
	}
}
static void senxorTask_Init(void);


/*
 * ***********************************************************************
 * @brief       senxorInit
 * @param       None
 * @return      None
 * @details     Initialise SenXor
 **************************************************************************/
uint8_t senxorInit(void)
{

	Initialize_McuRegister();																//Initialise SenXor software registers

	Power_On_Senxor(1);																//Power up SenXor and determine its model

	if(Initialize_SenXor(1))													//Initialise SenXor peripherals.
	{
#ifdef CONFIG_MI_LCD_EN
		drawIcon(96,76,ICON_ERROR);
		drawText(1,76+48,"Failed to initialise \nSenXor. Program halted.");
#endif
		return 1; 																			//Exit program immediately if failed.
	}//End if

	Read_CalibrationData();																	//Load calibration data from flash
	ESP_LOGI(SXRTAG,SXR_PROCESS_CALI);
	Process_CalibrationData(1,(uint16_t*)CalibData_BufferData);		//Process calibration data
	ESP_LOGI(SXRTAG,SXR_FITLER_INIT);
	Initialize_Filter();																	//Initialise filters
	Read_AGC_LUT();																			//Read auto gain

	/*
	 * If TCP server is used, TCP server should be started BEFORE SenXor starting capture.
	 */
	Acces_Write_Reg(0xB1,0);													//Stop capturing

	ESP_LOGI(SXRTAG,SXR_INIT_DONE);

	return 0;
}

/*
 * ***********************************************************************
 * @brief       senxorTask
 * @param       pvParameters - Task arguments
 * @return      None
 * @details     SenXor task
 **************************************************************************/
/*
 * Probe state shared by the loop and tvSendFrame.
 */
static uint32_t tvSeq = 0, tvProcPrev = 0, tvLoops = 0, tvProcCount = 0, tvIdxAfterProc = 0;
static uint32_t tvLoop, tvRx, tvIdx0, tvIdx1, tvIdx2;
static uint8_t tvSlot = 0;

static const uint8_t *tvFrameBase(uint32_t idx)		// start of FrameBufs[idx].TXBuf
{
	return FrameBufs + idx * TV_FRAMEBUF_STRIDE + 12;
}

static void tvSendFrame(const uint16_t *senxorData, uint16_t tag, uint8_t tOpMode)
{
#ifdef CONFIG_MI_SENXOR_DBG
	printSenXorLog(senxorData);
#endif
	senxorFrame* pSenxorFrameObj = &mSenxorFrames[tvSlot];				// one of three slots, so the USB task never reads a frame being written
	tvSlot = (tvSlot + 1) % THERMAL_FRAME_BUFFER_NO;
	memcpy(pSenxorFrameObj->mFrame,senxorData,sizeof(pSenxorFrameObj->mFrame));	//Get a copy of thermal frame
	uint32_t* d = pSenxorFrameObj->mDbg;
	memset(d, 0, sizeof(pSenxorFrameObj->mDbg));
	d[0] = TV_DBG_MAGIC;
	d[1] = ++tvSeq;
	d[2] = tvIsr.isr_frames;
	d[3] = tvIsr.isr_last_us;
	d[4] = tvLoop;
	d[5] = tvRx;
	d[7] = tvProcPrev;
	d[8] = tvIsr.isr_busy_us;
	d[12] = tvFilt.total_us;
	d[13] = tvFilt.stark_us;
	d[14] = tvFilt.median_us;
	d[15] = tvFilt.kxms_us;
	d[16] = tag;
	d[17] = tvIsr.start_us[tag % TV_RING];
	d[18] = tvIsr.end_us[tag % TV_RING];
	d[19] = tvIdx0;
	d[20] = tvIdx1;
	d[21] = tvIdx2;
	d[22] = tvIdxAfterProc;
	d[23] = tvLoops;
	d[24] = tvProcCount;
	d[25] = tvMode;
	uint32_t last = tvIsr.isr_frames;
	d[26] = tvIsr.start_us[last % TV_RING];
	d[27] = tvIsr.start_us[(last - 1) % TV_RING];
	d[28] = tvIsr.end_us[(last - 1) % TV_RING];
	d[31] = tvKalman.last_us;
	d[32] = tvKalman.frames;
	d[33] = tvKalman.out_diff;
	d[34] = tvKalman.out_max;
	d[35] = tvKalman.p_diff;
	d[36] = tvKalman.p_max;
	d[37] = tvKalman.x_diff;
	d[38] = tvKalman.x_max;
	d[39] = tvKalman.misc;
	d[6] = (uint32_t)esp_timer_get_time();		// queued
	if (tOpMode == 1 || tcpServerGetIsClientConnected())
	{
		xQueueSend(senxorFrameQueue, (void *)&pSenxorFrameObj, 0);			//Send to queue and do not wait for queue
	}
}

void senxorTask(void * pvParameters)
{
	uint8_t tOpMode = MCU_getOpMode();
	ESP_LOGI(SXRTAG,SXR_TASK_INFO,xPortGetCoreID());
	ESP_LOGI(SXRTAG,MAIN_FREE_RAM " / " MAIN_TOTAL_RAM,heap_caps_get_free_size(MALLOC_CAP_INTERNAL), heap_caps_get_total_size(MALLOC_CAP_INTERNAL));				//Display the total amount of DRAM
	ESP_LOGI(SXRTAG,MAIN_FREE_SPIRAM " / " MAIN_TOTAL_SPIRAM,heap_caps_get_free_size(MALLOC_CAP_SPIRAM), heap_caps_get_total_size(MALLOC_CAP_SPIRAM));				//Display the total amount of PSRAM

	senxorTask_Init();																																					//Initialise queue
	for(;;)
	{
		tvApplyCustomerWrites();
		if ( (Acces_Read_Reg(0xB1) & B1_SINGLE_CONT) || (Acces_Read_Reg(0xB1) & B1_START_CAPTURE) )
		{
			tvLoop = (uint32_t)esp_timer_get_time();
			tvIdx0 = tvIndexes();
			DataFrameReceiveSenxor();													//Receive frame from SenXor (re-arms the next capture)
			tvRx = (uint32_t)esp_timer_get_time();
			tvIdx1 = tvIndexes();
			const uint16_t* senxorData = DataFrameGetPointer();							//Frame processed by the previous pass
			tvIdx2 = tvIndexes();
			++tvLoops;
			const bool sendAfter = (tvMode & TV_MODE_SEND_AFTER_PROCESS) != 0;

			if (senxorData != 0 && !sendAfter)
			{
				tvSendFrame(senxorData, ((const uint16_t*)tvFrameBase(FrameTransmit))[TV_TAG_WORD], tOpMode);
			}//End if
			const int doneBefore = *(volatile int*)&DataProcessComplete;
			uint32_t tvP = (uint32_t)esp_timer_get_time();
			DataFrameProcess();															//Thermal frame post-processing
			uint32_t tvPd = (uint32_t)esp_timer_get_time() - tvP;
			if (tvPd > 1000)
			{
				tvProcPrev = tvPd;
				++tvProcCount;
			}
			tvIdxAfterProc = tvIndexes();
			// The ring only advances in DataFrameReceiveSenxor: DataFrameProcess filters the frame that
			// just finished capturing (FrameProcess) in place, and the stock loop sends it a whole loop
			// later, when the next receive has made it the transmit buffer. Send it now instead, but only
			// if this pass finished a frame: with averaging (0xB4 > 1) most passes only add the raw frame
			// to the running sum and leave raw data in the buffer.
			if (sendAfter && doneBefore == 0 && *(volatile int*)&DataProcessComplete == 1)
			{
				const uint8_t *base = tvFrameBase(FrameProcess);
				const uint16_t start = *(const uint16_t*)(FrameBufs + FrameProcess * TV_FRAMEBUF_STRIDE + TV_FRAMEBUF_START);
				tvSendFrame((const uint16_t*)base + start, ((const uint16_t*)base)[TV_TAG_WORD], tOpMode);
			}
		}//End if

		ulTaskNotifyTake(pdTRUE, 1);													// wake on the next captured frame, or after one tick
	}//End for
}//End senxorTask


/*
 * ***********************************************************************
 * @brief       DataFrameReceiveError
 * @param       None
 * @return      None
 * @details     Frame receive error handler
 **************************************************************************/
void DataFrameReceiveError(void)
{
	if(SenXorError)
    {
	  ESP_LOGE(SXRTAG,SXR_ERR,SenXorError);
	  ESP_LOGW(SXRTAG,SXR_WARN_RECR);
      SenXorError = 0;                                                    //Clear error flag
      Acces_Write_Reg(0xB1,0);                                            //Stop capturing
      Acces_Write_Reg(0xB0,3);                                            //Reinitialise SenXor
    }//End if
}


/*
 * ***********************************************************************
 * @brief       senxorTask_Init
 * @param       None
 * @return      None
 * @details     Initialise SenXorTask
 **************************************************************************/
static void senxorTask_Init(void)
{
	ESP_LOGI(MTAG,MAIN_INIT_QUEUE);

	senxorFrameQueue = xQueueCreate(THERMAL_FRAME_BUFFER_NO, sizeof(senxorFrame*));
	tvCustQueue = xQueueCreate(16, sizeof(uint16_t));
	extern void tvDiagStart(void);
	tvDiagStart();
	if( senxorFrameQueue == 0 )
	{
		vTaskDelete(NULL);
	}

}
