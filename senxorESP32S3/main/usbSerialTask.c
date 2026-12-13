/*****************************************************************************
 * @file     usbSerialTask.c
 * @version  1.00
 * @brief    USB CDC Task
 * @date	 23 Apr 2024
 * @author	 Meridian Innovations
 ******************************************************************************/
#include "usbSerialTask.h"
#include "SenXorLib.h"
#include "class/cdc/cdc_device.h"
#include "projdefs.h"
#include "esp_timer.h"
#include "tvTiming.h"
static uint32_t tvFlushDone = 0, tvFlushUs = 0, tvDropped = 0;
#include "device/usbd_pvt.h"
#include "freertos/semphr.h"
extern void tvWedgeNow(uint32_t reason, uint32_t age_ms);

/*
 * Frames go out from the TinyUSB task only. TinyUSB's DWC2 driver keeps endpoint state and the
 * TX-FIFO-empty interrupt mask without locks, so starting transfers from this task as well (the
 * stock firmware does, from the other core) can lose a transfer and stall the port for good.
 * usbSerialTask hands a finished frame over and the TinyUSB task copies it into the CDC FIFO in
 * one piece once there is room, so a command reply is never spliced into a frame either. The
 * transmit-complete callback keeps the FIFO draining and retries a frame that did not fit yet.
 */
#define TV_CDC_EP 2						// CDC data endpoint (DIEPCTL2)
static SemaphoreHandle_t tvTxLock;			// guards tvTxBuf/tvTxLen
static SemaphoreHandle_t tvTxTaken;			// given once the TinyUSB task has copied the frame
static const uint8_t *tvTxBuf;
static uint32_t tvTxLen;					// 0 when no frame is waiting
static volatile uint32_t tvTxQueuedUs;		// when the last frame entered the FIFO
static volatile uint32_t tvTxEmptyUs;		// when the FIFO last ran empty after a frame
static volatile bool tvTxInFlight;

static uint32_t tvTxFree(void)
{
	return tud_cdc_n_write_available(TINYUSB_CDC_ACM_0);
}

static void tvTxPump(void *arg)				// TinyUSB task only
{
	(void)arg;
	xSemaphoreTake(tvTxLock, portMAX_DELAY);
	if (tvTxLen && tvTxFree() >= tvTxLen)
	{
		tud_cdc_n_write(TINYUSB_CDC_ACM_0, tvTxBuf, tvTxLen);
		tvTxLen = 0;
		tvTxQueuedUs = (uint32_t)esp_timer_get_time();
		tvTxInFlight = true;
		xSemaphoreGive(tvTxTaken);
	}
	xSemaphoreGive(tvTxLock);
	tud_cdc_n_write_flush(TINYUSB_CDC_ACM_0);
}

void tud_cdc_tx_complete_cb(uint8_t itf)		// TinyUSB task, after each IN transfer
{
	if (tvTxInFlight && tvTxFree() == CFG_TUD_CDC_TX_BUFSIZE)
	{
		tvTxInFlight = false;
		tvTxEmptyUs = (uint32_t)esp_timer_get_time();
	}
	tvTxPump(NULL);
}

/*
 * Hand a frame to the TinyUSB task and wait until it is in the FIFO, so the caller may reuse the
 * buffer. If the host has the port open but nothing moves for 1.5 s, record the USB state and
 * restart rather than hang; with the port closed the frame is dropped after 200 ms.
 */
static esp_err_t tvUsbSend(const uint8_t *buf, size_t len)
{
	xSemaphoreTake(tvTxTaken, 0);				// clear a stale give
	xSemaphoreTake(tvTxLock, portMAX_DELAY);
	tvTxBuf = buf;
	tvTxLen = len;
	xSemaphoreGive(tvTxLock);
	usbd_defer_func(tvTxPump, NULL, false);

	uint32_t lastFree = tvTxFree(), lastMove = (uint32_t)esp_timer_get_time();
	for (;;)
	{
		if (xSemaphoreTake(tvTxTaken, pdMS_TO_TICKS(20)) == pdTRUE)
		{
			return ESP_OK;
		}
		uint32_t now = (uint32_t)esp_timer_get_time(), f = tvTxFree();
		if (f != lastFree)
		{
			lastFree = f;
			lastMove = now;
			continue;
		}
		bool open = tud_cdc_n_connected(TINYUSB_CDC_ACM_0);
		if ((open && now - lastMove > 1500000u) || (!open && now - lastMove > 200000u))
		{
			xSemaphoreTake(tvTxLock, portMAX_DELAY);
			bool taken = (tvTxLen == 0);
			tvTxLen = 0;						// withdraw the frame
			xSemaphoreGive(tvTxLock);
			if (taken)
			{
				return ESP_OK;
			}
			// An armed IN endpoint means the host has stopped reading (its buffer is full), which
			// is normal; data waiting with nothing armed is the lost-transfer fault.
			bool armed = (*(volatile uint32_t *)(0x60080000u + 0x900u + 0x20u * TV_CDC_EP) & 0x80000000u) != 0;
			if (open && !armed)
			{
				tvWedgeNow(2, (now - lastMove) / 1000);
			}
			return ESP_ERR_TIMEOUT;
		}
	}
}


#include "soc/rtc_cntl_reg.h"
#include "soc/usb_serial_jtag_reg.h"
#include "esp_private/periph_ctrl.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"

/*
 * Opening the port at 1200 baud reboots into the ROM download mode on the built-in
 * USB-Serial/JTAG port, so esptool can flash without the BOOT button (Arduino's
 * "1200 bps touch"). The PHY has to be handed back from USB-OTG first.
 */
static void tvRebootToDownload(void)
{
	periph_module_reset(PERIPH_USB_MODULE);
	periph_module_disable(PERIPH_USB_MODULE);
	CLEAR_PERI_REG_MASK(RTC_CNTL_USB_CONF_REG, RTC_CNTL_SW_HW_USB_PHY_SEL | RTC_CNTL_SW_USB_PHY_SEL | RTC_CNTL_USB_PAD_ENABLE);
	CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_PHY_SEL);
	CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_USB_PAD_ENABLE);
	// Hold D-/D+ low so the host sees a disconnect and enumerates the ROM's port
	gpio_set_direction(GPIO_NUM_19, GPIO_MODE_OUTPUT_OD);
	gpio_set_direction(GPIO_NUM_20, GPIO_MODE_OUTPUT_OD);
	gpio_set_level(GPIO_NUM_19, 0);
	gpio_set_level(GPIO_NUM_20, 0);
	esp_rom_delay_us(100000);
	// Hand the pads to USB-Serial/JTAG so the host enumerates it before the ROM takes over
	SET_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_USB_PAD_ENABLE);
	vTaskDelay(pdMS_TO_TICKS(600));
	REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
	// esp_restart() arms a 1 s RTC watchdog that would throw the ROM out of download mode,
	// so reset the digital system directly (RTC registers, including OPTION1, survive it)
	portDISABLE_INTERRUPTS();
	esp_rom_software_reset_system();
}

static void tvLineCodingChanged(int itf, cdcacm_event_t *event)
{
	if (event->line_coding_changed_data.p_line_coding->bit_rate == 1200)
	{
		tvRebootToDownload();
	}
}

//public:
extern QueueHandle_t senxorFrameQueue;
TaskHandle_t usbSerialTaskHandle = NULL;						//TCP server handler

//private:
EXT_RAM_BSS_ATTR static uint8_t 	mCDCRxbuf[CONFIG_TINYUSB_CDC_RX_BUFSIZE + 1];
EXT_RAM_BSS_ATTR static uint8_t 	mAckBuff[CONFIG_TINYUSB_CDC_RX_BUFSIZE];			//Buffer for returning data to host
EXT_RAM_BSS_ATTR static uint8_t 	mFrameTxBuff[USB_TX_SIZE];							//Buffer holding the thermal data
EXT_RAM_BSS_ATTR static cmdPhaser	cmdPhaserObj;														//Command phaser object

static uint16_t mAckSize = 0;
static uint16_t mMemcpySize = 0;
static uint16_t mMemcpyOffset = 12;
static uint8_t mTxErr = 0;
static uint16_t mTxSize = USB_TX_SIZE;
static uint16_t mTxSizeRemain = USB_TX_SIZE % CONFIG_TINYUSB_CDC_TX_BUFSIZE;
static uint16_t mTxPacketSize = 0;

static void usbSerialTask_Init(void);

/*
 * ***********************************************************************
 * @brief       tinyusb_cdc_rx_callback
 * @param       itf - CDC port
 * 				event - CDC event
 * @return      None
 * @details     RX callback
 **************************************************************************/
static void tinyusb_cdc_rx_callback(int itf, cdcacm_event_t *event)
{
    /* initialization */
    size_t rx_size = 0;


#if CONFIG_MI_EVK_USB_RX_DBG
    esp_err_t ret = tinyusb_cdcacm_read(itf, mCDCRxbuf, CONFIG_TINYUSB_CDC_RX_BUFSIZE, &rx_size);
   
	if (ret == ESP_OK) 
    {
        ESP_LOGI(USBTaskTAG, "Data from channel %d:", itf);
        ESP_LOG_BUFFER_HEXDUMP(USBTaskTAG, mCDCRxbuf, rx_size, ESP_LOG_INFO);
		ESP_LOGI(USBTaskTAG, "Size =  %d", rx_size);
    } 
    else 
    {
        ESP_LOGE(USBTaskTAG, "Read error");
    }
#else 
	tinyusb_cdcacm_read(itf, mCDCRxbuf, CONFIG_TINYUSB_CDC_RX_BUFSIZE, &rx_size);		// Read regardless of the result
#endif

	/*
	*	The minimum length of the command is 12 bytes
	*	4 bytes - Delimiter
	*	4 bytes - Command
	*	variable bytes - Data
	*	4 bytes - CRC
	*	Therefore any data received from USB less than 12 bytes is rejected
	*	alongside missing the delimiter character 'X' for data longer than 12 bytes
	*/
	extern void tvCbEnter(const uint8_t *data, size_t len);
	extern void tvCbExit(void);
	if(rx_size > 12)
	{
		tvCbEnter(mCDCRxbuf, rx_size);
		cmdParser_PharseCmd(&cmdPhaserObj, mCDCRxbuf, rx_size);
		mAckSize = cmdParser_CommitCmd(&cmdPhaserObj, mAckBuff);
		if(mAckSize != 0)
		{
			tinyusb_cdcacm_write_queue(itf, mAckBuff, mAckSize);
#if CONFIG_MI_EVK_USB_RX_DBG
			ESP_LOGI(USBTaskTAG, "mAckBuff %s:", mAckBuff);
#endif
			tinyusb_cdcacm_write_flush(itf, 0);			// No blocking here
		}
		cmdParser_Init(&cmdPhaserObj);
		tvCbExit();
	}
	else 
	{
		ESP_LOGW(USBTaskTAG, USBTASK_ERR_RX_LEN_TOO_SHORT);
	}
	

}// tinyusb_cdc_rx_callback

/*
 * ***********************************************************************
 * @brief       usbSerialTask
 * @param       pvParameters - Task arguments
 * @return      None
 * @details     USB Serial Task
 **************************************************************************/
void usbSerialTask(void * pvParameters)
{
	esp_err_t tEspErr = ESP_OK;
    senxorFrame *pSenxorFrameRecObj;
    usbSerialTask_Init();
	
    for(;;)
    {
        if(xQueueReceive(senxorFrameQueue, &pSenxorFrameRecObj, portMAX_DELAY))
        {
			// Send the newest frame only: older ones are stale, and their slots get reused
			while (xQueueReceive(senxorFrameQueue, &pSenxorFrameRecObj, 0) == pdTRUE)
			{
				++tvDropped;
			}
			uint32_t tvDeq = (uint32_t)esp_timer_get_time();
			memcpy(mFrameTxBuff+mMemcpyOffset, pSenxorFrameRecObj->mFrame, mMemcpySize*sizeof(uint16_t));		//Copy received object to buffer
#if TV_TIMING
			{
				uint32_t dbg[TV_DBG_WORDS];
				memcpy(dbg, pSenxorFrameRecObj->mDbg, sizeof(dbg));
				dbg[9] = tvDeq;
				dbg[10] = tvTxEmptyUs;		// previous frame's last byte handed to the USB hardware
				dbg[11] = tvTxEmptyUs - tvTxQueuedUs;	// previous frame's time in the FIFO
				dbg[29] = tvDropped;
				dbg[30] = tvFlushUs;		// previous frame's wait for FIFO room
				memcpy(mFrameTxBuff + 12, dbg, sizeof(dbg));			// payload bytes 0..159, unused by the format
			}
#endif
			sprintf((char *)&mFrameTxBuff[mTxSize - 4], "%04X", getCRC(mFrameTxBuff+4,mTxSize-8));		// length+command+data, not the CRC field itself
			uint32_t tvF0 = (uint32_t)esp_timer_get_time();
			
			tEspErr = tvUsbSend(mFrameTxBuff, mTxSize);
			if(tEspErr != ESP_OK)
			{
				ESP_LOGE(USBTaskTAG, USBTASK_ERR_FLUSH_BUFF, esp_err_to_name(tEspErr));
				++mTxErr;
			}// End if
			tvFlushDone = (uint32_t)esp_timer_get_time();
			tvFlushUs = tvFlushDone - tvF0;
        }// End if
		// The stock firmware stopped capture after 5 failed sends; a reader that stalls briefly
		// would then find the camera stopped, so frames are just dropped instead.
    }// End for
}// usbSerialTask

/*
 * ***********************************************************************
 * @brief       usbSerialTask_Init
 * @param       None
 * @return      None
 * @details     Initialise Task
 **************************************************************************/
static void usbSerialTask_Init(void)
{
    tinyusb_config_cdcacm_t acmCfgObj = {0};
    acmCfgObj.usb_dev = TINYUSB_USBDEV_0;
    acmCfgObj.cdc_port = TINYUSB_CDC_ACM_0;
    acmCfgObj.callback_rx = &tinyusb_cdc_rx_callback;
    acmCfgObj.callback_line_coding_changed = &tvLineCodingChanged;

    tvTxLock = xSemaphoreCreateMutex();
    tvTxTaken = xSemaphoreCreateBinary();
    Drv_USB_CDC_Init(&acmCfgObj);
	cmdParser_Init(&cmdPhaserObj);
	ESP_LOGI(USBTaskTAG, USBTASK_INFO_INIT, xPortGetCoreID());
	ESP_LOGI(USBTaskTAG,MAIN_FREE_RAM " / " MAIN_TOTAL_RAM,heap_caps_get_free_size(MALLOC_CAP_INTERNAL), heap_caps_get_total_size(MALLOC_CAP_INTERNAL));								//Display the total amount of DRAM
	ESP_LOGI(USBTaskTAG,MAIN_FREE_SPIRAM " / " MAIN_TOTAL_SPIRAM,heap_caps_get_free_size(MALLOC_CAP_SPIRAM), heap_caps_get_total_size(MALLOC_CAP_SPIRAM));								//Display the total amount of PSRAM
	usbSerialTask_InitThermalBuff();
}// usbSerialTask_Init

 /******************************************************************************
 * @brief       usbSerialTask_InitThermalBuff
 * @param       pMi48 - MI48 Object
 * @return      none
 * @details     Initialise thermal buffer for USB
 *****************************************************************************/
void usbSerialTask_InitThermalBuff(void)
{
	memset(mAckBuff,0,CONFIG_TINYUSB_CDC_RX_BUFSIZE);
	memset(mFrameTxBuff,0,USB_TX_SIZE);                         // Initialise Frame buffers
	mMemcpySize = 80*63;					// header row + 62 pixel rows (80*64 read past the frame into the CRC field)

	mTxSize = 10256;
	mTxPacketSize = mTxSize; 
	mMemcpyOffset = 12+80*2; 				//(80 words + 4 words)
	
	// Using 10248 (0x2808) byte packet
	mFrameTxBuff[0]=' ';
	mFrameTxBuff[1]=' ';
	mFrameTxBuff[2]=' ';
	mFrameTxBuff[3]='#';
	mFrameTxBuff[4]='2';
	mFrameTxBuff[5]='8';
	mFrameTxBuff[6]='0';
	mFrameTxBuff[7]='8';
	mFrameTxBuff[8]='G';
	mFrameTxBuff[9]='F';
	mFrameTxBuff[10]='R';
	mFrameTxBuff[11]='A';
	// CRC
	mFrameTxBuff[mTxSize-4]='X';
	mFrameTxBuff[mTxSize-3]='X';
	mFrameTxBuff[mTxSize-2]='X';
	mFrameTxBuff[mTxSize-1]='X';

	// Determine if the frame size exceed the limit of CDC buffer size
	if(mTxSize > CONFIG_TINYUSB_CDC_TX_BUFSIZE)
	{
		mTxSizeRemain = mTxSize%CONFIG_TINYUSB_CDC_TX_BUFSIZE;				// Determine the remaining bytes
		mTxPacketSize = CONFIG_TINYUSB_CDC_TX_BUFSIZE;							// Limiting the transfer size
	}
	else
	{
		mTxSizeRemain = 0;
	}// End if-else
				
}// usbSerialTask_InitThermalBuff
