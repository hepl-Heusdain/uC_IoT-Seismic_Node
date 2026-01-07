/*
 * app_peripherals.c
 *
 *  Created on: Jan 6, 2026
 *      Author: marvi
 */

#include "app_shared.h"


/* Helper: BCD conversions */
static uint8_t decToBcd(uint8_t val) { return ((val / 10) << 4) | (val % 10); }
static uint8_t bcdToDec(uint8_t val) { return ((val >> 4) * 10) + (val & 0x0F); }


void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	if (GPIO_Pin == SYSbtn_Pin){
		static uint32_t last_btn_tick = 0;
		uint32_t current_tick = HAL_GetTick();
		if ((current_tick - last_btn_tick) > BTN_DEBOUNCE_TIME) {
			osSignalSet(defaultTaskHandle, SYS_BTN_SIGNAL);
			last_btn_tick = current_tick;
			}
		}
//	appLog("[SYS] External Interrupt Triggered\r\n");
	}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc){
	if (hadc->Instance == ADC1)
		osSignalSet(AdcConvertHandle, ADC_BUF_READY);
	}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart){
	if(huart->Instance == USART3)
		osSignalSet(logMessageTaskHandle, UART_TX_SIGNAL);
	}

void RTC_WriteTime(rtc_time_t* t){
	uint8_t buf[7];
	buf[0] = decToBcd(t->sec);
	buf[1] = decToBcd(t->min);
	buf[2] = decToBcd(t->hour);
	buf[3] = decToBcd(t->wday);
	buf[4] = decToBcd(t->day);
	buf[5] = decToBcd(t->month);
	buf[6] = decToBcd(t->year);

	I2C_Access(OP_WRITE, RTC_I2C_ADDR, 0x00, I2C_MEMADD_SIZE_8BIT, buf, 7);
	appLog("[RTC] Time updated to 20%02d-%02d-%02d %02d:%02d:%02d\r\n", t->year, t->month, t->day, t->hour, t->min, t->sec);
	}

void RTC_GetTime(rtc_time_t* t){
	uint8_t buf[7];
	xEventGroupWaitBits(sysEventGroup, SYS_BIT_TIME_SYNC, pdFALSE, pdTRUE, osWaitForever);
	I2C_Access(OP_READ, RTC_I2C_ADDR, 0x00, I2C_MEMADD_SIZE_8BIT, buf, 7);

	t->sec   = bcdToDec(buf[0] & 0x7F);
	t->min   = bcdToDec(buf[1]);
	t->hour  = bcdToDec(buf[2]);
	t->wday  = bcdToDec(buf[3]);
	t->day   = bcdToDec(buf[4]);
	t->month = bcdToDec(buf[5]);
	t->year  = bcdToDec(buf[6]);
	}

void Starti2cGatekeeperTask(void const* argument){
	osEvent evt;
	i2cMail_t* mail;
	appLog("[I2C] Gatekeeper Online\r\n");

	while(1){
		evt = osMailGet(i2cMailHandle, osWaitForever);
		if(evt.status == osEventMail){
			mail = (i2cMail_t*)evt.value.p;

			if(mail->op == OP_WRITE){
				if(HAL_I2C_Mem_Write(&hi2c2, mail->devAddr, mail->regAddr, mail->memAddSize, mail->pData, mail->len, 100) != HAL_OK)
					appLog("[RTC] I2C Write Fail\r\n");	}
			else if(mail->op == OP_READ){
				if (HAL_I2C_Mem_Read(&hi2c2, mail->devAddr, mail->regAddr, mail->memAddSize, mail->pData, mail->len, 100) != HAL_OK)
					appLog("[RTC] I2C Read Fail\r\n");	}
				/* Notify calling task that transfer is done */
			if(mail->clientTask != NULL)		osSignalSet(mail->clientTask, I2C_DONE_SIGNAL);
			osMailFree(i2cMailHandle, mail);	}
		}
	}

/**
* @brief Function implementing the heartBeatTask thread.
* @param argument: Not used
* @retval None
*/
void StartHeartBeatTask(void const * argument){
	uint32_t previousWakeTime;
	while(1){
		waitForRunSignal();
		previousWakeTime = osKernelSysTick();
		HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
		osDelayUntil(&previousWakeTime, HEARTBEAT_INTERVAL);	}
	}

void I2C_Access(opcode_t op, uint16_t devAddr, uint16_t regAddr, uint16_t memAddSize, uint8_t* data, uint16_t len){
	i2cMail_t* mail = (i2cMail_t*)osMailAlloc(i2cMailHandle, osWaitForever);
	if(mail == NULL){
		appLog("[I2C] Error: Mail allocation failed\r\n");
		return;	}

	mail->op=op;
	mail->devAddr = devAddr;
	mail->regAddr = regAddr;
	mail->memAddSize = memAddSize;
	mail->pData = data;
	mail->len = len;
	mail->clientTask = osThreadGetId();

	osMailPut(i2cMailHandle, mail);
	osSignalWait(I2C_DONE_SIGNAL, osWaitForever);
	}
