/*
 * app_processing.c
 *
 *  Created on: Jan 6, 2026
 *      Author: marvi
 */

#include "app_shared.h"


	/* global variables */
uint16_t adcBuffer[ADC_SAMPLES];
#if ARITH_AVG
float avg_gx = 0.0f;
float avg_gy = 0.0f;
float avg_gz = 0.0f;
#endif
float avg_sq_gx = 0.0f;
float avg_sq_gy = 0.0f;
float avg_sq_gz = 0.0f;

void JSONsubstring(const char* json, const char* key, char* out_val, size_t max_len){
	char searchKey[32];
	snprintf(searchKey, sizeof(searchKey), "\"%s\"", key);
	char* pos = strstr(json, searchKey);			// Search key position in JSON
		/* Return if key doesn't exist */
	if(!pos){
		out_val[0] = '\0';
		return;	}
		/* move past key and find colon */
	pos += strlen(searchKey);
	if(!(pos=strchr(pos, ':'))){
		out_val[0] = '\0';
		return;	}
	pos++;
		/* Skip whitespace */
	while((*pos ==  ' ' || *pos == '\"' || *pos == '\t') && *pos != '\0')		pos++;
		/* Copy until closing symbol */
	size_t i = 0;
	while(*pos != '\0' && *pos != '\"' && *pos != ',' && *pos != '}' && i < max_len-1)		out_val[i++] = *pos++;
	out_val[i] = '\0';
	}

void msgProcess(const char* data){
	msgMail_t* mail = (msgMail_t*)osMailAlloc(msgMailHandle, 0);
	if(mail == NULL){
		appLog("[MSG] Mail queue full, dropping message\r\n");
		return;	}
	strncpy(mail->buffer, data, MSG_MAX_STR_LEN-1);
	mail->buffer[MSG_MAX_STR_LEN-1] = '\0';
	osMailPut(msgMailHandle, mail);
	}

void StartJsonProcessingTask(void const* argument){
	char tempVal_buf[32];
	char id_buf[32];
	char ip_buf[16];
	msgType_t currMsgType;
	osEvent evt;
	appLog("[MSG] Network JSON message processing online\r\n");

	while(1){
		if ((evt = osMailGet(msgMailHandle, osWaitForever)).status == osEventMail){
			msgMail_t* mail = (msgMail_t*)evt.value.p;
			if (mail != NULL){
				mail->buffer[sizeof(mail->buffer)-1] = '\0';
				currMsgType = MSG_TYPE_UNKNOWN;
					/* Message type determination */
				JSONsubstring(mail->buffer, "type", tempVal_buf, sizeof(tempVal_buf));
				if(strcmp(tempVal_buf, "data") == 0)		currMsgType = MSG_TYPE_DATA;
				else if (strcmp(tempVal_buf, "presence") == 0)		currMsgType = MSG_TYPE_PRESENCE;

					/* Message processing */
				switch(currMsgType){
				case MSG_TYPE_PRESENCE:
					JSONsubstring(mail->buffer, "id", id_buf, sizeof(id_buf));
					JSONsubstring(mail->buffer, "ip", ip_buf, sizeof(ip_buf));
						/* Validate received IP address */
					struct sockaddr_in sa_check;
					if(strlen(ip_buf) > 0 && inet_pton(AF_INET, ip_buf, &(sa_check.sin_addr)) == 1){
						osMutexWait(ipConfigMutexHandle, osWaitForever);
							/* check if peer exists/update timestamp */
						int found_idx = -1;
						for(int i = 0; i < ip_count; i++)
							if(strncmp(peerList[i].ip, ip_buf, 16) == 0){
								found_idx = i;
								break;	}
							/* update known peer timestamp */
						if(found_idx >=0)		peerList[found_idx].last_seen = HAL_GetTick();
						else if(ip_count < MAX_TARGET_IPS){
							strncpy(peerList[ip_count].ip, ip_buf, 16);
							peerList[ip_count].ip[15] = '\0';
							peerList[ip_count].last_seen = HAL_GetTick();
							ip_count++;
							appLog("[MSG] Found peer: %s @ %s\r\n", id_buf, ip_buf);	}
						osMutexRelease(ipConfigMutexHandle);	}
					else if (strlen(ip_buf) > 0)		appLog("[MSG] Invalid IP, ignored: %s\r\n", ip_buf);
					break;

				case MSG_TYPE_ALERT:
					appLog("[MSG] Quake alert signaled on broadcast\r\n");
					break;

				default:
					appLog("[MSG] Message type unknown: %s\r\n", tempVal_buf);
					break;
					}
				osMailFree(msgMailHandle, mail);
				}
			}
		}
	}

/**
* @brief Function implementing the AdcConvertion thread.
* @param argument: Not used
* @retval None
*/
void StartAdcConvert(void const * argument){
  /* USER CODE BEGIN StartAdcConvert */
	uint16_t sum_x, sum_y, sum_z;
	float inst_gx, inst_gy, inst_gz;

	static float hist_x[MOVING_AVR_WINDOW] = {0};
	static float hist_y[MOVING_AVR_WINDOW] = {0};
	static float hist_z[MOVING_AVR_WINDOW] = {0};
	uint8_t hist_idx = 0;
#if ARITH_AVG
	static float win_sum_x = 0;
	static float win_sum_y = 0;
	static float win_sum_z = 0;
#endif
	static float win_sq_sum_x = 0;
	static float win_sq_sum_y = 0;
	static float win_sq_sum_z = 0;

	static const float ACCEL_SCALE_FACTOR = VCC / (SAMPLES_PER_CHANNEL * ADC_RES * SENSITIVITY);
	static const float ACCEL_OFFSET_XY = ZERO_G_BIAS / SENSITIVITY;
	static const float ACCEL_OFFSET_Z = Z_BIAS / SENSITIVITY;
	static const float INV_MOVING_AVG_WINDOW = 1.0f / MOVING_AVR_WINDOW;

	while(1){
		if (osSignalWait(ADC_BUF_READY, osWaitForever).status == osEventSignal){
			sum_x = sum_y = sum_z = 0;
			for(int i = 0; i < SAMPLES_PER_CHANNEL; i++){
				sum_x += adcBuffer[i*ADC_CHANNELS];
				sum_y += adcBuffer[i*ADC_CHANNELS+1];
				sum_z += adcBuffer[i*ADC_CHANNELS+2];	}

			inst_gx = ((float)sum_x * ACCEL_SCALE_FACTOR) - ACCEL_OFFSET_XY;
			inst_gy = ((float)sum_y * ACCEL_SCALE_FACTOR) - ACCEL_OFFSET_XY;
			inst_gz = ((float)sum_z * ACCEL_SCALE_FACTOR) - ACCEL_OFFSET_Z;
#if ARITH_AVG
			win_sum_x -= hist_x[hist_idx];
			win_sum_y -= hist_y[hist_idx];
			win_sum_z -= hist_z[hist_idx];
#endif
			win_sq_sum_x -= hist_x[hist_idx] * hist_x[hist_idx];
			win_sq_sum_y -= hist_y[hist_idx] * hist_y[hist_idx];
			win_sq_sum_z -= hist_z[hist_idx] * hist_z[hist_idx];

			hist_x[hist_idx] = inst_gx;
			hist_y[hist_idx] = inst_gy;
			hist_z[hist_idx] = inst_gz;
#if ARITH_AVG
			win_sum_x += hist_x[hist_idx];
			win_sum_y += hist_y[hist_idx];
			win_sum_z += hist_z[hist_idx];
#endif
			win_sq_sum_x += hist_x[hist_idx] * hist_x[hist_idx];
			win_sq_sum_y += hist_y[hist_idx] * hist_y[hist_idx];
			win_sq_sum_z += hist_z[hist_idx] * hist_z[hist_idx];

			hist_idx++;
			if(hist_idx >= MOVING_AVR_WINDOW)
				hist_idx = 0;

#if ARITH_AVG
			avg_gx = win_sum_x * INV_MOVING_AVG_WINDOW;
			avg_gy = win_sum_y * INV_MOVING_AVG_WINDOW;
			avg_gz = win_sum_z * INV_MOVING_AVG_WINDOW;
#endif
			avg_sq_gx = sqrtf(win_sq_sum_x * INV_MOVING_AVG_WINDOW);
			avg_sq_gy = sqrtf(win_sq_sum_y * INV_MOVING_AVG_WINDOW);
			avg_sq_gz = sqrtf(win_sq_sum_z * INV_MOVING_AVG_WINDOW);

				/* /!\ Thread stack size must be increased by 128 is using this function */
			//appLog("[ADC] X:%.2f Y:%.2f Z:%.2f\r\n", avg_sq_gx, avg_sq_gy, avg_sq_gz);
			HAL_GPIO_TogglePin(GPIOB, LD1_Pin);	}
		}
	}
