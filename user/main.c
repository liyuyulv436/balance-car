#include "stm32f10x.h"                  // Device header
#include "FreeRTOS.h"
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "MPU6050.h"
#include "Motor.h"
#include "Encoder.h"
#include "Serial.h"
#include "BlueSerial.h"
#include <math.h>
#include "PID.h"
#include "NRF24L01.h"
#include <string.h>
#include <stdlib.h>
#include "freertos_demo.h"

int main (void)
{
	OLED_Init();
	LED_Init();
	Timer_Init();
	Key_Init();
	MPU6050_Init();
	Motor_Init();
	Encoder_Init();
	Serial_Init();
	BlueSerial_Init();
	NRF24L01_Init();
	
    freertos_demo();				 			 
	
	while (1)
	{
		
	}
}