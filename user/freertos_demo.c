#include "stm32f10x.h"                  // Device header
#include "FreeRTOS.h"
#include "Task.h" 
#include "freertos_demo.h"
#include "queue.h"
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

uint8_t  Num;
int16_t AX, AY, AZ, GX, GY, GZ;
int8_t PWML, PWMR;
float SpeedL, SpeedR;
uint8_t TimerErrorFlag;
uint16_t TimerCount;
uint8_t KeyNum;
volatile uint8_t RunFlag;

float AngleGyro;
float AngleAcc;
volatile float Angle;
float LeftSpeed,RightSpeed;
float AveSpeed,DifSpeed;

int16_t LeftPWM,RightPWM;
int16_t AvePWM;
volatile int16_t DifPWM;

PID_t AnglePID = {
    .Kp = 5,
	.Ki = 0.1,
	.Kd = 5,
	
	.OutMax = 100,
	.OutMin = -100,
	
	.OutOffset = 3,
	
	.ErrorIntMax = 600,
	.ErrorIntMin = -600,
};

PID_t SpeedPID = {
    .Kp = 2,
	.Ki = 0.05,
	.Kd = 0,
	
	.OutMax = 20,
	.OutMin = -20,
	
	.ErrorIntMax = 150,
	.ErrorIntMin = -150,
};

PID_t TurnPID = {
    .Kp = 4,
	.Ki = 3,
	.Kd = 0,
	
	.OutMax = 50,
	.OutMin = -50,
	
	.ErrorIntMax = 20,
	.ErrorIntMin = -20,
};

typedef enum {
    CMD_SRC_NONE = 0,
    CMD_SRC_NRF,
    CMD_SRC_BT
} CmdSrc_t;

typedef struct {
    int8_t LV,LH,RV,RH;
	uint8_t KEY;
	CmdSrc_t src;
	uint32_t tick;
} ParamCmd_t;

static ParamCmd_t LastCmd;
static uint32_t PlotCount;

#define CMD_TIMEOUT_MS 300

TaskHandle_t start_task_handle;
TaskHandle_t task1_handle;
TaskHandle_t task2_handle;
TaskHandle_t task3_handle;
TaskHandle_t task4_handle;
TaskHandle_t task5_handle;

QueueHandle_t Queue;

static uint8_t StartBalance(void)
{
	if (Angle > 30.0f || Angle < -30.0f)
	{
		return 0;
	}

	taskENTER_CRITICAL();
	PID_Init(&AnglePID);
	PID_Init(&SpeedPID);
	PID_Init(&TurnPID);
	RunFlag = 1;
	taskEXIT_CRITICAL();

	return 1;
}

static void StopBalance(void)
{
	taskENTER_CRITICAL();
	RunFlag = 0;
	PID_Init(&AnglePID);
	PID_Init(&SpeedPID);
	PID_Init(&TurnPID);
	taskEXIT_CRITICAL();
}

static int16_t AtoiSafe(char *s, int16_t def)
{
	return (s != NULL) ? (int16_t)atoi(s) : def;
}

static int8_t ClampI8(int16_t v)
{
	if (v > 127) return 127;
	if (v < -127) return -127;
	return (int8_t)v;
}

static void BlueSerial_Parse(ParamCmd_t *cmd, uint8_t *updated)
{
	char *Tag = strtok(BlueSerial_RxPacket, ",");
	if (Tag == NULL) return;

	if (strcmp(Tag, "key") == 0)
	{
		char *Name = strtok(NULL, ",");
		char *Action = strtok(NULL, ",");

		if (Name == NULL) return;
		if (Action != NULL && atoi(Action) == 0) return;

		if (strcmp(Name, "start") == 0)
		{
			StartBalance();
		}
		else if (strcmp(Name, "stop") == 0)
		{
			StopBalance();
		}
	}
	else if (strcmp(Tag, "joystick") == 0)
	{
		cmd->LH = ClampI8(AtoiSafe(strtok(NULL, ","), 0));
		cmd->LV = ClampI8(AtoiSafe(strtok(NULL, ","), 0));
		cmd->RH = ClampI8(AtoiSafe(strtok(NULL, ","), 0));
		cmd->RV = ClampI8(AtoiSafe(strtok(NULL, ","), 0));
		cmd->src = CMD_SRC_BT;
		*updated = 1;
	}
	else if (strcmp(Tag, "slider") == 0)
	{
		char *Name = strtok(NULL, ",");
		char *Value = strtok(NULL, ",");
		float v;

		if (Name == NULL || Value == NULL) return;
		v = atof(Value);

		taskENTER_CRITICAL();
		if (strcmp(Name, "AngleKp") == 0) AnglePID.Kp = v;
		else if (strcmp(Name, "AngleKi") == 0) AnglePID.Ki = v;
		else if (strcmp(Name, "AngleKd") == 0) AnglePID.Kd = v;
		else if (strcmp(Name, "SpeedKp") == 0) SpeedPID.Kp = v;
		else if (strcmp(Name, "SpeedKi") == 0) SpeedPID.Ki = v;
		else if (strcmp(Name, "SpeedKd") == 0) SpeedPID.Kd = v;
		else if (strcmp(Name, "TurnKp") == 0) TurnPID.Kp = v;
		else if (strcmp(Name, "TurnKi") == 0) TurnPID.Ki = v;
		else if (strcmp(Name, "TurnKd") == 0) TurnPID.Kd = v;
		else if (strcmp(Name, "AnglePIDOutOffset") == 0) AnglePID.OutOffset = v;
		taskEXIT_CRITICAL();
	}
}

void freertos_demo(void)
{
	Queue = xQueueCreate(1, sizeof(ParamCmd_t));
	xTaskCreate( (TaskFunction_t) start_task,
                 (char * )"start_task",
                 (configSTACK_DEPTH_TYPE) START_TASK_STACK_SIZE,
                 (void *) NULL,
                 (UBaseType_t) START_TASK_PRIO,
                 (TaskHandle_t *) &start_task_handle);
		vTaskStartScheduler();	

}

void start_task( void * pvParameters )
{
	taskENTER_CRITICAL();        //进入临界区
   	xTaskCreate( (TaskFunction_t) task1,
                 (char * )"task1",
                 (configSTACK_DEPTH_TYPE) TASK1_STACK_SIZE,
                 (void *) NULL,
                 (UBaseType_t) TASK1_PRIO,
                 (TaskHandle_t *) &task1_handle);
				 
	xTaskCreate( (TaskFunction_t) task2,
                 (char * )"task2",
                 (configSTACK_DEPTH_TYPE) TASK2_STACK_SIZE,
                 (void *) NULL,
                 (UBaseType_t) TASK2_PRIO,
                 (TaskHandle_t *) &task2_handle);
				 
	xTaskCreate( (TaskFunction_t) task3,
                 (char * )"task3",
                 (configSTACK_DEPTH_TYPE) TASK3_STACK_SIZE,
                 (void *) NULL,
                 (UBaseType_t) TASK3_PRIO,
                 (TaskHandle_t *) &task3_handle);
				 
	xTaskCreate( (TaskFunction_t) task4,
                 (char * )"task4",
                 (configSTACK_DEPTH_TYPE) TASK4_STACK_SIZE,
                 (void *) NULL,
                 (UBaseType_t) TASK4_PRIO,
                 (TaskHandle_t *) &task4_handle);
				
	xTaskCreate( (TaskFunction_t) task5,
                 (char * )"task5",
                 (configSTACK_DEPTH_TYPE) TASK5_STACK_SIZE,
                 (void *) NULL,
                 (UBaseType_t) TASK5_PRIO,
                 (TaskHandle_t *) &task5_handle);
				
	taskEXIT_CRITICAL();  //退出临界区	
	vTaskDelete(NULL);
			 
}

void task1( void * pvParameters )
{
       for (;;)
	   {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
			
		MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);

		GY -=9;
		
		float a = 0.01;
			
		AngleAcc = -atan2(AX, AZ) /3.14159 * 180;
		AngleGyro = Angle + GY / 32768.0 * 2000 * 0.01;
		Angle = a * AngleAcc + (1-a) * AngleGyro;
		
		if(Angle > 50 || Angle < -50)
		{
			if (RunFlag)
			{
				StopBalance();
			}
		}
		
		if(RunFlag)
		{
		    AnglePID.Actual = Angle;
			PID_Update(&AnglePID);
			AvePWM = -AnglePID.Out;
			
			LeftPWM = AvePWM + DifPWM / 2;
			RightPWM = AvePWM -	DifPWM / 2;
		
			if(LeftPWM > 100){LeftPWM = 100;}else if (LeftPWM < -100){LeftPWM = -100;}
			if(RightPWM > 100){RightPWM = 100;}else if (RightPWM < -100){RightPWM = -100;}
			
		    Motor_SetPWM(1, LeftPWM);
			Motor_SetPWM(2, RightPWM);
		}
		else
		{
		    Motor_SetPWM(1, 0);
			Motor_SetPWM(2, 0);
		}

	}
}

void task2( void * pvParameters )
{
	 for (;;)
	   {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		   
			ParamCmd_t cmd;
             if (xQueueReceive(Queue, &cmd, 0) == pdTRUE)
          {
              SpeedPID.Target = cmd.LV / 25.0f;
              TurnPID.Target = cmd.RH / 25.0f;
          }
		   
			LeftSpeed = Encoder_Get(1) / 44.0 / 0.05 / 9.27666;
			RightSpeed = Encoder_Get(2) / 44.0 / 0.05 / 9.27666;
		   
			
			AveSpeed = (LeftSpeed + RightSpeed) / 2.0;
			DifSpeed = (LeftSpeed - RightSpeed);
			
			if(RunFlag)
			{
			    SpeedPID.Actual = AveSpeed;
				PID_Update(&SpeedPID);
				AnglePID.Target = SpeedPID.Out;
				
				TurnPID.Actual = DifSpeed;
				PID_Update(&TurnPID);
				DifPWM = TurnPID.Out;
			}

	    }
}

void task3( void * pvParameters )
{
	for(;;)
	{
		ParamCmd_t cmd = {0};
		uint8_t updated = 0;

		if(NRF24L01_Receive() == 1)
		{
			uint8_t ID = NRF24L01_RxPacket[0];
			
			if(ID == 0x00 || ID == 0x01)
			{
				if(ID ==0x01)
				{
				    NRF24L01_TxPacket[0] = 0x02;
					NRF24L01_TxPacket[1] = (int8_t)LeftPWM;
					NRF24L01_TxPacket[2] = (int8_t)RightPWM;
					*(float *)&NRF24L01_TxPacket[4] = (float)Angle;
					*(float *)&NRF24L01_TxPacket[8] = LeftSpeed;
					*(float *)&NRF24L01_TxPacket[12] = RightSpeed;
					
					NRF24L01_Send();
				}
			
				cmd.LV = (int8_t)NRF24L01_RxPacket[2];
				cmd.RH = (int8_t)NRF24L01_RxPacket[3];
				cmd.KEY = NRF24L01_RxPacket[5];
				cmd.src = CMD_SRC_NRF;
				updated = 1;
			}
		}
				
        if (BlueSerial_RxFlag == 1)
		{
			BlueSerial_Parse(&cmd, &updated);
			BlueSerial_RxFlag = 0;
		}

		if (updated)
		{
			LastCmd = cmd;
			LastCmd.tick = xTaskGetTickCount();
		}

		if (xTaskGetTickCount() - LastCmd.tick > pdMS_TO_TICKS(CMD_TIMEOUT_MS))
		{
			LastCmd.LV = 0;
			LastCmd.RH = 0;
		}

		xQueueOverwrite(Queue, &LastCmd);

		if (++PlotCount >= 5)
		{
			PlotCount = 0;
			BlueSerial_Printf("[plot,%f,%f]", TurnPID.Target, DifSpeed);
		}

		vTaskDelay(10);
	}
}

void task4( void * pvParameters )
{
	for(;;)
	{
 		OLED_Clear();
		OLED_Printf(0, 0, OLED_6X8, "  Angle");
		OLED_Printf(0, 8, OLED_6X8, "P:%05.2f", AnglePID.Kp);
		OLED_Printf(0, 16, OLED_6X8, "I:%05.2f", AnglePID.Ki);
		OLED_Printf(0, 24, OLED_6X8, "D:%05.2f", AnglePID.Kd);
		OLED_Printf(0, 32, OLED_6X8, "T:%+05.1f", AnglePID.Target);
		OLED_Printf(0, 40, OLED_6X8, "A:%+05.1f", (float)Angle);
		OLED_Printf(0, 48, OLED_6X8, "O:%+05.0f", AnglePID.Out);
		OLED_Printf(50, 0, OLED_6X8, "Speed");
		OLED_Printf(50, 8, OLED_6X8, ":%05.2f", SpeedPID.Kp);
		OLED_Printf(50, 16, OLED_6X8, ":%05.2f", SpeedPID.Ki);
		OLED_Printf(50, 24, OLED_6X8, ":%05.2f", SpeedPID.Kd);
		OLED_Printf(50, 32, OLED_6X8, ":%+05.1f", SpeedPID.Target);
		OLED_Printf(50, 40, OLED_6X8, ":%+05.1f", AveSpeed);
		OLED_Printf(50, 48, OLED_6X8, ":%+05.0f", SpeedPID.Out);
		OLED_Update();
        vTaskDelay(100);		
	}
}

void task5( void * pvParameters )
{
	for(;;)
	{
 		KeyNum = Key_GetNum();
		if(KeyNum == 1)
		{
		   if(RunFlag == 0)
		   {
			   StartBalance();
		   }
		   else
		   {
			   StopBalance();
		   }
		}
       vTaskDelay(20);	
	}		
}

void TIM1_UP_IRQHandler(void)
{
	static uint16_t Count0, Count1;
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		
		Key_Tick();
		
		Count0++;
		if(Count0 >= 10)
		{
			Count0 = 0;
          vTaskNotifyGiveFromISR(task1_handle, &xHigherPriorityTaskWoken);
		}
			
		Count1++;
		if(Count1 >=50)
		{
			Count1 = 0;
          vTaskNotifyGiveFromISR(task2_handle, &xHigherPriorityTaskWoken);
		}
		
		if(TIM_GetITStatus(TIM1 ,TIM_IT_Update) == SET)
		{
		    TimerErrorFlag = 1;
			TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		}
		TimerCount = TIM_GetCounter(TIM1);
	}
	 portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
