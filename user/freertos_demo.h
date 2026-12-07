#ifndef _FREERTOS_H
#define _FREERTOS_H

void freertos_demo(void);

void start_task( void * pvParameters );
#define START_TASK_STACK_SIZE 128
#define START_TASK_PRIO       1

void task1( void * pvParameters );
#define TASK1_STACK_SIZE 256
#define TASK1_PRIO       5

void task2( void * pvParameters );
#define TASK2_STACK_SIZE 256
#define TASK2_PRIO       4

void task3( void * pvParameters );
#define TASK3_STACK_SIZE 512
#define TASK3_PRIO       3

void task4( void * pvParameters );
#define TASK4_STACK_SIZE 512
#define TASK4_PRIO       2

void task5( void * pvParameters );
#define TASK5_STACK_SIZE 128
#define TASK5_PRIO       1

#endif