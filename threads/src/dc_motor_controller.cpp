/**
 * @file dc-motor-controller.cpp
 * @author Ayu Kanai (kni.krab.0830@gmail.com)
 * @brief main thread (motor drive)
 * @version 0.1
 * @date 2026-12-09
 *
 * @copyright Copyright (c) 2026
 *
 */

// this file control encoder,pwm...

#include "dc_motor_controller.hpp"
#include <cstdio>
#include <main.h>

TX_THREAD dc_motor_controller_thread;
void dc_motor_controller(ULONG thread_input);

#define DMC_APP_STACK_SIZE                  256
#define DMC_APP_THREAD_PRIO                 9
#define DMC_APP_THREAD_PREEMPTION_THRESHOLD DMC_APP_THREAD_PRIO
#define DMC_APP_THREAD_TIME_SLICE           TX_NO_TIME_SLICE
#define DMC_APP_THREAD_AUTO_START           TX_AUTO_START
#define DMC_APP_THREAD_DONT_START           TX_DONT_START

UINT dc_motor_controller_init(VOID *memory_ptr) {
  TX_BYTE_POOL *byte_pool = (TX_BYTE_POOL *)memory_ptr;
  CHAR *pointer;
  if (tx_byte_allocate(byte_pool, (VOID **)&pointer, DMC_APP_STACK_SIZE, TX_NO_WAIT) !=
      TX_SUCCESS) {
    printf("DMC pool allocate error\n");
    return APP_ERROR;
  }

  if (tx_thread_create(
          &dc_motor_controller_thread,
          (CHAR *)"DMC Thread",
          dc_motor_controller,
          0,
          pointer,
          DMC_APP_STACK_SIZE,
          DMC_APP_THREAD_PRIO,
          DMC_APP_THREAD_PREEMPTION_THRESHOLD,
          DMC_APP_THREAD_TIME_SLICE,
          DMC_APP_THREAD_AUTO_START
      ) != TX_SUCCESS) {
    printf("DMC thread initalizing error\n");
    return APP_ERROR;
  }

  return APP_SUCCESS;
} // create 完了
// test commmit

void dc_motor_controller(ULONG thread_input) {
  while (1) {
    tx_thread_sleep(100);
    HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
  };
}