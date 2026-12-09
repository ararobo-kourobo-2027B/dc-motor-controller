#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "include/dc-motor-controller-config.hpp"
#include "tx_api.h"

UINT dc_motor_controller_init(VOID *memory_ptr);

#ifdef __cplusplus
}
#endif