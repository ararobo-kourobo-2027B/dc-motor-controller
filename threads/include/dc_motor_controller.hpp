#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "dc_motor_controller_config.hpp"
#include "tx_api.h"

UINT dc_motor_controller_init(VOID *memory_ptr);
UINT can_communicator(VOID *memory_ptr);
#ifdef __cplusplus
}
#endif