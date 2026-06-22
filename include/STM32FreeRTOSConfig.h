#ifndef STM32_FREE_RTOS_CONFIG_H
#define STM32_FREE_RTOS_CONFIG_H

// Include default config first
#include "FreeRTOSConfig_Default.h"

// Ensure configUSE_TRACE_FACILITY is enabled
#undef configUSE_TRACE_FACILITY
#define configUSE_TRACE_FACILITY 1

// Include the Tracealyzer Recorder at the very end of FreeRTOSConfig
#include <trcRecorder.h>

#endif /* STM32_FREE_RTOS_CONFIG_H */
