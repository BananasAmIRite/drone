#pragma once

// C-callable entry point into the C++ app, used by Core/Src/main.c.

#ifdef __cplusplus
extern "C" {
#endif

// Creates the app's threads. Call between osKernelInitialize() and osKernelStart().
void app_start(void);

#ifdef __cplusplus
}
#endif
