#pragma once

// C-callable entry points into the C++ app, used by Core/Src/main.c.

#ifdef __cplusplus
extern "C" {
#endif

void app_start(void);
void app_loop(void);

#ifdef __cplusplus
}
#endif
