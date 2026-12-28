#include "app_entry.h"

#include "drone_app.hpp"

// Constructed before main(), so before HAL_Init() and the MX_*_Init() calls.
// Anything that touches hardware belongs in DroneApp::start(), not a constructor.
static DroneApp app;

void app_start(void) {
    app.start();
}

void app_loop(void) {
    app.loop();
}
