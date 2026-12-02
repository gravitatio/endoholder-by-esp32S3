#include <Arduino.h>
#include "rt/runtime.h"
void setup() { rt::startRuntime(); }
void loop() { vTaskDelay(pdMS_TO_TICKS(1000)); }
