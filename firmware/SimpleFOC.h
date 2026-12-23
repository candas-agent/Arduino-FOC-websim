// SimpleFOC.h for the native firmware build: only the parts the bench firmware uses (the full umbrella header
// pulls every sensor and driver; the magnetic sensors are included by bench.cpp). Same classes, same sources.
#pragma once
#include "BLDCMotor.h"
#include "sensors/HallSensor.h"
#include "sensors/Encoder.h"
#include "drivers/BLDCDriver6PWM.h"
#include "current_sense/LowsideCurrentSense.h"
#include "StepperMotor.h"
#include "HybridStepperMotor.h"
#include "drivers/BLDCDriver3PWM.h"
#include "drivers/StepperDriver4PWM.h"
#include "current_sense/InlineCurrentSense.h"
#include "communication/Commander.h"
#include "communication/SimpleFOCDebug.h"
