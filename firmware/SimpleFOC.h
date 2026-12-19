// SimpleFOC.h for the native firmware build: only the parts the bench firmware uses (the full umbrella header
// pulls SPI/I2C sensors that need the Arduino SPI/Wire libraries). Same classes, same sources.
#pragma once
#include "BLDCMotor.h"
#include "sensors/HallSensor.h"
#include "sensors/Encoder.h"
#include "drivers/BLDCDriver6PWM.h"
#include "current_sense/LowsideCurrentSense.h"
#include "StepperMotor.h"
#include "drivers/StepperDriver4PWM.h"
#include "current_sense/InlineCurrentSense.h"
#include "communication/Commander.h"
#include "communication/SimpleFOCDebug.h"
