#!/bin/sh
# Build the bench firmware against the motor model, for the PC or for the browser.
#   ./build.sh <Arduino-FOC checkout> <Arduino-FOC-drivers checkout> <sensor> [web]
#     sensor: hall | encoder | magnetic | sensorless (three phase motor, 6PWM, low side current sense)
#             stepper_encoder | stepper_magnetic (two phase stepper motor, 4PWM, inline current sense)
#             hybrid_encoder | hybrid_magnetic (the same motor on a three phase driver: HybridStepperMotor, 3PWM)
#     magnetic: SPI, I2C, analog or PWM sensor, chosen at the start-up (parameter mag_if)
#   SUFFIX=-name ./build.sh ...: another library version beside the first one (simfw_<sensor>-name), see LIBS in web/index.html
#     native: ./simfw_<sensor> (console, scripts, see README.md)
#     web:    web/simfw_<sensor>.js (WebAssembly embedded; needs Emscripten: source <emsdk>/emsdk_env.sh)
# The library is compiled unmodified; only its lowest layer (PWM, ADC, pins, SPI, time) is replaced by sim/simfw.cpp.
set -e
[ "$1" = list ] && { echo hall encoder magnetic sensorless stepper_encoder stepper_magnetic hybrid_encoder hybrid_magnetic; exit 0; }  # ./build.sh list
LIB=${1:?path to the Arduino-FOC checkout}
DRV=${2:?path to the Arduino-FOC-drivers checkout}
SENSOR=${3:?sensor: hall, encoder, magnetic or sensorless}
TARGET=${4:-native}
cd "$(dirname "$0")"
S=$LIB/src
D=$DRV/src
M=ext/arduino-foc-sim/sim/model   # motor and power stage model (Arduino-FOC-sim)
case "$SENSOR" in
  hall)       DEFS="-DSIM_SENSOR_HALL" ;;
  encoder)    DEFS="-DSIM_SENSOR_ENCODER" ;;
  magnetic)   DEFS="-DSIM_SENSOR_MAGNETIC" ;;
  sensorless) DEFS="" ;;
  stepper_encoder)  DEFS="-DSIM_STEPPER -DSIM_SENSOR_ENCODER" ;;
  stepper_magnetic) DEFS="-DSIM_STEPPER -DSIM_SENSOR_MAGNETIC" ;;
  hybrid_encoder)   DEFS="-DSIM_STEPPER -DSIM_HYBRID -DSIM_SENSOR_ENCODER" ;;
  hybrid_magnetic)  DEFS="-DSIM_STEPPER -DSIM_HYBRID -DSIM_SENSOR_MAGNETIC" ;;
  *) echo "sensor: hall, encoder, magnetic, sensorless, stepper_encoder, stepper_magnetic, hybrid_encoder or hybrid_magnetic"; exit 2 ;;
esac
# power stage: 6PWM inverter + low side current sense (three phase), 4PWM (stepper) or 3PWM (hybrid) + inline current sense
case "$SENSOR" in
  stepper_*) POWER="$S/StepperMotor.cpp $S/drivers/StepperDriver4PWM.cpp $S/current_sense/InlineCurrentSense.cpp" ;;
  hybrid_*)  POWER="$S/HybridStepperMotor.cpp $S/drivers/BLDCDriver3PWM.cpp $S/current_sense/InlineCurrentSense.cpp" ;;
  *)         POWER="$S/drivers/BLDCDriver6PWM.cpp $S/current_sense/LowsideCurrentSense.cpp" ;;
esac
DEFS="$DEFS -DBOARD_SIM -DBENCH_FORCE_SERIAL -DBENCH_SIMULATOR -DBENCH_NO_DEADTIME"
INC="-I firmware -I sim/stub -I sim -I $M -I $S -I $D"
# magnetic sensors of Arduino-FOC-sim (sim/magnetic.h) and its Wire.h; last: Arduino.h and SPI.h are the ones of sim/stub
INC="$INC -I ext/arduino-foc-sim/sim -I ext/arduino-foc-sim/sim/arduino"
case "$TARGET" in
  native) CC=gcc; CXX=g++; OUT=simfw_$SENSOR$SUFFIX ;;
  web)    CC=emcc; CXX=em++; OUT=web/simfw_$SENSOR$SUFFIX.js; mkdir -p web ;;
  *) echo "target: native or web"; exit 2 ;;
esac
# On the boards (GCC) __builtin_signbit() of a negative float is INT_MIN, with Clang / Emscripten it is 1: library code
# that uses the value itself (pull request 529, _sign()) must get the one of the boards.
[ "$TARGET" = web ] && DEFS="$DEFS -D__builtin_signbit(x)=(__builtin_signbit(x)?-2147483647-1:0)"
OBJ=obj/$TARGET/$SENSOR$SUFFIX
mkdir -p $OBJ
OBJS=""
for f in "$S/BLDCMotor.cpp" "$S/common/base_classes/FOCMotor.cpp" "$S/common/base_classes/CurrentSense.cpp" \
  "$S/common/base_classes/Sensor.cpp" "$S/common/foc_utils.cpp" "$S/common/lowpass_filter.cpp" "$S/common/pid.cpp" \
  "$S/common/time_utils.cpp" "$S/communication/SimpleFOCDebug.cpp" "$S/communication/Commander.cpp" \
  $POWER "$S/sensors/HallSensor.cpp" \
  "$S/sensors/Encoder.cpp" "$S/sensors/MagneticSensorSPI.cpp" \
  "$S/sensors/MagneticSensorI2C.cpp" "$S/sensors/MagneticSensorAnalog.cpp" "$S/sensors/MagneticSensorPWM.cpp" \
  "$D/encoders/smoothing/SmoothingSensor.cpp" "$D/encoders/MXLEMMING_observer/MXLEMMINGObserverSensor.cpp" \
  firmware/bench.cpp firmware/hall_glitch.cpp firmware/hall_table.cpp firmware/main.cpp \
  $M/plant.cpp $M/stepper.cpp sim/simfw.cpp; do
  o=$OBJ/$(echo "$f" | tr '/.' '__').o
  $CXX -O2 -std=c++17 -ffp-contract=off -Wno-unused-result $DEFS $INC -c "$f" -o "$o"
  OBJS="$OBJS $o"
done
if [ "$TARGET" = native ]; then
  $CXX -o $OUT $OBJS
else
  $CXX -O2 -o $OUT $OBJS -sMODULARIZE=1 -sEXPORT_NAME=createSim -sSINGLE_FILE=1 -sALLOW_MEMORY_GROWTH=1 \
    -sENVIRONMENT=web -sEXPORTED_RUNTIME_METHODS=ccall,cwrap,UTF8ToString,HEAPF32 \
    -sEXPORTED_FUNCTIONS=_sim_init,_sim_cmd,_sim_run,_sim_samples,_sim_stride,_sim_output,_sim_status,_sim_set,_sim_get,_sim_params,_sim_scope_req,_sim_scope,_malloc,_free
fi
echo "built $(pwd)/$OUT"
