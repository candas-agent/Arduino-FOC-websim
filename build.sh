#!/bin/sh
# Build the bench firmware against the motor model, for the PC or for the browser.
#   ./build.sh <Arduino-FOC checkout> <Arduino-FOC-drivers checkout> <sensor> [web]
#     sensor: hall | encoder | magnetic | sensorless (three phase motor, 6PWM, low side current sense)
#             stepper_encoder | stepper_magnetic (two phase stepper motor, 4PWM, inline current sense)
#     native: ./simfw_<sensor> (console, scripts, see README.md)
#     web:    web/simfw_<sensor>.js (WebAssembly embedded; needs Emscripten: source <emsdk>/emsdk_env.sh)
# The library is compiled unmodified; only its lowest layer (PWM, ADC, pins, SPI, time) is replaced by sim/simfw.cpp.
set -e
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
  *) echo "sensor: hall, encoder, magnetic, sensorless, stepper_encoder or stepper_magnetic"; exit 2 ;;
esac
# power stage: 6PWM inverter + low side current sense (three phase), or 4PWM + inline current sense (stepper)
case "$SENSOR" in
  stepper_*) POWER="$S/StepperMotor.cpp $S/drivers/StepperDriver4PWM.cpp $S/current_sense/InlineCurrentSense.cpp" ;;
  *)         POWER="$S/drivers/BLDCDriver6PWM.cpp $S/current_sense/LowsideCurrentSense.cpp" ;;
esac
DEFS="$DEFS -DBOARD_SIM -DBENCH_FORCE_SERIAL -DBENCH_SIMULATOR -DBENCH_NO_DEADTIME"
INC="-I firmware -I sim/stub -I sim -I $M -I $S -I $D"
case "$TARGET" in
  native) CC=gcc; CXX=g++; OUT=simfw_$SENSOR ;;
  web)    CC=emcc; CXX=em++; OUT=web/simfw_$SENSOR.js; mkdir -p web ;;
  *) echo "target: native or web"; exit 2 ;;
esac
OBJ=obj/$TARGET/$SENSOR
mkdir -p $OBJ
OBJS=""
for f in "$S/BLDCMotor.cpp" "$S/common/base_classes/FOCMotor.cpp" "$S/common/base_classes/CurrentSense.cpp" \
  "$S/common/base_classes/Sensor.cpp" "$S/common/foc_utils.cpp" "$S/common/lowpass_filter.cpp" "$S/common/pid.cpp" \
  "$S/common/time_utils.cpp" "$S/communication/SimpleFOCDebug.cpp" "$S/communication/Commander.cpp" \
  $POWER "$S/sensors/HallSensor.cpp" \
  "$S/sensors/Encoder.cpp" "$S/sensors/MagneticSensorSPI.cpp" \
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
