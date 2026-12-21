#!/bin/bash
# Flash the capstone firmware in capture mode (GripSense / lab kit) or normal mode (the wearable).
#   ./switch_mode.sh capture            # port auto-detected
#   ./switch_mode.sh normal
#   ./switch_mode.sh capture /dev/cu.usbmodem101
# If the upload can't connect: hold B (boot), tap R (reset), release B, run again; tap R after it finishes.
set -e
MODE="$1"
PORT="$2"
FW="$HOME/Documents/bicep-fatigue/embedded/firmware"
FQBN="esp32:esp32:XIAO_ESP32S3:PSRAM=opi"

if [ "$MODE" != "capture" ] && [ "$MODE" != "normal" ]; then
  echo "usage: ./switch_mode.sh capture|normal [port]"; exit 1
fi
if [ -z "$PORT" ]; then
  PORTS=(/dev/cu.usbmodem*)
  if [ ! -e "${PORTS[0]}" ]; then echo "No /dev/cu.usbmodem* found: is the board plugged in?"; exit 1; fi
  if [ "${#PORTS[@]}" -gt 1 ]; then echo "Several ports: ${PORTS[*]}  -> pass one as the 2nd argument"; exit 1; fi
  PORT="${PORTS[0]}"
fi

cd "$FW"
if [ "$MODE" = "capture" ]; then
  echo "Flashing CAPTURE mode to $PORT ..."
  arduino-cli compile --fqbn "$FQBN" --build-property "compiler.cpp.extra_flags=-DCAPTURE_MODE=1" -u -p "$PORT" fatigue_sensor
else
  echo "Flashing NORMAL mode to $PORT ..."
  arduino-cli compile --fqbn "$FQBN" -u -p "$PORT" fatigue_sensor
fi
echo "Done: board is in $MODE mode."
