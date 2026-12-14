#!/usr/bin/env bash
# Writes the Pi's supply readings once a second to ~/rover_trial/power.log and forces each line
# onto the card, so after a power cut the last lines show what the supply did just before.
#   ~/rover_trial/LidarRover/pi/power_log.sh &        start (stops at power-off or with kill)
#   tail ~/rover_trial/power.log                       read
# Columns: time, 5 V input (V), core current (A), throttled flags, SoC temp, load average.
# throttled bit 0 = under-voltage right now, bit 16 = under-voltage since boot.
LOG=~/rover_trial/power.log
echo "# boot $(date '+%F %T') rsts=$(vcgencmd get_rsts 2>/dev/null)" >> "$LOG"
while true; do
  adc=$(vcgencmd pmic_read_adc 2>/dev/null)
  v=$(echo "$adc" | awk -F= '/EXT5V_V/ {gsub(/V/,"",$2); printf "%.3f", $2}')
  a=$(echo "$adc" | awk -F= '/VDD_CORE_A/ {gsub(/A/,"",$2); printf "%.2f", $2}')
  echo "$(date +%T) ${v}V core=${a}A $(vcgencmd get_throttled | cut -d= -f2) $(vcgencmd measure_temp | cut -d= -f2) load=$(cut -d' ' -f1 /proc/loadavg)" >> "$LOG"
  sync "$LOG"
  sleep 1
done
