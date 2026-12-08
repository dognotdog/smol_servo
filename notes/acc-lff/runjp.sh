#!/bin/bash
# runjp.sh <log>: board 1 J pulses (id_jpulse) with 4 settings. Board 1 only (port 1 must be off). Each run replaces the stored J pulses record.
# The J in use (J_0) comes from the stored ramps record after a restart. At the end: drv_dis, the J store print. No voice.
SP=/private/tmp/claude-501/-Users-dog-Documents-electronics-stm32-nema17-servo/4f034021-63d5-4acf-9dbc-3d3b77968fa6/scratchpad
PY=$SP/lt3/py; T=/private/tmp/claude-501/s/851389915369/scratchpad/tools; M=/private/tmp/claude-501/s/851389915369/scratchpad/board
LOG=$1
st=$(timeout 30 $PY $M/hub.py status); echo "$st" | tee -a $LOG
echo "$st" | grep -q "port 1: enabled 0" || { echo "### port 1 is on, stop" | tee -a $LOG; exit 1; }
PORT=""; for p in /dev/cu.usbmodem*; do case $p in *14602|*A92751482) ;; *) PORT=$p ;; esac; done
[ -n "$PORT" ] || { echo "### board 1 not found, stop" | tee -a $LOG; exit 1; }
echo "### $(date +%T) board 1 console $PORT: J pulses, 4 settings" | tee -a $LOG
timeout 60 env PORT=$PORT LOG=$LOG $PY -u $T/runck.py help dyn_jstore dyn_param sleep:0.5 > /dev/null || exit 1
for v in "default:" "up400:1 4 400 0" "brake:1 4 300 -200" "band26:2 6"; do
  lab=${v%%:*}; args=${v#*:}
  echo "### $(date +%T) J pulses setting: $lab (id_jpulse $args)" | tee -a $LOG
  timeout 200 env PORT=$PORT LOG=$LOG $PY -u $T/runck.py help drv_en sleep:0.3 "id_jpulse $args" "wait:motor dyn: sequence done|J is not set|motor dyn: .*abort:180" sleep:1.0 drv_dis sleep:0.3 > /dev/null
  rc=$?; echo "### exit $rc" | tee -a $LOG
  [ $rc = 0 ] || { timeout 20 env NOBAD=1 PORT=$PORT LOG=$LOG $PY -u $T/runck.py stop drv_dis sleep:0.3 > /dev/null; echo "### run $lab failed, stop" | tee -a $LOG; exit 1; }
done
timeout 30 env PORT=$PORT LOG=$LOG $PY -u $T/runck.py dyn_jstore sleep:0.5 > /dev/null
echo "### $(date +%T) done" | tee -a $LOG
