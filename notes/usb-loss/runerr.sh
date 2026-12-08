#!/bin/bash
# runerr.sh <n> <log>: n speed-change runs on board 1 (emf_a 0, runemf2.sh NOFLASH), usb_err after each run (no clear)
SP=/private/tmp/claude-501/-Users-dog-Documents-electronics-stm32-nema17-servo/4f034021-63d5-4acf-9dbc-3d3b77968fa6/scratchpad
PY=$SP/lt3/py; T=/private/tmp/claude-501/s/851389915369/scratchpad/tools; L=$2
for k in $(seq $1); do
  RUNS="0" TAG=usberr$k NOFLASH=1 $SP/acc2/runemf2.sh 1 $L
  echo "### $(date +%T) usb_err after run $k" >> $L
  for i in $(seq 30); do [ -e /dev/cu.usbmodem12201 ] && break; sleep 1; done
  timeout 30 env NOBAD=1 PORT=/dev/cu.usbmodem12201 LOG=$L $PY -u $T/runck.py help usb_err usb_time sleep:1 > /dev/null
done
echo "### $(date +%T) runerr done" >> $L
