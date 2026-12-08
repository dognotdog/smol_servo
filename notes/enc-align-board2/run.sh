#!/bin/bash
# run.sh <log> <theta0 deg el.> [parts, default ABC]: board 2 test of commit 8e97d3e (quadrature encoder input, enc_align, FOC start fix). Board 2 has the AS5047D and no encoder on J11.
# Part A (encoder 0): foc_start with the stored theta0, enc_align at 600, 1500, 950, 950 mA, foc_start with the aligned theta0, then the stored theta0 again.
# Part B (encoder 1, reboot): enc_align and foc_start must fail (no encoder: count 0), loop end time with the quadrature reading. Then encoder 0 again (reboot).
# Only board 2 (hub port 1) is powered. At the end: the hub state of the start (port 1 off, port 2 on). No voice. Every wait has a timeout.
S=/private/tmp/claude-501/s/830765941189/scratchpad
PY=/private/tmp/claude-501/-Users-dog-Documents-electronics-stm32-nema17-servo/4f034021-63d5-4acf-9dbc-3d3b77968fa6/scratchpad/lt3/py
T=$S/tools; F=$(cd "$(dirname "$0")" && pwd); UF2=$S/fw_8e97d3e.uf2; SER=33FCAA4CC6FFFAB1; UART=/dev/cu.usbmodem14602
LOG=$1; TH0=$2; PARTS=${3:-ABC}
# theta0 to keep (the stored value before the test): an argument, not read from the log (2026-12-08: a log parse gave a wrong line)
[[ -n "$LOG" && "$TH0" =~ ^[0-9]+(\.[0-9]+)?$ ]] || { echo "usage: run.sh <log> <theta0 deg el.> [parts ABC]"; exit 1; }
LOGU=${LOG%.log}-uart.log
MYP=1; OTH=2
say() { echo "### $(date +%T) $*" | tee -a $LOG; }
hubs() { for i in 1 2 3; do o=$(timeout 30 $PY $T/hub.py status 2>&1) && echo "$o" | grep -q "port $MYP:" && { echo "$o"; return 0; }; sleep 2; done; echo "hub status failed"; return 1; }
hubset() { for i in 1 2 3; do timeout 30 $PY $T/hub.py $1 $2 >> $LOG 2>&1 && return 0; sleep 2; done; return 1; }
findp() { PORT=""; for p in /dev/cu.usbmodem*; do case $p in *14602|*A92751482|*12201) ;; *) PORT=$p ;; esac; done; }
waitp() { for i in $(seq 1 $1); do findp; [ -n "$PORT" ] && return 0; sleep 1; done; return 1; }
waitgone() { for i in $(seq 1 $1); do [ -e "$PORT" ] || return 0; sleep 0.5; done; return 1; }
waitv() { for i in $(seq 1 90); do hubs | grep "port $MYP:" | awk '{v=$6+0; exit !(v >= 19)}' && return 0; sleep 2; done; return 1; }
ck() { timeout ${2:-300} env $3 PORT=$PORT LOG=$LOG $PY -u $T/runck.py "${@:4}" > /dev/null; }
seqf() { SEQ=(); while IFS= read -r l; do [ -n "$l" ] && SEQ+=("${l//THETA0/$TH0}"); done < $F/$1; }
reboot() {
  say "reboot (picotool reboot -f)"; timeout 30 picotool reboot -f --ser $SER >> $LOG 2>&1; say "picotool exit $?"
  waitgone 20; sleep 1; waitp 90 || { say "board 2 console not found after the reboot, stop"; fin 1; }
  sleep 2; say "console $PORT"
}
fin() {
  [ -n "$UPID" ] && kill $UPID 2>/dev/null
  say "hub state of the start: port $MYP off, port $OTH on"
  hubset off $MYP; sleep 4; hubset on $OTH; sleep 2; hubs | tee -a $LOG
  say "end ($1)"; exit $1
}

say "board 2 test, firmware $(basename $UF2)"
hubs | tee -a $LOG
if ! hubs | grep -q "port $OTH: enabled 0"; then say "port $OTH off"; hubset off $OTH; sleep 4; fi
hubs | grep -q "port $OTH: enabled 0" || { say "port $OTH is still on, stop"; exit 1; }
if ! hubs | grep -q "port $MYP: enabled 1"; then say "port $MYP on"; hubset on $MYP; fi
waitv || { say "no PD contract on port $MYP after 180 s, stop"; fin 1; }
waitp 240 || { say "board 2 not found, stop"; fin 1; }
hubs | tee -a $LOG
say "console $PORT"
# probe UART (boot lines), in the background, 20 min at most
timeout 1200 $PY -u -c "
import serial,sys,time
s=serial.Serial('$UART',115200,timeout=0.2); f=open('$LOGU','a')
while True:
  b=s.read(4096)
  if b: f.write(b.decode(errors='replace')); f.flush()
" 2>>$LOG & UPID=$!

if [[ $PARTS == *A* ]]; then
  say "flash"
  timeout 90 picotool load -x $UF2 --ser $SER -f >> $LOG 2>&1; rc=$?; say "picotool exit $rc"; [ $rc = 0 ] || fin 1
  waitgone 20; sleep 1; waitp 90 || { say "board 2 console not found after the flash, stop"; fin 1; }
  sleep 2; say "console $PORT"
fi
ck x 30 NOBAD=1 help dyn_pstore dyn_param sleep:0.5 || { say "console check failed"; fin 1; }
grep -q "theta0 known" <(tail -60 $LOG) || { say "theta0 not known, stop"; fin 1; }
say "theta0 to keep $TH0 deg el."
restore() {
  say "theta0 $TH0 deg el. again (dyn_set, model store)"
  ck x 30 NOBAD=1 stop sleep:0.3 drv_dis "dyn_set theta0_deg $TH0" "wait:motor model store: /motor_param.bin written:5" dyn_param dyn_pstore
  grep "motor dyn: parameters" <(tail -30 $LOG) | grep -q "theta0 $TH0 deg el" && say "theta0 $TH0 in use" || say "WARNING: theta0 is not $TH0"
}

if [[ $PARTS == *A* ]]; then
  say "part A: encoder 0 (AS5047D)"
  seqf seq_a.txt; ck x 400 "" help "${SEQ[@]}"; rc=$?; say "part A exit $rc"
  [ $rc = 0 ] || { restore; fin 1; }
fi
restore
[[ $PARTS == *B* ]] || fin 0

say "part B: encoder 1 (quadrature input, no encoder on J11)"
seqf seq_b1.txt; ck x 30 NOBAD=1 help "${SEQ[@]}"
reboot
seqf seq_b2.txt; ck x 200 NOBAD=1 help "${SEQ[@]}"; rc=$?; say "part B exit $rc"
if [ $rc != 0 ]; then ck x 30 NOBAD=1 stop sleep:0.3 drv_dis "cfg_set encoder 0" cfg_save cfg; fi
reboot

say "part C: encoder 0 again"
seqf seq_c.txt; ck x 30 NOBAD=1 help "${SEQ[@]}"
grep -q "enc: source AS5047D" <(tail -40 $LOG) || say "WARNING: the encoder source is not AS5047D"
fin 0
