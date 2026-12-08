#!/bin/bash
# run.sh <log>: board 2 test of the motor power limit (power-limit-2026-12-08.md): flash, FOC run with the default limits, FOC run with a_max 500 rev/s^2 and v_max 5 rev/s,
# loop end time (loop_end_delay) of each run. Only board 2 (hub port 1) is powered: ports 2 (board 1) and 3 (board 3) off. At the end: the hub state of the start (port 1 off, ports 2 and 3 on).
# No voice. Every wait has a timeout. The sequence changes no stored value (foc_set is RAM only, set back at the end).
S=/private/tmp/claude-501/s/830765941189/scratchpad
PY=/private/tmp/claude-501/-Users-dog-Documents-electronics-stm32-nema17-servo/4f034021-63d5-4acf-9dbc-3d3b77968fa6/scratchpad/lt3/py
T=$S/tools; F=$(cd "$(dirname "$0")" && pwd); UF2=$S/fw_plim.uf2; SER=33FCAA4CC6FFFAB1
LOG=$1
[ -n "$LOG" ] || { echo "usage: run.sh <log>"; exit 1; }
MYP=1; OTH="2 3"
say() { echo "### $(date +%T) $*" | tee -a $LOG; }
hubs() { for i in 1 2 3; do o=$(timeout 30 $PY $T/hub.py status 2>&1) && echo "$o" | grep -q "port $MYP:" && { echo "$o"; return 0; }; sleep 2; done; echo "hub status failed"; return 1; }
hubset() { for i in 1 2 3; do timeout 30 $PY $T/hub.py $1 $2 >> $LOG 2>&1 && return 0; sleep 2; done; return 1; }
findp() { PORT=""; for p in /dev/cu.usbmodem*; do case $p in *14602|*A92751482|*12201|*12301) ;; *) PORT=$p ;; esac; done; }
waitp() { for i in $(seq 1 $1); do findp; [ -n "$PORT" ] && return 0; sleep 1; done; return 1; }
waitgone() { for i in $(seq 1 $1); do [ -e "$PORT" ] || return 0; sleep 0.5; done; return 1; }
waitv() { for i in $(seq 1 90); do hubs | grep "port $MYP:" | awk '{v=$6+0; exit !(v >= 19)}' && return 0; sleep 2; done; return 1; }
ck() { timeout ${2:-300} env $3 PORT=$PORT LOG=$LOG $PY -u $T/runck.py "${@:4}" > /dev/null; }
seqf() { SEQ=(); while IFS= read -r l; do [ -n "$l" ] && SEQ+=("$l"); done < $F/$1; }
fin() {
  say "hub state of the start: port $MYP off, ports $OTH on"
  hubset off $MYP; sleep 4; for p in $OTH; do hubset on $p; sleep 2; done; hubs | tee -a $LOG
  say "end ($1)"; exit $1
}

say "board 2 test, firmware $(basename $UF2)"
hubs | tee -a $LOG
for p in $OTH; do
  if ! hubs | grep -q "port $p: enabled 0"; then say "port $p off"; hubset off $p; sleep 2; fi
  hubs | grep -q "port $p: enabled 0" || { say "port $p is still on, stop"; fin 1; }
done
sleep 2
if ! hubs | grep -q "port $MYP: enabled 1"; then say "port $MYP on"; hubset on $MYP; fi
waitv || { say "no PD contract on port $MYP after 180 s, stop"; fin 1; }
waitp 240 || { say "board 2 not found, stop"; fin 1; }
hubs | tee -a $LOG
say "console $PORT"
say "flash"
timeout 90 picotool load -x $UF2 --ser $SER -f >> $LOG 2>&1; rc=$?; say "picotool exit $rc"; [ $rc = 0 ] || fin 1
waitgone 20; sleep 1; waitp 90 || { say "board 2 console not found after the flash, stop"; fin 1; }
sleep 2; say "console $PORT"
ck x 30 NOBAD=1 help dyn_pstore dyn_param sleep:0.5 || { say "console check failed"; fin 1; }
grep -q "theta0 known" <(tail -60 $LOG) || { say "theta0 not known, stop"; fin 1; }
seqf seq.txt; ck x 300 "" help "${SEQ[@]}"; rc=$?; say "sequence exit $rc"
if [ $rc != 0 ]; then ck x 30 NOBAD=1 stop sleep:0.3 "foc_set a_max 50" "foc_set v_max 2.5" drv_dis; fi
fin $rc
