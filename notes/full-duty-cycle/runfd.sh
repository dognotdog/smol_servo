#!/bin/bash
# runfd.sh <board 1|2> <log> <name:cal_use:seqfile[:extra,extra]> ...: extras are console commands (comma separated) after the standard settings, e.g. "foc_set kf_e 1". full-duty test runs (gen_fd.py sequences). No flash (fw_head.uf2, HEAD 98840aa, on both boards).
# Console runner: $T/runck.py (NOBAD=1: no stop on a fault line, for the status and stop commands).
# CONT=1: continue with the next run after a failed run (the runner turns the bridge off). Only the tested board is powered. off_est 0, rip_ff 1, l_ff 1, j_adapt 1, det_ff 1, cdiff 1, emf_a 0. Each run has its own FOC start. No voice.
SP=/private/tmp/claude-501/-Users-dog-Documents-electronics-stm32-nema17-servo/4f034021-63d5-4acf-9dbc-3d3b77968fa6/scratchpad
PY=$SP/lt3/py; T=/private/tmp/claude-501/s/851389915369/scratchpad/tools; M=/private/tmp/claude-501/s/851389915369/scratchpad/board; F=$(cd "$(dirname "$0")" && pwd)
cd /Users/dog/Documents/electronics/stm32-nema17-servo/notes
B=$1; LOG=$2; shift 2
if [ "$B" = 2 ]; then MYP=1; OTH=2; elif [ "$B" = 1 ]; then MYP=2; OTH=1; else echo "usage: runfd.sh 1|2 log runs..."; exit 1; fi
hubs() { for i in 1 2 3; do o=$(timeout 30 $PY $M/hub.py status 2>&1) && echo "$o" | grep -q "port $MYP:" && { echo "$o"; return 0; }; sleep 2; done; echo "hub status failed"; return 1; }
waitv() { for i in $(seq 1 90); do hubs | grep "port $MYP:" | awk '{v=$6+0; exit !(v >= 19)}' && return 0; sleep 2; done; echo "### no PD contract on port $MYP after 180 s, stop" | tee -a $LOG; exit 1; }
findp() { PORT=""; for p in /dev/cu.usbmodem*; do case $p in *14602|*A92751482) ;; *) PORT=$p ;; esac; done; }
if ! hubs | grep -q "port $OTH: enabled 0"; then echo "### $(date +%T) port $OTH off" | tee -a $LOG; timeout 30 $PY $M/hub.py off $OTH | tee -a $LOG; sleep 4; fi
hubs | grep -q "port $OTH: enabled 0" || { echo "### port $OTH is still on, stop" | tee -a $LOG; exit 1; }
if ! hubs | grep -q "port $MYP: enabled 1"; then echo "### $(date +%T) port $MYP on" | tee -a $LOG; timeout 30 $PY $M/hub.py on $MYP | tee -a $LOG; fi
ok=0; for i in $(seq 1 120); do findp; [ -n "$PORT" ] && { ok=1; break; }; sleep 2; done
waitv; sleep 3; for i in $(seq 1 60); do findp; [ -n "$PORT" ] && break; sleep 1; done
hubs | grep "port [12]" | tee -a $LOG
[ -n "$PORT" ] || ok=0
[ $ok = 1 ] || { echo "### board $B not found after 240 s, stop" | tee -a $LOG; exit 1; }
echo "### $(date +%T) board $B console: $PORT" | tee -a $LOG
sleep 2
timeout 30 env NOBAD=1 PORT=$PORT LOG=$LOG $PY -u $T/runck.py help dyn_pstore sleep:0.5 > /dev/null || { echo "### pstore check failed ($?)" | tee -a $LOG; exit 1; }
grep -q "theta0 known" <(tail -40 $LOG) || { echo "### theta0 not known, stop" | tee -a $LOG; exit 1; }
for r in "$@"; do
  IFS=: read N C S X <<< "$r"; EXTRA=(); [ -n "$X" ] && IFS=, read -ra EXTRA <<< "$X"
  SEQ=(); while IFS= read -r l; do [ -n "$l" ] && SEQ+=("$l"); done < $F/$S
  hubs | grep -q "port $OTH: enabled 0" || { echo "### port $OTH is on, stop" | tee -a $LOG; exit 1; }
  hubs | grep "port $MYP:" | awk '{v=$6+0; exit !(v >= 19)}' || { echo "### port $MYP below 19 V, stop" | tee -a $LOG; exit 1; }
  AM=$(grep -m1 "foc_set a_max" $F/$S | awk '{print $3}')
  echo "### $(date +%T) firmware setting: $N (full duty $S, a_max $AM, cal_use $C, off_est 0, rip_ff 1, l_ff 1, j_adapt 1, det_ff 1, cdiff 1, emf_a 0, kf_e 0.1, extra: ${X:-none})" | tee -a $LOG
  timeout 600 env PORT=$PORT LOG=$LOG $PY -u $T/runck.py help "cal_use $C" "cal_use" "foc_set off_est 0" "foc_set rip_ff 1" "foc_set l_ff 1" "foc_set j_adapt 1" "foc_set emf_a 0" "foc_set cdiff 1" "foc_set det_ff 1" "foc_set kf_e 0.1" "${EXTRA[@]}" "${SEQ[@]}" > /dev/null
  rc=$?; echo "### exit $rc" | tee -a $LOG
  timeout 20 env NOBAD=1 PORT=$PORT LOG=$LOG $PY -u $T/runck.py stop drv_dis sleep:0.3 > /dev/null
  if [ $rc != 0 ]; then if [ -n "$CONT" ]; then echo "### run $N failed ($rc), continue (CONT)" | tee -a $LOG; sleep 3; else echo "### run $N failed ($rc), stop" | tee -a $LOG; exit 1; fi; fi
done
timeout 20 env NOBAD=1 PORT=$PORT LOG=$LOG $PY -u $T/runck.py "cal_use 1" "foc_set kf_e 0.1" sleep:0.3 > /dev/null
hubs | grep "port [12]" | tee -a $LOG
echo "### $(date +%T) done" | tee -a $LOG
