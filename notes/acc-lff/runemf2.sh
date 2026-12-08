#!/bin/bash
# runemf.sh <board 1|2> <log>: flash fw_lff1.uf2 (default l_ff 1), then the speed-change sequence (seq_b<board>.txt)
# 7 times: warm (emf_a 0, not used), then emf_a 0, 1, 1, 0, 0, 1. l_ff at the new default 1 (not set). Each run has its own FOC start.
# Only the tested board is powered. CONT=1: continue after a failed run (the runner turns the bridge off). No voice.
SP=/private/tmp/claude-501/-Users-dog-Documents-electronics-stm32-nema17-servo/4f034021-63d5-4acf-9dbc-3d3b77968fa6/scratchpad
D=$SP/acc2; PY=$SP/lt3/py; T=/private/tmp/claude-501/s/851389915369/scratchpad/tools; M=/private/tmp/claude-501/s/851389915369/scratchpad/board
cd /Users/dog/Documents/electronics/stm32-nema17-servo/notes
B=$1; LOG=$2
if [ "$B" = 2 ]; then SER=33FCAA4CC6FFFAB1; MYP=1; OTH=2; elif [ "$B" = 1 ]; then SER=58F27A2B75136A06; MYP=2; OTH=1; else echo "usage: runacc.sh 1|2 log"; exit 1; fi
hubs() { for i in 1 2 3; do o=$(timeout 30 $PY $M/hub.py status 2>&1) && echo "$o" | grep -q "port $MYP:" && { echo "$o"; return 0; }; sleep 2; done; echo "hub status failed"; return 1; }
waitv() { for i in $(seq 1 90); do hubs | grep "port $MYP:" | awk '{v=$6+0; exit !(v >= 19)}' && return 0; sleep 2; done; echo "### no PD contract on port $MYP after 180 s, stop" | tee -a $LOG; exit 1; }
findp() { PORT=""; for p in /dev/cu.usbmodem*; do case $p in *14602|*A92751482) ;; *) PORT=$p ;; esac; done; }
guard() { hubs | grep -q "port $OTH: enabled 0" || { echo "### port $OTH is on, stop" | tee -a $LOG; exit 1; }
          hubs | grep "port $MYP:" | awk '{v=$6+0; exit !(v >= 19)}' || { echo "### port $MYP below 19 V, stop" | tee -a $LOG; exit 1; }; }
if ! hubs | grep -q "port $OTH: enabled 0"; then echo "### $(date +%T) port $OTH off" | tee -a $LOG; timeout 30 $PY $M/hub.py off $OTH | tee -a $LOG; sleep 4; fi
hubs | grep -q "port $OTH: enabled 0" || { echo "### port $OTH is still on, stop" | tee -a $LOG; exit 1; }
if ! hubs | grep -q "port $MYP: enabled 1"; then echo "### $(date +%T) port $MYP on" | tee -a $LOG; timeout 30 $PY $M/hub.py on $MYP | tee -a $LOG; fi
ok=0; for i in $(seq 1 120); do findp; [ -n "$PORT" ] && { ok=1; break; }; sleep 2; done
waitv; sleep 3; for i in $(seq 1 60); do findp; [ -n "$PORT" ] && break; sleep 1; done
hubs | grep "port [12]" | tee -a $LOG
[ -n "$PORT" ] || ok=0
[ $ok = 1 ] || { echo "### board $B not found after 240 s, stop" | tee -a $LOG; exit 1; }
if [ -z "$NOFLASH" ]; then
echo "### $(date +%T) flash acc2/fw_lff1.uf2 (HEAD c2099cd firmware with the default l_ff 1)" | tee -a $LOG
timeout 120 picotool load -x $D/fw_lff1.uf2 --ser $SER -f 2>&1 | tail -1 | tee -a $LOG
else echo "### $(date +%T) no flash (NOFLASH): the board has acc2/fw_lff1.uf2" | tee -a $LOG; fi
sleep 3
for i in $(seq 1 60); do findp; [ -n "$PORT" ] && break; sleep 1; done
[ -n "$PORT" ] || { echo "### no serial port after 60 s, stop" | tee -a $LOG; exit 1; }
waitv; sleep 3; for i in $(seq 1 60); do findp; [ -n "$PORT" ] && break; sleep 1; done
echo "### $(date +%T) board $B console: $PORT" | tee -a $LOG
sleep 2
timeout 30 env NOBAD=1 PORT=$PORT LOG=$LOG $PY -u $T/runck.py help dyn_pstore sleep:0.5 > /dev/null || { echo "### pstore check failed ($?)" | tee -a $LOG; exit 1; }
grep -q "theta0 known" <(tail -40 $LOG) || { echo "### theta0 not known, stop" | tee -a $LOG; exit 1; }
timeout 30 env NOBAD=1 PORT=$PORT LOG=$LOG $PY -u $T/runck.py dyn_param sleep:0.5 > /dev/null
SEQ=(); while IFS= read -r l; do [ -n "$l" ] && SEQ+=("$l"); done < $D/seq_b$B.txt
for lf in ${RUNS:-warm 0 1 1 0 0 1}; do
  guard
  L=$lf; [ $lf = warm ] && L=0
  echo "### $(date +%T) firmware setting: ${TAG}emf$lf (speed changes fast and slow, foc_set emf_a $L, l_ff default 1, defaults: kf_e 0.1, j_adapt 1, off_est 0, cal_use 1)" | tee -a $LOG
  timeout 400 env PORT=$PORT LOG=$LOG $PY -u $T/runck.py help "cal_use 1" "foc_set off_est 0" "foc_set kf_e 0.1" "foc_set j_adapt 1" "foc_set rip_ff 1" "foc_set det_ff 1" "foc_set cdiff 1" "foc_set emf_a $L" "${SEQ[@]}" > /dev/null
  rc=$?; echo "### exit $rc" | tee -a $LOG
  timeout 20 env NOBAD=1 PORT=$PORT LOG=$LOG $PY -u $T/runck.py stop drv_dis sleep:0.3 > /dev/null
  if [ $rc != 0 ]; then if [ -n "$CONT" ]; then echo "### run ${TAG}emf$lf failed ($rc), continue (CONT)" | tee -a $LOG; sleep 3; else echo "### run emf$lf failed ($rc), stop" | tee -a $LOG; exit 1; fi; fi
done
timeout 20 env NOBAD=1 PORT=$PORT LOG=$LOG $PY -u $T/runck.py "foc_set emf_a 0" sleep:0.3 > /dev/null
hubs | grep "port [12]" | tee -a $LOG
echo "### $(date +%T) done" | tee -a $LOG
