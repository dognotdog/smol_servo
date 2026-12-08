#!/bin/bash
# devmon.sh <dev> <seconds>: print the time of each appear/disappear of the device node (10 ms poll)
D=$1; END=$(( $(date +%s) + $2 )); p=-1
while [ $(date +%s) -lt $END ]; do
  if [ -e $D ]; then s=1; else s=0; fi
  if [ $s != $p ]; then echo "$(python3 -c 'import time;print(time.strftime("%H:%M:%S")+("%.3f"%(time.time()%1))[1:])') $D present $s"; p=$s; fi
  sleep 0.01
done
