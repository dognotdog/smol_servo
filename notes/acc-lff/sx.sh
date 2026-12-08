#!/bin/bash
# sx.sh <plant a|b> <scenario> <tag> <seed>: one sim run. a: board 2 plant (42BLF01), b: board 1 plant (stepper)
D=/private/tmp/claude-501/-Users-dog-Documents-electronics-stm32-nema17-servo/4f034021-63d5-4acf-9dbc-3d3b77968fa6/scratchpad/acc2
P=$1; S=$2; T=$3; SD=$4; shift 4
if [ $P = a ]; then CF=bldc_42blf01.cfg; PL="-s inertia=41e-7 -s psi_m=7.0e-3 -s tau_coulomb=4e-3 -s b_visc=1e-5 -s mag_noise_counts=1.5 -s r_winding=1.1 -s l_ls=0.03e-3 -s l_m=0.447e-3 -s l_2=0 -s cog_nm=10.9e-3 -s cog_harmonic=6 -s cog2_nm=2.9e-3 -s cog2_harmonic=3"
else CF=stepper_17hs16.cfg; PL="-s inertia=41.5e-7 -s psi_m=3.98e-3 -s r_winding=1.55 -s l_ls=0 -s l_m=2.7e-3 -s l_2=0 -s tau_coulomb=16e-3 -s b_visc=1.36e-4 -s mag_noise_counts=1.5"; fi
cd /Users/dog/Documents/electronics/stm32-nema17-servo/firmware_rpico/sim
mkdir -p $D/log
$D/smol_sim -c configs/board.cfg -c configs/$CF -s locked=0 $PL -s seed=$SD "$@" $D/$S > $D/log/${T}_s${SD}.log 2>&1
