#!/bin/bash
# fx.sh: board 1 plant sim variants of the fast set (l_ff default 1), seeds 0 and 1
D=$(dirname $0); cd $D
run() { ./sx.sh b $1 $2 $3 "${@:4}"; }
for sd in 0 1; do
  run f_b_base.scn fb_base $sd &
  run f_b_emfa.scn fb_emfa $sd &
  run f_b_base.scn fb_nofric $sd -s tau_coulomb=0 -s b_visc=1e-7 &
  run f_b_base.scn fb_nocog $sd -s cog_nm=0 &
  run f_b_base.scn fb_nonoise $sd -s mag_noise_counts=0 &
done
wait
