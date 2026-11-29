#!/bin/sh
# J measurement test matrix: id_dyn without a J start value on two motors, with the board conditions that broke earlier versions of the J pulses
# (notes/motor-id-dynamic.md 6.11 to 6.15). bldc_r3: a torque at 3 per el. period of the size of board 2 (approx. 69 mA). The noise and all cases have an encoder noise of 3 counts (board value). Usage, from firmware_rpico/sim: tools/jp_matrix.sh [sim binary] [output directory]
# Prints for each case: the J pulse lines, the J after the k_t scaling, the ramps J and the plant J.
SIM=${1:-./build/smol_sim}
OUT=${2:-/tmp/jp_matrix}
mkdir -p "$OUT"
BLDC_START="dyn_set phases 3; dyn_set np 4; dyn_set r 0.95; dyn_set r_dt 0.05; dyn_set l_mh 0.27; dyn_set psi_mwb 6.1;"

# name | motor config | plant settings
CASES="
bldc|bldc_42blf01|
bldc_b2|bldc_42blf01|-s tau_coulomb=4e-3 -s b_visc=1.5e-5
bldc_stribeck|bldc_42blf01|-s tau_coulomb=4e-3 -s b_visc=1.5e-5 -s tau_stribeck=4e-3 -s w_stribeck=4
bldc_pos|bldc_42blf01|-s tau_coulomb=4e-3 -s b_visc=1.5e-5 -s tau_pos_nm=1e-3 -s tau_pos_per_rev=1 -s cog2_nm=1e-3 -s cog2_harmonic=2
bldc_sense|bldc_42blf01|-s tau_coulomb=4e-3 -s b_visc=1.5e-5 -s sense_q_w=2e-4 -s sense_q_g=1e-3
bldc_r3|bldc_42blf01|-s tau_coulomb=4e-3 -s b_visc=1.5e-5 -s mag_noise_counts=1.5 -s cog2_nm=2.5e-3 -s cog2_harmonic=3
bldc_noise|bldc_42blf01|-s tau_coulomb=4e-3 -s b_visc=1.5e-5 -s mag_noise_counts=3
bldc_all|bldc_42blf01|-s mag_noise_counts=3 -s tau_coulomb=4e-3 -s b_visc=1.5e-5 -s tau_stribeck=4e-3 -s w_stribeck=4 -s tau_pos_nm=1e-3 -s tau_pos_per_rev=1 -s cog2_nm=1e-3 -s cog2_harmonic=2 -s sense_q_w=2e-4 -s sense_q_g=1e-3
step|stepper_17hs16|
step_drag|stepper_17hs16|-s tau_coulomb=14e-3 -s b_visc=3.6e-4
step_stribeck|stepper_17hs16|-s tau_coulomb=10e-3 -s b_visc=3.6e-4 -s tau_stribeck=8e-3 -s w_stribeck=5
step_pos|stepper_17hs16|-s tau_coulomb=14e-3 -s b_visc=3.6e-4 -s tau_pos_nm=2e-3 -s tau_pos_per_rev=1 -s cog2_nm=2e-3 -s cog2_harmonic=2
step_sense|stepper_17hs16|-s tau_coulomb=14e-3 -s b_visc=3.6e-4 -s sense_q_w=1e-3 -s sense_q_g=5e-3
step_noise|stepper_17hs16|-s tau_coulomb=14e-3 -s b_visc=3.6e-4 -s mag_noise_counts=3
step_all|stepper_17hs16|-s mag_noise_counts=3 -s tau_coulomb=10e-3 -s b_visc=3.6e-4 -s tau_stribeck=8e-3 -s w_stribeck=5 -s tau_pos_nm=2e-3 -s tau_pos_per_rev=1 -s cog2_nm=2e-3 -s cog2_harmonic=2 -s sense_q_w=1e-3 -s sense_q_g=5e-3
"

while IFS='|' read -r name cfg set; do
	[ -z "$name" ] && continue
	start=""
	[ "$cfg" = "bldc_42blf01" ] && start="$BLDC_START"
	# shellcheck disable=SC2086
	"$SIM" -c configs/board.cfg -c "configs/$cfg.cfg" -s locked=0 -s sense_mode=0 $set -e "start; wait_idle; drv_en; $start id_dyn; wait_idle 200000" > "$OUT/$name.log" 2>&1 &
done <<CASES_END
$CASES
CASES_END
wait

echo "$CASES" | while IFS='|' read -r name cfg set; do
	[ -z "$name" ] && continue
	plant=$(grep -E '^inertia' "configs/$cfg.cfg" | awk '{print $2 * 1e7}')
	echo "== $name (plant J $plant g cm^2)"
	grep -E "J pulses: (J |noise model|encoder noise|the |more |parameter|after|too)|J pulses \(try|ERR|J [0-9.e-]+ -> |ramps: J [0-9]|sequence (done|cancel)" "$OUT/$name.log" | sed -E 's/^(INF|ERR|WRN) [0-9.]+ motor dyn: /\1 /' | cut -c1-240
done
