#!/usr/bin/env bash
# Copyright 2026 The ZMK Contributors
# SPDX-License-Identifier: Apache-2.0
#
# One run of the conn_establish test (zephyr#130179 repro).
#
# Env:
#   BIN_SUFFIX   prj_conf (base) or prj_conf_overlay_pr130179_conf (patched)
#   SEED         base random seed (default 1)
#   SPLIT        1 = DUT holds the 7.5 ms split link, 0 = control without it
#   HOST_INT     host interval, 1.25 ms units (default 12 = 15 ms)
#   WIN_SIZE     CONNECT_IND transmit window, 1.25 ms units (0 = stock ll_sw)
#   WIN_OFFSET   CONNECT_IND transmit window offset, 1.25 ms units
#   ANCHOR_US    host's first packet, us into the window
#   HOLD_MS / GAP_MS  host link up-time and down-time per attempt
#
# Always exits 0; prints one RESULT line with attempt counts.

source "${ZEPHYR_BASE}/tests/bsim/sh_common.source"

seed="${SEED:-1}"
verbosity_level="${verbosity_level:-2}"
bin_suffix="${BIN_SUFFIX:-prj_conf}"
bin="./bs_${BOARD_TS}_tests_bsim_bluetooth_ll_conn_establish_${bin_suffix}"
split="${SPLIT:-1}"
host_int="${HOST_INT:-12}"
win_size="${WIN_SIZE:-0}"
win_offset="${WIN_OFFSET:-0}"
anchor_us="${ANCHOR_US:-0}"
hold_ms="${HOLD_MS:-1000}"
gap_ms="${GAP_MS:-200}"
sim_us="${SIM_US:-302e6}"
tag="sp${split}_h${host_int}_w${win_size}_o${win_offset}_a${anchor_us}_s${seed}_${bin_suffix}"
sid="ce_${tag}"
params="split=${split} host_int=${host_int} win_size=${win_size} win_offset=${win_offset}"
params="${params} anchor_us=${anchor_us} seed=${seed} build=${bin_suffix}"

cd "${BSIM_OUT_PATH}/bin"

"${bin}" -v=${verbosity_level} -s="${sid}" -d=0 -RealEncryption=0 \
  -testid=split -rs=$((seed + 10)) > "${sid}_split.log" 2>&1 &
"${bin}" -v=${verbosity_level} -s="${sid}" -d=1 -RealEncryption=0 \
  -testid=dut -rs=$((seed + 20)) -argstest split=${split} > "${sid}_dut.log" 2>&1 &
"${bin}" -v=${verbosity_level} -s="${sid}" -d=2 -RealEncryption=0 -xo_drift=20e-6 \
  -testid=host -rs=$((seed + 30)) \
  -argstest win_size=${win_size} win_offset=${win_offset} anchor_us=${anchor_us} \
  host_int=${host_int} hold_ms=${hold_ms} gap_ms=${gap_ms} > "${sid}_host.log" 2>&1 &

./bs_2G4_phy_v1 -v=${verbosity_level} -s="${sid}" -D=3 -sim_length="${sim_us}" \
  > "${sid}_phy.log" 2>&1

wait

host_final="$(grep -h 'HOST_FINAL' "${sid}_host.log" | tail -1)"
dut_final="$(grep -h 'DUT_FINAL' "${sid}_dut.log" | tail -1)"
echo "----- ${params}"
echo "  host: ${host_final}"
echo "  dut:  ${dut_final}"
if grep -qE 'ASSERTION FAIL' "${sid}"_*.log 2>/dev/null; then
  grep -hE -A1 'ASSERTION FAIL' "${sid}"_*.log | head -4 | sed 's/^/  /'
  echo "RESULT: ASSERT (${params})"
elif [ -z "${host_final}" ] || [ -z "${dut_final}" ]; then
  echo "----- log tails"
  tail -3 "${sid}_host.log" "${sid}_dut.log" 2>/dev/null
  echo "RESULT: HARNESS_DEATH (${params})"
elif grep -qE 'DUT lost the split link|ERROR' "${sid}_dut.log"; then
  grep -hE 'DUT lost the split link|ERROR' "${sid}_dut.log" | head -2 | sed 's/^/  /'
  echo "RESULT: DUT_FAILED (${params}) ${host_final#HOST_FINAL } ${dut_final#DUT_FINAL }"
else
  echo "RESULT: COMPLETED (${params}) ${host_final#HOST_FINAL } ${dut_final#DUT_FINAL }"
fi
exit 0
