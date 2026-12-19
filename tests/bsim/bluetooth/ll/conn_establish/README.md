# conn_establish

bsim check of zephyr#130179's claim: a dual-role, ZMK-central-shaped DUT
(central to `split` at 7.5 ms, advertising to `host`) fails 20-32% of host
connection attempts with 0x3e when the host's CONNECT_IND has a 15 ms
interval, 10 ms transmit window and 7.5 ms offset.

ll_sw initiators only ever send a 1-2 unit window, so `host` overrides its
CONNECT_IND through `LLL_TEST_CONN_IND_HOOKS` in `lll_scan.c`: window size,
offset, and how far into the window its first packet goes (`anchor_us`).

Builds: `prj.conf` is the base controller (`v4.1.0+zmk-fixes`, the tree the
PR was tested on). `overlay_pr130179.conf` sets `CONFIG_TEST_PR130179`, which
compiles in a v4.1 port of the PR (guarded in `lll_conn.c`, `lll_adv.c`,
`ull_conn.c`).

Reading a result: host `attempts` counts CONNECT_INDs sent, `fail_3e` the ones
that never synced. On the DUT, `conn_ind_rx` counts CONNECT_INDs received and
`dut_end_3e` links that then failed to sync (transmit-window preemption).
`attempts - conn_ind_rx` are CONNECT_INDs the DUT missed (advertising
preemption). `split=0` is the control without the 7.5 ms link.

Run one arm: `tests_scripts/conn_establish_run.sh` (env in the script). CI:
`.github/workflows/conn-establish-130179.yml`.
