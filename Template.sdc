derive_pll_clocks
derive_clock_uncertainty

# core specific constraints — DJ Boy

# ============================================================
# HDMI OSD (framework sys/osd.v): gp_outr (HPS strobe, h2f domain) -> osd|bcnt (OSD blanking
# counter, video domain). HPS->OSD CONFIG crossing (not timing-critical).
set_false_path -from [get_registers {*gp_outr*}] -to [get_registers {*_osd|bcnt*}]

# HPS CONFIG/STATUS -> core (async, static during gameplay). They change only when
# the user touches the OSD: async crossing, NOT a runtime path.
set_false_path -from [get_registers {*hps_io|status*}]
set_false_path -from [get_registers {*gp_outr*}] -to [get_registers {*cfg_custom*}]

# FALSE_PATH from the global reset: reset_hold_cnt drives ONLY `wire reset`, quasi-static
# (counts down at boot, then 0 forever). No single-cycle setup requirement.
set_false_path -from [get_registers {*reset_hold_cnt[*]}]

# ============================================================
# SAVESTATE (memory_stream): the save/load stream advances only during save/restore
# (gated, slow), NOT during gameplay. Generous multicycle.
set_multicycle_path -setup -from [get_registers {*u_save_state|*}] 8
set_multicycle_path -hold  -from [get_registers {*u_save_state|*}] 7
set_multicycle_path -setup -from [get_registers {*memory_stream|*}] 8
set_multicycle_path -hold  -from [get_registers {*memory_stream|*}] 7

# ============================================================
# CPU/AUDIO MULTICYCLES REMOVED 2026-07-25 — suspected cause of the broken boot.
# The blanket `-from X -to X` blocks over whole instances (Z80 x3, BEAST) and the one
# on the YM phase generator also covered paths where launch/latch are NOT both
# cen-gated: on those the -hold 7 is FALSE and lets the fitter skew them ->
# unstable boot (verified pattern: a false MC = the core does not start, with a
# misleadingly green STA). The resulting negative timing is NOT a fault (project
# rule: negative timing != broken core). If timing ever needs to be closed, declare
# MCs TARGETED ONLY at verified cen-gated registers, NEVER blanket, NEVER
# -hold on paths whose endpoint runs on the full clk.
# Only the savestate multicycles (above) remain, true by construction.

# ============================================================
# FINAL MULTICYCLES (2026-10-27) — only register-to-register paths with BOTH
# endpoints updated solely by their own chip's clock enable. Line-by-line checks in
# docs/timing_plan.md. Multiplier 4 (at 48 MHz the cens are always >= 8 clk apart): it also holds for
# registers read one clk before the cen. Never on the whole instance, never from the chip inputs.
# ============================================================

# Game configuration (kp_top cfg_*, bankxor): fixed registers, written by the download while the core
# is in reset (game_id/set_var). Quasi-static like the OSD state: no single-cycle requirement.
set_false_path -from [get_registers -nowarn {*|kp_top:game|cfg_hu *|kp_top:game|cfg_ab *|kp_top:game|cfg_dj *|kp_top:game|cfg_calc1 *|kp_top:game|bankxor[*]}]
