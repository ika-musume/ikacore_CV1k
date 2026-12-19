# ikacore_CV1k timing constraints.
#
# Clock architecture (static PLL, rtl/pll/pll_0002.v - ONE fractional VCO
# at 1228.8 MHz, exact-ratio outputs):
#   counter[0] 153.6 MHz  VRAM / DDR3 face                 ("c153", /8)
#   counter[1] 102.4 MHz  CPU / board glue / SDRAM ctrl /  ("c102", /12)
#                         blitter CKIO side / video face
#   counter[2] 102.4 MHz  SDRAM_CLK copy, +4374 ps static shift (phase
#              161.2 deg; SDRAMTest-qualified operating point 2026-07-28
#              = the 1933 ps bake + the eye sweep's +24 DPS units, cell
#              44; OSD DPS trim at runtime)
#   counter[3] 51.2 MHz   H8h grid-parity tap (+270 deg, data-sampled)
#
# c153 and c102 are RELATED (same VCO): 3 c153 = 2 c102 = 1 CKIO period
# (19.53 ns), rising edges coincident on every CKIO boundary.  1 char
# below ~ 0.81 ns:
#
#   ns        0       6.5     13.0    19.5
#   c153      /‾‾‾\___/‾‾‾\___/‾‾‾\___/‾‾‾\   6.51 ns
#   c102      /‾‾‾‾‾\_____/‾‾‾‾‾\_____/‾‾‾‾   9.766 ns
#   CKIO      /‾‾‾‾‾‾‾‾‾‾‾\___________/‾‾‾    19.53 ns (enable only,
#             ▲A          ▲B          ▲A           never a fabric clock)
#
#   A = coincident edges (CKIO rises): the CKIO_PCEN instant.
#   B = the mid-CKIO c102 edge.
#
# DOMAIN MAP after the c102 merge (2026-07-26) + SDRAM controller #1
# (2026-07-27).  c102 now owns: HS3, the board glue, CV1k_sdram, the
# CV1k_nand frontend, the CV1k_ioctl decoder, and the blitter's whole
# CKIO side (blit_regs/fetch/gov + the blit_video timing+face).  c153
# owns only the VRAM/DDR3 stack: blit_draw, blit_batch, the shared
# CV1k_ddr3_harness, the CV1k_nand return client, the CV1k_ioctl DDR3
# packer, and the blit_video line-store fill side.  Every remaining
# crossing is a gray-pointer FIFO or a 2-FF/toggle sync (blit_top CDC
# block, CV1k_nand bridge, CV1k_ioctl pf_* FIFO) and rides the 6.2 ns
# blanket below.
#
# RETIRED with the double pump (kept here as a map for anyone diffing
# against the H7b.8x SDCs): the blit_fetch->pump and pump->blit_fetch
# 9.76 ns grid crossings (both endpoints are c102 registers now - plain
# single-period paths), the BSC<->NAND and ord_*->skid grid exceptions
# (same reason), the ckio_ph->p3_q 3.0 ns path (the blit-domain PCEN
# regenerator is gone), the dq_n negedge-bank fan-out block and its
# multicycle, the H8c/H8g/H8m/H8q capture-exploration cuts and the
# H8d SDRAM_CLK-invert sync (one capture instant, no knobs), and the
# pump init-sequencer multicycle (controller #1 paces init off ic_gap).

derive_pll_clocks
derive_clock_uncertainty

# Derived-clock handles (same generated atom paths as the DDR3Test SDC).
set pin_c153 {emu|pll|pll_inst|altera_pll_i|cyclonev_pll|counter[0].output_counter|divclk}
set pin_c102 {emu|pll|pll_inst|altera_pll_i|cyclonev_pll|counter[1].output_counter|divclk}
set pin_csdr {emu|pll|pll_inst|altera_pll_i|cyclonev_pll|counter[2].output_counter|divclk}
set c153 [get_clocks $pin_c153]
set c102 [get_clocks $pin_c102]

# H8h: counter[3] = 51.2 MHz grid-parity tap ("c51", /24, +270 deg =
# 14648 ps).  It is sampled as DATA by the core's POR-release quantizer
# (go_q / the blit-side release synchronizers' launch parity): HIGH
# across type-A c102 edges, LOW across type-B.  derive_pll_clocks times
# the tap->register path with the true +/-4.88 ns window automatically
# (launch 14.648 -> capture 19.531 setup; the symmetric fall pairing is
# identical) - NO override here on purpose: if the fitter ever misses
# this single-net path, fix placement, don't relax the window.

# NOTE: no clock-uncertainty bias.  A fitter-only +1.5 ns intra-c102 bias
# was tried and made c102 WORSE (-5.93 -> -7.92): blanket uncertainty
# marks thousands of easy paths failing and the TNS-driven fitter dilutes
# effort.  Effort-steering that works = shrinking real TNS with RTL.

#---------------------------------------------------------------------
# HS3 M10K mixed-port RDW modeling arcs (the HS3 reference OOC flow
# carries exactly this exception; verified against cache_mem.sv).  A
# write-port we/datain input register has NO real launch arc: the write
# completes inside the following cycle, the read capture launches from
# the read-side registers, and a colliding read value is never consumed
# (the explicit write-through bypass registers supply it).
set_false_path -from [get_registers {*|cache:u_cache|*WRITE_ENABLE* *|cache:u_cache|*we_reg* *|cache:u_cache|*DATA_IN* *|cache:u_cache|*datain_reg* *u_gpr_bram*WRITE_ENABLE* *u_gpr_bram*we_reg* *u_gpr_bram*DATA_IN* *u_gpr_bram*datain_reg*}]

# r4: the same RDW modeling class on the two blitter FWFT FIFO M10Ks.
# fmem (blit_fetch attribute FIFO): a pushed word cannot be consumed in
# its write cycle -- since the c102 merge this FIFO is DUAL-CLOCK (push
# on c102, pop on c153) with gray-coded pointer syncs, so a push is not
# even visible to the read side for two c153 edges; the single-clock
# argument that preceded it (o_fifo_valid = (f_lvl != 0), level
# incremented at the push edge) held a fortiori.  bb_wfifo mem
# (blit_batch write-beat FIFO, single-clock c153): head refill requires
# cnt != 0 (a register), so a push-to-empty entry is never read the same
# edge, and cnt != 0 implies rp != wp.  Both are the we/datain LAUNCH
# registers only -- read-side timing is untouched.
set_false_path -from [get_registers {*|blit_fetch:u_blit_fetch|*WRITE_ENABLE* *|blit_fetch:u_blit_fetch|*DATA_IN* *|bb_wfifo:u_wfifo|*WRITE_ENABLE* *|bb_wfifo:u_wfifo|*DATA_IN*}]

# r5: the same RDW modeling class on the ascal downscale line buffer
# (framework sys/ascal.vhd, ILBUF process: i_mem write under i_lwr,
# registered read i_ldrm under i_pce -- Quartus absorbs i_ldrm as the
# M10K registered-address read, dataout combinational into the bilinear
# DSPs and captured at i_pix one cycle later).  The author's own
# ramstyle "no_rw_check" attribute on i_mem declares write/read address
# collisions DONT_CARE, so the WE/DATA_IN -> dataout write-through
# modeling arc cannot carry a consumed value: a non-colliding read's
# dataout is a pure function of the read-address register (that launch
# stays fully timed), and a colliding read is contractually undefined
# whether or not the arc makes timing.  we/datain LAUNCH registers only.
set_false_path -from [get_registers {ascal:ascal|*i_mem*WRITE_ENABLE* ascal:ascal|*i_mem*DATA_IN*}]

# r8 (proof: blitter_todo Part V 8i) covered the same RDW modeling
# class on q_mem, the 4096-deep gov cost QUEUE inferred RAM in the
# legacy closed-form governor (module wildcard *|blit_gov:u_blit_gov|*,
# deleted in 97fa0c5).  That module is dead-swept
# (docs/blitter_gov_alignment_plan.md) and its replacement - the
# cycle-stepped twin, also module blit_gov/instance u_blit_gov after a
# pure rename (was blit_gov2, 2026-08-25) - has no inferred RAM of this
# class - no equivalent exception is needed, so the constraint is
# retired rather than retargeted.

# H8 bring-up (CV1K_BRINGUP builds only; the get_registers silently match
# nothing in a mainline fit): the verdict-circle color state PTA[3:2]
# crosses c102 -> c153 through a 2-FF sync (ovl_m).  Quasi-static level -
# the diag ROM changes it at most once per check iteration and both edges
# are eventually sampled; no timing relationship needed.
set_false_path -to [get_registers {emu|core|ovl_m[*]}]
# H8p freeze-forensics sync, same class: the port-A heartbeat bit
# (toggles per frame) crosses c102 -> c153 through a 2-FF sync feeding
# an age counter; a missed sample slips one toggle of a ~60 Hz signal,
# invisible at the 0.87 s decay scale.  (The companion iq2_s shift is
# fed by blit_top's own IRQ2 shaper - same domain, no exception here.)
set_false_path -to [get_registers {emu|core|pta0_s[0]}]
# H8r: the any-payload CPU-activity toggle (vt_tgl, c102) into its
# blit-domain age sync - same class; the toggle can flip fast under
# load but a missed edge only delays an age reset by one transaction.
set_false_path -to [get_registers {emu|core|vtg_s[0]}]
# H8r CPU-vitals snapshot: 10 ms-period toggle handshake - the payload
# regs (vs_addr/vs_txn_s/vs_txf_s, c102) hold for the whole period and
# the blit-side copy fires 2-3 c153 cycles after the toggle edge, so
# the crossing arcs carry no timing requirement (ovl_m class).
set_false_path -to [get_registers {emu|core|vsg_s[0]}]
set_false_path -to [get_registers {emu|core|vsb_addr[*] emu|core|vsb_txn[*] emu|core|vsb_txf[*]}]
# H8s download forensics: the vf_* payload regs (c102, latched on the
# same 10 ms edge as vs_*) ride the SAME vs_tgl handshake into their
# blit-side vfb_* copies - identical class, same argument.
set_false_path -to [get_registers {emu|core|vfb_cnt[*] emu|core|vfb_sum[*] emu|core|vfb_bw[*] emu|core|vfb_nrw[*] emu|core|vfb_idx[*] emu|core|vfb_dcn[*]}]
# H8s panel page select (OSD status bit, quasi-static display-only
# toggle) into its blit-domain 2-FF - ovl_m class.
set_false_path -to [get_registers {emu|core|pnl_s[0]}]

#---------------------------------------------------------------------
# SDRAM (MiSTer 128 MB module, AS4C32M16SB-7 class, controller #1 at
# 102.4 MHz CL2/BL2; jtframe recipe - the hardware-proven pad-delay
# window across module types is 3.5-8.25 ns and the OSD DPS trim owns
# the per-module margin; the launch-side numbers below are datasheet
# nominals for bookkeeping, not the closure mechanism).
#
# Port phases (1 char ~ 0.81 ns; SDRAM_CLK as fitted: rise +4.37 at the
# port - the SDRAMTest-qualified +43-tap preset - tracked automatically
# by the generated clock; only this sketch is static):
#
#   ns          0        4.88     9.77     14.6     19.5
#   c102 fab    /‾‾‾‾‾‾\______/‾‾‾‾‾‾\______/‾‾‾‾‾‾\___
#   SDRAM_CLK   _____/‾‾‾‾‾‾\______/‾‾‾‾‾‾\______/‾‾‾‾
#                    C0            C1            C2      chip rises +4.37
#
#   CMD/A/DQout ==X=========================X============  IOE regs launch at
#                 fabric rise 0; chip registers at C1 (one period later,
#                 setup ~ 9.8 + 4.4 - tCO, ample; the eye campaign put
#                 the command/write-setup fail band ~2 ns further out at
#                 rel +4.4..+4.9 = abs ~6.3..6.8 ns).  The formal single-
#                 cycle check against C0 is what the SDRAM_CLK output-
#                 summary line reports (more negative at the larger
#                 preset by construction) - the documented OSD-sweep-
#                 owned class, not a real hazard.
#
# I/O nominals (-7 grade, CL2): tDS 1.5 / tDH 0.8, tIS 1.5 / tIH 0.8.
#---------------------------------------------------------------------
create_generated_clock -name SDRAM_CLK \
    -source [get_pins -compatibility_mode $pin_csdr] [get_ports {SDRAM_CLK}]

set_output_delay -clock SDRAM_CLK -max 1.5 [get_ports {SDRAM_DQ[*]}]
set_output_delay -clock SDRAM_CLK -min -0.8 [get_ports {SDRAM_DQ[*]}]
set_output_delay -clock SDRAM_CLK -max 1.5 [get_ports {SDRAM_A[*] SDRAM_BA[*] SDRAM_nCS SDRAM_nRAS SDRAM_nCAS SDRAM_nWE SDRAM_DQML SDRAM_DQMH SDRAM_CKE}]
set_output_delay -clock SDRAM_CLK -min -0.8 [get_ports {SDRAM_A[*] SDRAM_BA[*] SDRAM_nCS SDRAM_nRAS SDRAM_nCAS SDRAM_nWE SDRAM_DQML SDRAM_DQMH SDRAM_CKE}]

#---------------------------------------------------------------------
# DQ read capture - the ONE sampling instant (controller #1: altddio_in
# rise bank u_dq_ddin, tap +3.0).  Cut, exactly as the eye instrument
# cuts it (benchmarks/MiSTerSDRAMTest-CV1k/SDRAMTest.sdc), and for two
# independent reasons:
#   * the fitter has NO freedom on this arc - the capture register is
#     the pin's own hard IOE DDIO input cell, so pad->register delay is
#     a fixed device property.  A static input-delay model can only
#     redistribute global effort (the H8g lesson: an unconstrained /
#     mis-constrained port cone reprinted as -10..-20 ns of pure
#     SDRAM_CLK insertion-latency bookkeeping and warped the whole
#     c102 fit), never improve the physical result.
#   * the instant itself is board-qualified, not analysed: the eye core
#     swept phase x capture bank on real modules and controller #1 bakes
#     that operating point (docs/sdram_experiments.md sect.3, capture tap
#     +3.0 with the C2 +4374 ps preset = the qualified sweep cell 44).
#     Closure here is empirical, as in jtframe; the remaining trim is
#     the OSD DPS nudge.
# Everything downstream stays fully timed: dq_h is a c102 register and
# its fan-out (read-FIFO push data, the NOR halfword hold) is ordinary
# register-to-register c102 logic.
#---------------------------------------------------------------------
set_false_path -from [get_ports {SDRAM_DQ[*]}] -to [get_registers {*|u_pump|u_dq_ddin*}]

#---------------------------------------------------------------------
# CKIO-grid crossings between c102 and c153.  Grid-launched surfaces get
# a full CKIO by contract, but ONE c153 period must cover the documented
# mid-grid movers - so both directions are bounded at one 153.6 MHz
# period.  Conservative for everything registered on the grid; exact for
# the movers.  Since the c102 merge the surviving traffic is: the
# blit_top CDC block (exec/steal/busy toggles + level syncs), the
# blit_fetch attribute-FIFO and blit_video line-store gray pointers, the
# CV1k_nand c102<->c153 bridge (toggle request + return FIFO), the
# CV1k_ioctl packer FIFO, and the reset fan-out.
#---------------------------------------------------------------------
set_max_delay 6.2 -from $c102 -to $c153
set_min_delay 0   -from $c102 -to $c153
set_max_delay 6.2 -from $c153 -to $c102
set_min_delay 0   -from $c153 -to $c102

# Framework clocks (CLK_50M cfg FSM, CLK_AUDIO, HDMI/video PLLs) are
# grouped asynchronous by sys/sys_top.sdc; those crossings are 2-FF
# synchronized or quasi-static.

# RTC tick: emu divides CLK_AUDIO (24.576 MHz) by 750 into rtc_32k, which
# clocks HS3's RTC prescaler (EXTAL2 on silicon).  Declared and cut loose
# - the RTC treats it as an async crystal, exactly like the real chip.
create_generated_clock -name rtc32k -source [get_pins {emu|rtc_32k|clk}] \
    -divide_by 750 [get_pins {emu|rtc_32k|q}]
set_clock_groups -asynchronous -group {rtc32k}

# YMZ770C core domain (2026-09-09): runs on c102 with a 4-of-25 clock
# enable (enabled edges at counts 0/6/12/18 of a mod-25 counter, so at
# least SIX c102 cycles apart).  Every register in the YMZ hierarchy is
# gated by that enable (or by the free-running 153.6 MHz DDR side of
# rom_cdc, whose crossings are gray-pointer FIFOs), so register-to-register
# paths inside the core have 6 cycles: the 48-bit MAC lanes were designed
# for the 61 ns XI period and fail at -17 ns single-cycle (measured).
# Paths into the core from outside (enable, freeze, host CDC, agent ss
# port) and out of it (PCM, DDR client) stay single-cycle.  PLL C4 is no
# longer used by the core.
set ymz_regs [get_registers {emu|core|u_ymz770c|*}]
set_multicycle_path -setup -end 6 -from $ymz_regs -to $ymz_regs
set_multicycle_path -hold  -end 5 -from $ymz_regs -to $ymz_regs

#---------------------------------------------------------------------
# blit_video pixel readout: o_px loads only at dot_ce instants and every
# input of that load changes on the same cadence (per-line latch;
# display-half line_buf never written while displayed).  Since the c102
# merge a dot is DOT_CKIO CKIO periods = 16 c102 cycles, so 4 periods
# stays a conservative fraction.
#---------------------------------------------------------------------
set_multicycle_path -setup -end 4 -to [get_registers {emu|core|u_blit|u_blit_video|o_px[*]}]
set_multicycle_path -hold  -end 3 -to [get_registers {emu|core|u_blit|u_blit_video|o_px[*]}]

#---------------------------------------------------------------------
# Reset-release recovery (sys_rst_n = cpu_go = cpu_por_go & ~dl_hold &
# ~dl_hold_q, sim/ikacore_CV1k.sv reset sequencer).  Three proven cuts;
# dl_hold_q / cpu_por_go release arcs stay constrained on purpose.
#
# (1) Controller-#1 NOR-loader activity: dl_hold carries ld_busy =
#     o_LD_BUSY = (ldf_valid | i_LD_DOWNLOAD), so the download FIFO's
#     level registers comb into cpu_go.  Quiescent at every deassert BY
#     CONSTRUCTION: the FIFO only holds halfwords while a download is in
#     flight, and the release edge is launched by the dl_hold_q
#     quantizer one CKIO_PCEN after everything is quiet.  -to covers
#     every sys_rst_n async endpoint (the loader's functional consumers
#     - the SDRAM pads and o_IOCTL_WAIT - stay timed).
#
#     `bsr_s` JOINS THE ENDPOINT LIST (fit #1 finding, 2026-07-28): since
#     the c102 merge the VRAM stack no longer takes sys_rst_n directly -
#     it goes through the core's own async-assert/sync-release
#     synchronizer (`bsr_s`, clocked by blit_clk, cleared by sys_rst_n),
#     so THAT register pair is now the first async endpoint on the path
#     and the submodule filters below miss it.  Fit #1 reported exactly
#     that arc as the worst recovery family (c153 -1.756, TNS -5.6k,
#     u_ldf|rp/wp -> bsr_s).  The quiescence proof is unchanged - it is
#     the same launch registers and the same quantized release edge, one
#     level earlier in the reset tree.
set_false_path -from [get_registers {emu|core|u_pump|u_ldf|*}] -to [get_registers {emu|core|u_blit|* emu|core|u_batch|* emu|core|u_harness|* emu|core|u_u2_nand|* emu|core|u_u13_cpld|* emu|core|bsr_s[*]}]
# (2) ioctl stream/hold registers: same quiescence, same release edge.
#     Scoped to the blit core ONLY - the stream has REAL data arcs into
#     the harness DDR3 mux and the NAND image path, which stay timed.
set_false_path -from [get_registers {emu|core|u_ioctl|*}] -to [get_registers {emu|core|u_blit|* emu|core|u_batch|* emu|core|bsr_s[*]}]
# (3) The raw hps_io ioctl_download register: its fall can never be the
#     release edge - dl_hold_q sets the first blit clock after dl_hold
#     rises and clears only at a CKIO_PCEN edge, so cpu_go is still held
#     low by the quantizer when the raw bit falls.  Assertion needs no
#     timing.  Scoped to the blit core; the functional consumers
#     (CV1k_ioctl, the controller's loader port, emu DDRAM download mux)
#     stay timed.
set_false_path -from [get_registers {emu|hps_io|ioctl_download*}] -to [get_registers {emu|core|u_blit|* emu|core|u_batch|* emu|core|bsr_s[*]}]
