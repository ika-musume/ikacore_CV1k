// ikacore_CV1k core PLL - ONE fractional-N VCO at (as close as the 32-bit
// DSM allows to) 1228.8 MHz, hand-authored via the advanced physical
// parameters (the wizard GUI cannot express this plan):  [H7b.8]
//   VCO  = 50 MHz x (24 + 2473901162/2^32) = 1228.799999994 MHz (-5.9 mHz)
//   C0 /8  -> 153.6 MHz  (blit / DDR3 / video domain)
//   C1 /12 -> 102.4 MHz  (CPU / board / SDRAM-controller domain)
//   C2 /12 -> 102.4 MHz  SDRAM_CLK, phase preset +43 VCO/8 taps = +4374 ps
//              (2026-07-28: the SDRAMTest-QUALIFIED operating point =
//              the +19-tap/+1933 ps H8h bake PLUS the eye campaign's
//              +24 DPS units - sweep cell 44, center of chip 1's
//              20-minute-qualified bin, both chips' pass windows;
//              docs/sdram_experiments.md sect.3.  The eye instrument
//              swept ON TOP of the same +1933 bake with the same DDIO
//              IOE exit, so this bake reproduces the qualified silicon
//              state exactly; knob 0 = this point.)
//   C3 /24 -> 51.2 MHz   H8h grid-parity tap, +270 deg (144 taps)
//        (H7b.8: SDRAM_CLK leaves via a DDIO IOE cell - the first
//        +7833 ps value predates the DDIO output; a plain assign buried
//        the preset under ~13.8 ns of PLL->pad routing (fit #2).)
//            runtime trim = OSD dynamic phase shift via the reconfig
//            MGMT port (DPS reg 6, cnt_sel 2, latch-then-START), 1 tap
//            = 101.7 ps.
//   C4 /75 -> 16.384 MHz  YMZ770C-F XI (audio core reference clock);
//              1228.8 / 75 = exactly 16.384 MHz.  Odd division (hi=38,
//              lo=37) with c_cnt_odd_div_duty_en4 TRUE for the exact 50%
//              duty.  Static, no reconfig-walk term (like C0/C1).
// Base skeleton: benchmarks/MiSTerDDR3Test-CV1k rtl/pll (Quartus 17.0
// generated); cp/bwctrl left at the framework-wide 20/4000 +
// PLL_BANDWIDTH_PRESET AUTO (pll_0002.qip), same as sys/pll_hdmi.
`timescale 1ns/10ps
module  pll_0002(

	// interface 'refclk'
	input wire refclk,

	// interface 'reset'
	input wire rst,

	// interface 'outclk0'
	output wire outclk_0,

	// interface 'outclk1'
	output wire outclk_1,

	// interface 'outclk2'
	output wire outclk_2,

	// interface 'outclk3'  (H8h grid-parity tap)
	output wire outclk_3,

	// interface 'outclk4'  (YMZ770C-F XI, 16.384 MHz)
	output wire outclk_4,

	// interface 'locked'
	output wire locked,

	// interface 'reconfig_to_pll'
	input wire [63:0] reconfig_to_pll,

	// interface 'reconfig_from_pll'
	output wire [63:0] reconfig_from_pll
);

	altera_pll #(
		.fractional_vco_multiplier("true"),
		.reference_clock_frequency("50.0 MHz"),
		.pll_fractional_cout(32),
		.pll_dsm_out_sel("1st_order"),
		.operation_mode("direct"),
		.number_of_clocks(5),
		.output_clock_frequency0("153.600000 MHz"),
		.phase_shift0("0 ps"),
		.duty_cycle0(50),
		.output_clock_frequency1("102.400000 MHz"),
		.phase_shift1("0 ps"),
		.duty_cycle1(50),
		.output_clock_frequency2("102.400000 MHz"),
		.phase_shift2("4374 ps"),
		.duty_cycle2(50),
		// H8h: C3 = 51.2 MHz grid-parity tap at +270 deg (144 VCO/8 taps
		// = 18 VCO cycles = 14648 ps of the 19531 ps period).  Sampled
		// as DATA by the core's POR-release quantizer in the 102.4
		// domain: HIGH across the 102.4 edges coincident with a 153.6
		// rising edge (type A), LOW across the mid-grid edges - ~4.9 ns
		// from either transition.  NOT in the H8d reconfig write list -
		// a full-reconfig commit DPRIO-writes only touched counters, so
		// this static plan survives every OSD phase step.
		.output_clock_frequency3("51.200000 MHz"),
		.phase_shift3("14648 ps"),
		.duty_cycle3(50),
		// C4: YMZ770C-F XI, /75 off the 1228.8 MHz VCO = 16.384 MHz exact
		// (1228.8 / 75 = 16.384).  Odd division (hi=38, lo=37) - the
		// c_cnt_odd_div_duty_en4 param below carries the 50% duty per
		// the atom's own odd-mode counting (see altera_pll_reconfig_core
		// / the vendor scale_cntr rule); C0..C3 above are even divisions
		// so their odd_div_duty_en stays "false".
		.output_clock_frequency4("16.384000 MHz"),
		.phase_shift4("0 ps"),
		.duty_cycle4(50),
		.output_clock_frequency5("0 MHz"),
		.phase_shift5("0 ps"),
		.duty_cycle5(50),
		.output_clock_frequency6("0 MHz"),
		.phase_shift6("0 ps"),
		.duty_cycle6(50),
		.output_clock_frequency7("0 MHz"),
		.phase_shift7("0 ps"),
		.duty_cycle7(50),
		.output_clock_frequency8("0 MHz"),
		.phase_shift8("0 ps"),
		.duty_cycle8(50),
		.output_clock_frequency9("0 MHz"),
		.phase_shift9("0 ps"),
		.duty_cycle9(50),
		.output_clock_frequency10("0 MHz"),
		.phase_shift10("0 ps"),
		.duty_cycle10(50),
		.output_clock_frequency11("0 MHz"),
		.phase_shift11("0 ps"),
		.duty_cycle11(50),
		.output_clock_frequency12("0 MHz"),
		.phase_shift12("0 ps"),
		.duty_cycle12(50),
		.output_clock_frequency13("0 MHz"),
		.phase_shift13("0 ps"),
		.duty_cycle13(50),
		.output_clock_frequency14("0 MHz"),
		.phase_shift14("0 ps"),
		.duty_cycle14(50),
		.output_clock_frequency15("0 MHz"),
		.phase_shift15("0 ps"),
		.duty_cycle15(50),
		.output_clock_frequency16("0 MHz"),
		.phase_shift16("0 ps"),
		.duty_cycle16(50),
		.output_clock_frequency17("0 MHz"),
		.phase_shift17("0 ps"),
		.duty_cycle17(50),
		.pll_type("Cyclone V"),
		.pll_subtype("Reconfigurable"),
		.m_cnt_hi_div(12),
		.m_cnt_lo_div(12),
		.n_cnt_hi_div(256),
		.n_cnt_lo_div(256),
		.m_cnt_bypass_en("false"),
		.n_cnt_bypass_en("true"),
		.m_cnt_odd_div_duty_en("false"),
		.n_cnt_odd_div_duty_en("false"),
		.c_cnt_hi_div0(4),
		.c_cnt_lo_div0(4),
		.c_cnt_prst0(1),
		.c_cnt_ph_mux_prst0(0),
		.c_cnt_in_src0("ph_mux_clk"),
		.c_cnt_bypass_en0("false"),
		.c_cnt_odd_div_duty_en0("false"),
		.c_cnt_hi_div1(6),
		.c_cnt_lo_div1(6),
		.c_cnt_prst1(1),
		.c_cnt_ph_mux_prst1(0),
		.c_cnt_in_src1("ph_mux_clk"),
		.c_cnt_bypass_en1("false"),
		.c_cnt_odd_div_duty_en1("false"),
		.c_cnt_hi_div2(6),
		.c_cnt_lo_div2(6),
		// 2026-07-28: +43 taps (4374 ps) = the SDRAMTest-qualified
		// operating point.  Derivation: the eye instrument's own PLL
		// baked the same +19-tap/+1933 ps preset and its DPS sweep
		// applied ABSOLUTE offsets on top of it after every relock -
		// the hardware-qualified cell 44 therefore sits at 19 + 24 =
		// 43 taps total (chip 1 20-min soak green across cells 40-47
		// = 40..48 taps; both chips' pass windows span roughly 29..71
		// taps).  Knob 0 = this point; the OSD knob remains a
		// +/-16-click x 4-tap trim around THIS preset, executed by
		// the latch-then-START full walk (the emu glue).  History
		// (H8f/H8g/H8h ladders, board #9 "+1 click") is superseded by
		// the eye measurement - docs/sdram_experiments.md sect.3.
		// taps = (prst-1)*8 + ph_mux.
		.c_cnt_prst2(6),
		.c_cnt_ph_mux_prst2(3),
		.c_cnt_in_src2("ph_mux_clk"),
		.c_cnt_bypass_en2("false"),
		.c_cnt_odd_div_duty_en2("false"),
		// H8h C3: /24 off the 1228.8 MHz VCO = 51.2 MHz, phase preset
		// 144 taps ((prst-1)*8 + ph_mux, same convention as C2 above)
		.c_cnt_hi_div3(12),
		.c_cnt_lo_div3(12),
		.c_cnt_prst3(19),
		.c_cnt_ph_mux_prst3(0),
		.c_cnt_in_src3("ph_mux_clk"),
		.c_cnt_bypass_en3("false"),
		.c_cnt_odd_div_duty_en3("false"),
		// C4: /75 off the 1228.8 MHz VCO = 16.384 MHz exact (YMZ770C-F XI).
		// Odd division: hi=38/lo=37 (38+37=75), odd_div_duty_en TRUE so
		// the atom's half-VCO odd-mode counting lands the duty at the
		// exact 50% split instead of the (hi/(hi+lo)) even-mode ratio.
		.c_cnt_hi_div4(38),
		.c_cnt_lo_div4(37),
		.c_cnt_prst4(1),
		.c_cnt_ph_mux_prst4(0),
		.c_cnt_in_src4("ph_mux_clk"),
		.c_cnt_bypass_en4("false"),
		.c_cnt_odd_div_duty_en4("true"),
		.c_cnt_hi_div5(1),
		.c_cnt_lo_div5(1),
		.c_cnt_prst5(1),
		.c_cnt_ph_mux_prst5(0),
		.c_cnt_in_src5("ph_mux_clk"),
		.c_cnt_bypass_en5("true"),
		.c_cnt_odd_div_duty_en5("false"),
		.c_cnt_hi_div6(1),
		.c_cnt_lo_div6(1),
		.c_cnt_prst6(1),
		.c_cnt_ph_mux_prst6(0),
		.c_cnt_in_src6("ph_mux_clk"),
		.c_cnt_bypass_en6("true"),
		.c_cnt_odd_div_duty_en6("false"),
		.c_cnt_hi_div7(1),
		.c_cnt_lo_div7(1),
		.c_cnt_prst7(1),
		.c_cnt_ph_mux_prst7(0),
		.c_cnt_in_src7("ph_mux_clk"),
		.c_cnt_bypass_en7("true"),
		.c_cnt_odd_div_duty_en7("false"),
		.c_cnt_hi_div8(1),
		.c_cnt_lo_div8(1),
		.c_cnt_prst8(1),
		.c_cnt_ph_mux_prst8(0),
		.c_cnt_in_src8("ph_mux_clk"),
		.c_cnt_bypass_en8("true"),
		.c_cnt_odd_div_duty_en8("false"),
		.c_cnt_hi_div9(1),
		.c_cnt_lo_div9(1),
		.c_cnt_prst9(1),
		.c_cnt_ph_mux_prst9(0),
		.c_cnt_in_src9("ph_mux_clk"),
		.c_cnt_bypass_en9("true"),
		.c_cnt_odd_div_duty_en9("false"),
		.c_cnt_hi_div10(1),
		.c_cnt_lo_div10(1),
		.c_cnt_prst10(1),
		.c_cnt_ph_mux_prst10(0),
		.c_cnt_in_src10("ph_mux_clk"),
		.c_cnt_bypass_en10("true"),
		.c_cnt_odd_div_duty_en10("false"),
		.c_cnt_hi_div11(1),
		.c_cnt_lo_div11(1),
		.c_cnt_prst11(1),
		.c_cnt_ph_mux_prst11(0),
		.c_cnt_in_src11("ph_mux_clk"),
		.c_cnt_bypass_en11("true"),
		.c_cnt_odd_div_duty_en11("false"),
		.c_cnt_hi_div12(1),
		.c_cnt_lo_div12(1),
		.c_cnt_prst12(1),
		.c_cnt_ph_mux_prst12(0),
		.c_cnt_in_src12("ph_mux_clk"),
		.c_cnt_bypass_en12("true"),
		.c_cnt_odd_div_duty_en12("false"),
		.c_cnt_hi_div13(1),
		.c_cnt_lo_div13(1),
		.c_cnt_prst13(1),
		.c_cnt_ph_mux_prst13(0),
		.c_cnt_in_src13("ph_mux_clk"),
		.c_cnt_bypass_en13("true"),
		.c_cnt_odd_div_duty_en13("false"),
		.c_cnt_hi_div14(1),
		.c_cnt_lo_div14(1),
		.c_cnt_prst14(1),
		.c_cnt_ph_mux_prst14(0),
		.c_cnt_in_src14("ph_mux_clk"),
		.c_cnt_bypass_en14("true"),
		.c_cnt_odd_div_duty_en14("false"),
		.c_cnt_hi_div15(1),
		.c_cnt_lo_div15(1),
		.c_cnt_prst15(1),
		.c_cnt_ph_mux_prst15(0),
		.c_cnt_in_src15("ph_mux_clk"),
		.c_cnt_bypass_en15("true"),
		.c_cnt_odd_div_duty_en15("false"),
		.c_cnt_hi_div16(1),
		.c_cnt_lo_div16(1),
		.c_cnt_prst16(1),
		.c_cnt_ph_mux_prst16(0),
		.c_cnt_in_src16("ph_mux_clk"),
		.c_cnt_bypass_en16("true"),
		.c_cnt_odd_div_duty_en16("false"),
		.c_cnt_hi_div17(1),
		.c_cnt_lo_div17(1),
		.c_cnt_prst17(1),
		.c_cnt_ph_mux_prst17(0),
		.c_cnt_in_src17("ph_mux_clk"),
		.c_cnt_bypass_en17("true"),
		.c_cnt_odd_div_duty_en17("false"),
		.pll_vco_div(2),
		.pll_cp_current(20),
		.pll_bwctrl(4000),
		.pll_output_clk_frequency("1228.799999 MHz"),
		.pll_fractional_division("2473901162"),
		.mimic_fbclk_type("none"),
		.pll_fbclk_mux_1("glb"),
		.pll_fbclk_mux_2("m_cnt"),
		.pll_m_cnt_in_src("ph_mux_clk"),
		.pll_slf_rst("true")
	) altera_pll_i (
		.rst	(rst),
		.outclk	({outclk_4, outclk_3, outclk_2, outclk_1, outclk_0}),
		.locked	(locked),
		.reconfig_to_pll	(reconfig_to_pll),
		.fboutclk	( ),
		.fbclk	(1'b0),
		.refclk	(refclk),
		.reconfig_from_pll	(reconfig_from_pll)
	);
endmodule

