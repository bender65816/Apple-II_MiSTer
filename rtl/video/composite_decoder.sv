// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Jamie Blanks

// SMPTE-170M / RS-170A NTSC composite decoder (14.318 MHz, 4x fsc sample domain).
// Vertical flags pass through from the Apple II timing generator (Jim Sather,
// Understanding the Apple IIe, Ch. 3 & Ch. 8).

module composite_decoder #(
	parameter SPC = 4,
	parameter PHASE_SYNC_RISE = 24'h000000,
	parameter HCNT_W = 10,
	parameter LUMA_LP = 1,
	parameter PIX_DIV = 1,
	parameter AXIS = 0,
	parameter Q_NEG = 0,
	// SMPTE-170M / NTSC YIQ-to-RGB matrix in signed Q8:
	//   R = Y + 0.956*I + 0.621*Q
	//   G = Y - 0.272*I - 0.647*Q
	//   B = Y - 1.106*I + 1.703*Q
	parameter signed [17:0] MAT_RI = 18'sd245,
	parameter signed [17:0] MAT_RQ = 18'sd159,
	parameter signed [17:0] MAT_GI = -18'sd70,
	parameter signed [17:0] MAT_GQ = -18'sd166,
	parameter signed [17:0] MAT_BI = -18'sd283,
	parameter signed [17:0] MAT_BQ = 18'sd436
)(
	input                clk,
	input                reset,
	input                ce,
	input  signed [23:0] comp,
	input                vs,
	input                vb,
	input          [7:0] sat,
	input          [7:0] hue,
	input          [3:0] chroma_trail,
	input          [3:0] sharpness,
	input          [1:0] black_stretch,
	input  signed [15:0] brightness,
	input         [15:0] contrast,
	input                i_mirror,
	input                color_line,
	input          [1:0] comb_mode,

	output logic         ce_out,
	output logic         pix_out,
	output logic         hs_out,
	output logic         vs_out,
	output logic         hb_out,
	output logic         vb_out,
	output logic   [7:0] r_out,
	output logic   [7:0] g_out,
	output logic   [7:0] b_out
);

localparam HALFC       = SPC / 2;
localparam [31:0] PHASE_INC  = 32'd16777216 / SPC;
localparam [31:0] PHASE_FRAC = 32'd16777216 % SPC;
localparam PHASE_REM_W = $clog2(SPC);
localparam [31:0] BOX_RECIP  = 32'd65536 / SPC;

localparam BURST_ACC = 32;
localparam BURST_SH  = 5;
localparam CLAMP_ACC = 16;
localparam CLAMP_SH  = 4;

function automatic integer tenths_us(input integer t);
	tenths_us = (SPC * 3579545 / 1000) * t / 10000;
endfunction

localparam [10:0]       HS_WIDTH    = 11'(tenths_us(47));
localparam [10:0]       BURST_GATE  = 11'd74;
localparam [10:0]       CLAMP_GATE  = 11'(tenths_us(99));
localparam [10:0]       HB_END      = 11'(tenths_us(154));
localparam [HCNT_W-1:0] FRONT_PORCH = HCNT_W'(132);

localparam signed [23:0] SLICE     = 24'sd209715;
localparam signed [23:0] TIP_DECAY = 24'sd2;

localparam LP_DLY    = (LUMA_LP > 1) ? (LUMA_LP + 2) / 2 : 0;
localparam PK_SPAN   = SPC / 2 + 1;
localparam ALIGN_DLY = LP_DLY + PK_SPAN;
localparam [31:0] LP_RECIP    = 32'd65536 / LUMA_LP;
localparam [31:0] MIN_MAG2    = 32'd16384;
localparam        BURST_SHIFT = 8;
localparam [7:0]  BURST_CONV  = 8'(AXIS);
localparam [31:0] DIV_NUM     = 32'h49F700A6;

function automatic signed [15:0] sat16(input signed [17:0] v);
	if      (v >  18'sd32767) sat16 =  16'sd32767;
	else if (v < -18'sd32768) sat16 = 16'sh8000;
	else                      sat16 =  v[15:0];
endfunction

logic signed [23:0] tip;
logic sync_l, sync_d;
logic [HCNT_W-1:0] hcnt, line_len, front_at;

always_ff @(posedge clk) if (reset) begin
	tip <= 24'sh7fffff;
	sync_l <= 1'b0;
	sync_d <= 1'b0;
end else if (ce) begin
	tip <= (comp < tip) ? comp : tip + TIP_DECAY;
	sync_l <= comp < tip + SLICE;
	sync_d <= sync_l;
end

wire line_start = sync_l && ~sync_d;

wire [9:0] hpos;
generate
	if (HCNT_W > 10) begin : hpos_sat
		assign hpos = |hcnt[HCNT_W-1:10] ? 10'h3ff : hcnt[9:0];
	end else begin : hpos_full
		assign hpos = hcnt;
	end
endgenerate

wire in_burst  = ({1'b0, hpos} >= BURST_GATE) && ({1'b0, hpos} < BURST_GATE + 11'(BURST_ACC));
wire in_clamp  = ({1'b0, hpos} >= CLAMP_GATE) && ({1'b0, hpos} < CLAMP_GATE + 11'(CLAMP_ACC));
wire burst_fin = ({1'b0, hpos} == BURST_GATE + 11'(BURST_ACC));
wire clamp_fin = ({1'b0, hpos} == CLAMP_GATE + 11'(CLAMP_ACC));

always_ff @(posedge clk) if (reset) begin
	hcnt <= {HCNT_W{1'b1}};
	line_len <= {HCNT_W{1'b1}};
	front_at <= {HCNT_W{1'b1}};
end else if (ce) begin
	if (line_start) begin
		hcnt <= {HCNT_W{1'b0}};
		line_len <= hcnt + 1'b1;
		front_at <= hcnt + 1'b1 - FRONT_PORCH;
	end else if (~&hcnt) begin
		hcnt <= hcnt + 1'b1;
	end
end

wire hs_i = ({1'b0, hpos} < HS_WIDTH);
wire hb_i = ({1'b0, hpos} < HB_END) || (hcnt >= front_at);

logic signed [28:0] black_acc;
logic signed [23:0] black;
logic signed [15:0] c16;

wire signed [24:0] c_sub = comp - black;
wire signed [24:0] c_shf = c_sub >>> 8;

always_ff @(posedge clk) if (reset) begin
	black_acc <= 29'sd0;
	black <= 24'sd0;
	c16 <= 16'sd0;
end else if (ce) begin
	if (hpos == 10'd0) black_acc <= 29'sd0;
	else if (in_clamp) black_acc <= black_acc + {{5{comp[23]}}, comp};
	if (clamp_fin)     black <= black_acc[27:CLAMP_SH];

	if      (c_shf >  25'sd32767) c16 <=  16'sd32767;
	else if (c_shf < -25'sd32768) c16 <= 16'sh8000;
	else                          c16 <=  c_shf[15:0];
end

logic [HCNT_W-1:0]  hcnt_d;
logic signed [15:0] prev;
logic [15:0]        linebuf_rd;

wire [HCNT_W:0]   comb_ahead = {1'b0, hcnt} + 1'b1;
wire [HCNT_W-1:0] comb_rd = (comb_ahead >= {1'b0, line_len}) ?
	comb_ahead[HCNT_W-1:0] - line_len : comb_ahead[HCNT_W-1:0];

// Reset-free 1024x16 M10K prior-line store for 2-line vertical comb.
(* ramstyle = "M10K" *) logic [15:0] linebuf_mem [0:1023];
always_ff @(posedge clk) begin
	if (ce) linebuf_mem[hcnt_d] <= $unsigned(c16);
	linebuf_rd <= linebuf_mem[comb_rd];
end

logic [1:0] lines_seen;

always_ff @(posedge clk) if (reset) begin
	hcnt_d <= {HCNT_W{1'b0}};
	prev <= 16'sd0;
	lines_seen <= 2'd0;
end else if (ce) begin
	hcnt_d <= hcnt;
	prev   <= (lines_seen == 2'd3) ? $signed(linebuf_rd) : c16;
	if (line_start && lines_seen != 2'd3) lines_seen <= lines_seen + 2'd1;
end

// Shared 16-deep circular pointer and post-reset valid counter for MLAB histories.
logic [3:0] dly_wr_ptr;
logic [3:0] dly_pend_addr;
logic       dly_pend_we;
logic [4:0] dly_valid;

// Notch / comb luma-chroma separator (912-sample line = 228 fsc cycles).
logic [HALFC-1:0][15:0] nd, ndc;
logic signed [15:0] yc, cc, yc_d, y_lp;
logic [SPC-1:0][15:0] dbuf;
logic [15:0] dacc;
logic [4:0]  alpha;

wire signed [15:0] c_del = $signed(nd[HALFC-1]);
logic signed [15:0] c16_d2;
generate
	if (HALFC >= 2) begin : gen_c16d2_nd
		assign c16_d2 = $signed(nd[1]);
	end else begin : gen_c16d2_reg
		logic signed [15:0] c16_d1_r, c16_d2_r;
		always_ff @(posedge clk) if (reset) begin
			c16_d1_r <= 16'sd0;
			c16_d2_r <= 16'sd0;
		end else if (ce) begin
			c16_d1_r <= c16;
			c16_d2_r <= c16_d1_r;
		end
		assign c16_d2 = c16_d2_r;
	end
endgenerate
wire signed [16:0] v_sum = c16 + prev;

// Zero-DSP 4-bit shift-add blend for adaptive comb_mode == 2:
//   c16*(16 - alpha) + v_avg*alpha = (c16 <<< 4) + (v_avg - c16)*alpha
wire signed [16:0] cv_diff  = $signed(v_sum[16:1]) - c16;
wire signed [22:0] cv_mul   = (alpha[0] ? {{6{cv_diff[16]}}, cv_diff}         : 23'sd0)
                            + (alpha[1] ? {{5{cv_diff[16]}}, cv_diff, 1'b0}   : 23'sd0)
                            + (alpha[2] ? {{4{cv_diff[16]}}, cv_diff, 2'b00}  : 23'sd0)
                            + (alpha[3] ? {{3{cv_diff[16]}}, cv_diff, 3'b000} : 23'sd0);
wire signed [22:0] cs_blend = alpha[4] ? {{3{v_sum[16]}}, v_sum[16:1], 4'b0000}
                                       : ({{3{c16[15]}}, c16, 4'b0000} + cv_mul);

wire signed [15:0] cs = (comb_mode == 2'd0 || !color_line) ? c16 :
                        (comb_mode == 2'd1)                ? v_sum[16:1] :
                                                             cs_blend[17:2];
wire signed [15:0] cs_del = $signed(ndc[HALFC-1]);
wire signed [16:0] n_sum  = c16 + c_del;
wire signed [16:0] n_dif  = cs  - cs_del;

wire signed [16:0] v_err = v_sum[16:1] - n_sum[16:1];
wire [15:0] v_abs  = v_err[16] ? 16'(-v_err) : v_err[15:0];
wire [15:0] d_old  = dbuf[SPC-1];
wire [15:0] dacc_n = dacc + v_abs - d_old;
wire [15:0] d_mean;
generate
	if (SPC == 4) begin : gen_dmean_spc4
		assign d_mean = {2'b00, dacc_n[15:2]};
	end else begin : gen_dmean_gen
		wire [31:0] dacc_d = dacc_n * BOX_RECIP[15:0];
		assign d_mean = dacc_d[31:16];
	end
endgenerate
wire [4:0] alpha_adapt = (d_mean[15:5] >= 11'd16) ? 5'd0 : 5'd16 - {1'b0, d_mean[8:5]};
wire [4:0] alpha_n = (comb_mode == 2'd1) ? 5'd16 : (comb_mode == 2'd2) ? alpha_adapt : 5'd0;

wire signed [16:0] y_sum = yc + yc_d;

always_ff @(posedge clk) if (reset) begin
	nd    <= '0;
	ndc   <= '0;
	dbuf  <= '0;
	dacc  <= 16'd0;
	alpha <= 5'd0;
	yc    <= 16'sd0;
	cc    <= 16'sd0;
	yc_d  <= 16'sd0;
	y_lp  <= 16'sd0;
end else if (ce) begin
	nd    <= {nd[HALFC-2:0], c16};
	ndc   <= {ndc[HALFC-2:0], cs};
	dbuf  <= {dbuf[SPC-2:0], v_abs};
	dacc  <= dacc_n;
	alpha <= alpha_n;
	yc    <= n_sum[16:1];
	cc    <= n_dif[16:1];
	yc_d  <= yc;
	y_lp  <= color_line ? y_sum[16:1] : c16_d2;
end

function automatic signed [10:0] qsin(input [6:0] a);
	case (a)
		7'd0 : qsin = 11'sd0;
		7'd1 : qsin = 11'sd13;
		7'd2 : qsin = 11'sd25;
		7'd3 : qsin = 11'sd38;
		7'd4 : qsin = 11'sd50;
		7'd5 : qsin = 11'sd63;
		7'd6 : qsin = 11'sd75;
		7'd7 : qsin = 11'sd87;
		7'd8 : qsin = 11'sd100;
		7'd9 : qsin = 11'sd112;
		7'd10: qsin = 11'sd124;
		7'd11: qsin = 11'sd136;
		7'd12: qsin = 11'sd148;
		7'd13: qsin = 11'sd160;
		7'd14: qsin = 11'sd172;
		7'd15: qsin = 11'sd184;
		7'd16: qsin = 11'sd196;
		7'd17: qsin = 11'sd207;
		7'd18: qsin = 11'sd218;
		7'd19: qsin = 11'sd230;
		7'd20: qsin = 11'sd241;
		7'd21: qsin = 11'sd252;
		7'd22: qsin = 11'sd263;
		7'd23: qsin = 11'sd273;
		7'd24: qsin = 11'sd284;
		7'd25: qsin = 11'sd294;
		7'd26: qsin = 11'sd304;
		7'd27: qsin = 11'sd314;
		7'd28: qsin = 11'sd324;
		7'd29: qsin = 11'sd334;
		7'd30: qsin = 11'sd343;
		7'd31: qsin = 11'sd352;
		7'd32: qsin = 11'sd361;
		7'd33: qsin = 11'sd370;
		7'd34: qsin = 11'sd379;
		7'd35: qsin = 11'sd387;
		7'd36: qsin = 11'sd395;
		7'd37: qsin = 11'sd403;
		7'd38: qsin = 11'sd410;
		7'd39: qsin = 11'sd418;
		7'd40: qsin = 11'sd425;
		7'd41: qsin = 11'sd432;
		7'd42: qsin = 11'sd438;
		7'd43: qsin = 11'sd445;
		7'd44: qsin = 11'sd451;
		7'd45: qsin = 11'sd456;
		7'd46: qsin = 11'sd462;
		7'd47: qsin = 11'sd467;
		7'd48: qsin = 11'sd472;
		7'd49: qsin = 11'sd477;
		7'd50: qsin = 11'sd481;
		7'd51: qsin = 11'sd485;
		7'd52: qsin = 11'sd489;
		7'd53: qsin = 11'sd492;
		7'd54: qsin = 11'sd496;
		7'd55: qsin = 11'sd499;
		7'd56: qsin = 11'sd501;
		7'd57: qsin = 11'sd503;
		7'd58: qsin = 11'sd505;
		7'd59: qsin = 11'sd507;
		7'd60: qsin = 11'sd509;
		7'd61: qsin = 11'sd510;
		7'd62: qsin = 11'sd510;
		7'd63: qsin = 11'sd511;
		7'd64: qsin = 11'sd511;
		default: qsin = 11'sd511;
	endcase
endfunction

function automatic signed [10:0] sine(input [7:0] p);
	logic [6:0] idx;
	logic signed [10:0] v;
	idx  = p[6] ? (7'd64 - {1'b0, p[5:0]}) : {1'b0, p[5:0]};
	v    = qsin(idx);
	sine = p[7] ? -v : v;
endfunction

// Subcarrier demodulator: at SPC=4 (0/90/180/270 deg), sine is {0, +511, 0, -511},
// reducing both demodulator DSPs + sine ROMs to one exact (cc<<9) - cc subtractor.
logic signed [17:0] i_dem, q_dem;
generate
	if (SPC == 4 && PHASE_SYNC_RISE == 24'h000000) begin : gen_demod_spc4
		logic [1:0] ph_q;
		always_ff @(posedge clk) if (reset) begin
			ph_q <= 2'd0;
		end else if (line_start && (hpos == 10'd911)) begin
			ph_q <= 2'd1;
		end else if (ce) begin
			ph_q <= ph_q + 2'd1;
		end

		wire signed [26:0] cc_p511 = {{2{cc[15]}}, cc, 9'd0} - {{11{cc[15]}}, cc};
		wire signed [26:0] cc_n511 = {{11{cc[15]}}, cc} - {{2{cc[15]}}, cc, 9'd0};
		wire signed [17:0] i_raw_s  = (ph_q == 2'd1) ? cc_p511[26:9] :
		                              (ph_q == 2'd3) ? cc_n511[26:9] : 18'sd0;
		wire signed [17:0] q_raw_s  = (ph_q == 2'd0) ? cc_p511[26:9] :
		                              (ph_q == 2'd2) ? cc_n511[26:9] : 18'sd0;
		wire unused_dem = &{1'b0, cc_p511[8:0], cc_n511[8:0]};

		always_ff @(posedge clk) if (reset) begin
			i_dem <= 18'sd0;
			q_dem <= 18'sd0;
		end else if (ce) begin
			i_dem <= i_raw_s;
			q_dem <= Q_NEG ? -q_raw_s : q_raw_s;
		end
	end else begin : gen_demod_gen
		logic [23:0] phase;
		logic [PHASE_REM_W-1:0] phase_rem;
		wire [PHASE_REM_W:0] phase_rem_next = {1'b0, phase_rem} + PHASE_FRAC[PHASE_REM_W:0];

		always_ff @(posedge clk) if (reset) begin
			phase <= 24'd0;
			phase_rem <= '0;
		end else if (line_start && (hpos == 10'd911)) begin
			phase <= PHASE_SYNC_RISE + PHASE_INC[23:0];
		end else if (ce) begin
			if (phase_rem_next >= SPC[PHASE_REM_W:0]) begin
				phase <= phase + PHASE_INC[23:0] + 24'd1;
				phase_rem <= PHASE_REM_W'(phase_rem_next - SPC[PHASE_REM_W:0]);
			end else begin
				phase <= phase + PHASE_INC[23:0];
				phase_rem <= phase_rem_next[PHASE_REM_W-1:0];
			end
		end

		wire [7:0] ph = phase[23:16];
		wire signed [26:0] i_mul = cc * sine(ph);
		wire signed [26:0] q_mul = cc * sine(ph + 8'd64);
		wire unused_dem = &{1'b0, phase[15:0], i_mul[8:0], q_mul[8:0]};

		always_ff @(posedge clk) if (reset) begin
			i_dem <= 18'sd0;
			q_dem <= 18'sd0;
		end else if (ce) begin
			i_dem <= i_mul[26:9];
			q_dem <= Q_NEG ? -q_mul[26:9] : q_mul[26:9];
		end
	end
endgenerate

// Reset-free 16x36 MLAB circular history for demodulated I/Q boxcar delay (SPC <= 16).
(* ramstyle = "MLAB, no_rw_check" *) logic [35:0] iq_dem_mem [0:15];
logic [35:0]        iq_dem_pend;
logic signed [21:0] iacc, qacc;
logic signed [17:0] ibox, qbox;

wire [3:0]  iq_dem_rd_addr = dly_wr_ptr - 4'(SPC);
wire [35:0] iq_dem_raw     = (dly_pend_we && (iq_dem_rd_addr == dly_pend_addr))
                           ? iq_dem_pend
                           : iq_dem_mem[iq_dem_rd_addr];
wire [35:0] iq_dem_old     = (dly_valid > 5'(SPC - 1)) ? iq_dem_raw : 36'd0;
wire signed [17:0] i_old   = $signed(iq_dem_old[17:0]);
wire signed [17:0] q_old   = $signed(iq_dem_old[35:18]);

wire signed [21:0] iacc_n = iacc + {{4{i_dem[17]}}, i_dem} - {{4{i_old[17]}}, i_old};
wire signed [21:0] qacc_n = qacc + {{4{q_dem[17]}}, q_dem} - {{4{q_old[17]}}, q_old};
wire signed [17:0] ibox_n, qbox_n;
generate
	if (SPC == 4) begin : gen_box_spc4
		assign ibox_n = iacc_n[19:2];
		assign qbox_n = qacc_n[19:2];
	end else begin : gen_box_gen
		wire signed [38:0] iacc_d = iacc_n * $signed({1'b0, BOX_RECIP[16:0]});
		wire signed [38:0] qacc_d = qacc_n * $signed({1'b0, BOX_RECIP[16:0]});
		assign ibox_n = iacc_d[33:16];
		assign qbox_n = qacc_d[33:16];
	end
endgenerate

always_ff @(posedge clk) if (reset) begin
	iacc <= 22'sd0;
	qacc <= 22'sd0;
	ibox <= 18'sd0;
	qbox <= 18'sd0;
end else if (ce) begin
	iacc <= iacc_n;
	qacc <= qacc_n;
	ibox <= ibox_n;
	qbox <= qbox_n;
end

// Once-per-scanline burst/hue/AGC/saturation engine time-multiplexed onto 1 single 18x18 DSP
// and 1 shared sine() lookup during horizontal blanking (hpos 106..140).
logic signed [22:0] ib_acc, qb_acc;
logic signed [15:0] ib, qb;
logic signed [15:0] ibh, qbh;
logic signed [17:0] cg, sg;
logic signed [17:0] cg_raw_r, sg_raw_r;
logic signed [17:0] cg_pend, sg_pend;
logic signed [26:0] rot_acc;
logic        [31:0] mag_acc;

logic [31:0] div_rem, div_num, div_den;
logic [29:0] div_quo;
logic  [4:0] div_cnt;
logic [15:0] inv;
logic        colour_ok;
logic  [3:0] bst;
logic  [3:0] commit_wait;
logic        idle_sat_sel;

wire [7:0]         hue_ph  = BURST_CONV - hue;
wire [7:0]         hue_ang = (bst == 4'd1 || bst == 4'd4) ? (hue_ph + 8'd64) : hue_ph;
wire signed [10:0] hue_trig = sine(hue_ang);

logic signed [17:0] bm_a, bm_b;
always_comb begin
	case (bst)
		4'd1:    begin bm_a = {{2{ib[15]}}, ib};   bm_b = {{7{hue_trig[10]}}, hue_trig}; end
		4'd2:    begin bm_a = {{2{qb[15]}}, qb};   bm_b = {{7{hue_trig[10]}}, hue_trig}; end
		4'd3:    begin bm_a = {{2{ib[15]}}, ib};   bm_b = {{7{hue_trig[10]}}, hue_trig}; end
		4'd4:    begin bm_a = {{2{qb[15]}}, qb};   bm_b = {{7{hue_trig[10]}}, hue_trig}; end
		4'd5:    begin bm_a = {{2{ibh[15]}}, ibh}; bm_b = $signed({2'b00, inv});         end
		4'd6:    begin bm_a = {{2{qbh[15]}}, qbh}; bm_b = $signed({2'b00, inv});         end
		4'd7:    begin bm_a = cg_raw_r;            bm_b = $signed({10'd0, sat});         end
		4'd8:    begin bm_a = sg_raw_r;            bm_b = $signed({10'd0, sat});         end
		4'd9:    begin bm_a = {{2{ibh[15]}}, ibh}; bm_b = {{2{ibh[15]}}, ibh};           end
		4'd10:   begin bm_a = {{2{qbh[15]}}, qbh}; bm_b = {{2{qbh[15]}}, qbh};           end
		4'd12:   begin bm_a = {{2{ibh[15]}}, ibh}; bm_b = $signed({2'b00, inv});         end
		4'd13:   begin bm_a = {{2{qbh[15]}}, qbh}; bm_b = $signed({2'b00, inv});         end
		4'd14:   begin bm_a = cg_raw_r;            bm_b = $signed({10'd0, sat});         end
		4'd15:   begin bm_a = sg_raw_r;            bm_b = $signed({10'd0, sat});         end
		default: begin
			bm_a = idle_sat_sel ? sg_raw_r : cg_raw_r;
			bm_b = $signed({10'd0, sat});
		end
	endcase
end

wire signed [35:0] bm_p   = bm_a * bm_b;
wire signed [26:0] rot_i_w = rot_acc - bm_p[26:0];
wire signed [26:0] rot_q_w = rot_acc + bm_p[26:0];

// 2-bit-per-cycle restoring divider (completes 32-bit unsigned divide in 16 cycles).
wire [32:0] rem_sh0 = {div_rem, div_num[31]};
wire        rem_ge0 = (rem_sh0 >= {1'b0, div_den});
wire [32:0] rem_nx0 = rem_ge0 ? (rem_sh0 - {1'b0, div_den}) : rem_sh0;

wire [32:0] rem_sh1 = {rem_nx0[31:0], div_num[30]};
wire        rem_ge1 = (rem_sh1 >= {1'b0, div_den});
wire [32:0] rem_nx1 = rem_ge1 ? (rem_sh1 - {1'b0, div_den}) : rem_sh1;

always_ff @(posedge clk) if (reset) begin
	ib_acc       <= 23'sd0;
	qb_acc       <= 23'sd0;
	ib           <= 16'sd0;
	qb           <= 16'sd0;
	ibh          <= 16'sd0;
	qbh          <= 16'sd0;
	cg           <= 18'sd0;
	sg           <= 18'sd0;
	cg_raw_r     <= 18'sd0;
	sg_raw_r     <= 18'sd0;
	cg_pend      <= 18'sd0;
	sg_pend      <= 18'sd0;
	rot_acc      <= 27'sd0;
	mag_acc      <= 32'd0;
	div_rem      <= 32'd0;
	div_num      <= 32'd0;
	div_quo      <= 30'd0;
	div_den      <= 32'd1;
	div_cnt      <= 5'd0;
	inv          <= 16'd0;
	colour_ok    <= 1'b0;
	bst          <= 4'd0;
	commit_wait  <= 4'd0;
	idle_sat_sel <= 1'b0;
end else if (ce) begin
	if (hpos == 10'd0) begin
		ib_acc <= 23'sd0;
		qb_acc <= 23'sd0;
	end else if (in_burst) begin
		ib_acc <= ib_acc + {{5{ibox[17]}}, ibox};
		qb_acc <= qb_acc + {{5{qbox[17]}}, qbox};
	end

	if (burst_fin) begin
		ib          <= sat16(ib_acc[22:BURST_SH]);
		qb          <= sat16(qb_acc[22:BURST_SH]);
		commit_wait <= 4'd0;
		bst         <= 4'd1;
	end else if (|commit_wait) begin
		if (commit_wait == 4'd1) begin
			cg           <= cg_pend;
			sg           <= sg_pend;
			idle_sat_sel <= 1'b0;
			commit_wait  <= 4'd0;
		end else begin
			commit_wait <= commit_wait - 4'd1;
		end
	end else begin
		case (bst)
			4'd0: begin
				idle_sat_sel <= ~idle_sat_sel;
				if (!idle_sat_sel)
					cg <= colour_ok ? bm_p[24:7] : 18'sd0;
				else
					sg <= colour_ok ? bm_p[24:7] : 18'sd0;
			end
			4'd1: begin
				rot_acc <= bm_p[26:0];
				bst     <= 4'd2;
			end
			4'd2: begin
				ibh <= rot_i_w[24:9];
				bst <= 4'd3;
			end
			4'd3: begin
				rot_acc <= bm_p[26:0];
				bst     <= 4'd4;
			end
			4'd4: begin
				qbh <= rot_q_w[24:9];
				bst <= 4'd5;
			end
			4'd5: begin
				cg_raw_r <= bm_p[BURST_SHIFT+17:BURST_SHIFT];
				bst      <= 4'd6;
			end
			4'd6: begin
				sg_raw_r <= bm_p[BURST_SHIFT+17:BURST_SHIFT];
				bst      <= 4'd7;
			end
			4'd7: begin
				cg  <= colour_ok ? bm_p[24:7] : 18'sd0;
				bst <= 4'd8;
			end
			4'd8: begin
				sg  <= colour_ok ? bm_p[24:7] : 18'sd0;
				bst <= 4'd9;
			end
			4'd9: begin
				mag_acc <= $unsigned(bm_p[31:0]);
				bst     <= 4'd10;
			end
			4'd10: begin
				div_cnt <= 5'd16;
				div_rem <= 32'd0;
				div_quo <= 30'd0;
				div_num <= DIV_NUM;
				div_den <= mag_acc + $unsigned(bm_p[31:0]);
				bst     <= 4'd11;
			end
			4'd11: begin
				div_cnt <= div_cnt - 5'd1;
				div_num <= {div_num[29:0], 2'b00};
				div_quo <= {div_quo[27:0], rem_ge0, rem_ge1};
				div_rem <= rem_nx1[31:0];
				if (div_cnt == 5'd1) begin
					colour_ok <= (div_den >= MIN_MAG2);
					inv       <= (|div_quo[29:14]) ? 16'hFFFF : {div_quo[13:0], rem_ge0, rem_ge1};
					bst       <= 4'd12;
				end
			end
			4'd12: begin
				cg_raw_r <= bm_p[BURST_SHIFT+17:BURST_SHIFT];
				bst      <= 4'd13;
			end
			4'd13: begin
				sg_raw_r <= bm_p[BURST_SHIFT+17:BURST_SHIFT];
				bst      <= 4'd14;
			end
			4'd14: begin
				cg_pend <= colour_ok ? bm_p[24:7] : 18'sd0;
				bst     <= 4'd15;
			end
			4'd15: begin
				sg_pend     <= colour_ok ? bm_p[24:7] : 18'sd0;
				commit_wait <= 4'd5;
				bst         <= 4'd0;
			end
		endcase
	end
end

logic signed [17:0] i_cor, q_cor, i_sm, q_sm;

wire signed [36:0] icor_m = ibox * cg + qbox * sg;
wire signed [36:0] qcor_m = qbox * cg - ibox * sg;
wire signed [17:0] i_err  = i_cor - i_sm;
wire signed [17:0] q_err  = q_cor - q_sm;

always_ff @(posedge clk) if (reset) begin
	i_cor <= 18'sd0;
	q_cor <= 18'sd0;
	i_sm  <= 18'sd0;
	q_sm  <= 18'sd0;
end else if (ce) begin
	i_cor <= icor_m[29:12];
	q_cor <= qcor_m[29:12];
	i_sm  <= |chroma_trail ? (i_sm + (i_err >>> chroma_trail)) : i_cor;
	q_sm  <= |chroma_trail ? (q_sm + (q_err >>> chroma_trail)) : q_cor;
end

logic signed [15:0] y_bw;
generate
	if (LUMA_LP > 1) begin : luma_lp
		logic [LUMA_LP-1:0][15:0] lbuf;
		logic signed [20:0] lacc;
		wire signed [15:0] l_old = $signed(lbuf[LUMA_LP-1]);
		wire signed [20:0] lacc_n = lacc + {{5{y_lp[15]}}, y_lp} - {{5{l_old[15]}}, l_old};
		wire signed [37:0] lacc_d = lacc_n * $signed({1'b0, LP_RECIP[16:0]});
		wire unused_lp = &{1'b0, lacc_d[37:32], lacc_d[15:0]};
		always_ff @(posedge clk) if (reset) begin
			lbuf <= '0;
			lacc <= 21'sd0;
			y_bw <= 16'sd0;
		end else if (ce) begin
			lbuf <= {lbuf[LUMA_LP-2:0], y_lp};
			lacc <= lacc_n;
			y_bw <= lacc_d[31:16];
		end
	end else begin : luma_wide
		assign y_bw = y_lp;
	end
endgenerate

// Reset-free 16x16 MLAB circular buffer for 3 MHz aperture peaking taps (PK_SPAN & 2*PK_SPAN).
(* ramstyle = "MLAB, no_rw_check" *) logic [15:0] pk_mem [0:15];
logic [15:0]        pk_pend;
logic signed [15:0] y_pk;

wire [3:0]  pk_mid_addr = dly_wr_ptr - 4'(PK_SPAN);
wire [3:0]  pk_old_addr = dly_wr_ptr - 4'(2 * PK_SPAN);
wire [15:0] pk_mid_raw  = (dly_pend_we && (pk_mid_addr == dly_pend_addr)) ? pk_pend : pk_mem[pk_mid_addr];
wire [15:0] pk_old_raw  = (dly_pend_we && (pk_old_addr == dly_pend_addr)) ? pk_pend : pk_mem[pk_old_addr];
wire signed [15:0] pk_mid = (dly_valid > 5'(PK_SPAN - 1))     ? $signed(pk_mid_raw) : 16'sd0;
wire signed [15:0] pk_old = (dly_valid > 5'(2 * PK_SPAN - 1)) ? $signed(pk_old_raw) : 16'sd0;

wire signed [17:0] pk_diff = {pk_mid[15], pk_mid, 1'b0} - {{2{y_bw[15]}}, y_bw} - {{2{pk_old[15]}}, pk_old};
// Zero-DSP 4-bit shift-add for aperture sharpness peaking (0..15).
wire signed [22:0] pk_mul  = (sharpness[0] ? {{5{pk_diff[17]}}, pk_diff}         : 23'sd0)
                           + (sharpness[1] ? {{4{pk_diff[17]}}, pk_diff, 1'b0}   : 23'sd0)
                           + (sharpness[2] ? {{3{pk_diff[17]}}, pk_diff, 2'b00}  : 23'sd0)
                           + (sharpness[3] ? {{2{pk_diff[17]}}, pk_diff, 3'b000} : 23'sd0);
wire signed [18:0] pk_sum  = {{3{pk_mid[15]}}, pk_mid} + {pk_mul[22], pk_mul[22:5]};

always_ff @(posedge clk) if (reset) begin
	y_pk <= 16'sd0;
end else if (ce) begin
	if      (pk_sum >  19'sd32767) y_pk <=  16'sd32767;
	else if (pk_sum < -19'sd32768) y_pk <= 16'sh8000;
	else                           y_pk <=  pk_sum[15:0];
end

// Reset-free 16x16 MLAB dynamic luma delay buffer matched to chroma_trail mean delay.
wire [3:0] luma_delay = (chroma_trail == 4'd0) ? 4'd0 : (chroma_trail >= 4'd4) ? 4'd15 : 4'((1 << chroma_trail) - 1);

(* ramstyle = "MLAB, no_rw_check" *) logic [15:0] ybuf_mem [0:15];
logic [15:0]        ybuf_pend;
logic signed [15:0] y_dly, y_pipe;

wire [3:0]  ybuf_rd_addr = dly_wr_ptr - 4'd1 - luma_delay;
wire [15:0] ybuf_raw     = (dly_pend_we && (ybuf_rd_addr == dly_pend_addr)) ? ybuf_pend : ybuf_mem[ybuf_rd_addr];
wire [15:0] ybuf_tap     = (dly_valid > {1'b0, luma_delay}) ? ybuf_raw : 16'd0;

always_ff @(posedge clk) if (reset) begin
	y_dly  <= 16'sd0;
	y_pipe <= 16'sd0;
end else if (ce) begin
	y_dly  <= $signed(ybuf_tap);
	y_pipe <= y_dly;
end

// Reset-free 16x36 MLAB chroma alignment delay buffer (ALIGN_DLY <= 16).
(* ramstyle = "MLAB, no_rw_check" *) logic [35:0] iq_al_mem [0:15];
logic [35:0]        iq_al_pend;
logic signed [17:0] i_al, q_al;
generate
	if (ALIGN_DLY > 0) begin : chroma_wait
		wire [3:0]  iq_al_rd_addr = dly_wr_ptr - 4'(ALIGN_DLY);
		wire [35:0] iq_al_raw     = (dly_pend_we && (iq_al_rd_addr == dly_pend_addr))
		                          ? iq_al_pend
		                          : iq_al_mem[iq_al_rd_addr];
		wire [35:0] iq_al_tap     = (dly_valid > 5'(ALIGN_DLY - 1)) ? iq_al_raw : 36'd0;
		assign i_al = $signed(iq_al_tap[17:0]);
		assign q_al = $signed(iq_al_tap[35:18]);
	end else begin : chroma_direct
		assign i_al = i_sm;
		assign q_al = q_sm;
	end
endgenerate

// Shared reset-free 1-cycle deferred MLAB writes for all circular tap buffers.
integer mlab_init_i;
initial begin
	for (mlab_init_i = 0; mlab_init_i < 16; mlab_init_i = mlab_init_i + 1) begin
		iq_dem_mem[mlab_init_i] = 36'd0;
		pk_mem[mlab_init_i]     = 16'd0;
		ybuf_mem[mlab_init_i]   = 16'd0;
		iq_al_mem[mlab_init_i]  = 36'd0;
	end
end

always_ff @(posedge clk) begin
	if (dly_pend_we) begin
		iq_dem_mem[dly_pend_addr] <= iq_dem_pend;
		pk_mem[dly_pend_addr]     <= pk_pend;
		ybuf_mem[dly_pend_addr]   <= ybuf_pend;
		iq_al_mem[dly_pend_addr]  <= iq_al_pend;
	end
end

always_ff @(posedge clk) begin
	if (reset) begin
		dly_wr_ptr    <= 4'd0;
		dly_pend_addr <= 4'd0;
		dly_pend_we   <= 1'b0;
		dly_valid     <= 5'd0;
		iq_dem_pend   <= 36'd0;
		pk_pend       <= 16'd0;
		ybuf_pend     <= 16'd0;
		iq_al_pend    <= 36'd0;
	end else begin
		dly_pend_we <= 1'b0;
		if (ce) begin
			iq_dem_pend   <= {$unsigned(q_dem), $unsigned(i_dem)};
			pk_pend       <= $unsigned(y_bw);
			ybuf_pend     <= $unsigned(y_pk);
			iq_al_pend    <= {$unsigned(q_sm), $unsigned(i_sm)};
			dly_pend_addr <= dly_wr_ptr;
			dly_pend_we   <= 1'b1;
			dly_wr_ptr    <= dly_wr_ptr + 4'd1;
			if (!dly_valid[4])
				dly_valid <= dly_valid + 5'd1;
		end
	end
end

logic signed [17:0] y8, i8, q8;

logic signed [15:0] y_min, y_min_frame, stretch;
logic vb_q;
wire signed [15:0] stretch_amt = black_stretch == 2'd1 ? (y_min_frame >>> 2) :
                                 black_stretch == 2'd2 ? (y_min_frame >>> 1) :
                                 black_stretch == 2'd3 ? (y_min_frame - (y_min_frame >>> 2)) : 16'sd0;

wire signed [16:0] y_sub  = y_pipe + brightness - stretch;
wire signed [16:0] c_gain = $signed({1'b0, contrast});
wire signed [33:0] y8_m   = y_sub * c_gain;
wire signed [34:0] i8_m   = i_al  * c_gain;
wire signed [34:0] q8_m   = q_al  * c_gain;

always_ff @(posedge clk) if (reset) begin
	y8 <= 18'sd0;
	i8 <= 18'sd0;
	q8 <= 18'sd0;
end else if (ce) begin
	y8 <= y8_m[33:16];
	i8 <= i_mirror ? -i8_m[33:16] : i8_m[33:16];
	q8 <= q8_m[33:16];
end

// SMPTE-170M YIQ-to-RGB conversion: zero-DSP exact CSD shift-add for standard NTSC matrix.
wire signed [27:0] y_sh = {{2{y8[17]}}, y8, 8'd0};
wire signed [27:0] r_mix, g_mix, b_mix;
generate
	if (MAT_RI == 18'sd245  && MAT_RQ == 18'sd159  &&
	    MAT_GI == -18'sd70  && MAT_GQ == -18'sd166 &&
	    MAT_BI == -18'sd283 && MAT_BQ == 18'sd436) begin : gen_yiq_csd
		wire signed [27:0] i8_s    = {{10{i8[17]}}, i8};
		wire signed [27:0] q8_s    = {{10{q8[17]}}, q8};
		wire signed [27:0] i8_x5   = (i8_s <<< 2) + i8_s;
		wire signed [27:0] q8_x160 = (q8_s <<< 7) + (q8_s <<< 5);

		// 245*I + 159*Q = (256 - 16 + 5)*I + (160 - 1)*Q
		wire signed [27:0] r_iq = ((i8_s <<< 8) - (i8_s <<< 4) + i8_x5)
		                        + (q8_x160 - q8_s);
		// -70*I - 166*Q = (2 - 64 - 8)*I + (2 - 160 - 8)*Q
		wire signed [27:0] g_iq = ((i8_s <<< 1) - (i8_s <<< 6) - (i8_s <<< 3))
		                        + ((q8_s <<< 1) - q8_x160 - (q8_s <<< 3));
		// -283*I + 436*Q = (5 - 256 - 32)*I + (512 - 64 - 16 + 4)*Q
		wire signed [27:0] b_iq = (i8_x5 - (i8_s <<< 8) - (i8_s <<< 5))
		                        + ((q8_s <<< 9) - (q8_s <<< 6) - (q8_s <<< 4) + (q8_s <<< 2));

		assign r_mix = y_sh + r_iq;
		assign g_mix = y_sh + g_iq;
		assign b_mix = y_sh + b_iq;
	end else begin : gen_yiq_mul
		assign r_mix = y_sh + (i8 * MAT_RI + q8 * MAT_RQ);
		assign g_mix = y_sh + (i8 * MAT_GI + q8 * MAT_GQ);
		assign b_mix = y_sh + (i8 * MAT_BI + q8 * MAT_BQ);
	end
endgenerate

function automatic [7:0] clamp8(input signed [19:0] s);
	if      (s > 20'sd255) clamp8 = 8'd255;
	else if (s < 20'sd0)   clamp8 = 8'd0;
	else                   clamp8 = s[7:0];
endfunction

localparam LAT = 8 + ALIGN_DLY;
logic [LAT-1:0] hs_p, vs_p, hb_p, vb_p;

logic [4:0] act_cnt;
always_ff @(posedge clk) if (reset) begin
	y_min <= 16'sd32767;
	y_min_frame <= 16'sd0;
	stretch <= 16'sd0;
	vb_q <= 1'b0;
	act_cnt <= 5'd0;
end else if (ce) begin
	vb_q <= vb_p[LAT-2];
	act_cnt <= hb_p[LAT-2] ? 5'd0 : (&act_cnt ? act_cnt : act_cnt + 5'd1);
	if (vb_p[LAT-2] && !vb_q) begin
		y_min_frame <= (y_min > 16'sd0) ? y_min : 16'sd0;
		y_min <= 16'sd32767;
	end else if (&act_cnt && !hb_p[LAT-6] && !vb_p[LAT-2] && y_pipe < y_min) begin
		y_min <= y_pipe;
	end
	stretch <= stretch_amt;
end

always_ff @(posedge clk) begin
	if (reset) begin
		ce_out <= 1'b0;
		hs_p <= '0;
		vs_p <= '0;
		hb_p <= '0;
		vb_p <= '0;
		hs_out <= 1'b0;
		vs_out <= 1'b0;
		hb_out <= 1'b0;
		vb_out <= 1'b0;
		r_out <= 8'd0;
		g_out <= 8'd0;
		b_out <= 8'd0;
	end else begin
		ce_out <= ce;
		if (ce) begin
			hs_p <= {hs_p[LAT-2:0], hs_i};
			vs_p <= {vs_p[LAT-2:0], vs};
			hb_p <= {hb_p[LAT-2:0], hb_i};
			vb_p <= {vb_p[LAT-2:0], vb};

			hs_out <= hs_p[LAT-1];
			vs_out <= vs_p[LAT-1];
			hb_out <= hb_p[LAT-1];
			vb_out <= vb_p[LAT-1];

			r_out <= clamp8(r_mix[27:8]);
			g_out <= clamp8(g_mix[27:8]);
			b_out <= clamp8(b_mix[27:8]);
		end
	end
end

logic [7:0] pix_cnt;
logic hs_q;

always_ff @(posedge clk) if (reset) begin
	pix_cnt <= 8'd0;
	hs_q <= 1'b0;
	pix_out <= 1'b0;
end else begin
	pix_out <= 1'b0;
	if (ce_out) begin
		hs_q <= hs_out;
		pix_cnt <= (hs_out && !hs_q) ? 8'd0 : pix_cnt + 8'd1;
		pix_out <= (pix_cnt & 8'(PIX_DIV - 1)) == 8'(PIX_DIV - 1);
	end
end

wire unused_ok = &{1'b0, black_acc[28], black_acc[CLAMP_SH-1:0],
                   v_sum[0], n_sum[0], n_dif[0], y_sum[0],
                   cs_blend[22:18], cs_blend[1:0], d_mean[4:0],
                   iacc_n[21:20], iacc_n[1:0], qacc_n[21:20], qacc_n[1:0],
                   ib_acc[BURST_SH-1:0], qb_acc[BURST_SH-1:0],
                   bm_p[35:32], bm_p[6:0],
                   rot_i_w[26:25], rot_i_w[8:0], rot_q_w[26:25], rot_q_w[8:0],
                   rem_nx0[32], rem_nx1[32],
                   icor_m[36:30], icor_m[11:0], qcor_m[36:30], qcor_m[11:0],
                   pk_mul[4:0],
                   y8_m[15:0], i8_m[34], i8_m[15:0], q8_m[34], q8_m[15:0],
                   r_mix[7:0], g_mix[7:0], b_mix[7:0]};

endmodule
