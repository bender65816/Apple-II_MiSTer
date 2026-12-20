// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Newsdee

// Selects native RGB or NTSC composite-decoded RGB and matching timing.
// All processing runs in the 14.318 MHz machine-video domain (Jim Sather,
// Understanding the Apple IIe, Ch. 3 & Ch. 8; SMPTE-170M / RS-170A).

`default_nettype none

module video_pipeline
(
  input  wire        CLK_14M,
  input  wire        VIDEO,
  input  wire        HBL,
  input  wire        VBL,
  input  wire        COLOR_LINE,
  input  wire        TEXT_MODE,
  input  wire        LO_RES_TEXT,
  input  wire [1:0]  SCREEN_MODE,
  input  wire [1:0]  COLOR_PALETTE,
  input  wire        RUN_FILL_OK,
  input  wire        NTSC_VERTICAL_COMB,
  input  wire        EARLY_VIDEO,
  input  wire        HGR_MODE,
  input  wire        HGR80_MODE,
  input  wire        GR2,
  input  wire        COL80,
  input  wire        DHIRES_MODE,
  input  wire [24:0] ioctl_addr,
  input  wire [7:0]  ioctl_data,
  input  wire [7:0]  ioctl_index,
  input  wire        ioctl_download,
  input  wire        ioctl_wr,
  output wire        ioctl_wait,
  input  wire        reset,
  input  wire        machine_ce,
  input  wire        use_composite,
  input  wire [1:0]  comp_preset,
  input  wire [4:0]  comp_hue_adj,
  input  wire [1:0]  comp_bright_st,
  input  wire [1:0]  comp_sat_st,
  input  wire [1:0]  comp_contrast_st,
  input  wire [3:0]  HSHIFT,
  output wire [7:0]  R,
  output wire [7:0]  G,
  output wire [7:0]  B,
  output wire        HS,
  output wire        VS,
  output wire        HBL_O,
  output wire        VBL_O
);

  parameter HSHIFT_COMP = 14;
  parameter COMP_AXIS   = 0;
  parameter COMP_Q_NEG  = 0;

  // Monochrome display modes assert the color-killer gate on both paths.
  wire color_line_k    = COLOR_LINE & (SCREEN_MODE == 2'b00);
  wire color_line_comp = color_line_k & ~(LO_RES_TEXT & TEXT_MODE);

  wire [7:0] r_vga, g_vga, b_vga;
  wire       hs_vga, vs_vga, hbl_vga, vbl_vga;
  vga_controller tv (
    .CLK_14M(CLK_14M),
    .VIDEO(VIDEO),
    .COLOR_LINE(color_line_k),
    .SCREEN_MODE(SCREEN_MODE),
    .COLOR_PALETTE(COLOR_PALETTE),
    .RUN_FILL_OK(RUN_FILL_OK),
    .NTSC_VERTICAL_COMB(NTSC_VERTICAL_COMB),
    .EARLY_VIDEO(EARLY_VIDEO),
    .HGR_MODE(HGR_MODE),
    .HGR80_MODE(HGR80_MODE),
    .GR2(GR2),
    .COL80(COL80),
    .DHIRES_MODE(DHIRES_MODE),
    .TEXT_MODE(TEXT_MODE),
    .HSHIFT(HSHIFT),
    .HBL(HBL),
    .VBL(VBL),
    .VGA_HS(hs_vga),
    .VGA_VS(vs_vga),
    .VGA_HBL(hbl_vga),
    .VGA_VBL(vbl_vga),
    .VGA_R(r_vga),
    .VGA_G(g_vga),
    .VGA_B(b_vga),
    .ioctl_addr(ioctl_addr),
    .ioctl_data(ioctl_data),
    .ioctl_index(ioctl_index),
    .ioctl_download(ioctl_download),
    .ioctl_wr(ioctl_wr),
    .ioctl_wait(ioctl_wait)
  );

  // Derive RS-170A composite sync pulses from machine blanking.
  localparam [9:0] HSYNC_FRONT_PORCH = 10'd130;
  localparam [9:0] HSYNC_WIDTH       = 10'd68;
  localparam [6:0] VSYNC_FRONT_PORCH = 7'd33;
  localparam [6:0] VSYNC_LINES       = 7'd3;

  reg [9:0] hblank_cnt;
  always @(posedge CLK_14M) begin
    if (machine_ce) begin
      if (HBL) hblank_cnt <= hblank_cnt + 10'd1;
      else     hblank_cnt <= 10'd0;
    end
  end

  reg  hbl_d;
  wire hbl_rise = HBL & ~hbl_d;
  always @(posedge CLK_14M) if (machine_ce) hbl_d <= HBL;

  reg [6:0] vblank_lines;
  always @(posedge CLK_14M) begin
    if (machine_ce) begin
      if (VBL) begin
        if (hbl_rise) vblank_lines <= vblank_lines + 7'd1;
      end else begin
        vblank_lines <= 7'd0;
      end
    end
  end

  wire hs_c = HBL & (hblank_cnt >= HSYNC_FRONT_PORCH) &
              (hblank_cnt <  HSYNC_FRONT_PORCH + HSYNC_WIDTH);
  wire vs_c = VBL & (vblank_lines >= VSYNC_FRONT_PORCH) &
              (vblank_lines <  VSYNC_FRONT_PORCH + VSYNC_LINES);

  // Composite preset bases and fine adjustments.
  reg  [7:0] p_sat, p_hue, p_bright, p_contrast;
  reg        p_i_mirror;
  reg        p_chroma_short;
  reg  [3:0] p_smear, p_sharpness, p_luma_delay;
  reg        p_agc;
  reg  [7:0] comp_sat, comp_hue, comp_bright, comp_contrast;

  function signed [7:0] clamp_s8(input signed [15:0] v);
    if      (v >  16'sd127)  clamp_s8 = 8'sh81;
    else if (v < -16'sd127)  clamp_s8 = 8'sh81;
    else                     clamp_s8 = v[7:0];
  endfunction

  function [7:0] clamp_u8(input signed [15:0] v);
    if      (v >  16'sd255)  clamp_u8 = 8'hFF;
    else if (v <  16'sd0)    clamp_u8 = 8'h00;
    else                     clamp_u8 = v[7:0];
  endfunction

  logic signed [15:0] k_bright_c;
  always @(*) begin
    case (comp_bright_st)
      2'd0:    k_bright_c = 16'sd0;
      2'd1:    k_bright_c = -16'sd16;
      2'd2:    k_bright_c = 16'sd16;
      default: k_bright_c = 16'sd32;
    endcase
  end

  logic signed [15:0] k_sat_off_c;
  always @(*) begin
    case (comp_sat_st)
      2'd0:    k_sat_off_c = 16'sd0;
      2'd1:    k_sat_off_c = -16'sd16;
      2'd2:    k_sat_off_c = 16'sd16;
      default: k_sat_off_c = 16'sd32;
    endcase
  end

  logic signed [15:0] k_contrast_off_c;
  always @(*) begin
    case (comp_contrast_st)
      2'd0:    k_contrast_off_c = 16'sd0;
      2'd1:    k_contrast_off_c = -16'sd16;
      2'd2:    k_contrast_off_c = 16'sd16;
      default: k_contrast_off_c = 16'sd32;
    endcase
  end

  always @* begin
    p_i_mirror     = 1'b1;
    p_chroma_short = 1'b0;
    p_smear        = 4'd0;
    p_sharpness    = 4'd0;
    p_luma_delay   = 4'd0;
    p_agc          = 1'b1;

    comp_sat       = 8'd80;
    comp_hue       = 8'shFC;
    comp_bright    = 8'd16;
    comp_contrast  = 8'd144;
    case (comp_preset)
      2'd1: begin
        comp_sat      = 8'd115;
        comp_hue      = 8'd13;
        comp_bright   = 8'shE0;
        comp_contrast = 8'd144;
        p_smear       = 4'd3;
      end
      2'd2: begin
        comp_sat      = 8'd76;
        comp_hue      = 8'shF7;
        comp_bright   = 8'd0;
        comp_contrast = 8'd144;
      end
      2'd3: begin
        comp_sat      = 8'd32;
        comp_hue      = 8'shF5;
        comp_bright   = 8'd0;
        comp_contrast = 8'd160;
        p_smear       = 4'd3;
        p_sharpness   = 4'd15;
      end
      default: begin end
    endcase

    p_hue      = comp_hue;
    p_bright   = clamp_s8($signed({{8{comp_bright[7]}}, comp_bright}) + k_bright_c);
    p_sat      = clamp_u8($signed({8'd0, comp_sat}) + k_sat_off_c);
    p_contrast = clamp_u8($signed({8'd0, comp_contrast}) + k_contrast_off_c);
  end

  wire [7:0]         r_comp, g_comp, b_comp;
  wire               ce_c_unused, hs_c_unused, vs_c_out, hb_c_out, vb_c_out;
  wire signed [23:0] comp_sample_unused;

  apple_composite #(.COMP_AXIS(COMP_AXIS), .COMP_Q_NEG(COMP_Q_NEG)) u_comp (
    .clk(CLK_14M),
    .reset(reset),
    .ce(machine_ce),
    .video(VIDEO),
    .pixel_delay(2'd0),
    .hs(hs_c),
    .vs(vs_c),
    .hb(HBL),
    .vb(VBL),
    .color_line(color_line_comp),
    .sat(p_sat),
    .hue(p_hue + {3'b000, comp_hue_adj}),
    .bright(p_bright),
    .contrast(p_contrast),
    .i_mirror(p_i_mirror),
    .chroma_short(p_chroma_short),
    .smear(p_smear),
    .luma_delay(p_luma_delay),
    .agc_en(p_agc),
    .comb_mode(NTSC_VERTICAL_COMB ? 2'd1 : 2'd0),
    .black_stretch(2'd0),
    .sharpness(p_sharpness),
    .r(r_comp),
    .g(g_comp),
    .b(b_comp),
    .ce_out(ce_c_unused),
    .hs_out(hs_c_unused),
    .vs_out(vs_c_out),
    .hb_out(hb_c_out),
    .vb_out(vb_c_out),
    .comp_sample(comp_sample_unused)
  );

  // Reset-free 64x2 MLAB circular delay buffer for composite HS/HBL alignment.
  localparam HSHIFT_MAX = HSHIFT_COMP;
  localparam [3:0] HSHIFT_SMOOTH = 4'd7;
  localparam HSHIFT_PIPE = HSHIFT_MAX + HSHIFT_SMOOTH + 15 + 4;
  localparam [5:0] HSHIFT_TOP = HSHIFT_PIPE[5:0] - 6'd1;

  (* ramstyle = "MLAB, no_rw_check" *) reg [1:0] sync_dly_mem [0:63];
  reg [5:0] sync_wr_ptr;
  reg [5:0] sync_pend_addr;
  reg [1:0] sync_pend_data;
  reg       sync_pend_we;

  integer sync_init_i;
  initial begin
    hblank_cnt     = 10'd0;
    hbl_d          = 1'b0;
    vblank_lines   = 7'd0;
    sync_wr_ptr    = 6'd0;
    sync_pend_addr = 6'd0;
    sync_pend_data = 2'b00;
    sync_pend_we   = 1'b0;
    for (sync_init_i = 0; sync_init_i < 64; sync_init_i = sync_init_i + 1)
      sync_dly_mem[sync_init_i] = 2'b00;
  end

  always @(posedge CLK_14M) begin
    if (sync_pend_we)
      sync_dly_mem[sync_pend_addr] <= sync_pend_data;
  end

  always @(posedge CLK_14M) begin
    sync_pend_we <= 1'b0;
    if (machine_ce) begin
      sync_pend_data <= {hs_c, hb_c_out};
      sync_pend_addr <= sync_wr_ptr;
      sync_pend_we   <= 1'b1;
      sync_wr_ptr    <= sync_wr_ptr + 6'd1;
    end
  end

  wire [4:0] cs_req = (HGR_MODE || HGR80_MODE) ? (5'd2 + {1'b0, HSHIFT})
                        : (COL80 && !TEXT_MODE) ? (5'd1 + {1'b0, HSHIFT})
                        : (COL80 && TEXT_MODE)  ? (5'd0 + {1'b0, HSHIFT})
                        :                         (5'd7 + {1'b0, HSHIFT});
  wire [5:0] hshift_idx_w = {1'b0, HSHIFT_COMP[4:0]}
                          + ((p_smear != 4'd0) ? {2'b00, HSHIFT_SMOOTH} : 6'd0)
                          - (HGR80_MODE ? 6'd1 : 6'd8)
                          + {1'b0, cs_req};
  wire [5:0] hshift_idx   = (hshift_idx_w > HSHIFT_TOP) ? HSHIFT_TOP
                                                        : hshift_idx_w;

  wire [5:0] sync_rd_addr = sync_wr_ptr - 6'd1 - hshift_idx;
  wire [1:0] sync_tap     = (sync_pend_we && (sync_rd_addr == sync_pend_addr))
                          ? sync_pend_data
                          : sync_dly_mem[sync_rd_addr];
  wire       hb_c_s = sync_tap[0];
  wire       hs_c_s = sync_tap[1];

  // Zero-DSP shift-add monochrome phosphor tinting from color-killed composite luma:
  //   BW    : K=000000, W=FFFFFF -> span = 255*g = (g<<8) - g
  //   Green : K=000F01, W=00C001 -> G span = 177*g = (g<<7) + (g<<5) + (g<<4) + g
  //   Amber : K=200801, W=FF8001 -> R span = 223*g = (g<<8) - (g<<5) - g,
  //                                 G span = 120*g = (g<<7) - (g<<3)
  wire [15:0] g_x255 = {g_comp, 8'd0} - {8'd0, g_comp};
  wire [15:0] g_x223 = {g_comp, 8'd0} - {3'd0, g_comp, 5'd0} - {8'd0, g_comp};
  wire [15:0] g_x177 = {1'd0, g_comp, 7'd0} + {3'd0, g_comp, 5'd0}
                     + {4'd0, g_comp, 4'd0} + {8'd0, g_comp};
  wire [15:0] g_x120 = {1'd0, g_comp, 7'd0} - {5'd0, g_comp, 3'd0};

  reg [7:0] r_mono, g_mono, b_mono;
  always @(*) begin
    case (SCREEN_MODE)
      2'b10: begin
        r_mono = 8'h00;
        g_mono = 8'h0F + g_x177[15:8];
        b_mono = 8'h01;
      end
      2'b11: begin
        r_mono = 8'h20 + g_x223[15:8];
        g_mono = 8'h08 + g_x120[15:8];
        b_mono = 8'h01;
      end
      default: begin
        r_mono = g_x255[15:8];
        g_mono = g_x255[15:8];
        b_mono = g_x255[15:8];
      end
    endcase
  end

  wire unused_ok = &{1'b0, ce_c_unused, hs_c_unused, comp_sample_unused,
                     g_x255[7:0], g_x223[7:0], g_x177[7:0], g_x120[7:0]};

  assign R     = use_composite ? (SCREEN_MODE != 2'b00 ? r_mono : r_comp) : r_vga;
  assign G     = use_composite ? (SCREEN_MODE != 2'b00 ? g_mono : g_comp) : g_vga;
  assign B     = use_composite ? (SCREEN_MODE != 2'b00 ? b_mono : b_comp) : b_vga;
  assign HS    = use_composite ? hs_c_s     : hs_vga;
  assign VS    = use_composite ? vs_c_out   : vs_vga;
  assign HBL_O = use_composite ? hb_c_s     : hbl_vga;
  assign VBL_O = use_composite ? vb_c_out   : vbl_vga;

endmodule

`default_nettype wire
