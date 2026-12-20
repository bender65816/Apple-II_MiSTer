// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Newsdee

// apple_composite.sv
// 1-bit Apple II video (14.318 MHz, Jim Sather Understanding the Apple IIe Ch. 8)
// -> RS-170A / SMPTE-170M NTSC composite baseband sample stream.
//   sync : hs drives comp to -40 IRE tip; vs passes to decoder.
//   burst: +/-20 IRE square (SPC=4) at hcnt 8..71, re-anchored at hs fall.

`default_nettype none

module apple_composite #(
  parameter BURST_START = 8,
  parameter BURST_LEN   = 64,
  parameter COMP_AXIS   = 0,
  parameter COMP_Q_NEG  = 0
)(
  input  wire        clk,
  input  wire        reset,
  input  wire        ce,
  input  wire        video,
  input  wire [1:0]  pixel_delay,
  input  wire        hs, vs,
  input  wire        hb, vb,
  input  wire        color_line,
  input  wire [7:0]  sat,
  input  wire [7:0]  hue,
  input  wire [7:0]  bright,
  input  wire [7:0]  contrast,
  input  wire        i_mirror,
  input  wire        chroma_short,
  input  wire [3:0]  smear,
  input  wire [3:0]  luma_delay,
  input  wire        agc_en,
  input  wire [1:0]  comb_mode,
  input  wire [1:0]  black_stretch,
  input  wire [3:0]  sharpness,
  output wire [7:0]  r, g, b,
  output wire        ce_out, hs_out, vs_out, hb_out, vb_out,
  output wire signed [23:0] comp_sample
);

  // RS-170A baseband levels in signed Q2.21 volts (1.0 V = 2^21).
  localparam signed [23:0] V_SYNC  = -24'sd599186;  // -40 IRE (-0.286 V)
  localparam signed [23:0] V_BLANK =  24'sd0;       //   0 IRE
  localparam signed [23:0] V_BLACK =  24'sd0;       //   0 IRE
  localparam signed [23:0] V_WHITE =  24'sd1497380; // +70 IRE (+0.714 V)
  localparam signed [23:0] V_BURST =  24'sd299892;  // +/-20 IRE (0.286 V p-p)

  localparam [9:0] BS = BURST_START[9:0];
  localparam [9:0] BL = BURST_LEN[9:0];

  reg       hs_d;
  reg [9:0] hcnt;
  always @(posedge clk) begin
    if (ce) begin
      hs_d <= hs;
      if (hs_d && ~hs) hcnt <= 10'd0;
      else if (~&hcnt) hcnt <= hcnt + 10'd1;
    end
  end

  wire in_burst = (hcnt >= BS) && (hcnt < BS + BL);

  localparam [1:0] BURST_PHASE_HS_FALL = 2'b11;
  logic [1:0] burst_cnt;
  always @(posedge clk) begin
    if (ce) begin
      if (hs_d && ~hs) burst_cnt <= BURST_PHASE_HS_FALL;
      else             burst_cnt <= burst_cnt + 2'd1;
    end
  end

  wire burst_phase = burst_cnt[1];

  logic [2:0] video_pipe;
  always @(posedge clk)
    if (ce) video_pipe <= {video_pipe[1:0], video};

  logic video_sample;
  always_comb begin
    case (pixel_delay)
      2'd1:    video_sample = video_pipe[0];
      2'd2:    video_sample = video_pipe[1];
      2'd3:    video_sample = video_pipe[2];
      default: video_sample = video;
    endcase
  end

  logic signed [23:0] comp;
  wire in_fporch = (hcnt >= 10'd713) && (hcnt < 10'd841);

  assign comp = hs
                     ? V_SYNC
                    : (hb && in_burst && color_line)
                     ? (burst_phase ? V_BURST : -V_BURST)
                    : (hb && !in_fporch)
                     ? V_BLANK
                    : (video_sample ? V_WHITE : V_BLACK);

  wire signed [15:0] comp_brightness = {{3{bright[7]}}, bright, 5'b00000};
  // Zero-DSP exact shift-add: contrast * 2857 (2048 + 512 + 256 + 32 + 8 + 1), >> 7.
  wire [19:0] comp_contrast_prod = {1'b0, contrast, 11'b0}
                                 + {3'b0, contrast,  9'b0}
                                 + {4'b0, contrast,  8'b0}
                                 + {7'b0, contrast,  5'b0}
                                 + {9'b0, contrast,  3'b0}
                                 + {12'b0, contrast};
  wire [15:0] comp_contrast = {3'b000, comp_contrast_prod[19:7]};

  assign comp_sample = comp;

  wire [7:0] r_comp, g_comp, b_comp;
  wire       ce_comp, pix_comp_unused, hs_comp, vs_comp, hb_comp, vb_comp;
  composite_decoder #(.SPC(4), .AXIS(COMP_AXIS), .Q_NEG(COMP_Q_NEG)) u_dec (
    .clk          (clk),
    .reset        (reset),
    .ce           (ce),
    .comp         (comp),
    .vs           (vs),
    .vb           (vb),
    .sat          (sat),
    .hue          (hue),
    .chroma_trail (smear),
    .sharpness    (sharpness),
    .black_stretch(black_stretch),
    .brightness   (comp_brightness),
    .contrast     (comp_contrast),
    .i_mirror     (i_mirror),
    .color_line   (color_line),
    .comb_mode    (comb_mode),
    .ce_out       (ce_comp),
    .pix_out      (pix_comp_unused),
    .hs_out       (hs_comp),
    .vs_out       (vs_comp),
    .hb_out       (hb_comp),
    .vb_out       (vb_comp),
    .r_out        (r_comp),
    .g_out        (g_comp),
    .b_out        (b_comp)
  );

  wire unused_ok = &{1'b0, chroma_short, luma_delay, agc_en,
                     pix_comp_unused, comp_contrast_prod[6:0]};

  assign ce_out = ce_comp;
  assign hs_out = hs_comp;
  assign vs_out = vs_comp;
  assign hb_out = hb_comp;
  assign vb_out = vb_comp;
  assign r = r_comp;
  assign g = g_comp;
  assign b = b_comp;

endmodule

`default_nettype wire
