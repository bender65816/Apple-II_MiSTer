// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Newsdee

// Native-rate Apple II RGB renderer (560x192, 14.318 MHz CLK_14M domain).
// Timing and artifact phase follow Jim Sather, Understanding the Apple IIe,
// Ch. 3 & Ch. 8, and SMPTE-170M / RS-170A luma weighting.
// Original implementation by Stephen A. Edwards; palette and seam logic by Newsdee.

module vga_controller(
    input             CLK_14M,
    input             VIDEO,
    input             COLOR_LINE,
    input      [1:0]  SCREEN_MODE,
    input      [1:0]  COLOR_PALETTE,
    input             RUN_FILL_OK,
    input             NTSC_VERTICAL_COMB,
    input             HBL,
    input             VBL,
    input             EARLY_VIDEO,
    input             HGR_MODE,
    input             HGR80_MODE,
    input             GR2,
    input             TEXT_MODE,
    input             COL80,
    input             DHIRES_MODE,
    input      [3:0]  HSHIFT,
    output reg        VGA_HS,
    output reg        VGA_VS,
    output            VGA_HBL,
    output            VGA_VBL,
    output     [7:0]  VGA_R,
    output     [7:0]  VGA_G,
    output     [7:0]  VGA_B,
    input      [24:0] ioctl_addr,
    input      [7:0]  ioctl_data,
    input      [7:0]  ioctl_index,
    input             ioctl_download,
    input             ioctl_wr,
    output reg        ioctl_wait
);

localparam [10:0] VGA_HSYNC       = 11'd68;
localparam [10:0] VGA_ACTIVE      = 11'd564; // 282 * 2
localparam [10:0] VGA_FRONT_PORCH = 11'd130;
localparam [7:0]  VBL_TO_VSYNC    = 8'd33;
localparam [7:0]  VGA_VSYNC_LINES = 8'd3;
localparam        GRAY_SEAM_FIX          = 1'b1;
localparam        SEAM_RUN_FILL          = 1'b1;
localparam        SEAM_NEUTRAL_RUN_GUARD = 1'b1;
localparam        SEAM_RUN_WIDE          = 1'b0;

reg [5:0]  shift_reg;
reg        last_hbl;
reg [10:0] hcount;
reg [7:0]  vcount;
reg        vbl_delayed;

(* ramstyle = "M10K" *) reg [23:0] previous_line_rgb [0:559];
reg        previous_line_valid;
reg        seam_active_d;
reg [9:0]  comb_hcount;
reg [9:0]  line_wr_addr;
reg [23:0] line_wr_data;
reg [23:0] hgr80_shift_hold;
reg [23:0] hgr80_cur_hold;
reg        line_wr_en;

// Synchronous 128x24 M10K palette store:
//   bank 0 (0..15)  : NTSC IIe palette
//   bank 1 (16..31) : IIgs RGB palette
//   bank 2 (32..47) : Vibrant RGB palette
//   bank 3 (48..63) : Custom A2P palette buffer 0
//   bank 4 (64..79) : Custom A2P palette buffer 1 (ping-pong staging during ioctl_download)
(* ramstyle = "M10K" *) reg [23:0] palette_ram [0:127];
reg [23:0] pal_rd_q;
reg [2:0]  raw_sel_q;
reg        custom_bank;
reg        pal_dirty;

reg        raw_bit;
reg        raw_settled;
reg [23:0] seam_rgb;
reg [23:0] previous_rgb_q;
reg [23:0] current_rgb_q;
reg [23:0] filtered_rgb;
reg        raw_active;
reg        raw_vbl;
reg        raw_color_mode;
reg        raw_color_line;

reg        seam_timing_active;
reg        seam_vbl;
reg        seam_vbl_d;
reg        seam_color_mode;
reg        seam_color_mode_d;
reg        current_timing_active_q;
reg        filtered_timing_active;
reg        line_valid_q;
reg        color_mode_q;
reg [15:0] timing_active_delay;

// 9-sample seam cleanup window (raw-1 .. raw-9).
reg [23:0] seam_rgb_window [0:8];
reg [7:0]  seam_luma_window [0:8];
reg [8:0]  seam_colored_window;
reg [8:0]  seam_valid_window;
reg [8:0]  seam_vbl_window;
reg [8:0]  seam_color_line_window;
reg [8:0]  seam_bit_window;
reg [8:0]  seam_settled_window;

reg [1:0]  color_addr;
reg [3:0]  palette_index;
reg [23:0] palette_rgb_in;

integer init_i;
initial begin
    VGA_HS = 1'b0;
    VGA_VS = 1'b0;
    ioctl_wait = 1'b0;
    shift_reg = 6'd0;
    last_hbl = 1'b0;
    hcount = 11'd0;
    vcount = 8'd0;
    vbl_delayed = 1'b0;
    previous_line_valid = 1'b0;
    seam_active_d = 1'b0;
    comb_hcount = 10'd0;
    line_wr_addr = 10'd0;
    line_wr_data = 24'd0;
    hgr80_shift_hold = 24'd0;
    hgr80_cur_hold = 24'd0;
    line_wr_en = 1'b0;
    pal_rd_q = 24'd0;
    raw_sel_q = 3'd1;
    custom_bank = 1'b0;
    pal_dirty = 1'b0;
    raw_bit = 1'b0;
    raw_settled = 1'b0;
    seam_rgb = 24'd0;
    previous_rgb_q = 24'd0;
    current_rgb_q = 24'd0;
    filtered_rgb = 24'd0;
    raw_active = 1'b0;
    raw_vbl = 1'b0;
    raw_color_mode = 1'b0;
    raw_color_line = 1'b0;
    seam_timing_active = 1'b0;
    seam_vbl = 1'b0;
    seam_vbl_d = 1'b0;
    seam_color_mode = 1'b0;
    seam_color_mode_d = 1'b0;
    current_timing_active_q = 1'b0;
    filtered_timing_active = 1'b0;
    line_valid_q = 1'b0;
    color_mode_q = 1'b0;
    timing_active_delay = 16'd0;
    seam_colored_window = 9'd0;
    seam_valid_window = 9'd0;
    seam_vbl_window = 9'd0;
    seam_color_line_window = 9'd0;
    seam_bit_window = 9'd0;
    seam_settled_window = 9'd0;
    color_addr = 2'd0;
    palette_index = 4'd0;
    palette_rgb_in = 24'd0;

    for (init_i = 0; init_i < 9; init_i = init_i + 1) begin
        seam_rgb_window[init_i]  = 24'd0;
        seam_luma_window[init_i] = 8'd0;
    end
    for (init_i = 0; init_i < 128; init_i = init_i + 1) begin
        palette_ram[init_i] = 24'h000000;
    end

    // Bank 0: Palette 2'b00 (NTSC IIe)
    palette_ram[{3'd0, 4'b0000}] = 24'h000000;
    palette_ram[{3'd0, 4'b0010}] = 24'h9F1B48;
    palette_ram[{3'd0, 4'b0100}] = 24'h4832EB;
    palette_ram[{3'd0, 4'b0110}] = 24'hD643EF;
    palette_ram[{3'd0, 4'b1000}] = 24'h197544;
    palette_ram[{3'd0, 4'b0101}] = 24'h818181;
    palette_ram[{3'd0, 4'b1100}] = 24'h3692FF;
    palette_ram[{3'd0, 4'b1110}] = 24'hD89EFF;
    palette_ram[{3'd0, 4'b0001}] = 24'h496500;
    palette_ram[{3'd0, 4'b0011}] = 24'hD87300;
    palette_ram[{3'd0, 4'b1010}] = 24'h818181;
    palette_ram[{3'd0, 4'b0111}] = 24'hFB8FBC;
    palette_ram[{3'd0, 4'b1001}] = 24'h3CCC00;
    palette_ram[{3'd0, 4'b1011}] = 24'hBCD600;
    palette_ram[{3'd0, 4'b1101}] = 24'h6CE6B8;
    palette_ram[{3'd0, 4'b1111}] = 24'hF1F1F1;

    // Bank 1: Palette 2'b01 (IIgs RGB)
    palette_ram[{3'd1, 4'b0000}] = 24'h000000;
    palette_ram[{3'd1, 4'b0010}] = 24'hDB1F42;
    palette_ram[{3'd1, 4'b0100}] = 24'h0C11A4;
    palette_ram[{3'd1, 4'b0110}] = 24'hDC43E1;
    palette_ram[{3'd1, 4'b1000}] = 24'h1C8231;
    palette_ram[{3'd1, 4'b0101}] = 24'hB3B3B3;
    palette_ram[{3'd1, 4'b1100}] = 24'h393DFF;
    palette_ram[{3'd1, 4'b1110}] = 24'h7AB3FF;
    palette_ram[{3'd1, 4'b0001}] = 24'h916400;
    palette_ram[{3'd1, 4'b0011}] = 24'hFA7700;
    palette_ram[{3'd1, 4'b1010}] = 24'h636363;
    palette_ram[{3'd1, 4'b0111}] = 24'hFBA593;
    palette_ram[{3'd1, 4'b1001}] = 24'h40DE00;
    palette_ram[{3'd1, 4'b1011}] = 24'hFEFE00;
    palette_ram[{3'd1, 4'b1101}] = 24'h67FCA4;
    palette_ram[{3'd1, 4'b1111}] = 24'hFFFFFF;

    // Bank 2: Palette 2'b10 (Vibrant RGB)
    palette_ram[{3'd2, 4'b0000}] = 24'h000000;
    palette_ram[{3'd2, 4'b0010}] = 24'h930B7C;
    palette_ram[{3'd2, 4'b0100}] = 24'h1F35D3;
    palette_ram[{3'd2, 4'b0110}] = 24'hBB36FF;
    palette_ram[{3'd2, 4'b1000}] = 24'h00760C;
    palette_ram[{3'd2, 4'b0101}] = 24'h7E7E7E;
    palette_ram[{3'd2, 4'b1100}] = 24'h07A8E0;
    palette_ram[{3'd2, 4'b1110}] = 24'h9DACFF;
    palette_ram[{3'd2, 4'b0001}] = 24'h624C00;
    palette_ram[{3'd2, 4'b0011}] = 24'hF9561D;
    palette_ram[{3'd2, 4'b1010}] = 24'h7E7E7E;
    palette_ram[{3'd2, 4'b0111}] = 24'hFF81EC;
    palette_ram[{3'd2, 4'b1001}] = 24'h43C800;
    palette_ram[{3'd2, 4'b1011}] = 24'hDCCD16;
    palette_ram[{3'd2, 4'b1101}] = 24'h5DF784;
    palette_ram[{3'd2, 4'b1111}] = 24'hFFFFFF;

    // Banks 3 & 4: Custom palette default entries (mapped at {idx[2:0], idx[3]})
    for (init_i = 3; init_i <= 4; init_i = init_i + 1) begin
        palette_ram[{init_i[2:0], 4'b0000}] = 24'h200820; // COL0
        palette_ram[{init_i[2:0], 4'b0010}] = 24'h802222; // COL1
        palette_ram[{init_i[2:0], 4'b0100}] = 24'h222280; // COL2
        palette_ram[{init_i[2:0], 4'b0110}] = 24'h490080; // COL3
        palette_ram[{init_i[2:0], 4'b1000}] = 24'h275412; // COL4
        palette_ram[{init_i[2:0], 4'b1010}] = 24'h636363; // COL5
        palette_ram[{init_i[2:0], 4'b1100}] = 24'h4063FF; // COL6
        palette_ram[{init_i[2:0], 4'b1110}] = 24'h4ADBFF; // COL7
        palette_ram[{init_i[2:0], 4'b0001}] = 24'h7B4513; // COL8
        palette_ram[{init_i[2:0], 4'b0011}] = 24'hFF8C00; // COL9
        palette_ram[{init_i[2:0], 4'b0101}] = 24'h818181; // COL10
        palette_ram[{init_i[2:0], 4'b0111}] = 24'hF87EFC; // COL11
        palette_ram[{init_i[2:0], 4'b1001}] = 24'h22FF22; // COL12
        palette_ram[{init_i[2:0], 4'b1011}] = 24'hFFFF22; // COL13
        palette_ram[{init_i[2:0], 4'b1101}] = 24'hADFFF1; // COL14
        palette_ram[{init_i[2:0], 4'b1111}] = 24'hF0F0F0; // COL15
    end
end

function [7:0] clamp_rgb;
    input integer value;
    begin
        if (value < 0) clamp_rgb = 8'h00;
        else if (value > 255) clamp_rgb = 8'hFF;
        else clamp_rgb = value[7:0];
    end
endfunction

// RS-170A / SMPTE-170M luma numerator: 306*R + 601*G + 117*B + 512 via exact shift-add (0 DSPs).
function [17:0] rgb_luma_sum;
    input [23:0] rgb;
    reg [17:0] r_term;
    reg [17:0] g_term;
    reg [17:0] b_term;
    begin
        r_term = {2'b0, rgb[23:16], 8'b0}
               + {5'b0, rgb[23:16], 5'b0}
               + {6'b0, rgb[23:16], 4'b0}
               + {9'b0, rgb[23:16], 1'b0};
        g_term = {1'b0, rgb[15:8], 9'b0}
               + {4'b0, rgb[15:8], 6'b0}
               + {6'b0, rgb[15:8], 4'b0}
               + {7'b0, rgb[15:8], 3'b0}
               + {10'b0, rgb[15:8]};
        b_term = {4'b0, rgb[7:0], 6'b0}
               + {5'b0, rgb[7:0], 5'b0}
               + {6'b0, rgb[7:0], 4'b0}
               + {8'b0, rgb[7:0], 2'b0}
               + {10'b0, rgb[7:0]};
        rgb_luma_sum = r_term + g_term + b_term + 18'd512;
    end
endfunction

function rgb_is_colored;
    input [23:0] rgb;
    reg [7:0] red;
    reg [7:0] green;
    reg [7:0] blue;
    reg [7:0] maximum;
    reg [7:0] minimum;
    begin
        red = rgb[23:16];
        green = rgb[15:8];
        blue = rgb[7:0];
        maximum = red;
        minimum = red;
        if (green > maximum) maximum = green;
        if (blue > maximum) maximum = blue;
        if (green < minimum) minimum = green;
        if (blue < minimum) minimum = blue;
        rgb_is_colored = ((maximum - minimum) >= 8'd32);
    end
endfunction

// Custom A2P palette loader (ioctl_index == 2); stages into the inactive custom bank.
wire       pal_dl      = ioctl_download && (ioctl_index == 8'h02);
wire       pal_wr_en   = pal_dl && ioctl_wr;
wire [2:0] pal_wr_bank = custom_bank ? 3'd3 : 3'd4;
wire [6:0] pal_wr_addr = {pal_wr_bank, palette_index[2:0], palette_index[3]};

always @(posedge CLK_14M) begin
    ioctl_wait <= 1'b0;
    if (pal_dl) begin
        if (ioctl_wr) begin
            case (color_addr)
                2'b00:   palette_rgb_in <= {ioctl_data, palette_rgb_in[15:0]};
                2'b01:   palette_rgb_in <= {palette_rgb_in[23:16], ioctl_data, palette_rgb_in[7:0]};
                default: palette_rgb_in <= {palette_rgb_in[23:8], ioctl_data};
            endcase
            pal_dirty <= 1'b1;
            if (color_addr < 2'b11)
                color_addr <= color_addr + 2'd1;
            else begin
                color_addr <= 2'd0;
                palette_index <= palette_index + 4'd1;
            end
        end
    end else begin
        palette_index <= 4'd0;
        color_addr <= 2'd0;
        palette_rgb_in <= 24'd0;
        if (pal_dirty) begin
            custom_bank <= ~custom_bank;
            pal_dirty <= 1'b0;
        end
    end
end

always @(posedge CLK_14M) begin
    if (last_hbl && !HBL) begin
        hcount <= 11'd0;
        vbl_delayed <= VBL;
        if (VBL) vcount <= vcount + 8'd1;
        else vcount <= 8'd0;
    end else hcount <= hcount + 11'd1;
    last_hbl <= HBL;
end

always @(posedge CLK_14M) begin
    if (hcount == VGA_ACTIVE + VGA_FRONT_PORCH) begin
        VGA_HS <= 1'b1;
        if (vcount == VBL_TO_VSYNC) VGA_VS <= 1'b1;
        else if (vcount == VBL_TO_VSYNC + VGA_VSYNC_LINES) VGA_VS <= 1'b0;
    end else if (hcount == VGA_ACTIVE + VGA_FRONT_PORCH + VGA_HSYNC)
        VGA_HS <= 1'b0;
end

// Combinational palette address and monochrome constant select for synchronous M10K lookup.
wire [2:0] active_pal_bank = (COLOR_PALETTE == 2'b11) ? (custom_bank ? 3'd4 : 3'd3)
                                                      : {1'b0, COLOR_PALETTE};
reg  [3:0] shift_color_c;
reg  [3:0] pal_idx_c;
reg  [2:0] raw_sel_c;

always @* begin
    case (hcount[1:0])
        2'd0: shift_color_c = shift_reg[4:1];
        2'd1: shift_color_c = {shift_reg[3:1], shift_reg[4]};
        2'd2: shift_color_c = {shift_reg[2:1], shift_reg[4:3]};
        2'd3: shift_color_c = {shift_reg[1],   shift_reg[4:2]};
    endcase

    pal_idx_c = 4'b0000;
    case (SCREEN_MODE)
        2'b00:   raw_sel_c = 3'd0; // palette entry 0000 (000000 for built-in, COL0 for custom)
        2'b10:   raw_sel_c = 3'd3; // 24'h000F01
        2'b11:   raw_sel_c = 3'd5; // 24'h200801
        default: raw_sel_c = 3'd1; // 24'h000000
    endcase

    if (!COLOR_LINE) begin
        if (shift_reg[2]) begin
            case (SCREEN_MODE)
                2'b00:   begin raw_sel_c = 3'd0; pal_idx_c = 4'b1111; end
                2'b01:   raw_sel_c = 3'd2; // 24'hFFFFFF
                2'b10:   raw_sel_c = 3'd4; // 24'h00C001
                default: raw_sel_c = 3'd6; // 24'hFF8001
            endcase
        end
    end else if ((shift_reg[0] == shift_reg[4] && shift_reg[5] == shift_reg[1]) ||
        (GRAY_SEAM_FIX && (shift_reg[3:2] == 2'b01 || shift_reg[3:2] == 2'b10) &&
        !((shift_reg[1:0] == 2'b11 && shift_reg[5:4] == 2'b00) ||
          (shift_reg[1:0] == 2'b00 && shift_reg[5:4] == 2'b11)))) begin
        raw_sel_c = 3'd0;
        pal_idx_c = shift_color_c;
    end else begin
        case (shift_reg[3:2])
            2'b11: begin
                raw_sel_c = 3'd0;
                pal_idx_c = 4'b1111;
            end
            2'b01, 2'b10: begin
                if (GRAY_SEAM_FIX) begin
                    if (shift_reg[1]) begin
                        raw_sel_c = 3'd0;
                        pal_idx_c = 4'b1111;
                    end
                end else if (COLOR_PALETTE == 2'b11) begin
                    raw_sel_c = 3'd0;
                    pal_idx_c = 4'b1010;
                end else begin
                    raw_sel_c = 3'd7;
                end
            end
            default: raw_sel_c = 3'd1;
        endcase
    end
end

// Reset-free synchronous M10K read/write port for palette_ram.
always @(posedge CLK_14M) begin
    if (pal_wr_en)
        palette_ram[pal_wr_addr] <= palette_rgb_in;
    pal_rd_q <= palette_ram[{active_pal_bank, pal_idx_c}];
end

// Artifact-color pixel generator metadata aligned with pal_rd_q.
always @(posedge CLK_14M) begin: pixel_generator
    shift_reg      <= {VIDEO, shift_reg[5:1]};
    raw_sel_q      <= raw_sel_c;
    raw_bit        <= shift_reg[3];
    raw_settled    <= (!COLOR_LINE) ||
                      (shift_reg[0] == shift_reg[4] && shift_reg[5] == shift_reg[1]);
    raw_vbl        <= VBL;
    raw_color_line <= COLOR_LINE;
    raw_active     <= (HGR80_MODE && !VBL) ? (hcount <= 11'd559)
                    : ((HGR_MODE && !VBL)  ? (hcount <= 11'd559)
                    : (!VBL && ((hcount <= 11'd552) ||
                                (hcount >= 11'd905 && hcount <= 11'd911))));
    raw_color_mode <= (SCREEN_MODE == 2'b00);
end

reg [23:0] raw_rgb_w;
always @* begin
    case (raw_sel_q)
        3'd0:    raw_rgb_w = pal_rd_q;
        3'd2:    raw_rgb_w = 24'hFFFFFF;
        3'd3:    raw_rgb_w = 24'h000F01;
        3'd4:    raw_rgb_w = 24'h00C001;
        3'd5:    raw_rgb_w = 24'h200801;
        3'd6:    raw_rgb_w = 24'hFF8001;
        3'd7:    raw_rgb_w = 24'h636363;
        default: raw_rgb_w = 24'h000000;
    endcase
end

wire [17:0] raw_luma_sum  = rgb_luma_sum(raw_rgb_w);
wire [17:0] cur_luma_sum  = rgb_luma_sum(current_rgb_q);
wire [17:0] prev_luma_sum = rgb_luma_sum(previous_rgb_q);
wire        unused_ok     = &{1'b0, EARLY_VIDEO, GR2, TEXT_MODE, DHIRES_MODE, ioctl_addr,
                              raw_luma_sum[9:0], cur_luma_sum[9:0], prev_luma_sum[9:0]};

integer seam_index;
wire run_fill_en = SEAM_RUN_FILL && RUN_FILL_OK;
wire [3:0] tad_feed_idx = (GRAY_SEAM_FIX && run_fill_en) ? 4'd5 : 4'd7;

always @(posedge CLK_14M) begin: seam_cleanup
    integer c_luma;
    integer l_luma;
    integer r_luma;
    integer run_l;
    integer run_r;
    integer lb_luma;
    integer rb_luma;
    reg fill_ok;
    reg [23:0] fill_rgb;
    for (seam_index = 0; seam_index < 8; seam_index = seam_index + 1) begin
        seam_rgb_window[seam_index]        <= seam_rgb_window[seam_index + 1];
        seam_luma_window[seam_index]       <= seam_luma_window[seam_index + 1];
        seam_colored_window[seam_index]    <= seam_colored_window[seam_index + 1];
        seam_valid_window[seam_index]      <= seam_valid_window[seam_index + 1];
        seam_vbl_window[seam_index]        <= seam_vbl_window[seam_index + 1];
        seam_color_line_window[seam_index] <= seam_color_line_window[seam_index + 1];
        seam_bit_window[seam_index]        <= seam_bit_window[seam_index + 1];
        seam_settled_window[seam_index]    <= seam_settled_window[seam_index + 1];
    end
    seam_rgb_window[8]        <= raw_rgb_w;
    seam_luma_window[8]       <= raw_luma_sum[17:10];
    seam_colored_window[8]    <= rgb_is_colored(raw_rgb_w);
    seam_valid_window[8]      <= raw_active;
    seam_vbl_window[8]        <= raw_vbl;
    seam_color_line_window[8] <= raw_color_line;
    seam_bit_window[8]        <= raw_bit;
    seam_settled_window[8]    <= raw_settled;

    timing_active_delay <= {timing_active_delay[14:0],
        seam_valid_window[tad_feed_idx]};
    seam_vbl_d <= raw_vbl;
    seam_color_mode_d <= raw_color_mode;
    if (GRAY_SEAM_FIX) begin
        if (run_fill_en) begin
            c_luma = {24'd0, seam_luma_window[5]};
            l_luma = {24'd0, seam_luma_window[4]};
            r_luma = {24'd0, seam_luma_window[6]};
            fill_ok = !seam_colored_window[5]
                && (c_luma > 226 || c_luma < 28)
                && seam_valid_window[5] && seam_valid_window[4]
                && seam_valid_window[6]
                && !seam_vbl_window[5]
                && seam_color_line_window[5];
            if (fill_ok && seam_colored_window[4] &&
                seam_colored_window[6] && seam_color_line_window[4] &&
                seam_color_line_window[6]) begin
                fill_rgb = ((c_luma >= l_luma ? c_luma - l_luma : l_luma - c_luma) <=
                            (c_luma >= r_luma ? c_luma - r_luma : r_luma - c_luma))
                    ? seam_rgb_window[4] : seam_rgb_window[6];
            end else begin
                fill_ok = 1'b0;
                if (c_luma > 226 && !seam_bit_window[5] &&
                    (!SEAM_NEUTRAL_RUN_GUARD || seam_colored_window[4] ||
                     seam_colored_window[6])) begin
                    if (!seam_bit_window[4] && seam_luma_window[4] < 8'd28) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[4];
                    end else if (!seam_bit_window[6] &&
                                 seam_luma_window[6] < 8'd28) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[6];
                    end else if (!seam_bit_window[3] &&
                                 seam_luma_window[3] < 8'd28) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[3];
                    end
                end else if (c_luma < 28 && seam_bit_window[5] &&
                             (!SEAM_NEUTRAL_RUN_GUARD || seam_colored_window[4] ||
                              seam_colored_window[6])) begin
                    if (seam_bit_window[4] && seam_luma_window[4] > 8'd226) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[4];
                    end else if (seam_bit_window[6] &&
                                 seam_luma_window[6] > 8'd226) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[6];
                    end else if (seam_bit_window[3] &&
                                 seam_luma_window[3] > 8'd226) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[3];
                    end
                end
                if (!fill_ok && c_luma > 226 && !seam_bit_window[5] &&
                    (!SEAM_NEUTRAL_RUN_GUARD || seam_colored_window[4] ||
                     seam_colored_window[6])) begin
                    if (seam_settled_window[4] && seam_colored_window[4]) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[4];
                    end else if (seam_settled_window[6] && seam_colored_window[6]) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[6];
                    end
                end else if (!fill_ok && c_luma < 28 &&
                             seam_bit_window[5] &&
                             (!SEAM_NEUTRAL_RUN_GUARD || seam_colored_window[4] ||
                              seam_colored_window[6])) begin
                    if (seam_settled_window[4] && seam_colored_window[4]) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[4];
                    end else if (seam_settled_window[6] && seam_colored_window[6]) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[6];
                    end
                end
                if (!fill_ok && !seam_colored_window[5] &&
                    (c_luma > 226 || c_luma < 28)) begin
                    run_l = (!seam_colored_window[4] &&
                             (seam_luma_window[4] > 8'd226 ||
                              seam_luma_window[4] < 8'd28))
                        ? ((!seam_colored_window[3] &&
                            (seam_luma_window[3] > 8'd226 ||
                             seam_luma_window[3] < 8'd28))
                            ? ((!seam_colored_window[2] &&
                                (seam_luma_window[2] > 8'd226 ||
                                 seam_luma_window[2] < 8'd28))
                                ? ((!seam_colored_window[1] &&
                                    (seam_luma_window[1] > 8'd226 ||
                                     seam_luma_window[1] < 8'd28))
                                    ? ((!seam_colored_window[0] &&
                                        (seam_luma_window[0] > 8'd226 ||
                                         seam_luma_window[0] < 8'd28)) ? 5 : 4)
                                    : 3)
                                : 2)
                            : 1)
                        : 0;
                    run_r = (!seam_colored_window[6] &&
                             (seam_luma_window[6] > 8'd226 ||
                              seam_luma_window[6] < 8'd28))
                        ? ((!seam_colored_window[7] &&
                            (seam_luma_window[7] > 8'd226 ||
                             seam_luma_window[7] < 8'd28))
                            ? ((!seam_colored_window[8] &&
                                (seam_luma_window[8] > 8'd226 ||
                                 seam_luma_window[8] < 8'd28)) ? 3 : 2)
                            : 1)
                        : 0;
                    lb_luma = {24'd0, (run_l == 0 ? seam_luma_window[4] :
                                       run_l == 1 ? seam_luma_window[3] :
                                       run_l == 2 ? seam_luma_window[2] :
                                       run_l == 3 ? seam_luma_window[1] :
                                                    seam_luma_window[0])};
                    rb_luma = {24'd0, (run_r == 0 ? seam_luma_window[6] :
                                       run_r == 1 ? seam_luma_window[7] :
                                                    seam_luma_window[8])};
                    if ((run_l < 5) && (run_r < 3)
                        && (run_l + run_r == 1 || run_l + run_r == 2 ||
                            (SEAM_RUN_WIDE &&
                             (run_l + run_r == 3 || run_l + run_r == 4)))
                        && (run_l == 0 ? seam_colored_window[4] :
                            run_l == 1 ? seam_colored_window[3] :
                            run_l == 2 ? seam_colored_window[2] :
                            run_l == 3 ? seam_colored_window[1] :
                                         seam_colored_window[0])
                        && (run_r == 0 ? seam_colored_window[6] :
                            run_r == 1 ? seam_colored_window[7] :
                                         seam_colored_window[8])
                        && (run_l == 0 ? seam_valid_window[4] :
                            run_l == 1 ? seam_valid_window[3] :
                            run_l == 2 ? seam_valid_window[2] :
                            run_l == 3 ? seam_valid_window[1] :
                                         seam_valid_window[0])
                        && (run_r == 0 ? seam_valid_window[6] :
                            run_r == 1 ? seam_valid_window[7] :
                                         seam_valid_window[8])) begin
                        fill_ok = 1'b1;
                        fill_rgb = ((c_luma >= lb_luma ?
                                        c_luma - lb_luma : lb_luma - c_luma) <=
                                    (c_luma >= rb_luma ?
                                        c_luma - rb_luma : rb_luma - c_luma))
                            ? (run_l == 0 ? seam_rgb_window[4] :
                                run_l == 1 ? seam_rgb_window[3] :
                                run_l == 2 ? seam_rgb_window[2] :
                                run_l == 3 ? seam_rgb_window[1] :
                                             seam_rgb_window[0])
                            : (run_r == 0 ? seam_rgb_window[6] :
                                run_r == 1 ? seam_rgb_window[7] :
                                             seam_rgb_window[8]);
                    end
                    else if (SEAM_RUN_WIDE &&
                             ((run_l == 5) != (run_r == 3))) begin
                        if (run_r == 3) begin
                            if ((run_l == 0 ? seam_colored_window[4] :
                                run_l == 1 ? seam_colored_window[3] :
                                run_l == 2 ? seam_colored_window[2] :
                                run_l == 3 ? seam_colored_window[1] :
                                             seam_colored_window[0])
                                && (run_l == 0 ? seam_valid_window[4] :
                                    run_l == 1 ? seam_valid_window[3] :
                                    run_l == 2 ? seam_valid_window[2] :
                                    run_l == 3 ? seam_valid_window[1] :
                                                 seam_valid_window[0])
                                && ((seam_bit_window[5] == 1'b1) ==
                                    (lb_luma > 127))
                                && (seam_bit_window[6] != seam_bit_window[5])) begin
                                fill_ok = 1'b1;
                                fill_rgb = (run_l == 0 ? seam_rgb_window[4] :
                                    run_l == 1 ? seam_rgb_window[3] :
                                    run_l == 2 ? seam_rgb_window[2] :
                                    run_l == 3 ? seam_rgb_window[1] :
                                                 seam_rgb_window[0]);
                            end
                        end else begin
                            if ((run_r == 0 ? seam_colored_window[6] :
                                run_r == 1 ? seam_colored_window[7] :
                                             seam_colored_window[8])
                                && (run_r == 0 ? seam_valid_window[6] :
                                    run_r == 1 ? seam_valid_window[7] :
                                                 seam_valid_window[8])
                                && ((seam_bit_window[5] == 1'b1) ==
                                    (rb_luma > 127))
                                && (seam_bit_window[4] != seam_bit_window[5])) begin
                                fill_ok = 1'b1;
                                fill_rgb = (run_r == 0 ? seam_rgb_window[6] :
                                    run_r == 1 ? seam_rgb_window[7] :
                                                 seam_rgb_window[8]);
                            end
                        end
                    end
                end
            end
            seam_rgb <= (seam_color_line_window[5] && fill_ok)
                ? fill_rgb : seam_rgb_window[5];
            seam_timing_active <= timing_active_delay[15];
        end else begin
            c_luma = {24'd0, seam_luma_window[7]};
            l_luma = {24'd0, seam_luma_window[6]};
            r_luma = {24'd0, seam_luma_window[8]};
            fill_ok = !seam_colored_window[7]
                && (c_luma > 226 || c_luma < 28)
                && seam_valid_window[7] && seam_valid_window[6]
                && seam_valid_window[8]
                && !seam_vbl_window[7]
                && seam_color_line_window[7];
            if (fill_ok && seam_colored_window[6] &&
                seam_colored_window[8] && seam_color_line_window[6] &&
                seam_color_line_window[8]) begin
                fill_rgb = ((c_luma >= l_luma ? c_luma - l_luma : l_luma - c_luma) <=
                            (c_luma >= r_luma ? c_luma - r_luma : r_luma - c_luma))
                    ? seam_rgb_window[6] : seam_rgb_window[8];
            end else begin
                fill_ok = 1'b0;
                if (c_luma > 226 && !seam_bit_window[7]) begin
                    if (!seam_bit_window[6] && seam_luma_window[6] < 8'd28) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[6];
                    end else if (!seam_bit_window[8] &&
                                 seam_luma_window[8] < 8'd28) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[8];
                    end else if (!seam_bit_window[5] &&
                                 seam_luma_window[5] < 8'd28) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[5];
                    end
                end else if (c_luma < 28 && seam_bit_window[7]) begin
                    if (seam_bit_window[6] && seam_luma_window[6] > 8'd226) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[6];
                    end else if (seam_bit_window[8] &&
                                 seam_luma_window[8] > 8'd226) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[8];
                    end else if (seam_bit_window[5] &&
                                 seam_luma_window[5] > 8'd226) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[5];
                    end
                end
                if (!fill_ok && c_luma > 226 && !seam_bit_window[7]) begin
                    if (seam_settled_window[6] && seam_colored_window[6]) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[6];
                    end else if (seam_settled_window[8] && seam_colored_window[8]) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[8];
                    end
                end else if (!fill_ok && c_luma < 28 &&
                             seam_bit_window[7]) begin
                    if (seam_settled_window[6] && seam_colored_window[6]) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[6];
                    end else if (seam_settled_window[8] && seam_colored_window[8]) begin
                        fill_ok = 1'b1; fill_rgb = seam_rgb_window[8];
                    end
                end
            end
            seam_rgb <= (seam_color_line_window[7] && fill_ok)
                ? fill_rgb : seam_rgb_window[7];
            seam_timing_active <= timing_active_delay[15];
        end
        seam_vbl <= seam_vbl_d;
        seam_color_mode <= seam_color_mode_d;
    end else begin
        seam_rgb <= raw_rgb_w;
        seam_timing_active <= timing_active_delay[13];
        seam_vbl <= raw_vbl;
        seam_color_mode <= raw_color_mode;
    end
end

// One-line M10K RGB buffer with 1-cycle delayed write for read-before-write semantics.
always @(posedge CLK_14M) begin: vertical_line_buffer
    if (HGR80_MODE && !current_timing_active_q && hcount == 11'd22)
        current_rgb_q <= 24'h000000;
    else if (HGR80_MODE && seam_timing_active)
        current_rgb_q <= hgr80_cur_hold;
    else
        current_rgb_q <= seam_rgb;
    if (HGR80_MODE && seam_timing_active)
        hgr80_cur_hold <= seam_rgb;
    current_timing_active_q <= HGR80_MODE ? (hcount >= 11'd22 && hcount <= 11'd581)
                                          : seam_timing_active;
    line_valid_q <= previous_line_valid;
    color_mode_q <= seam_color_mode;
    line_wr_en <= 1'b0;
    seam_active_d <= seam_timing_active;
    if (seam_vbl) begin
        previous_line_valid <= 1'b0;
        line_valid_q <= 1'b0;
        comb_hcount <= 10'd0;
    end else if (seam_timing_active) begin
        previous_rgb_q <= previous_line_rgb[comb_hcount];
        if (HGR80_MODE) begin
            line_wr_addr <= comb_hcount;
            line_wr_data <= (comb_hcount == 10'd0) ? 24'h000000
                                                   : hgr80_shift_hold;
            line_wr_en   <= 1'b1;
            hgr80_shift_hold <= seam_rgb;
        end else begin
            line_wr_addr <= comb_hcount;
            line_wr_data <= seam_rgb;
            line_wr_en   <= 1'b1;
        end
        comb_hcount <= comb_hcount + 10'd1;
    end else if (seam_active_d) begin
        previous_line_valid <= 1'b1;
        comb_hcount <= 10'd0;
    end
    if (line_wr_en) previous_line_rgb[line_wr_addr] <= line_wr_data;
end

// Two-line vertical comb: preserve current-line luma and average chroma.
always @(posedge CLK_14M) begin: vertical_comb_filter
    integer current_luma;
    integer previous_luma;
    integer current_red;
    integer current_green;
    integer current_blue;
    integer previous_red;
    integer previous_green;
    integer previous_blue;
    integer red_chroma;
    integer green_chroma;
    integer blue_chroma;
    reg [23:0] output_rgb;
    begin
        output_rgb = current_rgb_q;
        filtered_timing_active <= current_timing_active_q;
        if (NTSC_VERTICAL_COMB && current_timing_active_q && line_valid_q && color_mode_q) begin
            current_red    = {24'd0, current_rgb_q[23:16]};
            current_green  = {24'd0, current_rgb_q[15:8]};
            current_blue   = {24'd0, current_rgb_q[7:0]};
            previous_red   = {24'd0, previous_rgb_q[23:16]};
            previous_green = {24'd0, previous_rgb_q[15:8]};
            previous_blue  = {24'd0, previous_rgb_q[7:0]};
            current_luma   = {24'd0, cur_luma_sum[17:10]};
            previous_luma  = {24'd0, prev_luma_sum[17:10]};
            red_chroma = (current_red - current_luma +
                          previous_red - previous_luma) / 2;
            green_chroma = (current_green - current_luma +
                            previous_green - previous_luma) / 2;
            blue_chroma = (current_blue - current_luma +
                           previous_blue - previous_luma) / 2;
            output_rgb = {clamp_rgb(current_luma + red_chroma),
                          clamp_rgb(current_luma + green_chroma),
                          clamp_rgb(current_luma + blue_chroma)};
        end
        filtered_rgb <= output_rgb;
    end
end

assign VGA_R   = filtered_rgb[23:16];
assign VGA_G   = filtered_rgb[15:8];
assign VGA_B   = filtered_rgb[7:0];
assign VGA_VBL = vbl_delayed;

localparam integer HSHIFT_BASE_HR = 0;
localparam integer HSHIFT_BASE_TX = 7;
localparam integer HSHIFT_MAX     = 15;
localparam integer HSHIFT_TOTAL   = HSHIFT_BASE_TX + HSHIFT_MAX;

wire [4:0] hshift_req = (HGR_MODE || HGR80_MODE || COL80)
    ? (HSHIFT_BASE_HR[4:0] + {1'b0, HSHIFT}) : (5'd7 + {1'b0, HSHIFT});

reg [HSHIFT_TOTAL-1:0] hshift_strobe;
always @(posedge CLK_14M)
    hshift_strobe <= {hshift_strobe[HSHIFT_TOTAL-2:0], filtered_timing_active};

assign VGA_HBL = ~((hshift_req == 5'd0) ? filtered_timing_active
                                        : hshift_strobe[hshift_req - 5'd1]);

endmodule
