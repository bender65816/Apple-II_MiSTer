module virtual_keyboard_overlay #(
	parameter integer PANEL_X = 4,
	parameter integer PANEL_Y = 94,
	parameter integer PANEL_WIDTH = 552,
	parameter integer PANEL_HEIGHT = 98
) (
	input  wire        clk,
	input  wire        reset,
	input  wire        active,
	input  wire        commands_page,
	input  wire [2:0]  selected_row,
	input  wire [3:0]  selected_col,
	input  wire        shift_latched,
	input  wire        control_latched,
	input  wire        caps_latched,
	input  wire        open_apple,
	input  wire        closed_apple,
	input  wire [1:0]  transparency,
	input  wire        overlay_top,
	input  wire        pixel_clock_double,
	input  wire        hblank,
	input  wire        vblank,
	input  wire [23:0] rgb_in,
	output reg         font_alternate,
	output reg         font_lowercase,
	output reg  [6:0]  font_character,
	output reg  [2:0]  font_row,
	input  wire [7:0]  font_data,
	output reg  [23:0] rgb_out
);

localparam [23:0] PANEL_COLOR        = 24'hD0C4B1;
localparam [23:0] BORDER_COLOR       = 24'hB8B8B0;
localparam [23:0] WELL_COLOR         = 24'h686A65;
localparam [23:0] LINE_COLOR         = 24'h4F504C;
localparam [23:0] KEY_COLOR          = 24'h343633;
localparam [23:0] SELECT_COLOR       = 24'h506D61;
localparam [23:0] LATCH_COLOR        = 24'h8A7040;
localparam [23:0] TEXT_COLOR         = 24'hF2EEE2;
localparam [23:0] INACTIVE_TEXT_COLOR= 24'h8F8C84;
localparam [23:0] ON_HOUSING_COLOR   = 24'h656864;
localparam [23:0] ON_LIGHT_COLOR     = 24'hA8D89A;
localparam [23:0] ON_BORDER_COLOR    = 24'h20211F;
localparam [23:0] SELECT_SHADOW_COLOR= 24'h3B5148;
localparam [23:0] LATCH_SHADOW_COLOR = 24'h66522F;
localparam [23:0] BADGE_BEVEL_COLOR  = 24'h5B5D57;
localparam [23:0] BADGE_SHADOW_COLOR = 24'h161715;
localparam [23:0] BADGE_GREEN        = 24'h63C65A;
localparam [23:0] BADGE_YELLOW       = 24'hF2C84B;
localparam [23:0] BADGE_ORANGE       = 24'hF28B3C;
localparam [23:0] BADGE_RED          = 24'hE9564F;
localparam [23:0] BADGE_PURPLE       = 24'hA64D9B;
localparam [23:0] BADGE_BLUE         = 24'h3D91C9;

// ---------------------------------------------------------------------------
// 256 x 40 synchronous M10K key-geometry & label ROM (1 M10K block)
//   Address = {word_sel, band[2:0], key_idx[3:0]}
//   Word 0 (geometry):
//     [9:0]   hit_left     (relative to PANEL_X)
//     [19:10] hit_right    (key_left + key_width relative to PANEL_X; 0 = end)
//     [27:20] key_width
//     [30:28] pixel_row
//     [34:31] pixel_col
//     [37:35] text_len
//     [38]    has_sym_pair
//     [39]    font_alt
//   Word 1 (labels & flags):
//     [6:0]   ch0 (or unshifted char for symbol pair)
//     [13:7]  ch1 (or shifted char for symbol pair)
//     [20:14] ch2
//     [27:21] ch3
//     [34:28] ch4
//     [35]    is_letter
//     [36]    is_return
//     [37]    is_move
//     [38]    is_diamond
//     [39]    is_cmd_key
// ---------------------------------------------------------------------------
(* ramstyle = "M10K" *) reg [39:0] osk_rom [0:255];

initial begin : osk_rom_init
	integer idx;
	/* verilator lint_off UNUSEDSIGNAL */
	reg [7:0] c0, c1;
	/* verilator lint_on UNUSEDSIGNAL */

	for (idx = 0; idx < 256; idx = idx + 1)
		osk_rom[idx] = 40'd0;

	// Band 0: Main row 0 (ly = 7..20), 15 keys (k = 0..14)
	// k=0: Esc (14..52, w=38)
	osk_rom[{1'b0, 3'd0, 4'd0}]  = {1'b0, 1'b0, 3'd3, 4'd0, 3'd0, 8'd38, 10'd52, 10'd14};
	osk_rom[{1'b1, 3'd0, 4'd0}]  = {5'b00000, 7'd0, 7'd0, 7'h63, 7'h73, 7'h45}; // "Esc"
	// k=1..12: 1..= (54 + (k-1)*32, w=30, symbol pairs)
	for (idx = 1; idx <= 12; idx = idx + 1) begin
		case (idx)
			1:  begin c0 = "1"; c1 = "!"; end
			2:  begin c0 = "2"; c1 = "@"; end
			3:  begin c0 = "3"; c1 = "#"; end
			4:  begin c0 = "4"; c1 = "$"; end
			5:  begin c0 = "5"; c1 = "%"; end
			6:  begin c0 = "6"; c1 = "^"; end
			7:  begin c0 = "7"; c1 = "&"; end
			8:  begin c0 = "8"; c1 = "*"; end
			9:  begin c0 = "9"; c1 = "("; end
			10: begin c0 = "0"; c1 = ")"; end
			11: begin c0 = "-"; c1 = "_"; end
			default: begin c0 = "="; c1 = "+"; end
		endcase
		osk_rom[{1'b0, 3'd0, idx[3:0]}] = {
			1'b0, 1'b1, 3'd1, idx[3:0], 3'd0, 8'd30,
			10'(54 + (idx - 1) * 32 + 30), 10'(54 + (idx - 1) * 32)
		};
		osk_rom[{1'b1, 3'd0, idx[3:0]}] = {5'b00000, 7'd0, 7'd0, 7'd0, c1[6:0], c0[6:0]};
	end
	// k=13: Del (438..484, w=46)
	osk_rom[{1'b0, 3'd0, 4'd13}] = {1'b0, 1'b0, 3'd3, 4'd13, 3'd0, 8'd46, 10'd484, 10'd438};
	osk_rom[{1'b1, 3'd0, 4'd13}] = {5'b00000, 7'd0, 7'd0, 7'h6C, 7'h65, 7'h44}; // "Del"
	// k=14: CMD (499..539, w=40)
	osk_rom[{1'b0, 3'd0, 4'd14}] = {1'b0, 1'b0, 3'd3, 4'd14, 3'd0, 8'd40, 10'd539, 10'd499};
	osk_rom[{1'b1, 3'd0, 4'd14}] = {5'b00000, 7'd0, 7'd0, 7'h44, 7'h4D, 7'h43}; // "CMD"

	// Band 1: Main row 1 (ly = 24..37), 15 keys (k = 0..14)
	// k=0: Tab glyph (14..60, w=46, alt=1)
	osk_rom[{1'b0, 3'd1, 4'd0}]  = {1'b1, 1'b0, 3'd2, 4'd0, 3'd1, 8'd46, 10'd60, 10'd14};
	osk_rom[{1'b1, 3'd1, 4'd0}]  = {5'b00000, 7'd0, 7'd0, 7'd0, 7'h5F, 7'h55};
	// k=1..12: Q..] (62 + (k-1)*32, w=30)
	for (idx = 1; idx <= 12; idx = idx + 1) begin
		c1 = 8'd0;
		case (idx)
			1:  c0 = "Q"; 2:  c0 = "W"; 3:  c0 = "E"; 4:  c0 = "R";
			5:  c0 = "T"; 6:  c0 = "Y"; 7:  c0 = "U"; 8:  c0 = "I";
			9:  c0 = "O"; 10: c0 = "P";
			11: begin c0 = "["; c1 = "{"; end
			default: begin c0 = "]"; c1 = "}"; end
		endcase
		osk_rom[{1'b0, 3'd1, idx[3:0]}] = {
			1'b0, (idx >= 11) ? 1'b1 : 1'b0, 3'd1, idx[3:0], 3'd1, 8'd30,
			10'(62 + (idx - 1) * 32 + 30), 10'(62 + (idx - 1) * 32)
		};
		osk_rom[{1'b1, 3'd1, idx[3:0]}] = {
			4'b0000, (idx <= 10) ? 1'b1 : 1'b0, 7'd0, 7'd0, 7'd0, c1[6:0], c0[6:0]
		};
	end
	// k=13: Return top (446..484, w=38, alt=1, is_return=1)
	osk_rom[{1'b0, 3'd1, 4'd13}] = {1'b1, 1'b0, 3'd1, 4'd13, 3'd1, 8'd38, 10'd484, 10'd446};
	osk_rom[{1'b1, 3'd1, 4'd13}] = {5'b00010, 7'd0, 7'd0, 7'd0, 7'd0, 7'h4D};
	// k=14: Move (row=2, col=13, 499..539, w=40, alt=1, is_move=1)
	osk_rom[{1'b0, 3'd1, 4'd14}] = {1'b1, 1'b0, 3'd2, 4'd13, 3'd2, 8'd40, 10'd539, 10'd499};
	osk_rom[{1'b1, 3'd1, 4'd14}] = {5'b00100, 7'd0, 7'd0, 7'd0, 7'h47, 7'h46};

	// Band 2: Main Return stem only (ly = 38..40), 1 key (k = 0)
	osk_rom[{1'b0, 3'd2, 4'd0}]  = {1'b1, 1'b0, 3'd1, 4'd13, 3'd1, 8'd38, 10'd484, 10'd460};
	osk_rom[{1'b1, 3'd2, 4'd0}]  = {5'b00010, 7'd0, 7'd0, 7'd0, 7'd0, 7'h4D};

	// Band 3: Main row 2 (ly = 41..54), 15 keys (k = 0..14)
	// k=0: Ctrl (14..74, w=60)
	osk_rom[{1'b0, 3'd3, 4'd0}]  = {1'b0, 1'b0, 3'd4, 4'd0, 3'd2, 8'd60, 10'd74, 10'd14};
	osk_rom[{1'b1, 3'd3, 4'd0}]  = {5'b00000, 7'd0, 7'h6C, 7'h72, 7'h74, 7'h43}; // "Ctrl"
	// k=1..12: A..` (76 + (k-1)*32, w=30)
	for (idx = 1; idx <= 12; idx = idx + 1) begin
		c1 = 8'd0;
		case (idx)
			1:  c0 = "A"; 2:  c0 = "S"; 3:  c0 = "D"; 4:  c0 = "F";
			5:  c0 = "G"; 6:  c0 = "H"; 7:  c0 = "J"; 8:  c0 = "K";
			9:  c0 = "L";
			10: begin c0 = ";";   c1 = ":";   end
			11: begin c0 = "'";   c1 = 8'h22; end
			default: begin c0 = 8'h60; c1 = "~"; end
		endcase
		osk_rom[{1'b0, 3'd3, idx[3:0]}] = {
			1'b0, (idx >= 10) ? 1'b1 : 1'b0, 3'd1, idx[3:0], 3'd2, 8'd30,
			10'(76 + (idx - 1) * 32 + 30), 10'(76 + (idx - 1) * 32)
		};
		osk_rom[{1'b1, 3'd3, idx[3:0]}] = {
			4'b0000, (idx <= 9) ? 1'b1 : 1'b0, 7'd0, 7'd0, 7'd0, c1[6:0], c0[6:0]
		};
	end
	// k=13: Return stem (row=1, col=13, hit_left=460, hit_right=484, w=38, alt=1, is_return=1)
	osk_rom[{1'b0, 3'd3, 4'd13}] = {1'b1, 1'b0, 3'd1, 4'd13, 3'd1, 8'd38, 10'd484, 10'd460};
	osk_rom[{1'b1, 3'd3, 4'd13}] = {5'b00010, 7'd0, 7'd0, 7'd0, 7'd0, 7'h4D};
	// k=14: Transparency diamond (row=4, col=8, 499..539, w=40, is_diamond=1)
	osk_rom[{1'b0, 3'd3, 4'd14}] = {1'b0, 1'b0, 3'd1, 4'd8, 3'd4, 8'd40, 10'd539, 10'd499};
	osk_rom[{1'b1, 3'd3, 4'd14}] = {5'b01000, 7'd0, 7'd0, 7'd0, 7'd0, 7'd0};

	// Band 4: Main row 3 (ly = 58..71), 13 keys (k = 0..12)
	// k=0: Left Shift glyph (14..57, w=43, alt=1)
	osk_rom[{1'b0, 3'd4, 4'd0}]  = {1'b1, 1'b0, 3'd1, 4'd0, 3'd3, 8'd43, 10'd57, 10'd14};
	osk_rom[{1'b1, 3'd4, 4'd0}]  = {5'b00000, 7'd0, 7'd0, 7'd0, 7'd0, 7'h52};
	// k=1..11: \ Z../ (59 + (k-1)*32, w=30)
	for (idx = 1; idx <= 11; idx = idx + 1) begin
		c1 = 8'd0;
		case (idx)
			1:  begin c0 = 8'h5C; c1 = "|"; end
			2:  c0 = "Z"; 3:  c0 = "X"; 4:  c0 = "C"; 5:  c0 = "V";
			6:  c0 = "B"; 7:  c0 = "N"; 8:  c0 = "M";
			9:  begin c0 = ","; c1 = "<"; end
			10: begin c0 = "."; c1 = ">"; end
			default: begin c0 = "/"; c1 = "?"; end
		endcase
		osk_rom[{1'b0, 3'd4, idx[3:0]}] = {
			1'b0, (idx == 1 || idx >= 9) ? 1'b1 : 1'b0, 3'd1, idx[3:0], 3'd3, 8'd30,
			10'(59 + (idx - 1) * 32 + 30), 10'(59 + (idx - 1) * 32)
		};
		osk_rom[{1'b1, 3'd4, idx[3:0]}] = {
			4'b0000, (idx >= 2 && idx <= 8) ? 1'b1 : 1'b0, 7'd0, 7'd0, 7'd0, c1[6:0], c0[6:0]
		};
	end
	// k=12: Right Shift (411..484, w=73)
	osk_rom[{1'b0, 3'd4, 4'd12}] = {1'b0, 1'b0, 3'd5, 4'd12, 3'd3, 8'd73, 10'd484, 10'd411};
	osk_rom[{1'b1, 3'd4, 4'd12}] = {5'b00000, 7'h74, 7'h66, 7'h69, 7'h68, 7'h53}; // "Shift"

	// Band 5: Main row 4 (ly = 75..88), 8 keys (k = 0..7)
	// k=0: Caps (14..62, w=48)
	osk_rom[{1'b0, 3'd5, 4'd0}] = {1'b0, 1'b0, 3'd4, 4'd0, 3'd4, 8'd48, 10'd62,  10'd14};
	osk_rom[{1'b1, 3'd5, 4'd0}] = {5'b00000, 7'd0, 7'h73, 7'h70, 7'h61, 7'h43}; // "Caps"
	// k=1: Open Apple (96..126, w=30, alt=1)
	osk_rom[{1'b0, 3'd5, 4'd1}] = {1'b1, 1'b0, 3'd1, 4'd1, 3'd4, 8'd30, 10'd126, 10'd96};
	osk_rom[{1'b1, 3'd5, 4'd1}] = {5'b00000, 7'd0, 7'd0, 7'd0, 7'd0, 7'h41};
	// k=2: Space (128..318, w=190, text_len=0)
	osk_rom[{1'b0, 3'd5, 4'd2}] = {1'b0, 1'b0, 3'd0, 4'd2, 3'd4, 8'd190, 10'd318, 10'd128};
	osk_rom[{1'b1, 3'd5, 4'd2}] = 40'd0;
	// k=3: Closed Apple (320..350, w=30, alt=1)
	osk_rom[{1'b0, 3'd5, 4'd3}] = {1'b1, 1'b0, 3'd1, 4'd3, 3'd4, 8'd30, 10'd350, 10'd320};
	osk_rom[{1'b1, 3'd5, 4'd3}] = {5'b00000, 7'd0, 7'd0, 7'd0, 7'd0, 7'h40};
	// k=4: Left arrow (352..383, w=31, alt=1)
	osk_rom[{1'b0, 3'd5, 4'd4}] = {1'b1, 1'b0, 3'd1, 4'd4, 3'd4, 8'd31, 10'd383, 10'd352};
	osk_rom[{1'b1, 3'd5, 4'd4}] = {5'b00000, 7'd0, 7'd0, 7'd0, 7'd0, 7'h48};
	// k=5: Right arrow (385..416, w=31, alt=1)
	osk_rom[{1'b0, 3'd5, 4'd5}] = {1'b1, 1'b0, 3'd1, 4'd5, 3'd4, 8'd31, 10'd416, 10'd385};
	osk_rom[{1'b1, 3'd5, 4'd5}] = {5'b00000, 7'd0, 7'd0, 7'd0, 7'd0, 7'h55};
	// k=6: Down arrow (418..449, w=31, alt=1)
	osk_rom[{1'b0, 3'd5, 4'd6}] = {1'b1, 1'b0, 3'd1, 4'd6, 3'd4, 8'd31, 10'd449, 10'd418};
	osk_rom[{1'b1, 3'd5, 4'd6}] = {5'b00000, 7'd0, 7'd0, 7'd0, 7'd0, 7'h4A};
	// k=7: Up arrow (451..484, w=33, alt=1)
	osk_rom[{1'b0, 3'd5, 4'd7}] = {1'b1, 1'b0, 3'd1, 4'd7, 3'd4, 8'd33, 10'd484, 10'd451};
	osk_rom[{1'b1, 3'd5, 4'd7}] = {5'b00000, 7'd0, 7'd0, 7'd0, 7'd0, 7'h4B};

	// Band 7: Commands page body (ly = 24..54), k = 0..3 (k=4 aliased to band 1/3 k=14)
	osk_rom[{1'b0, 3'd7, 4'd0}] = {1'b0, 1'b0, 3'd4, 4'd0, 3'd0, 8'd114, 10'd128, 10'd14};
	osk_rom[{1'b1, 3'd7, 4'd0}] = {5'b10000, 7'd0, 7'h4B, 7'h43, 7'h41, 7'h42}; // "BACK"
	osk_rom[{1'b0, 3'd7, 4'd1}] = {1'b0, 1'b0, 3'd4, 4'd1, 3'd0, 8'd114, 10'd246, 10'd132};
	osk_rom[{1'b1, 3'd7, 4'd1}] = {5'b10000, 7'd0, 7'h4D, 7'h52, 7'h41, 7'h57}; // "WARM"
	osk_rom[{1'b0, 3'd7, 4'd2}] = {1'b0, 1'b0, 3'd4, 4'd2, 3'd0, 8'd114, 10'd364, 10'd250};
	osk_rom[{1'b1, 3'd7, 4'd2}] = {5'b10000, 7'd0, 7'h44, 7'h4C, 7'h4F, 7'h43}; // "COLD"
	osk_rom[{1'b0, 3'd7, 4'd3}] = {1'b0, 1'b0, 3'd4, 4'd3, 3'd0, 8'd114, 10'd482, 10'd368};
	osk_rom[{1'b1, 3'd7, 4'd3}] = {5'b10000, 7'd0, 7'h54, 7'h53, 7'h45, 7'h54}; // "TEST"
end

// ---------------------------------------------------------------------------
// Raster position & per-scanline band decode
// ---------------------------------------------------------------------------
reg [9:0] source_x;
reg [8:0] video_y;
reg       hblank_d;

initial begin
	source_x = 10'd0;
	video_y  = 9'd0;
	hblank_d = 1'b1;
end

always @(posedge clk) begin
	hblank_d <= hblank;
	if (reset || vblank) begin
		source_x <= 10'd0;
		video_y  <= 9'd0;
	end else begin
		if (hblank) source_x <= 10'd0;
		else        source_x <= source_x + 10'd1;
		if (!hblank_d && hblank) video_y <= video_y + 9'd1;
	end
end

wire [9:0] video_x      = pixel_clock_double ? source_x : {source_x[9:1], 1'b0};
wire [9:0] next_source_x = hblank ? 10'd0 : (source_x + 10'd1);
wire [9:0] next_video_x  = pixel_clock_double ? next_source_x : {next_source_x[9:1], 1'b0};

wire [8:0] panel_y = overlay_top ? 9'd0 : 9'(PANEL_Y);
wire       in_y    = (video_y >= panel_y) && (video_y < panel_y + 9'(PANEL_HEIGHT));
wire [8:0] ly      = video_y - panel_y;

reg        band_active;
reg  [2:0] cur_band;
reg        cmd_right_2_13;
reg        cmd_right_4_8;
reg  [8:0] band_key_top;

always @(*) begin
	band_active    = 1'b0;
	cur_band       = 3'd0;
	cmd_right_2_13 = 1'b0;
	cmd_right_4_8  = 1'b0;
	band_key_top   = panel_y + 9'd7;
	if (in_y) begin
		if (commands_page) begin
			if (ly >= 9'd7 && ly < 9'd21) begin
				band_active  = 1'b1;
				cur_band     = 3'd6;
				band_key_top = panel_y + 9'd7;
			end else if (ly >= 9'd24 && ly < 9'd55) begin
				band_active    = 1'b1;
				cur_band       = 3'd7;
				cmd_right_2_13 = (ly < 9'd38);
				cmd_right_4_8  = (ly >= 9'd41);
				band_key_top   = panel_y + 9'd24;
			end
		end else begin
			if (ly >= 9'd7 && ly < 9'd21) begin
				band_active  = 1'b1; cur_band = 3'd0; band_key_top = panel_y + 9'd7;
			end else if (ly >= 9'd24 && ly < 9'd38) begin
				band_active  = 1'b1; cur_band = 3'd1; band_key_top = panel_y + 9'd24;
			end else if (ly >= 9'd38 && ly < 9'd41) begin
				band_active  = 1'b1; cur_band = 3'd2; band_key_top = panel_y + 9'd24;
			end else if (ly >= 9'd41 && ly < 9'd55) begin
				band_active  = 1'b1; cur_band = 3'd3; band_key_top = panel_y + 9'd41;
			end else if (ly >= 9'd58 && ly < 9'd72) begin
				band_active  = 1'b1; cur_band = 3'd4; band_key_top = panel_y + 9'd58;
			end else if (ly >= 9'd75 && ly < 9'd89) begin
				band_active  = 1'b1; cur_band = 3'd5; band_key_top = panel_y + 9'd75;
			end
		end
	end
end

// ---------------------------------------------------------------------------
// Horizontal key stepper & reset-free synchronous M10K ROM fetch
// ---------------------------------------------------------------------------
localparam [1:0] F_INIT  = 2'd0;
localparam [1:0] F_LOAD0 = 2'd1;
localparam [1:0] F_LOAD1 = 2'd2;
localparam [1:0] F_READY = 2'd3;

reg [1:0]  fetch_state;
reg [3:0]  fetch_k;
reg [39:0] cur_geom;
reg [39:0] cur_label;
reg [39:0] rom_q;

wire [9:0] cur_hit_left  = cur_geom[9:0];
wire [9:0] cur_hit_right = cur_geom[19:10];
wire [7:0] cur_key_width = cur_geom[27:20];
wire [2:0] cur_row       = cur_geom[30:28];
wire [3:0] cur_col       = cur_geom[34:31];
wire [2:0] cur_text_len  = cur_geom[37:35];
wire       cur_sym_pair  = cur_geom[38];
wire       cur_font_alt  = cur_geom[39];

wire [6:0] cur_ch0       = cur_label[6:0];
wire [6:0] cur_ch1       = cur_label[13:7];
wire [6:0] cur_ch2       = cur_label[20:14];
wire [6:0] cur_ch3       = cur_label[27:21];
wire [6:0] cur_ch4       = cur_label[34:28];
wire       cur_is_letter = cur_label[35];
wire       cur_is_return = cur_label[36];
wire       cur_is_move   = cur_label[37];
wire       cur_is_diamond= cur_label[38];
wire       cur_is_cmd_key= cur_label[39];

wire step_next_key = (fetch_state == F_READY) && (cur_hit_right != 10'd0) &&
                     (next_video_x >= 10'(PANEL_X) + cur_hit_right);

wire       req_word = (fetch_state == F_LOAD0);
wire [3:0] req_k    = (fetch_state == F_INIT) ? 4'd0 :
                      step_next_key           ? (fetch_k + 4'd1) : fetch_k;

reg [2:0] rom_band;
reg [3:0] rom_k;
always @(*) begin
	rom_band = cur_band;
	rom_k    = req_k;
	if (cur_band == 3'd6) begin
		if (req_k == 4'd0) begin
			rom_band = 3'd0;
			rom_k    = 4'd14;
		end else begin
			rom_band = 3'd6;
			rom_k    = 4'd0;
		end
	end else if (cur_band == 3'd7 && req_k == 4'd4) begin
		if (cmd_right_2_13) begin
			rom_band = 3'd1;
			rom_k    = 4'd14;
		end else if (cmd_right_4_8) begin
			rom_band = 3'd3;
			rom_k    = 4'd14;
		end else begin
			rom_band = 3'd6;
			rom_k    = 4'd0;
		end
	end
end

wire [7:0] rom_addr = {req_word, rom_band, rom_k};

// Reset-free synchronous M10K ROM read
always @(posedge clk) begin
	rom_q <= osk_rom[rom_addr];
end

always @(posedge clk) begin
	if (reset || vblank || hblank) begin
		fetch_state <= F_INIT;
		fetch_k     <= 4'd0;
	end else begin
		case (fetch_state)
			F_INIT: begin
				fetch_k     <= 4'd0;
				fetch_state <= F_LOAD0;
			end
			F_LOAD0: begin
				cur_geom    <= rom_q;
				fetch_state <= F_LOAD1;
			end
			F_LOAD1: begin
				cur_label   <= rom_q;
				fetch_state <= F_READY;
			end
			F_READY: begin
				if (step_next_key) begin
					fetch_k     <= fetch_k + 4'd1;
					fetch_state <= F_LOAD0;
				end
			end
		endcase
	end
end

// ---------------------------------------------------------------------------
// Pixel helper functions
// ---------------------------------------------------------------------------
function automatic diamond_pixel(input [2:0] x, input [2:0] y);
	begin
		diamond_pixel = (y == 3'd1 && x == 3'd3) ||
			(y == 3'd2 && (x == 3'd2 || x == 3'd4)) ||
			(y == 3'd3 && (x == 3'd1 || x == 3'd5)) ||
			(y == 3'd4 && (x == 3'd2 || x == 3'd4)) ||
			(y == 3'd5 && x == 3'd3);
	end
endfunction

function automatic rendered_diamond_pixel(input [2:0] x, input [2:0] y);
	reg [2:0] pair_x;
	begin
		pair_x = {x[2:1], 1'b0};
		rendered_diamond_pixel = pixel_clock_double ? diamond_pixel(x, y) :
			(diamond_pixel(pair_x, y) || diamond_pixel(pair_x + 3'd1, y));
	end
endfunction

function automatic rendered_font_pixel(
	input [7:0] data,
	input [2:0] column,
	input       alternate
);
	reg [2:0] pair_column;
	begin
		pair_column = {column[2:1], 1'b0};
		if (pixel_clock_double)
			rendered_font_pixel = alternate ? !data[column] : data[column];
		else if (alternate)
			rendered_font_pixel = !(data[pair_column] && data[pair_column + 3'd1]);
		else
			rendered_font_pixel = data[pair_column] || data[pair_column + 3'd1];
	end
endfunction

function automatic horizontal_edge(input [9:0] target);
	begin
		horizontal_edge = pixel_clock_double ? (video_x == target) :
			(video_x[9:1] == target[9:1]);
	end
endfunction

function automatic [9:0] badge_logo_row(input [3:0] row);
	begin
		case (row)
			4'd0:    badge_logo_row = 10'b0011110000;
			4'd1:    badge_logo_row = 10'b0111111100;
			4'd2:    badge_logo_row = 10'b1111111110;
			4'd3:    badge_logo_row = 10'b1111110000;
			4'd4:    badge_logo_row = 10'b1111111000;
			4'd5:    badge_logo_row = 10'b1111111110;
			4'd6:    badge_logo_row = 10'b0111111110;
			4'd7:    badge_logo_row = 10'b0011111100;
			4'd8:    badge_logo_row = 10'b0001111000;
			default: badge_logo_row = 10'd0;
		endcase
	end
endfunction

function automatic badge_logo_pixel(input signed [5:0] x, input signed [5:0] y);
	reg [9:0] row_bits;
	reg [3:0] x_idx;
	begin
		row_bits = badge_logo_row(y[3:0]);
		x_idx    = 4'd9 - x[3:0];
		badge_logo_pixel = (x >= 6'sd0) && (x < 6'sd10) &&
		                   (y >= 6'sd0) && (y < 6'sd9) && row_bits[x_idx];
	end
endfunction

// Shared blend datapath: mode 0=opaque, 1=25% bg, 2=50% bg, 3=75% bg
function automatic [23:0] blend_color(
	input [23:0] background,
	input [23:0] foreground,
	input [1:0]  mode
);
	reg [23:0] a, b;
	/* verilator lint_off UNUSEDSIGNAL */
	reg [9:0]  r_sum, g_sum, b_sum;
	/* verilator lint_on UNUSEDSIGNAL */
	begin
		a = (mode == 2'd3) ? foreground : background;
		b = (mode == 2'd3) ? background : foreground;
		r_sum = {2'b0, a[23:16]} + {1'b0, b[23:16], 1'b0} + {2'b0, b[23:16]};
		g_sum = {2'b0, a[15:8]}  + {1'b0, b[15:8],  1'b0} + {2'b0, b[15:8]};
		b_sum = {2'b0, a[7:0]}   + {1'b0, b[7:0],   1'b0} + {2'b0, b[7:0]};
		case (mode)
			2'd1, 2'd3: blend_color = {r_sum[9:2], g_sum[9:2], b_sum[9:2]};
			2'd2: blend_color = {
				{1'b0, background[23:17]} + {1'b0, foreground[23:17]},
				{1'b0, background[15:9]}  + {1'b0, foreground[15:9]},
				{1'b0, background[7:1]}   + {1'b0, foreground[7:1]}
			};
			default: blend_color = foreground;
		endcase
	end
endfunction

// ---------------------------------------------------------------------------
// Active pixel compositor
// ---------------------------------------------------------------------------
wire [9:0] key_left_abs  = 10'(PANEL_X) + cur_hit_right - {2'b00, cur_key_width};
wire [9:0] key_right_m1  = 10'(PANEL_X) + cur_hit_right - 10'd1;
wire [9:0] hit_left_abs  = 10'(PANEL_X) + cur_hit_left;
wire [9:0] hit_right_abs = 10'(PANEL_X) + cur_hit_right;

reg [8:0]  key_top;
reg [5:0]  key_height;
reg [9:0]  text_left;
reg [3:0]  text_slot;
reg [2:0]  glyph_column;
reg [3:0]  glyph_y;
reg [4:0]  badge_x;
reg [4:0]  badge_y;
reg        key_pixel;
reg        key_shadow_pixel;
reg        badge_pixel;
reg [23:0] badge_color;
reg [23:0] overlay_color;
reg        panel_pixel;
reg        border_pixel;
reg        well_pixel;
reg        separator_pixel;
reg        selected_pixel;
reg        latched_pixel;
reg        glyph_pixel;
reg        glyph_inactive;
reg        label_pixel;
reg        on_light_pixel;
reg        on_light_border_pixel;
reg        on_light_lit_pixel;
reg [7:0]  requested_character;
reg [8:0]  v_off;

always @(*) begin
	key_pixel             = 1'b0;
	key_shadow_pixel      = 1'b0;
	badge_pixel           = 1'b0;
	badge_color           = KEY_COLOR;
	overlay_color         = PANEL_COLOR;
	panel_pixel           = 1'b0;
	border_pixel          = 1'b0;
	well_pixel            = 1'b0;
	separator_pixel       = 1'b0;
	selected_pixel        = 1'b0;
	latched_pixel         = 1'b0;
	glyph_pixel           = 1'b0;
	glyph_inactive        = 1'b0;
	label_pixel           = 1'b0;
	on_light_pixel        = 1'b0;
	on_light_border_pixel = 1'b0;
	on_light_lit_pixel    = 1'b0;
	font_character        = 7'd0;
	font_row              = 3'd0;
	font_alternate        = 1'b0;
	font_lowercase        = 1'b0;
	requested_character   = 8'd0;
	key_top               = band_key_top;
	key_height            = 6'd14;
	text_left             = 10'd0;
	text_slot             = 4'd0;
	glyph_column          = 3'd0;
	glyph_y               = 4'd0;
	badge_x               = 5'd0;
	badge_y               = 5'd0;
	v_off                 = 9'd3;

	if (active && !hblank && !vblank && in_y &&
		video_x >= 10'(PANEL_X) && video_x < 10'(PANEL_X + PANEL_WIDTH)) begin

		panel_pixel = (video_x >= 10'(PANEL_X + 1)) && (video_x < 10'(PANEL_X + 551)) &&
			(ly >= 9'd1) && (ly < 9'd97) &&
			!(((ly == 9'd1 || ly == 9'd96) &&
				(video_x < 10'(PANEL_X + 6) || video_x >= 10'(PANEL_X + 547))) ||
			  ((ly == 9'd2 || ly == 9'd95) &&
				(video_x == 10'(PANEL_X + 1) || video_x == 10'(PANEL_X + 550))));

		border_pixel = panel_pixel &&
			(ly == 9'd1 || ly == 9'd96 ||
			 horizontal_edge(10'(PANEL_X + 1)) || horizontal_edge(10'(PANEL_X + 550)));

		well_pixel = panel_pixel && (video_x >= 10'(PANEL_X + 11)) &&
			(video_x < 10'(PANEL_X + 487)) && (ly >= 9'd6) && (ly < 9'd90);

		separator_pixel = well_pixel &&
			(ly == 9'd22 || ly == 9'd39 || ly == 9'd56 || ly == 9'd73);

		// Rainbow badge in bottom-right corner
		if (video_x >= 10'(PANEL_X + 499) && video_x < 10'(PANEL_X + 539) &&
			ly >= 9'd71 && ly < 9'd91) begin
			badge_x = 5'((video_x - 10'(PANEL_X + 499)) >> 1);
			badge_y = 5'(ly - 9'd71);
			badge_pixel = !((badge_x == 5'd0 || badge_x == 5'd19) &&
				(badge_y == 5'd0 || badge_y == 5'd19));
			if (badge_y == 5'd0 || badge_x == 5'd0)
				badge_color = ON_BORDER_COLOR;
			else if (badge_y == 5'd19 || badge_x == 5'd19)
				badge_color = BADGE_BEVEL_COLOR;
			else
				badge_color = KEY_COLOR;
			if (badge_logo_pixel($signed({1'b0, badge_x}) - 6'sd6,
			                     $signed({1'b0, badge_y}) - 6'sd7))
				badge_color = BADGE_SHADOW_COLOR;
			if (badge_logo_pixel($signed({1'b0, badge_x}) - 6'sd5,
			                     $signed({1'b0, badge_y}) - 6'sd6)) begin
				case (badge_y)
					5'd6, 5'd7:   badge_color = BADGE_GREEN;
					5'd8:         badge_color = BADGE_YELLOW;
					5'd9:         badge_color = BADGE_ORANGE;
					5'd10, 5'd11: badge_color = BADGE_RED;
					5'd12:        badge_color = BADGE_PURPLE;
					default:      badge_color = BADGE_BLUE;
				endcase
			end
			if ((badge_y == 5'd4 && (badge_x == 5'd11 || badge_x == 5'd12)) ||
				(badge_y == 5'd5 && badge_x == 5'd11))
				badge_color = BADGE_GREEN;
		end

		// Power indicator light in row 4 gap (main page only)
		if (!commands_page && ly >= 9'd75 && ly < 9'd89) begin
			on_light_pixel = (video_x >= 10'(PANEL_X + 64)) && (video_x < 10'(PANEL_X + 94)) &&
				!((horizontal_edge(10'(PANEL_X + 64)) || horizontal_edge(10'(PANEL_X + 93))) &&
				  (ly == 9'd75 || ly == 9'd88));
			on_light_border_pixel = on_light_pixel &&
				(horizontal_edge(10'(PANEL_X + 64)) || horizontal_edge(10'(PANEL_X + 93)) ||
				 ly == 9'd75 || ly == 9'd88);
			on_light_lit_pixel = (video_x >= 10'(PANEL_X + 74)) && (video_x < 10'(PANEL_X + 84)) &&
				(ly >= 9'd79) && (ly < 9'd85);
		end

		// Key hit test against active M10K descriptor
		if (band_active && (fetch_state == F_READY) && (cur_hit_right != 10'd0) &&
			(video_x >= hit_left_abs) && (video_x < hit_right_abs)) begin
			key_pixel = 1'b1;
			if (cur_is_return)
				key_top = panel_y + 9'd24;
			else if (commands_page && !cur_is_cmd_key && cmd_right_4_8)
				key_top = panel_y + 9'd41;
			else
				key_top = band_key_top;
			key_height = (cur_is_return || cur_is_cmd_key) ? 6'd31 : 6'd14;

			if (commands_page) begin
				selected_pixel = cur_is_cmd_key && (cur_col == selected_col);
			end else begin
				selected_pixel = (cur_row == selected_row) && (cur_col == selected_col);
				latched_pixel  = (cur_row == 3'd2 && cur_col == 4'd0 && control_latched) ||
					(cur_row == 3'd3 && (cur_col == 4'd0 || cur_col == 4'd12) && shift_latched) ||
					(cur_row == 3'd4 && cur_col == 4'd0 && caps_latched) ||
					(cur_row == 3'd4 && cur_col == 4'd1 && open_apple) ||
					(cur_row == 3'd4 && cur_col == 4'd3 && closed_apple) ||
					(cur_row == 3'd4 && cur_col == 4'd8 && transparency > 2'd1);
			end
		end

		// Corner rounding and bottom-right drop shadow
		if (key_pixel && !cur_is_return &&
			((video_y == key_top &&
				(horizontal_edge(key_left_abs) || horizontal_edge(key_right_m1))) ||
			 (video_y == key_top + {3'b000, key_height} - 9'd1 && horizontal_edge(key_left_abs))))
			key_pixel = 1'b0;
		if (key_pixel && cur_is_return &&
			((video_y == key_top &&
				(horizontal_edge(key_left_abs) || horizontal_edge(key_right_m1))) ||
			 (video_y == key_top + 9'd13 && horizontal_edge(key_left_abs))))
			key_pixel = 1'b0;
		key_shadow_pixel = key_pixel && horizontal_edge(key_right_m1) &&
			(video_y == key_top + {3'b000, key_height} - 9'd1);

		// Keycap label lookup & font query
		if (key_pixel) begin
			if (!commands_page && cur_sym_pair) begin
				if (video_y < key_top + 9'd6 ||
					((video_y == key_top + 9'd6 || video_y == key_top + 9'd7) &&
					 video_x < key_left_abs + 10'd16)) begin
					glyph_y             = 4'(video_y - key_top);
					requested_character = {1'b0, cur_ch1};
					glyph_inactive      = !shift_latched;
					if (video_x >= key_left_abs + 10'd4 && video_x < key_left_abs + 10'd12 && glyph_y < 4'd8) begin
						glyph_column = 3'(video_x - key_left_abs - 10'd4);
						label_pixel  = 1'b1;
					end
				end else begin
					glyph_y             = 4'(video_y - key_top - 9'd6);
					requested_character = {1'b0, cur_ch0};
					glyph_inactive      = shift_latched;
					if (video_x >= key_left_abs + 10'd18 && video_x < key_left_abs + 10'd26 && glyph_y < 4'd8) begin
						glyph_column = 3'(video_x - key_left_abs - 10'd18);
						label_pixel  = 1'b1;
					end
				end
				if (requested_character != 8'd0) begin
					font_character = requested_character[6:0];
					font_row       = glyph_y[2:0];
					font_lowercase = (requested_character >= 8'h60);
					if (label_pixel)
						glyph_pixel = rendered_font_pixel(font_data, glyph_column, 1'b0);
				end
			end else begin
				glyph_inactive = commands_page && !cur_is_cmd_key;
				text_left      = key_left_abs + {2'b00, (cur_key_width - {2'b00, cur_text_len, 3'b000}) >> 1};
				if (cur_is_return) begin
					if (video_y >= key_top + 9'd3 && video_y < key_top + 9'd11) begin
						glyph_y = 4'(video_y - key_top - 9'd3);
						if (video_x >= text_left && video_x < text_left + 10'd8) begin
							glyph_column = 3'(video_x - text_left);
							label_pixel  = 1'b1;
						end
					end
				end else begin
					v_off = (key_height == 6'd31) ? 9'd11 : 9'd3;
					if (video_y >= key_top + v_off && video_y < key_top + v_off + 9'd8) begin
						glyph_y = 4'(video_y - key_top - v_off);
						if (cur_is_move && video_x >= text_left + 10'd2 && video_x < text_left + 10'd10) begin
							text_slot    = 4'd0;
							glyph_column = 3'(video_x - text_left - 10'd2);
							label_pixel  = 1'b1;
						end else if (cur_is_move && video_x >= text_left + 10'd8 && video_x < text_left + 10'd16) begin
							text_slot    = 4'd1;
							glyph_column = 3'(video_x - text_left - 10'd8);
							label_pixel  = 1'b1;
						end else if (video_x < text_left) begin
							text_slot = 4'd0;
						end else begin
							text_slot = 4'((video_x - text_left + 10'd1) >> 3);
							if (text_slot >= {1'b0, cur_text_len})
								text_slot = {1'b0, cur_text_len} - 4'd1;
						end
						if (!cur_is_move &&
							video_x >= text_left && video_x < text_left + {4'b0000, cur_text_len, 3'b000}) begin
							glyph_column = 3'(video_x - text_left);
							label_pixel  = 1'b1;
						end
					end
				end

				if (cur_text_len != 3'd0 && glyph_y < 4'd8) begin
					case (text_slot[2:0])
						3'd0:    requested_character = (cur_is_letter && !(shift_latched ^ caps_latched))
						                             ? ({1'b0, cur_ch0} + 8'h20) : {1'b0, cur_ch0};
						3'd1:    requested_character = {1'b0, cur_ch1};
						3'd2:    requested_character = {1'b0, cur_ch2};
						3'd3:    requested_character = {1'b0, cur_ch3};
						default: requested_character = {1'b0, cur_ch4};
					endcase
					font_character = requested_character[6:0];
					font_row       = glyph_y[2:0];
					font_lowercase = (requested_character >= 8'h60);
					font_alternate = cur_font_alt;
					if (cur_is_diamond && label_pixel)
						glyph_pixel = rendered_diamond_pixel(glyph_column, glyph_y[2:0]);
					else if (label_pixel)
						glyph_pixel = rendered_font_pixel(font_data, glyph_column, font_alternate);
				end
			end
		end
	end

	if (panel_pixel) begin
		overlay_color = border_pixel ? BORDER_COLOR : PANEL_COLOR;
		if (well_pixel)            overlay_color = separator_pixel ? LINE_COLOR : WELL_COLOR;
		if (badge_pixel)           overlay_color = badge_color;
		if (on_light_pixel)        overlay_color = ON_HOUSING_COLOR;
		if (on_light_border_pixel) overlay_color = ON_BORDER_COLOR;
		if (on_light_lit_pixel)    overlay_color = ON_LIGHT_COLOR;
		if (key_pixel) begin
			if (selected_pixel)     overlay_color = SELECT_COLOR;
			else if (latched_pixel) overlay_color = LATCH_COLOR;
			else                    overlay_color = KEY_COLOR;
		end
		if (key_shadow_pixel) begin
			if (selected_pixel)     overlay_color = SELECT_SHADOW_COLOR;
			else if (latched_pixel) overlay_color = LATCH_SHADOW_COLOR;
			else                    overlay_color = LINE_COLOR;
		end
		if (glyph_pixel)
			overlay_color = glyph_inactive ? INACTIVE_TEXT_COLOR : TEXT_COLOR;
	end
	rgb_out = panel_pixel ? blend_color(rgb_in, overlay_color, transparency) : rgb_in;
end

endmodule
