module virtual_keyboard_controller #(
	parameter integer RESET_CYCLES = 1024,
	parameter integer BUTTON_HOLD_CYCLES = 65536,
	parameter integer CLK_HZ = 14318181,
	parameter integer INITIAL_DELAY_MS = 500,
	parameter integer REPEAT_INTERVAL_1_MS = 160,
	parameter integer REPEAT_INTERVAL_2_MS = 90,
	parameter integer REPEAT_INTERVAL_3_MS = 50,
	parameter integer STAGE2_AFTER_MS = 900,
	parameter integer STAGE3_AFTER_MS = 1600,
	parameter integer SNAP_AFTER_MS = 2200,
	parameter bit SNAP_ENABLED = 1,
	parameter bit WRAP = 0,
	parameter bit DIAGONAL_LOCKED = 1,
	parameter integer ANALOG_DEADZONE = 40
) (
	input  wire        clk,
	input  wire        reset,
	input  wire [10:0] ps2_key,
	input  wire [10:0] joystick,
	input  wire [15:0] joystick_analog,
	input  wire        enabled,
	output reg  [10:0] filtered_ps2_key,
	output reg         active,
	output reg         commands_page,
	output reg  [2:0]  selected_row,
	output reg  [3:0]  selected_col,
	output reg         shift_latched,
	output reg         control_latched,
	output reg         caps_latched,
	output wire        shift_active,
	output wire        control_active,
	output reg         enabled_toggle,
	output reg         open_apple,
	output reg         closed_apple,
	output reg         transparency_cycle,
	output reg         overlay_top,
	output reg         virtual_event,
	output reg         virtual_pressed,
	output reg  [6:0]  virtual_code,
	output reg         command_reset
);

localparam [7:0] SC_F10         = 8'h09;
localparam [7:0] SC_ESC         = 8'h76;
localparam [7:0] SC_ENTER       = 8'h5A;
localparam [7:0] SC_UP          = 8'h75;
localparam [7:0] SC_DOWN        = 8'h72;
localparam [7:0] SC_LEFT        = 8'h6B;
localparam [7:0] SC_RIGHT       = 8'h74;
localparam [7:0] SC_PAGE_UP     = 8'h7D;
localparam [7:0] SC_PAGE_DOWN   = 8'h7A;
localparam [7:0] SC_LEFT_SHIFT  = 8'h12;
localparam [7:0] SC_RIGHT_SHIFT = 8'h59;
localparam [7:0] SC_CTRL        = 8'h14;
localparam [7:0] SC_CAPS        = 8'h58;

localparam [2:0] CMD_NONE = 3'd0;
localparam [2:0] CMD_WARM = 3'd1;
localparam [2:0] CMD_COLD = 3'd2;
localparam [2:0] CMD_TEST = 3'd3;

localparam [2:0] DIR_NONE  = 3'd0;
localparam [2:0] DIR_RIGHT = 3'd1;
localparam [2:0] DIR_LEFT  = 3'd2;
localparam [2:0] DIR_DOWN  = 3'd3;
localparam [2:0] DIR_UP    = 3'd4;

localparam [2:0] SOURCE_NONE   = 3'd0;
localparam [2:0] SOURCE_SELECT = 3'd1;
localparam [2:0] SOURCE_BACK   = 3'd2;
localparam [2:0] SOURCE_ENTER  = 3'd3;
localparam [2:0] SOURCE_SPACE  = 3'd4;

localparam [3:0] ACT_KEY          = 4'd0;
localparam [3:0] ACT_CMD_PAGE     = 4'd1;
localparam [3:0] ACT_OVERLAY_TOP  = 4'd2;
localparam [3:0] ACT_CTRL         = 4'd3;
localparam [3:0] ACT_SHIFT        = 4'd4;
localparam [3:0] ACT_CAPS         = 4'd5;
localparam [3:0] ACT_OPEN_APPLE   = 4'd6;
localparam [3:0] ACT_CLOSED_APPLE = 4'd7;
localparam [3:0] ACT_TRANSPARENCY = 4'd8;

localparam integer RESET_BITS      = $clog2(RESET_CYCLES + 1);
localparam integer HOLD_BITS       = $clog2(BUTTON_HOLD_CYCLES + 1);
localparam integer CYCLES_PER_MS   = CLK_HZ / 1000;
localparam integer MS_DIVIDER_BITS = $clog2(CYCLES_PER_MS + 1);
localparam [MS_DIVIDER_BITS-1:0] MS_DIVIDER_MAX =
	CYCLES_PER_MS[MS_DIVIDER_BITS-1:0] - {{(MS_DIVIDER_BITS-1){1'b0}}, 1'b1};
localparam [RESET_BITS-1:0] RESET_COUNT_VALUE = RESET_CYCLES[RESET_BITS-1:0];
localparam [HOLD_BITS-1:0]  HOLD_COUNT_VALUE  = BUTTON_HOLD_CYCLES[HOLD_BITS-1:0];

// Compact millisecond timer widths (sufficient for all repeat/snap thresholds)
localparam integer HOLD_MS_MAX_VAL = (SNAP_AFTER_MS > STAGE3_AFTER_MS)
                                   ? ((SNAP_AFTER_MS > INITIAL_DELAY_MS) ? SNAP_AFTER_MS : INITIAL_DELAY_MS)
                                   : ((STAGE3_AFTER_MS > INITIAL_DELAY_MS) ? STAGE3_AFTER_MS : INITIAL_DELAY_MS);
localparam integer HOLD_MS_BITS    = $clog2(HOLD_MS_MAX_VAL + 2);
localparam integer STEP_MS_MAX_VAL = (REPEAT_INTERVAL_1_MS > REPEAT_INTERVAL_2_MS)
                                   ? ((REPEAT_INTERVAL_1_MS > REPEAT_INTERVAL_3_MS) ? REPEAT_INTERVAL_1_MS : REPEAT_INTERVAL_3_MS)
                                   : ((REPEAT_INTERVAL_2_MS > REPEAT_INTERVAL_3_MS) ? REPEAT_INTERVAL_2_MS : REPEAT_INTERVAL_3_MS);
localparam integer STEP_MS_BITS    = $clog2(STEP_MS_MAX_VAL + 2);

localparam [HOLD_MS_BITS-1:0] HOLD_MS_SAT    = {HOLD_MS_BITS{1'b1}};
localparam [STEP_MS_BITS-1:0] STEP_MS_SAT    = {STEP_MS_BITS{1'b1}};
localparam [HOLD_MS_BITS-1:0] P_INIT_DELAY   = INITIAL_DELAY_MS[HOLD_MS_BITS-1:0];
localparam [HOLD_MS_BITS-1:0] P_STAGE2_MS    = STAGE2_AFTER_MS[HOLD_MS_BITS-1:0];
localparam [HOLD_MS_BITS-1:0] P_STAGE3_MS    = STAGE3_AFTER_MS[HOLD_MS_BITS-1:0];
localparam [HOLD_MS_BITS-1:0] P_SNAP_MS      = SNAP_AFTER_MS[HOLD_MS_BITS-1:0];
localparam [STEP_MS_BITS-1:0] P_REP1_MS      = REPEAT_INTERVAL_1_MS[STEP_MS_BITS-1:0];
localparam [STEP_MS_BITS-1:0] P_REP2_MS      = REPEAT_INTERVAL_2_MS[STEP_MS_BITS-1:0];
localparam [STEP_MS_BITS-1:0] P_REP3_MS      = REPEAT_INTERVAL_3_MS[STEP_MS_BITS-1:0];

// ---------------------------------------------------------------------------
// 128 x 40 synchronous M10K key-metadata & navigation ROM (1 M10K block)
//   [39]    is_letter
//   [38:32] right_rc  {row[2:0], col[3:0]} (non-wrapping)
//   [31:25] down_rc   {row[2:0], col[3:0]} (non-wrapping)
//   [24:18] up_rc     {row[2:0], col[3:0]} (non-wrapping)
//   [17:14] action    ACT_*
//   [13:7]  shifted_code
//   [6:0]   normal_code
// ---------------------------------------------------------------------------
(* ramstyle = "M10K" *) reg [39:0] key_rom [0:127];

initial begin : rom_init
	integer ri, ci;
	reg [7:0] init_norm;
	/* verilator lint_off UNUSEDSIGNAL */
	reg [7:0] init_shft;
	/* verilator lint_on UNUSEDSIGNAL */
	reg [3:0] init_act;
	reg [6:0] init_up, init_dn, init_rt;
	reg [3:0] init_last, init_prev_last, init_next_last;
	reg       init_let;

	for (ri = 0; ri < 128; ri = ri + 1)
		key_rom[ri] = 40'd0;

	for (ri = 0; ri < 5; ri = ri + 1) begin
		case (ri)
			0: init_last = 4'd14;
			1: init_last = 4'd13;
			2: init_last = 4'd13;
			3: init_last = 4'd12;
			default: init_last = 4'd8;
		endcase
		case (ri - 1)
			0: init_prev_last = 4'd14;
			1: init_prev_last = 4'd13;
			2: init_prev_last = 4'd13;
			3: init_prev_last = 4'd12;
			default: init_prev_last = 4'd8;
		endcase
		case (ri + 1)
			0: init_next_last = 4'd14;
			1: init_next_last = 4'd13;
			2: init_next_last = 4'd13;
			3: init_next_last = 4'd12;
			default: init_next_last = 4'd8;
		endcase

		for (ci = 0; ci < 16; ci = ci + 1) begin
			init_norm = 8'd0;
			case (ri)
				0: case (ci)
					0:  init_norm = 8'h1B;
					1:  init_norm = "1"; 2:  init_norm = "2";
					3:  init_norm = "3"; 4:  init_norm = "4";
					5:  init_norm = "5"; 6:  init_norm = "6";
					7:  init_norm = "7"; 8:  init_norm = "8";
					9:  init_norm = "9"; 10: init_norm = "0";
					11: init_norm = "-"; 12: init_norm = "=";
					13: init_norm = 8'h7F;
					default: init_norm = 8'd0;
				endcase
				1: case (ci)
					0:  init_norm = 8'h09;
					1:  init_norm = "Q"; 2:  init_norm = "W";
					3:  init_norm = "E"; 4:  init_norm = "R";
					5:  init_norm = "T"; 6:  init_norm = "Y";
					7:  init_norm = "U"; 8:  init_norm = "I";
					9:  init_norm = "O"; 10: init_norm = "P";
					11: init_norm = "["; 12: init_norm = "]";
					13: init_norm = 8'h0D;
					default: init_norm = 8'd0;
				endcase
				2: case (ci)
					1:  init_norm = "A"; 2:  init_norm = "S";
					3:  init_norm = "D"; 4:  init_norm = "F";
					5:  init_norm = "G"; 6:  init_norm = "H";
					7:  init_norm = "J"; 8:  init_norm = "K";
					9:  init_norm = "L"; 10: init_norm = ";";
					11: init_norm = "'"; 12: init_norm = 8'h60;
					default: init_norm = 8'd0;
				endcase
				3: case (ci)
					1:  init_norm = 8'h5C;
					2:  init_norm = "Z"; 3:  init_norm = "X";
					4:  init_norm = "C"; 5:  init_norm = "V";
					6:  init_norm = "B"; 7:  init_norm = "N";
					8:  init_norm = "M"; 9:  init_norm = ",";
					10: init_norm = "."; 11: init_norm = "/";
					default: init_norm = 8'd0;
				endcase
				4: case (ci)
					2: init_norm = 8'h20;
					4: init_norm = 8'h08;
					5: init_norm = 8'h15;
					6: init_norm = 8'h0A;
					7: init_norm = 8'h0B;
					default: init_norm = 8'd0;
				endcase
				default: init_norm = 8'd0;
			endcase

			init_shft = init_norm;
			if (ri == 0) begin
				case (ci)
					1:  init_shft = "!"; 2:  init_shft = "@";
					3:  init_shft = "#"; 4:  init_shft = "$";
					5:  init_shft = "%"; 6:  init_shft = "^";
					7:  init_shft = "&"; 8:  init_shft = "*";
					9:  init_shft = "("; 10: init_shft = ")";
					11: init_shft = "_"; 12: init_shft = "+";
					default: init_shft = init_norm;
				endcase
			end else if (ri == 1) begin
				if (ci == 11)      init_shft = "{";
				else if (ci == 12) init_shft = "}";
			end else if (ri == 2) begin
				if (ci == 10)      init_shft = ":";
				else if (ci == 11) init_shft = 8'h22;
				else if (ci == 12) init_shft = "~";
			end else if (ri == 3) begin
				if (ci == 1)       init_shft = "|";
				else if (ci == 9)  init_shft = "<";
				else if (ci == 10) init_shft = ">";
				else if (ci == 11) init_shft = "?";
			end

			init_let = (init_norm >= "A" && init_norm <= "Z");

			if (ri == 0 && ci == 14)                     init_act = ACT_CMD_PAGE;
			else if (ri == 2 && ci == 13)                init_act = ACT_OVERLAY_TOP;
			else if (ri == 2 && ci == 0)                 init_act = ACT_CTRL;
			else if (ri == 3 && (ci == 0 || ci == 12))   init_act = ACT_SHIFT;
			else if (ri == 4 && ci == 0)                 init_act = ACT_CAPS;
			else if (ri == 4 && ci == 1)                 init_act = ACT_OPEN_APPLE;
			else if (ri == 4 && ci == 3)                 init_act = ACT_CLOSED_APPLE;
			else if (ri == 4 && ci == 8)                 init_act = ACT_TRANSPARENCY;
			else                                         init_act = ACT_KEY;

			// Non-wrapping RIGHT target
			if (ri == 1 && ci == 13)                     init_rt = {3'd2, 4'd13};
			else if (ri == 3 && ci == 12)                init_rt = {3'd4, 4'd8};
			else if (ri == 2 && ci == 12)                init_rt = {3'd1, 4'd13};
			else if (ci[3:0] < init_last)                init_rt = {ri[2:0], ci[3:0] + 4'd1};
			else                                         init_rt = {ri[2:0], ci[3:0]};

			// Non-wrapping UP target
			if (ri == 2 && ci == 13)                     init_up = {3'd0, 4'd14};
			else if (ri == 4 && ci == 8)                 init_up = {3'd2, 4'd13};
			else if (ri == 4 && ci == 2)                 init_up = {3'd3, 4'd6};
			else if (ri == 4 && ci == 1)                 init_up = {3'd3, 4'd2};
			else if (ri == 4 && ci == 3)                 init_up = {3'd3, 4'd8};
			else if (ri == 4 && ci == 4)                 init_up = {3'd3, 4'd9};
			else if (ri == 4 && ci == 5)                 init_up = {3'd3, 4'd10};
			else if (ri == 4 && ci == 6)                 init_up = {3'd3, 4'd11};
			else if (ri == 4 && ci == 7)                 init_up = {3'd3, 4'd12};
			else if (ri != 0)                            init_up = {ri[2:0] - 3'd1,
				(ci[3:0] > init_prev_last) ? init_prev_last : ci[3:0]};
			else                                         init_up = {ri[2:0], ci[3:0]};

			// Non-wrapping DOWN target
			if (ri == 1 && ci == 13)                     init_dn = {3'd3, 4'd12};
			else if (ri == 3 && ci == 12)                init_dn = {3'd4, 4'd7};
			else if (ri == 3 && ci >= 3 && ci <= 7)      init_dn = {3'd4, 4'd2};
			else if (ri == 0 && ci == 14)                init_dn = {3'd2, 4'd13};
			else if (ri == 2 && ci == 13)                init_dn = {3'd4, 4'd8};
			else if (ri != 4)                            init_dn = {ri[2:0] + 3'd1,
				(ci[3:0] > init_next_last) ? init_next_last : ci[3:0]};
			else                                         init_dn = {ri[2:0], ci[3:0]};

			key_rom[{ri[2:0], ci[3:0]}] = {
				init_let, init_rt, init_dn, init_up, init_act, init_shft[6:0], init_norm[6:0]
			};
		end
	end
end

reg raw_toggle;
reg virtual_key_down;
reg [RESET_BITS-1:0] reset_counter;
reg [HOLD_BITS-1:0] hold_counter;
reg [2:0] command;
reg [6:0] joystick_buttons_d;
reg [2:0] virtual_key_source;
reg enabled_d;
reg [2:0] saved_row;
reg [3:0] saved_col;
reg physical_left_shift;
reg physical_right_shift;
reg physical_control;
reg [MS_DIVIDER_BITS-1:0] ms_divider;
reg [2:0] direction;
reg first_step_done;
reg repeat_active;
reg [HOLD_MS_BITS-1:0] hold_elapsed_ms;
reg [STEP_MS_BITS-1:0] step_elapsed_ms;
reg [1:0] repeat_stage;
reg snapped;
reg back_repeat_active;
reg [HOLD_MS_BITS-1:0] back_hold_elapsed_ms;
reg [STEP_MS_BITS-1:0] back_step_elapsed_ms;
reg [1:0] back_repeat_stage;

initial begin
	filtered_ps2_key     = 11'd0;
	active               = 1'b0;
	commands_page        = 1'b0;
	selected_row         = 3'd1;
	selected_col         = 4'd1;
	shift_latched        = 1'b0;
	control_latched      = 1'b0;
	caps_latched         = 1'b1;
	enabled_toggle       = 1'b0;
	open_apple           = 1'b0;
	closed_apple         = 1'b0;
	transparency_cycle   = 1'b0;
	overlay_top          = 1'b0;
	virtual_event        = 1'b0;
	virtual_pressed      = 1'b0;
	virtual_code         = 7'd0;
	command_reset        = 1'b0;
	raw_toggle           = 1'b0;
	virtual_key_down     = 1'b0;
	reset_counter        = 0;
	hold_counter         = 0;
	command              = CMD_NONE;
	joystick_buttons_d   = 7'd0;
	virtual_key_source   = SOURCE_NONE;
	enabled_d            = 1'b0;
	saved_row            = 3'd1;
	saved_col            = 4'd1;
	physical_left_shift  = 1'b0;
	physical_right_shift = 1'b0;
	physical_control     = 1'b0;
	ms_divider           = 0;
	direction            = DIR_NONE;
	first_step_done      = 1'b0;
	repeat_active        = 1'b0;
	hold_elapsed_ms      = 0;
	step_elapsed_ms      = 0;
	repeat_stage         = 2'd0;
	snapped              = 1'b0;
	back_repeat_active   = 1'b0;
	back_hold_elapsed_ms = 0;
	back_step_elapsed_ms = 0;
	back_repeat_stage    = 2'd0;
end

wire new_event              = ps2_key[10] != raw_toggle;
wire joystick_fire_pressed  = joystick[4] && !joystick_buttons_d[0];
wire joystick_fire_released = !joystick[4] && joystick_buttons_d[0];
wire visibility_pressed     = joystick[6] && !joystick_buttons_d[2];
wire transparency_pressed   = joystick[7] && !joystick_buttons_d[3];
wire move_pressed           = joystick[8] && !joystick_buttons_d[4];
wire enter_pressed          = joystick[9] && !joystick_buttons_d[5];
wire enter_released         = !joystick[9] && joystick_buttons_d[5];
wire space_pressed          = joystick[10] && !joystick_buttons_d[6];
wire space_released         = !joystick[10] && joystick_buttons_d[6];
wire key_down               = ps2_key[9];
wire extended               = ps2_key[8];
wire [7:0] scan_code        = ps2_key[7:0];
wire millisecond_tick       = (ms_divider == MS_DIVIDER_MAX);

function automatic [2:0] requested_direction(input [3:0] dirs);
	begin
		if      (dirs[0]) requested_direction = DIR_RIGHT;
		else if (dirs[1]) requested_direction = DIR_LEFT;
		else if (dirs[2]) requested_direction = DIR_DOWN;
		else if (dirs[3]) requested_direction = DIR_UP;
		else              requested_direction = DIR_NONE;
	end
endfunction

function automatic direction_held(input [2:0] held_dir, input [3:0] dirs);
	begin
		case (held_dir)
			DIR_RIGHT: direction_held = dirs[0];
			DIR_LEFT:  direction_held = dirs[1];
			DIR_DOWN:  direction_held = dirs[2];
			DIR_UP:    direction_held = dirs[3];
			default:   direction_held = 1'b0;
		endcase
	end
endfunction

wire signed [7:0] osk_dz = $signed(ANALOG_DEADZONE[7:0]);
wire signed [7:0] osk_x  = $signed(joystick_analog[7:0]);
wire signed [7:0] osk_y  = $signed(joystick_analog[15:8]);
wire [3:0] dpad_dir      = joystick[3:0];
wire [3:0] analog_dir    = {
	(osk_y >  osk_dz),
	(osk_y < -osk_dz),
	(osk_x < -osk_dz),
	(osk_x >  osk_dz)
};
wire [3:0] directions          = |dpad_dir ? dpad_dir : analog_dir;
wire [2:0] next_direction      = requested_direction(directions);
wire       locked_direction_held = direction_held(direction, directions);
wire       direction_press     = active && next_direction != DIR_NONE &&
	(direction == DIR_NONE || !locked_direction_held ||
	 (!DIAGONAL_LOCKED && next_direction != direction));

wire [HOLD_MS_BITS-1:0] next_hold_elapsed_ms =
	(hold_elapsed_ms == HOLD_MS_SAT) ? HOLD_MS_SAT : (hold_elapsed_ms + 1'd1);
wire [STEP_MS_BITS-1:0] next_step_elapsed_ms =
	(step_elapsed_ms == STEP_MS_SAT) ? STEP_MS_SAT : (step_elapsed_ms + 1'd1);
wire [1:0] effective_repeat_stage =
	(next_hold_elapsed_ms >= P_STAGE3_MS) ? 2'd3 :
	(next_hold_elapsed_ms >= P_STAGE2_MS) ? 2'd2 : repeat_stage;
wire [STEP_MS_BITS-1:0] navigation_interval_ms =
	(effective_repeat_stage == 2'd3) ? P_REP3_MS :
	(effective_repeat_stage == 2'd2) ? P_REP2_MS : P_REP1_MS;
wire navigation_snap_due = millisecond_tick && locked_direction_held && SNAP_ENABLED &&
	!snapped && (next_hold_elapsed_ms >= P_SNAP_MS);
wire navigation_first_repeat_due = millisecond_tick && locked_direction_held &&
	first_step_done && !repeat_active && (next_hold_elapsed_ms >= P_INIT_DELAY);
wire navigation_repeat_due = millisecond_tick && locked_direction_held && repeat_active &&
	first_step_done && !snapped && (next_step_elapsed_ms >= navigation_interval_ms);
wire navigation_step = direction_press || navigation_snap_due ||
	navigation_first_repeat_due || navigation_repeat_due;
wire [2:0] navigation_direction = direction_press ? next_direction : direction;
wire navigation_right = navigation_step && (navigation_direction == DIR_RIGHT);
wire navigation_left  = navigation_step && (navigation_direction == DIR_LEFT);
wire navigation_down  = navigation_step && (navigation_direction == DIR_DOWN);
wire navigation_up    = navigation_step && (navigation_direction == DIR_UP);

wire [HOLD_MS_BITS-1:0] next_back_hold_elapsed_ms =
	(back_hold_elapsed_ms == HOLD_MS_SAT) ? HOLD_MS_SAT : (back_hold_elapsed_ms + 1'd1);
wire [STEP_MS_BITS-1:0] next_back_step_elapsed_ms =
	(back_step_elapsed_ms == STEP_MS_SAT) ? STEP_MS_SAT : (back_step_elapsed_ms + 1'd1);
wire [1:0] effective_back_repeat_stage =
	(next_back_hold_elapsed_ms >= P_STAGE3_MS) ? 2'd3 :
	(next_back_hold_elapsed_ms >= P_STAGE2_MS) ? 2'd2 : back_repeat_stage;
wire [STEP_MS_BITS-1:0] back_interval_ms =
	(effective_back_repeat_stage == 2'd3) ? P_REP3_MS :
	(effective_back_repeat_stage == 2'd2) ? P_REP2_MS : P_REP1_MS;
wire back_pressed          = active && joystick[5] && !joystick_buttons_d[1];
wire back_released         = !joystick[5] && joystick_buttons_d[1];
wire back_first_repeat_due = millisecond_tick && joystick[5] && !back_repeat_active &&
	(next_back_hold_elapsed_ms >= P_INIT_DELAY);
wire back_repeat_due       = millisecond_tick && joystick[5] && back_repeat_active &&
	(next_back_step_elapsed_ms >= back_interval_ms);
wire back_step             = back_pressed || back_first_repeat_due || back_repeat_due;

assign shift_active   = shift_latched | physical_left_shift | physical_right_shift;
assign control_active = control_latched | physical_control;

function automatic [3:0] row_last_col(input [2:0] row);
	case (row)
		3'd0:    row_last_col = 4'd14;
		3'd1:    row_last_col = 4'd13;
		3'd2:    row_last_col = 4'd13;
		3'd3:    row_last_col = 4'd12;
		default: row_last_col = 4'd8;
	endcase
endfunction

function automatic [3:0] row_snap_down_col(input [2:0] row, input [3:0] col);
	begin
		if (row == 3'd4)                                          row_snap_down_col = col;
		else if ((row == 3'd0 && col == 4'd14) ||
		         (row == 3'd2 && col == 4'd13))                   row_snap_down_col = 4'd8;
		else if (col <= 4'd2)                                     row_snap_down_col = col;
		else if (col <= 4'd7)                                     row_snap_down_col = 4'd2;
		else if (col <= 4'd11)                                    row_snap_down_col = 4'd8;
		else                                                      row_snap_down_col = 4'd7;
	end
endfunction

function automatic [3:0] row_snap_up_col(input [2:0] row, input [3:0] col);
	begin
		if (row == 3'd2 && col == 4'd13) row_snap_up_col = 4'd14;
		else if (row == 3'd4) begin
			case (col)
				4'd1:    row_snap_up_col = 4'd2;
				4'd2:    row_snap_up_col = 4'd6;
				4'd3:    row_snap_up_col = 4'd8;
				4'd4:    row_snap_up_col = 4'd9;
				4'd5:    row_snap_up_col = 4'd10;
				4'd6:    row_snap_up_col = 4'd11;
				4'd7:    row_snap_up_col = 4'd12;
				4'd8:    row_snap_up_col = 4'd14;
				default: row_snap_up_col = 4'd0;
			endcase
		end else row_snap_up_col = col;
	end
endfunction

// Reset-free synchronous M10K ROM read: tracks next cursor position so rom_q
// always matches {selected_row, selected_col} on every cycle with 0 stall.
reg  [39:0] rom_q;
reg  [6:0]  next_rc;
always @(posedge clk) begin
	rom_q <= key_rom[next_rc];
end

wire [6:0] rom_norm_code = rom_q[6:0];
wire [6:0] rom_shft_code = rom_q[13:7];
wire [3:0] rom_action    = rom_q[17:14];
wire [6:0] rom_up_rc     = rom_q[24:18];
wire [6:0] rom_down_rc   = rom_q[31:25];
wire [6:0] rom_right_rc  = rom_q[38:32];
wire       rom_is_letter = rom_q[39];

wire [6:0] cur_rc        = {selected_row, selected_col};
wire       can_move_rt   = (rom_right_rc != cur_rc);
wire       can_move_up   = (rom_up_rc != cur_rc);
wire       can_move_dn   = (rom_down_rc != cur_rc);

// Resolved keycode for the currently selected key from rom_q
reg [6:0] active_key_code;
always @(*) begin
	active_key_code = rom_norm_code;
	if (rom_is_letter) begin
		if (!(shift_active ^ caps_latched))
			active_key_code = rom_norm_code + 7'h20;
	end else if (shift_active) begin
		active_key_code = rom_shft_code;
	end
	if (control_active && active_key_code >= 7'h40)
		active_key_code = active_key_code & 7'h1F;
end

// Unified single-site action decoder (eliminates duplicated task cones)
reg        act_close;
reg        act_open;
reg        act_activate;
reg        act_start_cmd;
reg        act_cmd_back;
reg        act_press_en;
reg  [6:0] act_press_code;
reg  [2:0] act_press_src;
reg        act_release;
reg        act_en_toggle;
reg        act_trans_cycle;
reg        act_top_toggle;
reg        act_top_set;
reg        act_top_val;
reg        act_ps2_fwd;

always @(*) begin
	next_rc         = cur_rc;
	act_close       = 1'b0;
	act_open        = 1'b0;
	act_activate    = 1'b0;
	act_start_cmd   = 1'b0;
	act_cmd_back    = 1'b0;
	act_press_en    = 1'b0;
	act_press_code  = 7'd0;
	act_press_src   = SOURCE_NONE;
	act_release     = 1'b0;
	act_en_toggle   = 1'b0;
	act_trans_cycle = 1'b0;
	act_top_toggle  = 1'b0;
	act_top_set     = 1'b0;
	act_top_val     = 1'b0;
	act_ps2_fwd     = 1'b0;

	if (reset) begin
		next_rc = {3'd1, 4'd1};
	end else if (command != CMD_NONE) begin
		if (reset_counter == 0 && hold_counter == 0) begin
			act_close     = 1'b1;
			act_en_toggle = enabled;
		end
	end else if (!enabled && active) begin
		act_close = 1'b1;
	end else if (enabled && !enabled_d) begin
		act_open = 1'b1;
		next_rc  = {saved_row, saved_col};
	end else if (visibility_pressed) begin
		act_en_toggle = 1'b1;
	end else if (active && transparency_pressed) begin
		act_trans_cycle = 1'b1;
	end else if (active && move_pressed) begin
		act_top_toggle = 1'b1;
	end else if (enter_pressed && !virtual_key_down) begin
		act_press_en   = 1'b1;
		act_press_code = 7'h0D;
		act_press_src  = SOURCE_ENTER;
	end else if (enter_released && virtual_key_source == SOURCE_ENTER) begin
		act_release = 1'b1;
	end else if (space_pressed && !virtual_key_down) begin
		act_press_en   = 1'b1;
		act_press_code = 7'h20;
		act_press_src  = SOURCE_SPACE;
	end else if (space_released && virtual_key_source == SOURCE_SPACE) begin
		act_release = 1'b1;
	end else if (active && back_step &&
		(!virtual_key_down || virtual_key_source == SOURCE_BACK)) begin
		act_press_en   = 1'b1;
		act_press_code = 7'h08;
		act_press_src  = SOURCE_BACK;
	end else if (active && back_released && virtual_key_source == SOURCE_BACK) begin
		act_release = 1'b1;
	end else if (active && commands_page && navigation_snap_due && navigation_left) begin
		next_rc = {selected_row, 4'd0};
	end else if (active && commands_page && navigation_snap_due && navigation_right) begin
		next_rc = {selected_row, 4'd3};
	end else if (active && !commands_page && navigation_snap_due && navigation_left) begin
		next_rc = {selected_row, 4'd0};
	end else if (active && !commands_page && navigation_snap_due && navigation_right) begin
		next_rc = {selected_row, row_last_col(selected_row)};
	end else if (active && !commands_page && navigation_snap_due && navigation_up) begin
		next_rc = {3'd0, row_snap_up_col(selected_row, selected_col)};
	end else if (active && !commands_page && navigation_snap_due && navigation_down) begin
		next_rc = {3'd4, row_snap_down_col(selected_row, selected_col)};
	end else if (active && commands_page && navigation_left && selected_col != 4'd0) begin
		next_rc = {selected_row, selected_col - 4'd1};
	end else if (active && commands_page && navigation_right && selected_col != 4'd3) begin
		next_rc = {selected_row, selected_col + 4'd1};
	end else if (active && !commands_page && navigation_left && selected_col != 4'd0) begin
		next_rc = {selected_row, selected_col - 4'd1};
	end else if (active && !commands_page && navigation_right && can_move_rt) begin
		next_rc = rom_right_rc;
	end else if (active && !commands_page && navigation_right && WRAP) begin
		next_rc = {selected_row, 4'd0};
	end else if (active && !commands_page && navigation_up && can_move_up) begin
		next_rc = rom_up_rc;
	end else if (active && !commands_page && navigation_up && WRAP) begin
		next_rc = {3'd4, row_snap_down_col(selected_row, selected_col)};
	end else if (active && !commands_page && navigation_down && can_move_dn) begin
		next_rc = rom_down_rc;
	end else if (active && !commands_page && navigation_down && WRAP) begin
		next_rc = {3'd0, (selected_col > 4'd14) ? 4'd14 : selected_col};
	end else if (active && joystick_fire_pressed && !virtual_key_down) begin
		if (commands_page) begin
			if (selected_col == 4'd0) begin
				act_cmd_back = 1'b1;
				next_rc      = {3'd0, 4'd14};
			end else begin
				act_start_cmd = 1'b1;
			end
		end else begin
			act_activate = 1'b1;
			if (rom_action == ACT_CMD_PAGE)
				next_rc = {selected_row, 4'd0};
		end
	end else if (active && joystick_fire_released && virtual_key_source == SOURCE_SELECT) begin
		act_release = 1'b1;
	end else if (new_event) begin
		if (!active) begin
			if (key_down && !extended && scan_code == SC_F10)
				act_en_toggle = 1'b1;
			else
				act_ps2_fwd = 1'b1;
		end else if (key_down && !extended && (scan_code == SC_F10 || scan_code == SC_ESC)) begin
			act_en_toggle = 1'b1;
		end else if (key_down && extended && scan_code == SC_PAGE_UP) begin
			act_top_set = 1'b1;
			act_top_val = 1'b1;
		end else if (key_down && extended && scan_code == SC_PAGE_DOWN) begin
			act_top_set = 1'b1;
			act_top_val = 1'b0;
		end else if (commands_page) begin
			if (key_down && extended && scan_code == SC_LEFT && selected_col != 4'd0)
				next_rc = {selected_row, selected_col - 4'd1};
			else if (key_down && extended && scan_code == SC_RIGHT && selected_col != 4'd3)
				next_rc = {selected_row, selected_col + 4'd1};
			else if (key_down && !extended && scan_code == SC_ENTER) begin
				if (selected_col == 4'd0) begin
					act_cmd_back = 1'b1;
					next_rc      = {3'd0, 4'd14};
				end else begin
					act_start_cmd = 1'b1;
				end
			end
		end else begin
			if (key_down && extended && scan_code == SC_LEFT && selected_col != 4'd0)
				next_rc = {selected_row, selected_col - 4'd1};
			else if (key_down && extended && scan_code == SC_RIGHT && can_move_rt)
				next_rc = rom_right_rc;
			else if (key_down && extended && scan_code == SC_UP && can_move_up)
				next_rc = rom_up_rc;
			else if (key_down && extended && scan_code == SC_DOWN && can_move_dn)
				next_rc = rom_down_rc;
			else if (key_down && !extended && scan_code == SC_ENTER) begin
				act_activate = 1'b1;
				if (rom_action == ACT_CMD_PAGE)
					next_rc = {selected_row, 4'd0};
			end else if (!key_down && !extended && scan_code == SC_ENTER) begin
				act_release = 1'b1;
			end
		end
	end
end

wire do_release = act_release ||
	(act_close && (virtual_key_source == SOURCE_SELECT || virtual_key_source == SOURCE_BACK));
wire do_press   = act_press_en ||
	(act_activate && (rom_action == ACT_KEY) && (active_key_code != 7'd0));
wire [6:0] final_press_code = act_press_en ? act_press_code : active_key_code;
wire [2:0] final_press_src  = act_press_en ? act_press_src  : SOURCE_SELECT;

always @(posedge clk) begin
	command_reset      <= 1'b0;
	transparency_cycle <= 1'b0;
	enabled_toggle     <= 1'b0;

	if (reset) begin
		raw_toggle           <= ps2_key[10];
		filtered_ps2_key     <= 11'd0;
		active               <= 1'b0;
		commands_page        <= 1'b0;
		selected_row         <= 3'd1;
		selected_col         <= 4'd1;
		saved_row            <= 3'd1;
		saved_col            <= 4'd1;
		shift_latched        <= 1'b0;
		control_latched      <= 1'b0;
		caps_latched         <= 1'b1;
		open_apple           <= 1'b0;
		closed_apple         <= 1'b0;
		overlay_top          <= 1'b0;
		virtual_event        <= 1'b0;
		virtual_pressed      <= 1'b0;
		virtual_code         <= 7'd0;
		virtual_key_down     <= 1'b0;
		virtual_key_source   <= SOURCE_NONE;
		reset_counter        <= 0;
		hold_counter         <= 0;
		command              <= CMD_NONE;
		joystick_buttons_d   <= joystick[10:4];
		enabled_d            <= 1'b0;
		physical_left_shift  <= 1'b0;
		physical_right_shift <= 1'b0;
		physical_control     <= 1'b0;
		ms_divider           <= 0;
		direction            <= DIR_NONE;
		first_step_done      <= 1'b0;
		repeat_active        <= 1'b0;
		hold_elapsed_ms      <= 0;
		step_elapsed_ms      <= 0;
		repeat_stage         <= 2'd0;
		snapped              <= 1'b0;
		back_repeat_active   <= 1'b0;
		back_hold_elapsed_ms <= 0;
		back_step_elapsed_ms <= 0;
		back_repeat_stage    <= 2'd0;
	end else begin
		joystick_buttons_d <= joystick[10:4];
		enabled_d          <= enabled;
		if (millisecond_tick) ms_divider <= 0;
		else                  ms_divider <= ms_divider + 1'd1;

		// Navigation repeat/snap timers
		if (direction_press) begin
			direction       <= next_direction;
			first_step_done <= 1'b1;
			repeat_active   <= 1'b0;
			hold_elapsed_ms <= 0;
			step_elapsed_ms <= 0;
			repeat_stage    <= 2'd0;
			snapped         <= 1'b0;
		end else if (!active || !locked_direction_held) begin
			direction       <= DIR_NONE;
			first_step_done <= 1'b0;
			repeat_active   <= 1'b0;
			hold_elapsed_ms <= 0;
			step_elapsed_ms <= 0;
			repeat_stage    <= 2'd0;
			snapped         <= 1'b0;
		end else if (millisecond_tick) begin
			hold_elapsed_ms <= next_hold_elapsed_ms;
			if (next_hold_elapsed_ms >= P_STAGE3_MS)      repeat_stage <= 2'd3;
			else if (next_hold_elapsed_ms >= P_STAGE2_MS) repeat_stage <= 2'd2;
			else if (repeat_active)                       repeat_stage <= 2'd1;
			if (navigation_snap_due) snapped <= 1'b1;
			if (navigation_first_repeat_due) begin
				repeat_active <= 1'b1;
				repeat_stage  <= 2'd1;
			end
			if (navigation_snap_due || navigation_first_repeat_due || navigation_repeat_due)
				step_elapsed_ms <= 0;
			else if (repeat_active)
				step_elapsed_ms <= next_step_elapsed_ms;
		end

		// Backspace button repeat timer
		if (!active || !joystick[5] || back_pressed) begin
			back_repeat_active   <= 1'b0;
			back_hold_elapsed_ms <= 0;
			back_step_elapsed_ms <= 0;
			back_repeat_stage    <= 2'd0;
		end else if (millisecond_tick) begin
			back_hold_elapsed_ms <= next_back_hold_elapsed_ms;
			if (next_back_hold_elapsed_ms >= P_STAGE3_MS)      back_repeat_stage <= 2'd3;
			else if (next_back_hold_elapsed_ms >= P_STAGE2_MS) back_repeat_stage <= 2'd2;
			else if (back_repeat_active)                       back_repeat_stage <= 2'd1;
			if (back_first_repeat_due) begin
				back_repeat_active <= 1'b1;
				back_repeat_stage  <= 2'd1;
			end
			if (back_first_repeat_due || back_repeat_due)
				back_step_elapsed_ms <= 0;
			else if (back_repeat_active)
				back_step_elapsed_ms <= next_back_step_elapsed_ms;
		end

		// Track physical keyboard modifiers
		if (new_event) begin
			raw_toggle <= ps2_key[10];
			if (!extended && scan_code == SC_LEFT_SHIFT)
				physical_left_shift <= key_down;
			else if (!extended && scan_code == SC_RIGHT_SHIFT)
				physical_right_shift <= key_down;
			else if (scan_code == SC_CTRL)
				physical_control <= key_down;
			else if (!key_down && !extended && scan_code == SC_CAPS)
				caps_latched <= ~caps_latched;
		end

		// Command reset/hold sequencer
		if (command != CMD_NONE) begin
			if (reset_counter != 0) begin
				command_reset <= 1'b1;
				reset_counter <= reset_counter - 1'd1;
			end else if (hold_counter != 0) begin
				hold_counter <= hold_counter - 1'd1;
			end else begin
				command <= CMD_NONE;
			end
		end

		// Apply unified cursor & action updates
		selected_row <= next_rc[6:4];
		selected_col <= next_rc[3:0];

		if (act_en_toggle)   enabled_toggle     <= 1'b1;
		if (act_trans_cycle) transparency_cycle <= 1'b1;
		if (act_top_toggle)  overlay_top        <= ~overlay_top;
		if (act_top_set)     overlay_top        <= act_top_val;

		if (act_ps2_fwd) begin
			filtered_ps2_key[10]  <= ~filtered_ps2_key[10];
			filtered_ps2_key[9:0] <= ps2_key[9:0];
		end

		if (act_close) begin
			if (!commands_page) begin
				saved_row <= selected_row;
				saved_col <= selected_col;
			end
			active          <= 1'b0;
			commands_page   <= 1'b0;
			shift_latched   <= 1'b0;
			control_latched <= 1'b0;
			open_apple      <= 1'b0;
			closed_apple    <= 1'b0;
		end

		if (act_open) begin
			active          <= 1'b1;
			commands_page   <= 1'b0;
			shift_latched   <= 1'b0;
			control_latched <= 1'b0;
			open_apple      <= 1'b0;
			closed_apple    <= 1'b0;
		end

		if (act_cmd_back)
			commands_page <= 1'b0;

		if (act_start_cmd) begin
			command         <= selected_col[2:0];
			reset_counter   <= RESET_COUNT_VALUE;
			hold_counter    <= HOLD_COUNT_VALUE;
			control_latched <= (selected_col[2:0] != CMD_WARM);
			open_apple      <= (selected_col[2:0] == CMD_COLD);
			closed_apple    <= (selected_col[2:0] == CMD_TEST);
		end

		if (act_activate) begin
			case (rom_action)
				ACT_CMD_PAGE:     commands_page      <= 1'b1;
				ACT_OVERLAY_TOP:  overlay_top        <= ~overlay_top;
				ACT_CTRL:         control_latched    <= ~control_latched;
				ACT_SHIFT:        shift_latched      <= ~shift_latched;
				ACT_CAPS:         caps_latched       <= ~caps_latched;
				ACT_OPEN_APPLE:   open_apple         <= ~open_apple;
				ACT_CLOSED_APPLE: closed_apple       <= ~closed_apple;
				ACT_TRANSPARENCY: transparency_cycle <= 1'b1;
				default: begin end
			endcase
		end

		if (do_release && virtual_key_down) begin
			virtual_pressed    <= 1'b0;
			virtual_event      <= ~virtual_event;
			virtual_key_down   <= 1'b0;
			virtual_key_source <= SOURCE_NONE;
		end else if (do_press) begin
			virtual_code       <= final_press_code;
			virtual_pressed    <= 1'b1;
			virtual_event      <= ~virtual_event;
			virtual_key_down   <= 1'b1;
			virtual_key_source <= final_press_src;
		end
	end
end

endmodule
