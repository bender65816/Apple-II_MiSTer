//=============================================================================
// joy_to_key_ext.sv - Joystick-to-keystroke mapper with OSD presets & custom
// .a2k profile stored in a single synchronous M10K table.
//=============================================================================

module joy_to_key_ext (
    input  wire        clk,
    input  wire        reset,             // machine reset, not power-up
    input  wire        enable,            // master on/off switch
    input  wire [2:0]  dpad_sel,          // preset for direction bytes 0..3
    input  wire [2:0]  fire_sel,          // preset for button bytes 4..15
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [15:0] joy,               // live joystick bus (bits 0..5, 8..11)
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire        shift,             // Select held
    input  wire        ioctl_download,
    input  wire        ioctl_wr,
    input  wire [24:0] ioctl_addr,
    input  wire [7:0]  ioctl_data,
    input  wire [7:0]  ioctl_index,
    output reg         joy_key_press,
    output reg  [6:0]  joy_key_code
);

    localparam [7:0] JOYMAP_INDEX = 8'h03;

    // 128 x 7 synchronous M10K: 8 slots of 16 bytes.
    //   Slots 0..4: built-in presets (bytes 0..3 = dpad, bytes 4..15 = fire)
    //   Slot 5:     unused
    //   Slots 6..7: ping-pong custom .a2k profile banks (staging vs published)
    (* ramstyle = "M10K" *) reg [6:0] keymap [0:127];
    integer init_i;
    initial begin
        for (init_i = 0; init_i < 128; init_i = init_i + 1)
            keymap[init_i] = 7'h00;

        // Slot 0: dpad Cursor, fire None
        keymap[7'd0]  = 7'h15; // right
        keymap[7'd1]  = 7'h08; // left
        keymap[7'd2]  = 7'h0A; // down
        keymap[7'd3]  = 7'h0B; // up

        // Slot 1: dpad IJKL, fire Space/Ret/ESC/Ret
        keymap[7'd16] = 7'h4C; // L
        keymap[7'd17] = 7'h4A; // J
        keymap[7'd18] = 7'h4B; // K
        keymap[7'd19] = 7'h49; // I
        keymap[7'd20] = 7'h20; // A -> Space
        keymap[7'd21] = 7'h0D; // B -> Return
        keymap[7'd22] = 7'h1B; // L -> ESC
        keymap[7'd23] = 7'h0D; // R -> Return

        // Slot 2: dpad IJKM, fire U/O
        keymap[7'd32] = 7'h4B; // K
        keymap[7'd33] = 7'h4A; // J
        keymap[7'd34] = 7'h4D; // M
        keymap[7'd35] = 7'h49; // I
        keymap[7'd36] = 7'h55; // A -> U
        keymap[7'd37] = 7'h4F; // B -> O

        // Slot 3: dpad QAOP, fire 1-5/Ret + Select 6-9/0/Ret
        keymap[7'd48] = 7'h50; // P
        keymap[7'd49] = 7'h4F; // O
        keymap[7'd50] = 7'h41; // A
        keymap[7'd51] = 7'h51; // Q
        keymap[7'd52] = 7'h31; // A -> 1
        keymap[7'd53] = 7'h32; // B -> 2
        keymap[7'd54] = 7'h35; // L -> 5
        keymap[7'd55] = 7'h0D; // R -> Return
        keymap[7'd56] = 7'h33; // X -> 3
        keymap[7'd57] = 7'h34; // Y -> 4
        keymap[7'd58] = 7'h36; // Select+A -> 6
        keymap[7'd59] = 7'h37; // Select+B -> 7
        keymap[7'd60] = 7'h30; // Select+L -> 0
        keymap[7'd61] = 7'h0D; // Select+R -> Return
        keymap[7'd62] = 7'h38; // Select+X -> 8
        keymap[7'd63] = 7'h39; // Select+Y -> 9

        // Slot 4: dpad A/Z + Left/Right
        keymap[7'd64] = 7'h15; // right
        keymap[7'd65] = 7'h08; // left
        keymap[7'd66] = 7'h5A; // down -> Z
        keymap[7'd67] = 7'h41; // up   -> A
    end

    //-------------------------------------------------------------------------
    // Custom .a2k profile reception (ping-pong bank survives machine reset)
    //-------------------------------------------------------------------------
    reg        pub_bank;       // published custom bank (0 -> slot 6, 1 -> slot 7)
    reg [15:0] dl_seen;
    reg        dl_d;

    initial begin
        pub_bank = 1'b0;
        dl_seen  = 16'h0;
        dl_d     = 1'b0;
    end

    wire       prof_wr   = !reset && ioctl_download && (ioctl_index == JOYMAP_INDEX) &&
                           ioctl_wr && (ioctl_addr < 25'd16);
    wire [6:0] prof_waddr = {2'b11, ~pub_bank, ioctl_addr[3:0]};
    wire [6:0] prof_wdata = ioctl_data[7] ? 7'h00 : ioctl_data[6:0];

    always @(posedge clk) begin
        if (reset) begin
            dl_seen <= 16'h0;
            dl_d    <= 1'b0;
        end else begin
            dl_d <= ioctl_download;
            if (ioctl_download && (!dl_d || ioctl_index != JOYMAP_INDEX))
                dl_seen <= 16'h0;
            if (ioctl_download && (ioctl_index == JOYMAP_INDEX) && ioctl_wr &&
                (ioctl_addr < 25'd16))
                dl_seen[ioctl_addr[3:0]] <= 1'b1;
            if (dl_d && !ioctl_download && (&dl_seen))
                pub_bank <= ~pub_bank;
        end
    end

    //-------------------------------------------------------------------------
    // Button edge capture & synchronous M10K lookup FSM
    //-------------------------------------------------------------------------
    wire [9:0] joy_mapped = {joy[11:8], joy[5:0]};
    reg  [9:0] joy_d;
    wire [9:0] down_edge  = joy_mapped & ~joy_d;

    always @(posedge clk) begin
        if (reset) joy_d <= 10'd0;
        else       joy_d <= joy_mapped;
    end

    // Fold out-of-range OSD selector values to slot 0
    wire [2:0] dsel = (dpad_sel == 3'd6 || dpad_sel == 3'd7) ? 3'd0 : dpad_sel;
    wire [2:0] fsel = (fire_sel == 3'd5 || fire_sel == 3'd6 || fire_sel == 3'd7)
                    ? 3'd0 : fire_sel;

    // Lowest set bit priority encoder (matches joy_to_key bus-bit priority)
    function [3:0] lowest_bit;
        input [9:0] mask;
        begin
            if      (mask[0]) lowest_bit = 4'd0;
            else if (mask[1]) lowest_bit = 4'd1;
            else if (mask[2]) lowest_bit = 4'd2;
            else if (mask[3]) lowest_bit = 4'd3;
            else if (mask[4]) lowest_bit = 4'd4;
            else if (mask[5]) lowest_bit = 4'd5;
            else if (mask[6]) lowest_bit = 4'd6;
            else if (mask[7]) lowest_bit = 4'd7;
            else if (mask[8]) lowest_bit = 4'd8;
            else if (mask[9]) lowest_bit = 4'd9;
            else              lowest_bit = 4'd0;
        end
    endfunction

    localparam [1:0] ST_IDLE  = 2'd0;
    localparam [1:0] ST_FETCH = 2'd1;
    localparam [1:0] ST_CHECK = 2'd2;

    reg [1:0] state;
    reg [9:0] pending;
    reg [3:0] cur_idx;
    reg       cur_shift;
    reg       try_shifted;

    wire [3:0] rd_byte_idx = (try_shifted && cur_idx >= 4'd4)
                           ? (cur_idx + 4'd6) : cur_idx;
    wire [2:0] rd_slot     = (cur_idx < 4'd4)
                           ? ((dsel == 3'd5) ? {2'b11, pub_bank} : dsel)
                           : ((fsel == 3'd4) ? {2'b11, pub_bank} : fsel);
    wire [6:0] rd_addr     = {rd_slot, rd_byte_idx};

    // Reset-free M10K read/write process
    reg [6:0] rd_data;
    always @(posedge clk) begin
        if (prof_wr)
            keymap[prof_waddr] <= prof_wdata;
        rd_data <= keymap[rd_addr];
    end

    wire [9:0] rem_pending = pending & ~(10'd1 << cur_idx);
    wire [3:0] first_idx   = lowest_bit(down_edge);
    wire [3:0] next_idx    = lowest_bit(rem_pending);

    always @(posedge clk) begin
        joy_key_press <= 1'b0;
        joy_key_code  <= 7'h00;

        if (reset) begin
            state       <= ST_IDLE;
            pending     <= 10'd0;
            cur_idx     <= 4'd0;
            cur_shift   <= 1'b0;
            try_shifted <= 1'b0;
        end else if (!enable) begin
            state       <= ST_IDLE;
            pending     <= 10'd0;
        end else begin
            case (state)
                ST_IDLE: begin
                    if (|down_edge) begin
                        pending     <= down_edge;
                        cur_idx     <= first_idx;
                        cur_shift   <= shift;
                        try_shifted <= shift && (first_idx >= 4'd4);
                        state       <= ST_FETCH;
                    end
                end
                ST_FETCH: begin
                    state <= ST_CHECK;
                end
                ST_CHECK: begin
                    if (rd_data != 7'h00) begin
                        joy_key_press <= 1'b1;
                        joy_key_code  <= rd_data;
                        state         <= ST_IDLE;
                    end else if (try_shifted) begin
                        try_shifted <= 1'b0;
                        state       <= ST_FETCH;
                    end else if (|rem_pending) begin
                        pending     <= rem_pending;
                        cur_idx     <= next_idx;
                        try_shifted <= cur_shift && (next_idx >= 4'd4);
                        state       <= ST_FETCH;
                    end else begin
                        state <= ST_IDLE;
                    end
                end
                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
