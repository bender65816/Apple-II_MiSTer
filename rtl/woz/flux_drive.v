//============================================================================
//  5.25" Apple Disk II physical drive mechanics and flux generator
//
//  Copyright (c) 2026 Alan Steremberg
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 3 of the License, or (at your option)
//  any later version.
//
//  This program is distributed in the hope that it will be useful, but WITHOUT
//  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
//  FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
//  more details.
//
//  You should have received a copy of the GNU General Public License along
//  with this program. If not, see <https://www.gnu.org/licenses/>.
//============================================================================
//
// Models Shugart SA-390 4-phase quarter-track stepper mechanics, 300 RPM
// rotational bit/flux playback, Motorola MC3470 zero-run AGC weak-bit noise,
// and synchronous read-modify-write bit updates to the 16 KB track buffer.
//
// References:
// - Jim Sather, Understanding the Apple IIe, Ch. 9 (Disk II Controller)
// - Motorola MC3470 Floppy Disk Read Amplifier System datasheet
// - WOZ 1.0 / 2.1 Disk Image Reference specification

module flux_drive (
    input  wire        CLK_14M,
    input  wire        DISK_CE,
    input  wire        RESET,

    // Stepper, spindle and media controls
    input  wire [3:0]  PHASES,
    input  wire        MOTOR_ON,
    input  wire        DISK_MOUNTED,
    input  wire        DISK_WP,

    // Read/sense and acoustic event outputs
    output reg         FLUX_TRANSITION,
    output wire        WRITE_PROTECT,
    output wire        STEP_EVENT,
    output wire        TRACK0_EVENT,
    output wire [8:0]  HEAD_QTRACK,

    // Shared bit-cell timing outputs (keeps Disk II LSS locked to drive cell)
    output wire [5:0]  BIT_TIMER_OUT,
    output wire [5:0]  BIT_CELL_BASE_OUT,
    output wire [9:0]  BIT_CELL_STEP_OUT,

    // Track buffer metadata & synchronous 16 KB M10K read port (1-cycle latency)
    input  wire [31:0] TRACK_BIT_COUNT,
    input  wire        TRACK_LOADED,
    input  wire        TRACK_LOAD_COMPLETE,
    output wire [13:0] BRAM_ADDR,
    input  wire [7:0]  BRAM_DATA,

    // WOZ 2.1 optimal bit timing and FLUX stream inputs
    input  wire [7:0]  OPTIMAL_BIT_TIMING,
    input  wire        IS_FLUX_TRACK,
    input  wire [31:0] FLUX_DATA_SIZE,

    // Write path from Disk II P6A Logic State Sequencer
    input  wire        WRITE_BIT,
    input  wire        WRITE_STROBE,
    input  wire        WRITE_MODE,
    output reg  [7:0]  WRITE_BYTE_OUT,
    output reg         WRITE_WE_OUT,
    output reg  [13:0] WRITE_ADDR_OUT
);

    localparam [8:0]  MAX_PHASE_525  = 9'd139;  // 35 tracks * 4 quarter-tracks - 1
    localparam [5:0]  BIT_CELL_525   = 6'd56;
    localparam [5:0]  BIT_HALF_525   = 6'd28;
    localparam [13:0] PHASE_DEBOUNCE = 14'd286; // ~20 us at 14.31818 MHz

    // Spindle and stepper state
    reg        motor_spinning_r;
    reg        prev_motor_spinning;
    reg        drive_ready_r;
    reg        prev_drive_ready;
    reg [8:0]  head_phase;
    reg        step_event_r;
    reg        track0_event_r;
    reg        trk0_done;
    reg [3:0]  prev_phases_525;
    reg [3:0]  last_valid_phases;
    reg [13:0] step_hold_cnt;

    // Rotational bit-cell state (18-bit position supports up to 131,072 bits = 16 KB)
    reg [17:0] bit_position_r;
    reg [5:0]  bit_timer;
    reg [5:0]  bit_half_timer;
    reg [9:0]  bit_cell_frac;
    reg [9:0]  bit_half_frac;
    reg        prev_write_mode;
    reg        write_strobe_steal;
    reg        bram_first_read_pending;
    reg        track_load_pending;

    // WOZ FLUX timing playback state (125 ns ticks via exact 100/179 accumulator)
    reg [7:0]  flux_phase_accum;
    reg [7:0]  flux_byte_counter;
    reg [13:0] flux_byte_addr;
    reg [7:0]  next_flux_byte;
    reg        next_byte_valid;
    reg        flux_byte_pending;
    reg        flux_waiting_bram;
    reg        flux_is_continuation;
    reg [8:0]  flux_no_flux_ticks;
    reg [4:0]  flux_weak_cell_cnt;

    // MC3470 zero-run weak-bit LFSR state
    reg [15:0] weak_lfsr;
    reg [2:0]  zero_run_count;
    reg        weak_bit_active;

    // Synchronous RMW write pipeline registers (run on continuous CLK_14M)
    reg        write_strobe_d1;
    reg        write_bit_d1;
    reg [2:0]  write_shift_d1;
    reg [13:0] write_addr_d1;

    initial begin
        FLUX_TRANSITION         = 1'b0;
        WRITE_BYTE_OUT          = 8'h00;
        WRITE_WE_OUT            = 1'b0;
        WRITE_ADDR_OUT          = 14'd0;
        motor_spinning_r        = 1'b0;
        prev_motor_spinning     = 1'b0;
        drive_ready_r           = 1'b0;
        prev_drive_ready        = 1'b0;
        head_phase              = 9'd0;
        step_event_r            = 1'b0;
        track0_event_r          = 1'b0;
        trk0_done               = 1'b0;
        prev_phases_525         = 4'b0000;
        last_valid_phases       = 4'b0000;
        step_hold_cnt           = 14'd0;
        bit_position_r          = 18'd0;
        bit_timer               = BIT_CELL_525;
        bit_half_timer          = BIT_HALF_525;
        bit_cell_frac           = 10'd0;
        bit_half_frac           = 10'd0;
        prev_write_mode         = 1'b0;
        write_strobe_steal      = 1'b0;
        bram_first_read_pending = 1'b1;
        track_load_pending      = 1'b0;
        flux_phase_accum        = 8'd0;
        flux_byte_counter       = 8'd0;
        flux_byte_addr          = 14'd0;
        next_flux_byte          = 8'd0;
        next_byte_valid         = 1'b0;
        flux_byte_pending       = 1'b1;
        flux_waiting_bram       = 1'b0;
        flux_is_continuation    = 1'b0;
        flux_no_flux_ticks      = 9'd0;
        flux_weak_cell_cnt      = 5'd0;
        weak_lfsr               = 16'hACE1;
        zero_run_count          = 3'd0;
        weak_bit_active         = 1'b0;
        write_strobe_d1         = 1'b0;
        write_bit_d1            = 1'b0;
        write_shift_d1          = 3'd0;
        write_addr_d1           = 14'd0;
    end

    // Closed-form 5.25" bit-cell calculator
    wire [5:0] cell525_base;
    wire [9:0] cell525_step;
    wire [5:0] half525_base;
    wire [9:0] half525_step;
    woz_cell525 u_cell525 (
        .clk       (CLK_14M),
        .timing    (OPTIMAL_BIT_TIMING),
        .bit_count (TRACK_BIT_COUNT),
        .cell_base (cell525_base),
        .cell_step (cell525_step),
        .half_base (half525_base),
        .half_step (half525_step)
    );

    // Shared fractional bit-timer reload math
    wire [10:0] next_cell_frac_sum  = {1'b0, bit_cell_frac} + {1'b0, cell525_step};
    wire        next_cell_frac_wrap = (next_cell_frac_sum >= 11'd1000);
    wire [9:0]  next_cell_frac_val  = next_cell_frac_wrap ? (next_cell_frac_sum[9:0] - 10'd1000) : next_cell_frac_sum[9:0];
    wire [5:0]  next_cell_full_val  = next_cell_frac_wrap ? (cell525_base + 6'd1) : cell525_base;

    wire [10:0] next_half_frac_sum  = {1'b0, bit_half_frac} + {1'b0, half525_step};
    wire        next_half_frac_wrap = (next_half_frac_sum >= 11'd1000);
    wire [9:0]  next_half_frac_val  = next_half_frac_wrap ? (next_half_frac_sum[9:0] - 10'd1000) : next_half_frac_sum[9:0];
    wire [5:0]  next_half_full_val  = next_half_frac_wrap ? (half525_base + 6'd1) : half525_base;

    // Exact 125 ns FLUX tick accumulator at 14.31818 MHz (100 / 179 == 1 / 1.79 clocks)
    wire [8:0]  flux_phase_sum  = {1'b0, flux_phase_accum} + 9'd100;
    wire [8:0]  flux_phase_diff = flux_phase_sum - 9'd179;
    wire        flux_tick       = (flux_phase_sum >= 9'd179);
    wire [7:0]  flux_phase_next = flux_tick ? flux_phase_diff[7:0] : flux_phase_sum[7:0];

    // Modulo angular bit position within current track
    wire        tbc_nonzero     = (TRACK_BIT_COUNT != 32'd0);
    wire [17:0] track_bits_18   = (TRACK_BIT_COUNT > 32'd131072) ? 18'd131072 : TRACK_BIT_COUNT[17:0];
    wire        pos_exceeds_1x  = tbc_nonzero && (bit_position_r >= track_bits_18);
    wire [17:0] pos_minus_1x    = bit_position_r - track_bits_18;
    wire        pos_exceeds_2x  = tbc_nonzero && (pos_minus_1x >= track_bits_18);
    wire [17:0] pos_minus_2x    = pos_minus_1x - track_bits_18;
    wire [17:0] eff_bit_pos     = pos_exceeds_1x ? (pos_exceeds_2x ? pos_minus_2x : pos_minus_1x) : bit_position_r;

    wire [17:0] track_max_bit   = track_bits_18 - 18'd1;
    wire [13:0] raw_byte_index  = eff_bit_pos[16:3];
    wire [13:0] max_byte_index  = tbc_nonzero ? track_max_bit[16:3] : 14'd0;
    wire [13:0] byte_index      = (raw_byte_index > max_byte_index) ? max_byte_index : raw_byte_index;
    wire [2:0]  bit_shift       = 3'd7 - eff_bit_pos[2:0];
    wire        current_bit     = BRAM_DATA[bit_shift];

    wire [17:0] bit_pos_plus_1  = bit_position_r + 18'd1;
    wire        eff_pos_at_end  = (eff_bit_pos + 18'd1 >= track_bits_18);
    wire        wrap_next_bit   = tbc_nonzero && eff_pos_at_end;

    wire [13:0] flux_limit_14   = (FLUX_DATA_SIZE > 32'd16384) ? 14'd16383 :
                                  (FLUX_DATA_SIZE != 32'd0)    ? (FLUX_DATA_SIZE[13:0] - 14'd1) : 14'd0;

    wire        eff_load_done       = TRACK_LOAD_COMPLETE || track_load_pending;
    wire        drive_ready_rising  = drive_ready_r && !prev_drive_ready && tbc_nonzero;
    wire        motor_restart_ready = motor_spinning_r && !prev_motor_spinning && drive_ready_r && tbc_nonzero;
    wire        track_load_reset    = eff_load_done && !motor_spinning_r;
    wire        track_load_spinning = eff_load_done && motor_spinning_r;
    wire        skip_pos_advance    = track_load_reset || track_load_spinning || drive_ready_rising || motor_restart_ready;

    assign WRITE_PROTECT     = DISK_WP;
    assign STEP_EVENT        = step_event_r;
    assign TRACK0_EVENT      = track0_event_r;
    assign HEAD_QTRACK       = head_phase;
    assign BIT_TIMER_OUT     = bit_timer;
    assign BIT_CELL_BASE_OUT = cell525_base;
    assign BIT_CELL_STEP_OUT = cell525_step;
    assign BRAM_ADDR         = IS_FLUX_TRACK ? flux_byte_addr : byte_index;

    wire unused_ok = &{1'b0, next_cell_frac_sum[10], next_half_frac_sum[10],
                       flux_phase_sum[8], flux_phase_diff[8],
                       eff_bit_pos[17], track_max_bit[17], track_max_bit[2:0]};

    //=========================================================================
    // Synchronous Read-Modify-Write to 16 KB Track Buffer (Continuous CLK_14M)
    //=========================================================================
    // Stage 1 latches BRAM_ADDR and bit_shift on the DISK_CE-qualified write
    // strobe (cycle N); Stage 2 completes on cycle N+1 when synchronous M10K
    // BRAM_DATA is valid for write_addr_d1, independent of subsequent DISK_CE.
    wire write_strobe_fire = DISK_CE && WRITE_STROBE && WRITE_MODE && !WRITE_PROTECT && TRACK_LOADED;

    always @(posedge CLK_14M) begin
        if (RESET) begin
            write_strobe_d1 <= 1'b0;
            write_bit_d1    <= 1'b0;
            write_shift_d1  <= 3'd0;
            write_addr_d1   <= 14'd0;
            WRITE_BYTE_OUT  <= 8'h00;
            WRITE_WE_OUT    <= 1'b0;
            WRITE_ADDR_OUT  <= 14'd0;
        end else begin
            WRITE_WE_OUT    <= 1'b0;
            write_strobe_d1 <= write_strobe_fire;
            if (write_strobe_fire) begin
                write_bit_d1   <= WRITE_BIT;
                write_shift_d1 <= bit_shift;
                write_addr_d1  <= BRAM_ADDR;
            end

            if (write_strobe_d1) begin
                if (write_bit_d1)
                    WRITE_BYTE_OUT <= BRAM_DATA | (8'd1 << write_shift_d1);
                else
                    WRITE_BYTE_OUT <= BRAM_DATA & ~(8'd1 << write_shift_d1);
                WRITE_ADDR_OUT <= write_addr_d1;
                WRITE_WE_OUT   <= 1'b1;
            end
        end
    end

    //=========================================================================
    // 4-Phase Quarter-Track Stepper Motor (Gated on DISK_CE)
    //=========================================================================
    always @(posedge CLK_14M) begin : stepper_blk
        reg signed [3:0]  phase_change;
        reg signed [10:0] new_phase;
        reg signed [4:0]  snap_diff;
        reg [3:0]         rel_phase;
        reg [3:0]         snap_pole;

        if (RESET) begin
            head_phase        <= 9'd0;
            step_event_r      <= 1'b0;
            track0_event_r    <= 1'b0;
            trk0_done         <= 1'b0;
            prev_phases_525   <= 4'b0000;
            last_valid_phases <= 4'b0000;
            step_hold_cnt     <= 14'd0;
        end else begin
            // Clear 1-CLK_14M acoustic pulses every clock for clk_sys sound engine
            step_event_r   <= 1'b0;
            track0_event_r <= 1'b0;

            if (DISK_CE && motor_spinning_r) begin
                phase_change = 4'sd0;
                rel_phase    = PHASES;

                case (head_phase[2:1])
                    2'b00: rel_phase = {rel_phase[1:0], rel_phase[3:2]};
                    2'b01: rel_phase = {rel_phase[2:0], rel_phase[3]};
                    2'b10: ;
                    2'b11: rel_phase = {rel_phase[0], rel_phase[3:1]};
                endcase

                if (head_phase[0]) begin
                    case (rel_phase)
                        4'b0001: phase_change = -4'sd3;
                        4'b0010: phase_change = -4'sd1;
                        4'b0011: phase_change = -4'sd2;
                        4'b0100: phase_change =  4'sd1;
                        4'b0101: phase_change = -4'sd1;
                        4'b0110: phase_change =  4'sd0;
                        4'b0111: phase_change = -4'sd1;
                        4'b1000: phase_change =  4'sd3;
                        4'b1001: phase_change =  4'sd0;
                        4'b1010: phase_change =  4'sd1;
                        4'b1011: phase_change = -4'sd3;
                        default: phase_change =  4'sd0;
                    endcase
                end else begin
                    case (rel_phase)
                        4'b0001: phase_change = -4'sd2;
                        4'b0011: phase_change = -4'sd1;
                        4'b0100: phase_change =  4'sd2;
                        4'b0110: phase_change =  4'sd1;
                        4'b1001: phase_change =  4'sd1;
                        4'b1010: phase_change =  4'sd2;
                        4'b1011: phase_change = -4'sd2;
                        default: phase_change =  4'sd0;
                    endcase
                end

                if (PHASES != prev_phases_525) begin
                    step_hold_cnt <= 14'd0;
                    trk0_done     <= 1'b0;
                end else if (step_hold_cnt < PHASE_DEBOUNCE) begin
                    step_hold_cnt <= step_hold_cnt + 14'd1;
                end
                prev_phases_525 <= PHASES;

                if (step_hold_cnt >= PHASE_DEBOUNCE) begin
                    new_phase = $signed({2'b00, head_phase}) + $signed({{7{phase_change[3]}}, phase_change});
                    if (new_phase < 11'sd0) begin
                        if (head_phase != 9'd0) step_event_r <= 1'b1;
                        if (!trk0_done) begin
                            trk0_done      <= 1'b1;
                            track0_event_r <= 1'b1;
                        end
                        head_phase <= 9'd0;
                    end else if (new_phase > $signed({2'b00, MAX_PHASE_525})) begin
                        if (head_phase != MAX_PHASE_525) step_event_r <= 1'b1;
                        head_phase <= MAX_PHASE_525;
                    end else begin
                        if (new_phase[8:0] != head_phase) begin
                            step_event_r <= 1'b1;
                            if ((new_phase == 11'sd0) && (phase_change < 4'sd0) && !trk0_done) begin
                                trk0_done      <= 1'b1;
                                track0_event_r <= 1'b1;
                            end
                        end
                        head_phase <= new_phase[8:0];
                    end

                    if (PHASES != 4'b0000)
                        last_valid_phases <= PHASES;
                end

                // Detent snap when all phase coils release after a debounced hold
                if ((PHASES == 4'b0000) && (prev_phases_525 != 4'b0000) && (step_hold_cnt >= PHASE_DEBOUNCE)) begin
                    case (last_valid_phases)
                        4'b0001: snap_pole = 4'd2;
                        4'b0010: snap_pole = 4'd4;
                        4'b0100: snap_pole = 4'd6;
                        4'b1000: snap_pole = 4'd0;
                        4'b0011: snap_pole = 4'd3;
                        4'b0110: snap_pole = 4'd5;
                        4'b1100: snap_pole = 4'd7;
                        4'b1001: snap_pole = 4'd1;
                        default: snap_pole = 4'd15;
                    endcase
                    if (snap_pole != 4'd15) begin
                        snap_diff = $signed({1'b0, snap_pole}) - $signed({2'b00, head_phase[2:0]});
                        if (snap_diff >  5'sd3) snap_diff = snap_diff - 5'sd8;
                        if (snap_diff < -5'sd4) snap_diff = snap_diff + 5'sd8;
                        new_phase = $signed({2'b00, head_phase}) + $signed({{6{snap_diff[4]}}, snap_diff});
                        if (new_phase < 11'sd0) begin
                            if (head_phase != 9'd0) step_event_r <= 1'b1;
                            if (!trk0_done) begin
                                trk0_done      <= 1'b1;
                                track0_event_r <= 1'b1;
                            end
                            head_phase <= 9'd0;
                        end else if (new_phase > $signed({2'b00, MAX_PHASE_525})) begin
                            if (head_phase != MAX_PHASE_525) step_event_r <= 1'b1;
                            head_phase <= MAX_PHASE_525;
                        end else begin
                            if (new_phase[8:0] != head_phase) step_event_r <= 1'b1;
                            head_phase <= new_phase[8:0];
                        end
                    end
                end
            end
        end
    end

    //=========================================================================
    // Spindle State, Disk Rotation & Flux Playback (Gated on DISK_CE)
    //=========================================================================
    always @(posedge CLK_14M) begin
        if (RESET) begin
            motor_spinning_r        <= 1'b0;
            prev_motor_spinning     <= 1'b0;
            drive_ready_r           <= 1'b0;
            prev_drive_ready        <= 1'b0;
            bit_position_r          <= 18'd0;
            bit_timer               <= BIT_CELL_525;
            bit_half_timer          <= BIT_HALF_525;
            bit_cell_frac           <= 10'd0;
            bit_half_frac           <= 10'd0;
            prev_write_mode         <= 1'b0;
            write_strobe_steal      <= 1'b0;
            FLUX_TRANSITION         <= 1'b0;
            bram_first_read_pending <= 1'b1;
            track_load_pending      <= 1'b0;
            flux_phase_accum        <= 8'd0;
            flux_byte_counter       <= 8'd0;
            flux_byte_addr          <= 14'd0;
            next_flux_byte          <= 8'd0;
            next_byte_valid         <= 1'b0;
            flux_byte_pending       <= 1'b1;
            flux_waiting_bram       <= 1'b0;
            flux_is_continuation    <= 1'b0;
            flux_no_flux_ticks      <= 9'd0;
            flux_weak_cell_cnt      <= 5'd0;
            weak_lfsr               <= 16'hACE1;
            zero_run_count          <= 3'd0;
            weak_bit_active         <= 1'b0;
        end else begin
            // Latch 1-cycle TRACK_LOAD_COMPLETE if it arrives during DISK_CE == 0
            if (TRACK_LOAD_COMPLETE && !DISK_CE)
                track_load_pending <= 1'b1;

            if (DISK_CE) begin
                track_load_pending  <= 1'b0;
                FLUX_TRANSITION     <= 1'b0;
                prev_motor_spinning <= motor_spinning_r;
                prev_drive_ready    <= drive_ready_r;
                motor_spinning_r    <= MOTOR_ON;
                drive_ready_r       <= MOTOR_ON && DISK_MOUNTED;

                if (track_load_reset) begin
                    bit_position_r          <= 18'd0;
                    bit_timer               <= cell525_base;
                    bit_half_timer          <= half525_base;
                    bit_cell_frac           <= 10'd0;
                    bit_half_frac           <= 10'd0;
                    bram_first_read_pending <= 1'b1;
                    flux_phase_accum        <= 8'd0;
                    flux_byte_counter       <= 8'd0;
                    flux_byte_addr          <= 14'd0;
                    flux_byte_pending       <= 1'b1;
                    flux_waiting_bram       <= 1'b0;
                    flux_is_continuation    <= 1'b0;
                    flux_no_flux_ticks      <= 9'd0;
                    flux_weak_cell_cnt      <= 5'd0;
                    next_byte_valid         <= 1'b0;
                    zero_run_count          <= 3'd0;
                    weak_bit_active         <= 1'b0;
                end

                if (track_load_spinning) begin
                    // Preserve angular bit_position_r across head steps while spinning
                    if (tbc_nonzero && (bit_position_r >= track_bits_18))
                        bit_position_r <= eff_bit_pos;
                    bit_timer               <= cell525_base;
                    bit_half_timer          <= half525_base;
                    bit_cell_frac           <= 10'd0;
                    bit_half_frac           <= 10'd0;
                    flux_phase_accum        <= 8'd0;
                    flux_byte_counter       <= 8'd0;
                    flux_byte_addr          <= 14'd0;
                    flux_byte_pending       <= 1'b1;
                    flux_waiting_bram       <= 1'b0;
                    flux_is_continuation    <= 1'b0;
                    flux_no_flux_ticks      <= 9'd0;
                    flux_weak_cell_cnt      <= 5'd0;
                    next_byte_valid         <= 1'b0;
                    bram_first_read_pending <= 1'b1;
                end

                if (drive_ready_rising) begin
                    bit_position_r          <= 18'd0;
                    bit_timer               <= cell525_base;
                    bit_half_timer          <= half525_base;
                    bit_cell_frac           <= 10'd0;
                    bit_half_frac           <= 10'd0;
                    bram_first_read_pending <= 1'b1;
                    flux_phase_accum        <= 8'd0;
                    flux_byte_counter       <= 8'd0;
                    flux_byte_addr          <= 14'd0;
                    flux_byte_pending       <= 1'b1;
                    flux_waiting_bram       <= 1'b0;
                    flux_is_continuation    <= 1'b0;
                    flux_no_flux_ticks      <= 9'd0;
                    flux_weak_cell_cnt      <= 5'd0;
                    next_byte_valid         <= 1'b0;
                end

                if (motor_restart_ready)
                    bram_first_read_pending <= 1'b1;

                if (motor_spinning_r) begin
                    if (IS_FLUX_TRACK && TRACK_LOADED) begin
                        //-----------------------------------------------------
                        // WOZ FLUX 125 ns tick stream playback
                        //-----------------------------------------------------
                        if (bram_first_read_pending)
                            bram_first_read_pending <= 1'b0;

                        if (flux_waiting_bram) begin
                            flux_waiting_bram <= 1'b0;
                            if (flux_byte_pending) begin
                                flux_byte_counter    <= BRAM_DATA;
                                flux_is_continuation <= (BRAM_DATA == 8'hFF);
                                flux_byte_pending    <= 1'b0;
                            end else begin
                                next_flux_byte  <= BRAM_DATA;
                                next_byte_valid <= 1'b1;
                            end

                            if (flux_byte_addr >= flux_limit_14)
                                flux_byte_addr <= 14'd0;
                            else
                                flux_byte_addr <= flux_byte_addr + 14'd1;
                        end else if (flux_byte_pending) begin
                            flux_waiting_bram <= 1'b1;
                        end else if (flux_tick) begin
                            flux_phase_accum <= flux_phase_next;

                            if (flux_byte_counter > 8'd1) begin
                                flux_byte_counter <= flux_byte_counter - 8'd1;
                                if (flux_no_flux_ticks < 9'd320)
                                    flux_no_flux_ticks <= flux_no_flux_ticks + 9'd1;

                                // MC3470 AGC noise after >40 us (320 ticks) in 0xFF gap
                                if (flux_is_continuation && (flux_no_flux_ticks >= 9'd320)) begin
                                    if (flux_weak_cell_cnt >= 5'd31) begin
                                        flux_weak_cell_cnt <= 5'd0;
                                        weak_lfsr <= {weak_lfsr[14:0],
                                                      weak_lfsr[15] ^ weak_lfsr[13] ^ weak_lfsr[12] ^ weak_lfsr[10]};
                                        if (drive_ready_r && !WRITE_MODE && (weak_lfsr[3:0] < 4'd5))
                                            FLUX_TRANSITION <= 1'b1;
                                    end else begin
                                        flux_weak_cell_cnt <= flux_weak_cell_cnt + 5'd1;
                                    end
                                end

                                if ((flux_byte_counter <= 8'd3) && !next_byte_valid && !flux_waiting_bram)
                                    flux_waiting_bram <= 1'b1;
                            end else begin
                                if (!flux_is_continuation) begin
                                    flux_no_flux_ticks <= 9'd0;
                                    flux_weak_cell_cnt <= 5'd0;
                                    if (drive_ready_r && !WRITE_MODE) begin
                                        FLUX_TRANSITION <= 1'b1;
                                    end
                                end else if (flux_no_flux_ticks < 9'd320) begin
                                    flux_no_flux_ticks <= flux_no_flux_ticks + 9'd1;
                                end

                                if (next_byte_valid) begin
                                    flux_byte_counter    <= next_flux_byte;
                                    flux_is_continuation <= (next_flux_byte == 8'hFF);
                                    next_byte_valid      <= 1'b0;
                                    if (next_flux_byte <= 8'd3)
                                        flux_waiting_bram <= 1'b1;
                                end else begin
                                    flux_byte_pending <= 1'b1;
                                    if (!flux_waiting_bram)
                                        flux_waiting_bram <= 1'b1;
                                end
                            end
                        end else begin
                            flux_phase_accum <= flux_phase_next;
                            if (!next_byte_valid && !flux_waiting_bram && !flux_byte_pending)
                                flux_waiting_bram <= 1'b1;
                        end

                        if (!flux_waiting_bram && !flux_byte_pending && flux_tick &&
                            (flux_byte_counter <= 8'd1) && !flux_is_continuation &&
                            drive_ready_r && !WRITE_MODE && !skip_pos_advance) begin
                            // Phase-lock bit-cell window to mid-cell on each flux pulse (P6A LSS sync)
                            bit_timer <= half525_base;
                            if (bit_timer == 6'd1)
                                bit_position_r <= wrap_next_bit ? 18'd0 : bit_pos_plus_1;
                        end else if ((bit_timer == 6'd1) && !skip_pos_advance) begin
                            bit_cell_frac  <= next_cell_frac_val;
                            bit_half_frac  <= next_half_frac_val;
                            bit_timer      <= next_cell_full_val;
                            bit_half_timer <= next_half_full_val;
                            bit_position_r <= wrap_next_bit ? 18'd0 : bit_pos_plus_1;
                        end else if (!skip_pos_advance) begin
                            bit_timer <= bit_timer - 6'd1;
                        end
                    end else if (!IS_FLUX_TRACK) begin
                        //-----------------------------------------------------
                        // WOZ GCR bitstream playback & write synchronization
                        //-----------------------------------------------------
                        if (bram_first_read_pending) begin
                            bram_first_read_pending <= 1'b0;
                        end else if (bit_timer == bit_half_timer) begin
                            if (TRACK_LOADED && drive_ready_r && !WRITE_MODE &&
                                ((tbc_nonzero && weak_bit_active && !current_bit) || !tbc_nonzero)) begin
                                weak_lfsr <= {weak_lfsr[14:0],
                                              weak_lfsr[15] ^ weak_lfsr[13] ^ weak_lfsr[12] ^ weak_lfsr[10]};
                            end
                            if (TRACK_LOADED && drive_ready_r && !WRITE_MODE &&
                                ((tbc_nonzero &&
                                  (current_bit || (weak_bit_active && !current_bit && (weak_lfsr[3:0] < 4'd5))))
                                 || (!tbc_nonzero && (weak_lfsr[3:0] < 4'd5)))) begin
                                FLUX_TRANSITION <= 1'b1;
                            end
                        end

                        if (prev_write_mode && !WRITE_MODE)
                            write_strobe_steal <= 1'b0;
                        prev_write_mode <= WRITE_MODE;

                        if (WRITE_MODE && WRITE_STROBE && !skip_pos_advance) begin
                            bit_position_r     <= wrap_next_bit ? 18'd0 : bit_pos_plus_1;
                            write_strobe_steal <= 1'b1;
                        end

                        if (!bram_first_read_pending) begin
                            if (WRITE_MODE && WRITE_STROBE && !skip_pos_advance) begin
                                bit_cell_frac  <= next_cell_frac_val;
                                bit_half_frac  <= next_half_frac_val;
                                bit_timer      <= next_cell_full_val;
                                bit_half_timer <= next_half_full_val;
                            end else if ((bit_timer == 6'd1) && !skip_pos_advance) begin
                                bit_cell_frac  <= next_cell_frac_val;
                                bit_half_frac  <= next_half_frac_val;
                                bit_timer      <= next_cell_full_val;
                                bit_half_timer <= next_half_full_val;

                                if (current_bit) begin
                                    zero_run_count  <= 3'd0;
                                    weak_bit_active <= 1'b0;
                                end else begin
                                    if (zero_run_count < 3'd7)
                                        zero_run_count <= zero_run_count + 3'd1;
                                    if (zero_run_count == 3'd7)
                                        weak_bit_active <= 1'b1;
                                end

                                if (write_strobe_steal || (WRITE_MODE && WRITE_STROBE)) begin
                                    write_strobe_steal <= 1'b0;
                                end else if (wrap_next_bit) begin
                                    bit_position_r  <= 18'd0;
                                    zero_run_count  <= 3'd0;
                                    weak_bit_active <= 1'b0;
                                end else begin
                                    bit_position_r <= bit_pos_plus_1;
                                end
                            end else if (!skip_pos_advance) begin
                                bit_timer <= bit_timer - 6'd1;
                            end
                        end
                    end
                end else begin
                    bit_timer      <= cell525_base;
                    bit_half_timer <= half525_base;
                    bit_cell_frac  <= 10'd0;
                    bit_half_frac  <= 10'd0;
                end
            end
        end
    end

endmodule
