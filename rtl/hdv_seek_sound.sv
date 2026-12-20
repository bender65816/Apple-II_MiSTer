// ============================================================================
// hdv_seek_sound.sv - procedural HDV seek acoustic voice
//
// Fully procedural voice: triangle body, LFSR grit through a two-pole
// lowpass, and an amplitude scrape re-triggered during the seek.
// Triggered on accepted hdd_read|hdd_write pulses; block distance picks
// short or long duration. Runs on clk_sys (14.31818 MHz).
// ============================================================================
`timescale 1ns / 1ps

module hdv_seek_sound #(
    parameter integer BODY_START_HZ = 3040,
    parameter integer BODY_END_HZ   = 3040,
    parameter integer BODY_SHIFT    = 4,
    parameter integer GRIT_SHIFT    = 2,
    parameter integer ATK_MS        = 16,
    parameter integer REL_MS        = 30,
    parameter integer SCRAPE_HZ_S   = 70,
    parameter integer SCRAPE_HZ_L   = 55,
    parameter integer ENV_PEAK_I    = 1500,
    parameter integer ENV_FLOOR_I   = 900,
    parameter integer DECAY_DIV_I   = 192,
    parameter integer OUT_SHIFT     = -4
) (
    input  wire               clk,          // 14.31818 MHz
    input  wire               reset,        // active-high machine reset
    input  wire               enable,       // HDV sound option enable
    input  wire               cmd_valid,    // 1-cycle pulse: accepted read|write
    input  wire [15:0]        cmd_sector,
    input  wire               mounted,      // HDV image mounted level
    output reg  signed [15:0] sample,
    output reg                sample_tick   // 1 clk wide, 48 kHz rate
);

    // 48 kHz sample tick: 14.31818 MHz / 48000 ~= 298 cycles
    localparam [8:0] TICK_DIV = 9'd298;
    reg [8:0] tick_cnt;
    always @(posedge clk) begin
        if (reset) begin
            tick_cnt    <= 9'd0;
            sample_tick <= 1'b0;
        end else begin
            if (tick_cnt == TICK_DIV - 9'd1) tick_cnt <= 9'd0;
            else                             tick_cnt <= tick_cnt + 9'd1;
            sample_tick <= (tick_cnt == TICK_DIV - 9'd2);
        end
    end

    // Seek timing in 14.31818 MHz clocks
    localparam [20:0] DUR_SHORT = 21'd744_545;    //  52 ms
    localparam [20:0] DUR_LONG  = 21'd1_918_636;  // 134 ms
    localparam [31:0] ATK_LEN_F = ATK_MS * 32'd14_318;
    localparam [31:0] REL_LEN_F = REL_MS * 32'd14_318;
    localparam [20:0] ATK_LEN   = ATK_LEN_F[20:0];
    localparam [20:0] REL_LEN   = REL_LEN_F[20:0];
    localparam [20:0] REL_OFF_S = DUR_SHORT - REL_LEN;
    localparam [20:0] REL_OFF_L = DUR_LONG  - REL_LEN;

    // Q14.20 linear attack/release envelope increments (0..8192)
    localparam [33:0] EDGE_MAX  = {14'd8192, 20'd0};
    localparam [63:0] ATK_STEP_F = (ATK_LEN_F != 32'd0)
                                 ? ((64'd8192 << 20) / {32'd0, ATK_LEN_F}) : 64'd0;
    localparam [63:0] REL_STEP_F = (REL_LEN_F != 32'd0)
                                 ? ((64'd8192 << 20) / {32'd0, REL_LEN_F}) : 64'd0;
    localparam [33:0] ATK_STEP  = ATK_STEP_F[33:0];
    localparam [33:0] REL_STEP  = REL_STEP_F[33:0];

    // Body oscillator NCO increment: f * 2^32 / 14,318,180
    localparam [63:0] INC_START_F = (64'd4294967296 * BODY_START_HZ) / 64'd14318180;
    localparam [63:0] INC_END_F   = (64'd4294967296 * BODY_END_HZ)   / 64'd14318180;
    localparam [31:0] INC_START   = INC_START_F[31:0];
    localparam [31:0] INC_END     = INC_END_F[31:0];
    localparam [31:0] INC_SPAN    = (INC_START > INC_END) ? (INC_START - INC_END)
                                                          : (INC_END - INC_START);
    localparam [31:0] SWEEP_DIV_S_F = 32'd744545  / ((INC_SPAN != 32'd0) ? INC_SPAN : 32'd1);
    localparam [31:0] SWEEP_DIV_L_F = 32'd1918636 / ((INC_SPAN != 32'd0) ? INC_SPAN : 32'd1);
    localparam [24:0] SWEEP_DIV_S   = SWEEP_DIV_S_F[24:0];
    localparam [24:0] SWEEP_DIV_L   = SWEEP_DIV_L_F[24:0];

    // Scrape/swell period in 14.31818 MHz clocks
    localparam [31:0] SCRAPE_S_F = 32'd14_318_180 / SCRAPE_HZ_S;
    localparam [31:0] SCRAPE_L_F = 32'd14_318_180 / SCRAPE_HZ_L;
    localparam [19:0] SCRAPE_S   = SCRAPE_S_F[19:0];
    localparam [19:0] SCRAPE_L   = SCRAPE_L_F[19:0];

    localparam [14:0] ENV_PEAK  = ENV_PEAK_I[14:0];
    localparam [14:0] ENV_FLOOR = ENV_FLOOR_I[14:0];
    localparam [8:0]  DECAY_DIV = DECAY_DIV_I[8:0];

    localparam integer MIX_RSHIFT = 13 + OUT_SHIFT;

    // Seek state and sector distance detector
    reg        seeking;
    reg [20:0] elapsed;
    reg [20:0] dur;
    reg [24:0] sweep_div;
    reg [19:0] scrape_per;
    reg [20:0] rel_off;

    reg        hist_valid;
    reg [15:0] hist_sector;

    wire [15:0] sdist = (cmd_sector >= hist_sector) ? (cmd_sector - hist_sector)
                                                    : (hist_sector - cmd_sector);
    wire        trig_short = (sdist >= 16'd2) && (sdist < 16'd64);
    wire        trig_long  = (sdist >= 16'd64);

    // Voice oscillators and envelopes
    reg [31:0] phase_acc;
    reg [31:0] freq_inc;
    reg [24:0] sweep_cnt;

    reg [12:0] lfsr;
    reg signed [15:0] n1, nlp1, nlp2, noise_lp;

    reg [19:0] scrape_cnt;
    reg [19:0] scrape_next;
    reg [12:0] jit_lfsr;
    reg [14:0] env;
    reg [8:0]  decay_cnt;

    reg [33:0] edge_acc;
    reg [13:0] edge_q;

    // Serial shift-add multiplier (15 cycles x 2 passes within 298-cycle 48 kHz slot)
    localparam [1:0] MUL_IDLE  = 2'd0;
    localparam [1:0] MUL_PASS1 = 2'd1;
    localparam [1:0] MUL_PASS2 = 2'd2;
    reg [1:0]         mul_state;
    reg [3:0]         mul_cnt;
    reg signed [15:0] mul_a;
    reg [14:0]        mul_b;
    reg signed [31:0] mul_acc;

    wire signed [15:0] body_now = phase_acc[31]
                                ? -$signed({1'b0, ~phase_acc[30:16]})
                                :  $signed({1'b0,  phase_acc[30:16]});
    wire signed [15:0] mix_in   = (body_now >>> BODY_SHIFT) + (noise_lp >>> GRIT_SHIFT);

    wire signed [17:0] mul_sum      = $signed(mul_acc[31:14]) +
                                      (mul_b[0] ? {{2{mul_a[15]}}, mul_a} : 18'sd0);
    wire signed [32:0] mul_acc_next = {mul_sum[17], mul_sum, mul_acc[13:0]};
    wire signed [31:0] mix_shifted  = (MIX_RSHIFT >= 0)
                                    ? ($signed(mul_acc_next[31:0]) >>> MIX_RSHIFT)
                                    : ($signed(mul_acc_next[31:0]) <<< (-MIX_RSHIFT));

    always @(posedge clk) begin
        if (reset) begin
            seeking     <= 1'b0;
            elapsed     <= 21'd0;
            dur         <= DUR_SHORT;
            sweep_div   <= SWEEP_DIV_S;
            scrape_per  <= SCRAPE_S;
            rel_off     <= REL_OFF_S;
            hist_valid  <= 1'b0;
            hist_sector <= 16'd0;
            phase_acc   <= 32'd0;
            freq_inc    <= INC_START;
            sweep_cnt   <= 25'd0;
            lfsr        <= 13'h1ACE;
            n1          <= 16'sd0;
            nlp1        <= 16'sd0;
            nlp2        <= 16'sd0;
            noise_lp    <= 16'sd0;
            scrape_cnt  <= 20'd0;
            scrape_next <= SCRAPE_S;
            jit_lfsr    <= 13'h05B3;
            env         <= 15'd0;
            decay_cnt   <= 9'd0;
            edge_acc    <= 34'd0;
            edge_q      <= 14'd0;
            mul_state   <= MUL_IDLE;
            mul_cnt     <= 4'd0;
            mul_a       <= 16'sd0;
            mul_b       <= 15'd0;
            mul_acc     <= 32'sd0;
            sample      <= 16'sd0;
        end else begin
            // Command history always tracks accepted commands when mounted & enabled
            if (cmd_valid && mounted && enable) begin
                if (!hist_valid) hist_valid <= 1'b1;
                hist_sector <= cmd_sector;
            end

            // Voice advance per 14.318 MHz clock
            if (seeking) begin
                elapsed   <= elapsed + 21'd1;
                phase_acc <= phase_acc + freq_inc;
                sweep_cnt <= sweep_cnt + 25'd1;
                if (sweep_cnt >= sweep_div) begin
                    sweep_cnt <= 25'd0;
                    if (freq_inc > INC_END)      freq_inc <= freq_inc - 32'd1;
                    else if (freq_inc < INC_END) freq_inc <= freq_inc + 32'd1;
                end

                // LFSR grit + two-pole shift/add lowpass
                lfsr     <= {lfsr[11:0], lfsr[12] ^ lfsr[7]};
                n1       <= (lfsr[12] ^ lfsr[7]) ? 16'sd900 : -16'sd900;
                nlp1     <= n1 - (n1 >>> 2) + (nlp1 >>> 2);
                nlp2     <= nlp1 - (nlp1 >>> 2) + (nlp2 >>> 2);
                noise_lp <= nlp2 >>> 1;

                // Scrape amplitude envelope
                scrape_cnt <= scrape_cnt + 20'd1;
                decay_cnt  <= decay_cnt + 9'd1;
                if (scrape_cnt >= scrape_next) begin
                    scrape_cnt  <= 20'd0;
                    env         <= ENV_PEAK;
                    scrape_next <= scrape_per + {4'd0, jit_lfsr[9:0], 6'd0};
                    jit_lfsr    <= {jit_lfsr[11:0], jit_lfsr[12] ^ jit_lfsr[7]};
                end else if (decay_cnt == DECAY_DIV && env > ENV_FLOOR) begin
                    decay_cnt <= 9'd0;
                    env       <= env - 15'd1;
                end

                // Attack / sustain / release edge envelope (Q14.20)
                if (elapsed < ATK_LEN) begin
                    if (edge_acc + ATK_STEP >= EDGE_MAX)
                        edge_acc <= EDGE_MAX;
                    else
                        edge_acc <= edge_acc + ATK_STEP;
                end else if (elapsed >= rel_off) begin
                    if (edge_acc > REL_STEP)
                        edge_acc <= edge_acc - REL_STEP;
                    else
                        edge_acc <= 34'd0;
                end else begin
                    edge_acc <= EDGE_MAX;
                end
            end else begin
                env      <= 15'd0;
                edge_acc <= 34'd0;
                if (cmd_valid && mounted && enable && hist_valid && (trig_long || trig_short)) begin
                    seeking     <= 1'b1;
                    dur         <= trig_long ? DUR_LONG    : DUR_SHORT;
                    rel_off     <= trig_long ? REL_OFF_L   : REL_OFF_S;
                    sweep_div   <= trig_long ? SWEEP_DIV_L : SWEEP_DIV_S;
                    scrape_per  <= trig_long ? SCRAPE_L    : SCRAPE_S;
                    elapsed     <= 21'd0;
                    phase_acc   <= 32'd0;
                    freq_inc    <= INC_START;
                    sweep_cnt   <= 25'd0;
                    env         <= ENV_FLOOR;
                    scrape_cnt  <= 20'd0;
                    scrape_next <= (trig_long ? SCRAPE_L : SCRAPE_S) +
                                   {4'd0, jit_lfsr[9:0], 6'd0};
                    jit_lfsr    <= {jit_lfsr[11:0], jit_lfsr[12] ^ jit_lfsr[7]};
                end
            end

            // 48 kHz sample mix via 2-pass shift-add serial multiplier
            if (sample_tick) begin
                if (seeking) begin
                    edge_q    <= edge_acc[33:20];
                    mul_a     <= mix_in;
                    mul_b     <= env;
                    mul_acc   <= 32'sd0;
                    mul_cnt   <= 4'd14;
                    mul_state <= MUL_PASS1;
                end else begin
                    mul_state <= MUL_IDLE;
                    sample    <= 16'sd0;
                end
            end else begin
                case (mul_state)
                    MUL_PASS1: begin
                        if (mul_cnt == 4'd0) begin
                            mul_a     <= $signed(mul_acc_next[30:15]);
                            mul_b     <= {1'b0, edge_q};
                            mul_acc   <= 32'sd0;
                            mul_cnt   <= 4'd14;
                            mul_state <= MUL_PASS2;
                        end else begin
                            mul_acc <= mul_acc_next[32:1];
                            mul_b   <= {1'b0, mul_b[14:1]};
                            mul_cnt <= mul_cnt - 4'd1;
                        end
                    end
                    MUL_PASS2: begin
                        if (mul_cnt == 4'd0) begin
                            if (mix_shifted > 32'sd32767)       sample <= 16'sd32767;
                            else if (mix_shifted < -32'sd32768) sample <= -16'sd32768;
                            else                                sample <= mix_shifted[15:0];
                            mul_state <= MUL_IDLE;
                        end else begin
                            mul_acc <= mul_acc_next[32:1];
                            mul_b   <= {1'b0, mul_b[14:1]};
                            mul_cnt <= mul_cnt - 4'd1;
                        end
                    end
                    default: begin end
                endcase
            end

            // End of seek or eject/disable forces exact digital silence
            if (!mounted || !enable) begin
                seeking    <= 1'b0;
                hist_valid <= 1'b0;
                env        <= 15'd0;
                edge_acc   <= 34'd0;
                mul_state  <= MUL_IDLE;
                sample     <= 16'sd0;
            end else if (seeking && (elapsed >= dur - 21'd1)) begin
                seeking   <= 1'b0;
                env       <= 15'd0;
                edge_acc  <= 34'd0;
                mul_state <= MUL_IDLE;
                sample    <= 16'sd0;
            end
        end
    end

endmodule
