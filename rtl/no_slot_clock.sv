`timescale 1ns / 1ps
//-----------------------------------------------------------------------------
// no_slot_clock.sv
//
// No Slot Clock (NSC) -- Dallas DS1215/DS1216E Phantom Time Chip compatible
// software time interface for the Apple II at slot ROM offsets $00-$07.
//
// Adapted from jtflanagan's AppleTini no_slot_clock.sv:
//  - 64 unlock writes on A2=0 (!rw), data bit on A0, pattern 5CA33AC55CA33AC5
//  - 64 read bits on A2=1 (rw), LSB first on D0, atomic snapshot at unlock
//  - Calendar BCD [63:8] supplied by nsc_ticker via input_time/input_time_en;
//    this module maintains sub-second BCD centiseconds [7:0].
//
// BSD 2-Clause License
// Copyright (c) 2023, jtflanagan
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//-----------------------------------------------------------------------------

module no_slot_clock(
    input             clk,            // CLK_14M (14.31818 MHz)
    input             rst,
    input             strobe,         // PHASE_ZERO_R: one pulse per CPU cycle
    /* verilator lint_off UNUSEDSIGNAL */
    input      [15:0] addr,           // bus address (offsets $00-$07 decoded)
    /* verilator lint_on UNUSEDSIGNAL */
    input             rw,             // 1 = read cycle (~cpu_we)
    input             slot_sel,       // $C1xx-$C7xx or $C8xx-$CFFF slot access
    /* verilator lint_off UNUSEDSIGNAL */
    input      [83:0] input_time,     // {ticks[19:0], year_hi..csec_lo}
    /* verilator lint_on UNUSEDSIGNAL */
    input             input_time_en,  // 1-cycle reload pulse from nsc_ticker
    output     [7:0]  wr_data,        // read bit in bit 0
    output            wr_data_en      // one-cycle data valid on the bus
);

// DS1216E 64-bit recognition pattern: 5C A3 3A C5 repeated twice.
localparam logic [31:0] CLOCK_ACCESS_HALF = 32'h5CA33AC5;
localparam logic [63:0] fake_time         = 64'h2503300117510000;

// 10 ms centisecond period at 14.31818 MHz (143,182 cycles)
parameter [19:0] CSEC_WRAP = 20'd143181;

logic        wr_data_bit_d, wr_data_bit_q;
logic        wr_data_en_d, wr_data_en_q;

logic        clock_reg_en_d, clock_reg_en_q;
logic        write_en_d, write_en_q;
logic [6:0]  clock_reg_cnt_d, clock_reg_cnt_q;
logic [63:0] clock_reg_d, clock_reg_q;
logic [6:0]  cmp_reg_cnt_d, cmp_reg_cnt_q;

logic [19:0] csec_ticks;
logic [55:0] pub_date_time;
logic [3:0]  csec_hi;
logic [3:0]  csec_lo;

wire  [63:0] pub_time_q = {pub_date_time, csec_hi, csec_lo};
wire         nsc_access = strobe && slot_sel && (addr[3] == 1'b0);
wire         pattern_bit = CLOCK_ACCESS_HALF[cmp_reg_cnt_q[4:0]];

always_comb begin
    wr_data_bit_d   = wr_data_bit_q;
    wr_data_en_d    = wr_data_en_q;
    clock_reg_en_d  = clock_reg_en_q;
    write_en_d      = write_en_q;
    clock_reg_cnt_d = clock_reg_cnt_q;
    clock_reg_d     = clock_reg_q;
    cmp_reg_cnt_d   = cmp_reg_cnt_q;

    if (clock_reg_cnt_q == 7'd64) begin
        clock_reg_en_d  = 1'b0;
        clock_reg_cnt_d = 7'd0;
    end
    if (cmp_reg_cnt_q == 7'd64) begin
        clock_reg_en_d  = 1'b1;
        clock_reg_d     = pub_time_q;
        clock_reg_cnt_d = 7'd0;
        cmp_reg_cnt_d   = 7'd0;
    end

    if (nsc_access) begin
        wr_data_bit_d = 1'b0;
        wr_data_en_d  = 1'b0;
        if (addr[2]) begin
            if (!clock_reg_en_q) begin
                // Read at A2=1 resets recognition sequence and arms writes.
                cmp_reg_cnt_d = 7'd0;
                write_en_d    = 1'b1;
            end else if (rw) begin
                wr_data_bit_d   = clock_reg_q[0];
                wr_data_en_d    = 1'b1;
                clock_reg_cnt_d = clock_reg_cnt_q + 7'd1;
                clock_reg_d     = {1'b0, clock_reg_q[63:1]};
            end
        end else if (!rw && write_en_q) begin
            if (clock_reg_en_q) begin
                clock_reg_cnt_d = clock_reg_cnt_q + 7'd1;
            end else if (addr[0] != pattern_bit) begin
                write_en_d = 1'b0;
            end else begin
                cmp_reg_cnt_d = cmp_reg_cnt_q + 7'd1;
            end
        end
    end else if (strobe || !slot_sel || !rw || addr[3] || !addr[2]) begin
        wr_data_bit_d = 1'b0;
        wr_data_en_d  = 1'b0;
    end
end

always_ff @(posedge clk) begin
    if (rst) begin
        wr_data_bit_q   <= 1'b0;
        wr_data_en_q    <= 1'b0;
        clock_reg_en_q  <= 1'b0;
        write_en_q      <= 1'b0;
        clock_reg_cnt_q <= 7'd0;
        clock_reg_q     <= 64'h0;
        cmp_reg_cnt_q   <= 7'd0;
    end else begin
        wr_data_bit_q   <= wr_data_bit_d;
        wr_data_en_q    <= wr_data_en_d;
        clock_reg_en_q  <= clock_reg_en_d;
        write_en_q      <= write_en_d;
        clock_reg_cnt_q <= clock_reg_cnt_d;
        clock_reg_q     <= clock_reg_d;
        cmp_reg_cnt_q   <= cmp_reg_cnt_d;
    end
end

assign wr_data    = {7'h0, wr_data_bit_q};
assign wr_data_en = wr_data_en_q;

// Centisecond BCD counter paced by CSEC_WRAP; calendar fields latched from nsc_ticker.
always_ff @(posedge clk) begin
    if (rst) begin
        csec_ticks    <= 20'd0;
        pub_date_time <= fake_time[63:8];
        csec_hi       <= fake_time[7:4];
        csec_lo       <= fake_time[3:0];
    end else if (input_time_en) begin
        csec_ticks    <= 20'd0;
        pub_date_time <= input_time[63:8];
        csec_hi       <= 4'd0;
        csec_lo       <= 4'd0;
    end else if (csec_ticks == CSEC_WRAP) begin
        csec_ticks <= 20'd0;
        if (csec_lo == 4'd9) begin
            csec_lo <= 4'd0;
            csec_hi <= (csec_hi == 4'd9) ? 4'd0 : (csec_hi + 4'd1);
        end else begin
            csec_lo <= csec_lo + 4'd1;
        end
    end else begin
        csec_ticks <= csec_ticks + 20'd1;
    end
end

endmodule
