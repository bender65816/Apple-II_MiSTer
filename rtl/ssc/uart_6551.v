////////////////////////////////////////////////////////////////////////////////
// Project Name:	CoCo3FPGA Version 1.0
// File Name:		uart_6551.v
//
// CoCo3 in an FPGA
// Based on the Spartan 3 Starter board by Digilent Inc.
// with the 1000K gate upgrade
//
// Revision: 1.0 08/31/08
////////////////////////////////////////////////////////////////////////////////
//
// CPU section copyrighted by John Kent
//
////////////////////////////////////////////////////////////////////////////////
//
// Color Computer 3 compatible system on a chip
//
// Version : 1.0
//
// Copyright (c) 2008 Gary Becker (gary_l_becker@yahoo.com)
//
// All rights reserved
//
// Redistribution and use in source and synthezised forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// Redistributions of source code must retain the above copyright notice,
// this list of conditions and the following disclaimer.
//
// Redistributions in synthesized form must reproduce the above copyright
// notice, this list of conditions and the following disclaimer in the
// documentation and/or other materials provided with the distribution.
//
// Neither the name of the author nor the names of other contributors may
// be used to endorse or promote products derived from this software without
// specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
////////////////////////////////////////////////////////////////////////////////

// MOS / Rockwell R6551 ACIA running synchronously on CLK_14M (14.31818 MHz)
// with a 24-bit NCO generating the 1.8432 MHz crystal enable (xtal_ce) and
// BUS_CE qualifying CPU register writes and read side-effects once per cycle.

/* verilator lint_off DECLFILENAME */
module glb6551(
	input        CLK_14M,
	input        RESET_N,
	input        BUS_CE,
	input  [7:0] DI,
	output [7:0] DO,
	output       IRQ,
	input  [1:0] CS,
	input        RW_N,
	input  [1:0] RS,
	output       TXDATA_OUT,
	input        RXDATA_IN,
	output       RTS,
	input        CTS,
	input        DCD,
	output       DTR,
	input        DSR
);

reg  [7:0]  TX_BUFFER;
reg  [7:0]  TX_REG;
wire [7:0]  RX_BUFFER;
reg  [7:0]  RX_REG;
wire [7:0]  STATUS_REG;
reg  [7:0]  CTL_REG;
reg  [7:0]  CMD_REG;
reg         OVERRUN;
reg         FRAME;
reg         PARITY;

wire        TX_DONE;
reg         TX_START;
reg         TDRE;
reg         RDRF;
reg         rx_irq_pending;
reg         tx_irq_pending;

wire        FRAME_BUF;
wire [1:0]  WORD_SELECT;
wire        STOP;
wire        PARITY_ERR;
wire        PAR_DIS;
reg  [7:0]  LOOPBACK;
reg  [1:0]  rx_sync;
wire        RX_DATA;
wire        TX_DATA;
wire        GOT_DATA;

// 24-bit fractional NCO: 14,318,181.82 Hz * 2,159,164 / 2^24 = 1,843,200.06 Hz
reg  [23:0] xtal_acc;
reg         xtal_ce;
wire [24:0] xtal_next = {1'b0, xtal_acc} + 25'd2159164;

reg  [11:0] baud_cnt;
reg  [11:0] div_limit;

// R6551 16x baud clock divisor table from 1.8432 MHz crystal (divisor - 1).
// SBR = 0000 selects 16x external RxC, wired to 1.8432 MHz on the Apple II
// Super Serial Card (1,843,200 / 16 = 115,200 baud).
always @(*) begin
	case (CTL_REG[3:0])
		4'h0: div_limit = 12'd0;    // 115200 (16x 1.8432 MHz)
		4'h1: div_limit = 12'd2303; // 50
		4'h2: div_limit = 12'd1535; // 75
		4'h3: div_limit = 12'd1047; // 109.92
		4'h4: div_limit = 12'd855;  // 134.58
		4'h5: div_limit = 12'd767;  // 150
		4'h6: div_limit = 12'd383;  // 300
		4'h7: div_limit = 12'd191;  // 600
		4'h8: div_limit = 12'd95;   // 1200
		4'h9: div_limit = 12'd63;   // 1800
		4'hA: div_limit = 12'd47;   // 2400
		4'hB: div_limit = 12'd31;   // 3600
		4'hC: div_limit = 12'd23;   // 4800
		4'hD: div_limit = 12'd15;   // 7200
		4'hE: div_limit = 12'd11;   // 9600
		4'hF: div_limit = 12'd5;    // 19200
	endcase
end

wire baud_ce = xtal_ce && (baud_cnt >= div_limit);
wire tx_ce   = baud_ce;
wire rx_ce   = CTL_REG[4] ? baud_ce : xtal_ce;

wire cs_active  = (CS == 2'b01);
wire rx_irq_en  = (CMD_REG[1:0] == 2'b01);
wire tx_irq_en  = (CMD_REG[3:2] == 2'b01) && CMD_REG[0];
wire irq_active = (rx_irq_pending && rx_irq_en) || (tx_irq_pending && tx_irq_en);

assign IRQ        = ~irq_active;
assign STATUS_REG = {irq_active, DSR, DCD, TDRE, RDRF, OVERRUN, FRAME, PARITY};

assign DO = (RS == 2'b00) ? RX_REG :
            (RS == 2'b01) ? STATUS_REG :
            (RS == 2'b10) ? CMD_REG :
                            CTL_REG;

assign RTS         = (CMD_REG[3:2] == 2'b00);
assign DTR         = ~CMD_REG[0];
assign STOP        = (CTL_REG[7] == 1'b0) ? 1'b0 :
                     ({CTL_REG[7:5], CMD_REG[5]} == 4'b1001) ? 1'b0 : 1'b1;
assign PAR_DIS     = ~CMD_REG[5];
assign WORD_SELECT = CTL_REG[6:5];

assign RX_DATA     = (CMD_REG[4:2] == 3'b100) ? LOOPBACK[7] : rx_sync[1];
assign TXDATA_OUT  = (CMD_REG[4:2] == 3'b100) ? 1'b1        : TX_DATA;

wire _unused_ok = &{1'b0, CTS};

initial begin
	TX_BUFFER      = 8'h00;
	TX_REG         = 8'h00;
	RX_REG         = 8'h00;
	CTL_REG        = 8'h00;
	CMD_REG        = 8'h00;
	OVERRUN        = 1'b0;
	FRAME          = 1'b0;
	PARITY         = 1'b0;
	TX_START       = 1'b0;
	TDRE           = 1'b1;
	RDRF           = 1'b0;
	rx_irq_pending = 1'b0;
	tx_irq_pending = 1'b0;
	LOOPBACK       = 8'hFF;
	rx_sync        = 2'b11;
	xtal_acc       = 24'd0;
	xtal_ce        = 1'b0;
	baud_cnt       = 12'd0;
end

always @(posedge CLK_14M) begin
	rx_sync <= {rx_sync[0], RXDATA_IN};
	if (!RESET_N) begin
		xtal_acc       <= 24'd0;
		xtal_ce        <= 1'b0;
		baud_cnt       <= 12'd0;
		LOOPBACK       <= 8'hFF;
		RDRF           <= 1'b0;
		TX_BUFFER      <= 8'h00;
		TX_REG         <= 8'h00;
		CTL_REG        <= 8'h00;
		CMD_REG        <= 8'h00;
		TDRE           <= 1'b1;
		TX_START       <= 1'b0;
		RX_REG         <= 8'h00;
		OVERRUN        <= 1'b0;
		FRAME          <= 1'b0;
		PARITY         <= 1'b0;
		rx_irq_pending <= 1'b0;
		tx_irq_pending <= 1'b0;
	end else begin
		xtal_acc <= xtal_next[23:0];
		xtal_ce  <= xtal_next[24];

		if (xtal_ce) begin
			if (baud_cnt >= div_limit)
				baud_cnt <= 12'd0;
			else
				baud_cnt <= baud_cnt + 12'd1;
		end

		if (tx_ce)
			LOOPBACK <= {LOOPBACK[6:0], TX_DATA};

		if (!TX_DONE)
			TX_START <= 1'b0;

		if (!TDRE && TX_DONE && !TX_START && !(BUS_CE && cs_active && !RW_N && (RS == 2'b00))) begin
			TX_BUFFER      <= TX_REG;
			TDRE           <= 1'b1;
			tx_irq_pending <= 1'b1;
			TX_START       <= 1'b1;
		end

		if (BUS_CE && cs_active) begin
			if (RW_N) begin
				case (RS)
					2'b00: begin
						// Read Receiver Data Register: clears RDRF and error flags
						RDRF           <= 1'b0;
						rx_irq_pending <= 1'b0;
						OVERRUN        <= 1'b0;
						FRAME          <= 1'b0;
						PARITY         <= 1'b0;
					end
					2'b01: begin
						// Read Status Register: clears IRQ while preserving RDRF
						rx_irq_pending <= 1'b0;
						tx_irq_pending <= 1'b0;
					end
					default: ;
				endcase
			end else begin
				case (RS)
					2'b00: begin
						// Write Transmitter Data Register
						TX_REG         <= DI;
						TDRE           <= 1'b0;
						tx_irq_pending <= 1'b0;
					end
					2'b01: begin
						// Programmed Reset: preserves CTL_REG and CMD_REG[7:5]
						CMD_REG[4:0]   <= 5'b00010;
						OVERRUN        <= 1'b0;
						rx_irq_pending <= 1'b0;
						tx_irq_pending <= 1'b0;
					end
					2'b10: begin
						// Write Command Register
						CMD_REG <= DI;
						if (!DI[0]) begin
							rx_irq_pending <= 1'b0;
							tx_irq_pending <= 1'b0;
						end else if ((DI[3:2] == 2'b01) && TDRE) begin
							tx_irq_pending <= 1'b1;
						end
					end
					2'b11: begin
						// Write Control Register
						CTL_REG  <= DI;
						baud_cnt <= 12'd0;
					end
				endcase
			end
		end

		if (GOT_DATA) begin
			if (RDRF && !(BUS_CE && cs_active && RW_N && (RS == 2'b00)))
				OVERRUN <= 1'b1;
			RX_REG         <= RX_BUFFER;
			RDRF           <= 1'b1;
			rx_irq_pending <= 1'b1;
			PARITY         <= PARITY_ERR & ~PAR_DIS;
			FRAME          <= FRAME_BUF;
		end
	end
end

uart51_tx tx(
	.CLK        (CLK_14M),
	.RESET_N    (RESET_N),
	.BAUD_CE    (tx_ce),
	.TX_DATA    (TX_DATA),
	.TX_START   (TX_START),
	.TX_DONE    (TX_DONE),
	.TX_STOP    (STOP),
	.TX_WORD    (WORD_SELECT),
	.TX_PAR_DIS (PAR_DIS),
	.TX_PARITY  (CMD_REG[7:6]),
	.TX_BUFFER  (TX_BUFFER)
);

uart51_rx rx(
	.CLK        (CLK_14M),
	.RESET_N    (RESET_N),
	.BAUD_CE    (rx_ce),
	.RX_DATA    (RX_DATA),
	.RX_BUFFER  (RX_BUFFER),
	.RX_WORD    (WORD_SELECT),
	.RX_PAR_DIS (PAR_DIS),
	.RX_PARITY  (CMD_REG[7:6]),
	.PARITY_ERR (PARITY_ERR),
	.FRAME      (FRAME_BUF),
	.READY      (GOT_DATA)
);

endmodule
/* verilator lint_on DECLFILENAME */
