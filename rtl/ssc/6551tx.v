////////////////////////////////////////////////////////////////////////////////
// Project Name:	CoCo3FPGA Version 1.0
// File Name:		6551tx.v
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

/* verilator lint_off DECLFILENAME */
module uart51_tx(
	input            CLK,
	input            RESET_N,
	input            BAUD_CE,
	output reg       TX_DATA,
	input            TX_START,
	output reg       TX_DONE,
	input            TX_STOP,
	input      [1:0] TX_WORD,
	input            TX_PAR_DIS,
	input      [1:0] TX_PARITY,
	input      [7:0] TX_BUFFER
);

reg  [6:0] STATE;
reg  [2:0] BIT;

wire [7:0] masked_tx = {
	TX_BUFFER[7] & (TX_WORD == 2'b00),
	TX_BUFFER[6] & ~TX_WORD[1],
	TX_BUFFER[5] & (TX_WORD != 2'b11),
	TX_BUFFER[4:0]
};

wire PARITY = TX_PARITY[1] ? ~TX_PARITY[0] : ((^masked_tx) ^ ~TX_PARITY[0]);

wire last_data_bit = (BIT == 3'b111) ||
                     ((TX_WORD == 2'b01) && (BIT == 3'b110)) ||
                     ((TX_WORD == 2'b10) && (BIT == 3'b101)) ||
                     ((TX_WORD == 2'b11) && (BIT == 3'b100));

initial begin
	STATE   = 7'd0;
	TX_DATA = 1'b1;
	TX_DONE = 1'b1;
	BIT     = 3'd0;
end

always @(posedge CLK) begin
	if (!RESET_N) begin
		STATE   <= 7'd0;
		TX_DATA <= 1'b1;
		TX_DONE <= 1'b1;
		BIT     <= 3'd0;
	end else if (BAUD_CE) begin
		case (STATE)
			7'd0: begin
				BIT     <= 3'd0;
				TX_DATA <= 1'b1;
				if (TX_START) begin
					TX_DATA <= 1'b0;
					TX_DONE <= 1'b0;
					STATE   <= 7'd1;
				end
			end
			7'd16: begin
				// 16 BAUD_CE ticks of Start bit elapsed; drive Data bit 0
				BIT     <= 3'd0;
				TX_DATA <= TX_BUFFER[0];
				STATE   <= 7'd17;
			end
			7'd32: begin
				// 16 BAUD_CE ticks of Data bit BIT elapsed
				if (!last_data_bit) begin
					BIT     <= BIT + 3'd1;
					TX_DATA <= TX_BUFFER[BIT + 3'd1];
					STATE   <= 7'd17;
				end else if (!TX_PAR_DIS) begin
					TX_DATA <= PARITY;
					STATE   <= 7'd33;
				end else begin
					TX_DATA <= 1'b1;
					STATE   <= 7'd49;
				end
			end
			7'd48: begin
				// 16 BAUD_CE ticks of Parity bit elapsed; drive Stop bit
				TX_DATA <= 1'b1;
				STATE   <= 7'd49;
			end
			7'd63: begin
				// End of 1st Stop bit (tick 15 -> STATE 0 completes tick 16)
				if (!TX_STOP) begin
					TX_DONE <= 1'b1;
					STATE   <= 7'd0;
				end else begin
					STATE <= 7'd64;
				end
			end
			7'd71: begin
				// 1.5 Stop bits for 5-bit word with no parity per R6551 datasheet
				if ((TX_WORD == 2'b11) && TX_PAR_DIS) begin
					TX_DONE <= 1'b1;
					STATE   <= 7'd0;
				end else begin
					STATE <= 7'd72;
				end
			end
			7'd79: begin
				// End of 2nd Stop bit
				TX_DONE <= 1'b1;
				STATE   <= 7'd0;
			end
			default: STATE <= STATE + 7'd1;
		endcase
	end
end

endmodule
/* verilator lint_on DECLFILENAME */
