////////////////////////////////////////////////////////////////////////////////
// Project Name:	CoCo3FPGA Version 1.0
// File Name:		6551rx.v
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
module uart51_rx(
	input            CLK,
	input            RESET_N,
	input            BAUD_CE,
	input            RX_DATA,
	output reg [7:0] RX_BUFFER,
	input      [1:0] RX_WORD,
	input            RX_PAR_DIS,
	input      [1:0] RX_PARITY,
	output reg       PARITY_ERR,
	output reg       FRAME,
	output reg       READY
);

reg [5:0] STATE;
reg [2:0] BIT;

wire last_data_bit = (BIT == 3'b111) ||
                     ((RX_WORD == 2'b01) && (BIT == 3'b110)) ||
                     ((RX_WORD == 2'b10) && (BIT == 3'b101)) ||
                     ((RX_WORD == 2'b11) && (BIT == 3'b100));

initial begin
	RX_BUFFER  = 8'h00;
	PARITY_ERR = 1'b0;
	FRAME      = 1'b0;
	READY      = 1'b0;
	STATE      = 6'd0;
	BIT        = 3'd0;
end

always @(posedge CLK) begin
	if (!RESET_N) begin
		RX_BUFFER  <= 8'h00;
		PARITY_ERR <= 1'b0;
		FRAME      <= 1'b0;
		READY      <= 1'b0;
		STATE      <= 6'd0;
		BIT        <= 3'd0;
	end else begin
		READY <= 1'b0;
		if (BAUD_CE) begin
			case (STATE)
				6'b000000: begin
					BIT <= 3'b000;
					if (~RX_DATA)
						STATE <= 6'b000001;
				end
				6'b000111: begin
					// Mid-start-bit noise rejection per R6551 datasheet
					if (RX_DATA)
						STATE <= 6'b000000;
					else
						STATE <= 6'b001000;
				end
				6'b001111: begin
					STATE     <= 6'b010000;
					RX_BUFFER <= 8'h00;
				end
				6'b010111: begin
					RX_BUFFER[BIT] <= RX_DATA;
					STATE          <= 6'b011000;
				end
				6'b011111: begin
					if (last_data_bit) begin
						STATE <= RX_PAR_DIS ? 6'b110000 : 6'b100000;
					end else begin
						BIT   <= BIT + 3'd1;
						STATE <= 6'b010000;
					end
				end
				6'b100111: begin
					PARITY_ERR <= ~RX_PARITY[1] &
					              ((^RX_BUFFER) ^ (~RX_PARITY[0] ^ RX_DATA));
					STATE      <= 6'b101000;
				end
				6'b110111: begin
					FRAME <= ~RX_DATA;
					READY <= 1'b1;
					STATE <= 6'b111000;
				end
				6'b111000: begin
					if (RX_DATA)
						STATE <= 6'b000000;
				end
				default: STATE <= STATE + 6'd1;
			endcase
		end
	end
end

endmodule
/* verilator lint_on DECLFILENAME */
