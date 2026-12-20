// Saturn 128K/256K RAM Card (Slot 5)
// Reference: Saturn Systems 128K RAM Board Owner's Manual & Apple Language Card
// addressing ($C0D0-$C0DF).

module ramcard
(
	input         clk,
	input         reset_in,
	input         machine_ce,
	input         bus_strobe,
	input         we,
	input         inslot,
	input  [15:0] addr,
	output [17:0] ram_addr,
	output        card_ram_we,
	output        card_ram_rd
);

reg       bankB, sat_read_en, sat_write_en, sat_pre_wr_en;
reg [2:0] bank16k;
wire      Dxxx, DEF;

initial begin
	bankB         = 1'b0;
	sat_read_en   = 1'b0;
	sat_write_en  = 1'b0;
	sat_pre_wr_en = 1'b0;
	bank16k       = 3'd0;
end

always @(posedge clk) begin
	if (reset_in) begin
		bankB         <= 1'b0;
		sat_read_en   <= 1'b0;
		sat_write_en  <= 1'b0;
		sat_pre_wr_en <= 1'b0;
	end else if (machine_ce && bus_strobe && inslot && (addr[15:4] == 12'hC0D)) begin
		if (addr[2] == 1'b0) begin
			// 4K bank A/B and read/write state select (two consecutive odd reads enable write)
			bankB         <= addr[3];
			sat_read_en   <= ~(addr[0] ^ addr[1]);
			sat_pre_wr_en <= addr[0] & ~we;
			if (!addr[0])
				sat_write_en <= 1'b0;
			else if (!we && sat_pre_wr_en)
				sat_write_en <= 1'b1;
		end else begin
			// 16K bank select
			bank16k <= {addr[3], addr[1], addr[0]};
		end
	end
end

assign Dxxx        = (addr[15:12] == 4'b1101);
assign DEF         = ((addr[15:14] == 2'b11) & (addr[13:12] != 2'b00));
assign ram_addr    = {bank16k[2], ~bank16k[2], bank16k[1:0], addr[13], addr[12] & ~(bankB & Dxxx), addr[11:0]};
assign card_ram_we = sat_write_en & DEF;
assign card_ram_rd = sat_read_en  & DEF;

endmodule
