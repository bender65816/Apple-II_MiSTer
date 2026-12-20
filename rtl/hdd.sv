// Slot 7 ProDOS block device ($C700-$C7FF firmware ROM, $C0F0-$C0F8 registers).
// Implements the Apple ProDOS 8 Technical Reference Manual MLI block-driver
// protocol (STATUS/READ/WRITE, 512-byte sector buffer, Slot 7 Drive 1 = $70).
//
// Register map ($C0F0-$C0F8):
//   $C0F0 (r)   Execute command and return ProDOS MLI error code ($00/$28/$2B)
//   $C0F1 (r)   Status (bit 0 = error flag for ROR $C0F1 -> Carry)
//   $C0F2 (r/w) Command ($00=STATUS, $01=READ, $02=WRITE); write resets index
//   $C0F3 (r/w) Unit number ($70 = Slot 7, Drive 1)
//   $C0F4 (r/w) Memory buffer address low
//   $C0F5 (r/w) Memory buffer address high
//   $C0F6 (r/w) Block number low
//   $C0F7 (r/w) Block number high
//   $C0F8 (r/w) Sector buffer byte port (auto-increments 9-bit index on BUS_CE)

module hdd (
    input  wire        CLK_14M,
    input  wire        BUS_CE,        // 1-tick qualified PHI0 end-of-cycle commit pulse
    input  wire        IO_SELECT,     // $C700-$C7FF firmware ROM
    input  wire        DEVICE_SELECT, // $C0F0-$C0FF device registers
    input  wire        RESET,
    input  wire [15:0] A,
    input  wire        RD,            // 1 = CPU read (~cpu_we), 0 = CPU write
    input  wire  [7:0] D_IN,
    output wire  [7:0] D_OUT,
    output wire [15:0] sector,
    output reg         hdd_read,
    output reg         hdd_write,
    input  wire        hdd_mounted,
    input  wire        hdd_protect,
    input  wire  [8:0] ram_addr,
    input  wire  [7:0] ram_di,
    output reg   [7:0] ram_do,
    input  wire        ram_we
);

    localparam [7:0] PRODOS_COMMAND_STATUS   = 8'h00;
    localparam [7:0] PRODOS_COMMAND_READ     = 8'h01;
    localparam [7:0] PRODOS_COMMAND_WRITE    = 8'h02;
    localparam [7:0] PRODOS_STATUS_NO_DEVICE = 8'h28;
    localparam [7:0] PRODOS_STATUS_PROTECT   = 8'h2B;
    localparam [7:0] PRODOS_UNIT_S7D1        = 8'h70;

    wire _unused_a = &{1'b0, A[15:8]};

    // Interface registers
    reg [7:0] reg_status;
    reg [7:0] reg_command;
    reg [7:0] reg_unit;
    reg [7:0] reg_mem_l;
    reg [7:0] reg_mem_h;
    reg [7:0] reg_block_l;
    reg [7:0] reg_block_h;
    reg [8:0] sec_addr;

    assign sector = {reg_block_h, reg_block_l};

    // Replicated single-clock simple-dual-port M10Ks (1W+1R each, reset-free)
    (* ramstyle = "M10K, no_rw_check" *) reg [7:0] sector_buf_hps [0:511];
    (* ramstyle = "M10K, no_rw_check" *) reg [7:0] sector_buf_cpu [0:511];
    reg [7:0] cpu_sec_q;

    wire       cpu_buf_we = !RESET && BUS_CE && DEVICE_SELECT && !RD && (A[3:0] == 4'h8);
    wire       buf_we     = ram_we | cpu_buf_we;
    wire [8:0] buf_waddr  = ram_we ? ram_addr : sec_addr;
    wire [7:0] buf_wdata  = ram_we ? ram_di   : D_IN;

    always @(posedge CLK_14M) begin
        if (buf_we)
            sector_buf_hps[buf_waddr] <= buf_wdata;
        ram_do <= sector_buf_hps[ram_addr];
    end

    always @(posedge CLK_14M) begin
        if (buf_we)
            sector_buf_cpu[buf_waddr] <= buf_wdata;
        cpu_sec_q <= sector_buf_cpu[sec_addr];
    end

    // 256-byte Slot 7 firmware ROM ($C700-$C7FF), reset-free synchronous M10K
    (* ramstyle = "M10K" *) reg [7:0] boot_rom [0:255];
    reg [7:0] rom_dout;

    always @(posedge CLK_14M) begin
        rom_dout <= boot_rom[A[7:0]];
    end

    initial begin
        hdd_read    = 1'b0;
        hdd_write   = 1'b0;
        reg_status  = 8'h00;
        reg_command = 8'h00;
        reg_unit    = 8'h00;
        reg_mem_l   = 8'h00;
        reg_mem_h   = 8'h00;
        reg_block_l = 8'h00;
        reg_block_h = 8'h00;
        sec_addr    = 9'd0;

        boot_rom[8'h00] = 8'hA9; boot_rom[8'h01] = 8'h20; boot_rom[8'h02] = 8'hA9; boot_rom[8'h03] = 8'h00; boot_rom[8'h04] = 8'hA9; boot_rom[8'h05] = 8'h03; boot_rom[8'h06] = 8'hA9; boot_rom[8'h07] = 8'h3C;
        boot_rom[8'h08] = 8'hD0; boot_rom[8'h09] = 8'h08; boot_rom[8'h0A] = 8'h38; boot_rom[8'h0B] = 8'hB0; boot_rom[8'h0C] = 8'h01; boot_rom[8'h0D] = 8'h18; boot_rom[8'h0E] = 8'hB0; boot_rom[8'h0F] = 8'h79;
        boot_rom[8'h10] = 8'h90; boot_rom[8'h11] = 8'h15; boot_rom[8'h12] = 8'hA9; boot_rom[8'h13] = 8'h00; boot_rom[8'h14] = 8'h8D; boot_rom[8'h15] = 8'hF2; boot_rom[8'h16] = 8'hC0; boot_rom[8'h17] = 8'hA9;
        boot_rom[8'h18] = 8'h70; boot_rom[8'h19] = 8'h8D; boot_rom[8'h1A] = 8'hF3; boot_rom[8'h1B] = 8'hC0; boot_rom[8'h1C] = 8'hAD; boot_rom[8'h1D] = 8'hF0; boot_rom[8'h1E] = 8'hC0; boot_rom[8'h1F] = 8'h6E;
        boot_rom[8'h20] = 8'hF1; boot_rom[8'h21] = 8'hC0; boot_rom[8'h22] = 8'h90; boot_rom[8'h23] = 8'h42; boot_rom[8'h24] = 8'h4C; boot_rom[8'h25] = 8'h00; boot_rom[8'h26] = 8'hC6; boot_rom[8'h27] = 8'h68;
        boot_rom[8'h28] = 8'h85; boot_rom[8'h29] = 8'h46; boot_rom[8'h2A] = 8'h69; boot_rom[8'h2B] = 8'h03; boot_rom[8'h2C] = 8'hA8; boot_rom[8'h2D] = 8'h68; boot_rom[8'h2E] = 8'h85; boot_rom[8'h2F] = 8'h47;
        boot_rom[8'h30] = 8'h69; boot_rom[8'h31] = 8'h00; boot_rom[8'h32] = 8'h48; boot_rom[8'h33] = 8'h98; boot_rom[8'h34] = 8'h48; boot_rom[8'h35] = 8'hA0; boot_rom[8'h36] = 8'h01; boot_rom[8'h37] = 8'hB1;
        boot_rom[8'h38] = 8'h46; boot_rom[8'h39] = 8'h85; boot_rom[8'h3A] = 8'h42; boot_rom[8'h3B] = 8'hC8; boot_rom[8'h3C] = 8'hB1; boot_rom[8'h3D] = 8'h46; boot_rom[8'h3E] = 8'h85; boot_rom[8'h3F] = 8'h45;
        boot_rom[8'h40] = 8'hC8; boot_rom[8'h41] = 8'hB1; boot_rom[8'h42] = 8'h46; boot_rom[8'h43] = 8'h85; boot_rom[8'h44] = 8'h46; boot_rom[8'h45] = 8'hA0; boot_rom[8'h46] = 8'h01; boot_rom[8'h47] = 8'hB1;
        boot_rom[8'h48] = 8'h45; boot_rom[8'h49] = 8'h85; boot_rom[8'h4A] = 8'h43; boot_rom[8'h4B] = 8'hC8; boot_rom[8'h4C] = 8'hB1; boot_rom[8'h4D] = 8'h45; boot_rom[8'h4E] = 8'h85; boot_rom[8'h4F] = 8'h44;
        boot_rom[8'h50] = 8'hC8; boot_rom[8'h51] = 8'hB1; boot_rom[8'h52] = 8'h45; boot_rom[8'h53] = 8'h48; boot_rom[8'h54] = 8'hC8; boot_rom[8'h55] = 8'hB1; boot_rom[8'h56] = 8'h45; boot_rom[8'h57] = 8'h48;
        boot_rom[8'h58] = 8'hC8; boot_rom[8'h59] = 8'hB1; boot_rom[8'h5A] = 8'h45; boot_rom[8'h5B] = 8'h85; boot_rom[8'h5C] = 8'h47; boot_rom[8'h5D] = 8'h68; boot_rom[8'h5E] = 8'h85; boot_rom[8'h5F] = 8'h46;
        boot_rom[8'h60] = 8'h68; boot_rom[8'h61] = 8'h85; boot_rom[8'h62] = 8'h45; boot_rom[8'h63] = 8'hC8; boot_rom[8'h64] = 8'hD0; boot_rom[8'h65] = 8'h23; boot_rom[8'h66] = 8'hA9; boot_rom[8'h67] = 8'h70;
        boot_rom[8'h68] = 8'h85; boot_rom[8'h69] = 8'h43; boot_rom[8'h6A] = 8'hA9; boot_rom[8'h6B] = 8'h00; boot_rom[8'h6C] = 8'h85; boot_rom[8'h6D] = 8'h44; boot_rom[8'h6E] = 8'h85; boot_rom[8'h6F] = 8'h46;
        boot_rom[8'h70] = 8'h85; boot_rom[8'h71] = 8'h47; boot_rom[8'h72] = 8'hA9; boot_rom[8'h73] = 8'h08; boot_rom[8'h74] = 8'h85; boot_rom[8'h75] = 8'h45; boot_rom[8'h76] = 8'hA9; boot_rom[8'h77] = 8'h01;
        boot_rom[8'h78] = 8'h85; boot_rom[8'h79] = 8'h42; boot_rom[8'h7A] = 8'h20; boot_rom[8'h7B] = 8'h89; boot_rom[8'h7C] = 8'hC7; boot_rom[8'h7D] = 8'hB0; boot_rom[8'h7E] = 8'hA5; boot_rom[8'h7F] = 8'h2C;
        boot_rom[8'h80] = 8'h61; boot_rom[8'h81] = 8'hC0; boot_rom[8'h82] = 8'h30; boot_rom[8'h83] = 8'hA0; boot_rom[8'h84] = 8'hA2; boot_rom[8'h85] = 8'h70; boot_rom[8'h86] = 8'h4C; boot_rom[8'h87] = 8'h01;
        boot_rom[8'h88] = 8'h08; boot_rom[8'h89] = 8'h18; boot_rom[8'h8A] = 8'hA5; boot_rom[8'h8B] = 8'h43; boot_rom[8'h8C] = 8'h8D; boot_rom[8'h8D] = 8'hF3; boot_rom[8'h8E] = 8'hC0; boot_rom[8'h8F] = 8'hA5;
        boot_rom[8'h90] = 8'h44; boot_rom[8'h91] = 8'h8D; boot_rom[8'h92] = 8'hF4; boot_rom[8'h93] = 8'hC0; boot_rom[8'h94] = 8'hA5; boot_rom[8'h95] = 8'h45; boot_rom[8'h96] = 8'h8D; boot_rom[8'h97] = 8'hF5;
        boot_rom[8'h98] = 8'hC0; boot_rom[8'h99] = 8'hA5; boot_rom[8'h9A] = 8'h46; boot_rom[8'h9B] = 8'h8D; boot_rom[8'h9C] = 8'hF6; boot_rom[8'h9D] = 8'hC0; boot_rom[8'h9E] = 8'hA5; boot_rom[8'h9F] = 8'h47;
        boot_rom[8'hA0] = 8'h8D; boot_rom[8'hA1] = 8'hF7; boot_rom[8'hA2] = 8'hC0; boot_rom[8'hA3] = 8'hA5; boot_rom[8'hA4] = 8'h42; boot_rom[8'hA5] = 8'h8D; boot_rom[8'hA6] = 8'hF2; boot_rom[8'hA7] = 8'hC0;
        boot_rom[8'hA8] = 8'hC9; boot_rom[8'hA9] = 8'h02; boot_rom[8'hAA] = 8'hD0; boot_rom[8'hAB] = 8'h03; boot_rom[8'hAC] = 8'h20; boot_rom[8'hAD] = 8'hDE; boot_rom[8'hAE] = 8'hC7; boot_rom[8'hAF] = 8'hAD;
        boot_rom[8'hB0] = 8'hF0; boot_rom[8'hB1] = 8'hC0; boot_rom[8'hB2] = 8'h48; boot_rom[8'hB3] = 8'hA5; boot_rom[8'hB4] = 8'h42; boot_rom[8'hB5] = 8'hC9; boot_rom[8'hB6] = 8'h01; boot_rom[8'hB7] = 8'hD0;
        boot_rom[8'hB8] = 8'h03; boot_rom[8'hB9] = 8'h20; boot_rom[8'hBA] = 8'hC1; boot_rom[8'hBB] = 8'hC7; boot_rom[8'hBC] = 8'h6E; boot_rom[8'hBD] = 8'hF1; boot_rom[8'hBE] = 8'hC0; boot_rom[8'hBF] = 8'h68;
        boot_rom[8'hC0] = 8'h60; boot_rom[8'hC1] = 8'h98; boot_rom[8'hC2] = 8'h48; boot_rom[8'hC3] = 8'hA0; boot_rom[8'hC4] = 8'h00; boot_rom[8'hC5] = 8'hAD; boot_rom[8'hC6] = 8'hF8; boot_rom[8'hC7] = 8'hC0;
        boot_rom[8'hC8] = 8'h91; boot_rom[8'hC9] = 8'h44; boot_rom[8'hCA] = 8'hC8; boot_rom[8'hCB] = 8'hD0; boot_rom[8'hCC] = 8'hF8; boot_rom[8'hCD] = 8'hE6; boot_rom[8'hCE] = 8'h45; boot_rom[8'hCF] = 8'hA0;
        boot_rom[8'hD0] = 8'h00; boot_rom[8'hD1] = 8'hAD; boot_rom[8'hD2] = 8'hF8; boot_rom[8'hD3] = 8'hC0; boot_rom[8'hD4] = 8'h91; boot_rom[8'hD5] = 8'h44; boot_rom[8'hD6] = 8'hC8; boot_rom[8'hD7] = 8'hD0;
        boot_rom[8'hD8] = 8'hF8; boot_rom[8'hD9] = 8'hC6; boot_rom[8'hDA] = 8'h45; boot_rom[8'hDB] = 8'h68; boot_rom[8'hDC] = 8'hA8; boot_rom[8'hDD] = 8'h60; boot_rom[8'hDE] = 8'h98; boot_rom[8'hDF] = 8'h48;
        boot_rom[8'hE0] = 8'hA0; boot_rom[8'hE1] = 8'h00; boot_rom[8'hE2] = 8'hB1; boot_rom[8'hE3] = 8'h44; boot_rom[8'hE4] = 8'h8D; boot_rom[8'hE5] = 8'hF8; boot_rom[8'hE6] = 8'hC0; boot_rom[8'hE7] = 8'hC8;
        boot_rom[8'hE8] = 8'hD0; boot_rom[8'hE9] = 8'hF8; boot_rom[8'hEA] = 8'hE6; boot_rom[8'hEB] = 8'h45; boot_rom[8'hEC] = 8'hA0; boot_rom[8'hED] = 8'h00; boot_rom[8'hEE] = 8'hB1; boot_rom[8'hEF] = 8'h44;
        boot_rom[8'hF0] = 8'h8D; boot_rom[8'hF1] = 8'hF8; boot_rom[8'hF2] = 8'hC0; boot_rom[8'hF3] = 8'hC8; boot_rom[8'hF4] = 8'hD0; boot_rom[8'hF5] = 8'hF8; boot_rom[8'hF6] = 8'hC6; boot_rom[8'hF7] = 8'h45;
        boot_rom[8'hF8] = 8'h68; boot_rom[8'hF9] = 8'hA8; boot_rom[8'hFA] = 8'h60; boot_rom[8'hFB] = 8'h00; boot_rom[8'hFC] = 8'hFF; boot_rom[8'hFD] = 8'h7F; boot_rom[8'hFE] = 8'hD7; boot_rom[8'hFF] = 8'h0A;
    end

    // Combinational ProDOS command result for $C0F0 read
    wire unit_ok = hdd_mounted && (reg_unit == PRODOS_UNIT_S7D1);
    reg [7:0] cmd_dout;
    always @(*) begin
        case (reg_command)
            PRODOS_COMMAND_STATUS: cmd_dout = unit_ok ? 8'h00 : PRODOS_STATUS_NO_DEVICE;
            PRODOS_COMMAND_READ:   cmd_dout = unit_ok ? 8'h00 : PRODOS_STATUS_NO_DEVICE;
            PRODOS_COMMAND_WRITE: begin
                if (!unit_ok)
                    cmd_dout = PRODOS_STATUS_NO_DEVICE;
                else if (hdd_protect)
                    cmd_dout = PRODOS_STATUS_PROTECT;
                else
                    cmd_dout = 8'h00;
            end
            default: cmd_dout = 8'hFF;
        endcase
    end

    // Combinational CPU data output
    reg [7:0] dout_mux;
    always @(*) begin
        if (DEVICE_SELECT && RD) begin
            case (A[3:0])
                4'h0: dout_mux = cmd_dout;
                4'h1: dout_mux = reg_status;
                4'h2: dout_mux = reg_command;
                4'h3: dout_mux = reg_unit;
                4'h4: dout_mux = reg_mem_l;
                4'h5: dout_mux = reg_mem_h;
                4'h6: dout_mux = reg_block_l;
                4'h7: dout_mux = reg_block_h;
                4'h8: dout_mux = cpu_sec_q;
                default: dout_mux = 8'hFF;
            endcase
        end else if (IO_SELECT && RD) begin
            dout_mux = rom_dout;
        end else begin
            dout_mux = 8'hFF;
        end
    end
    assign D_OUT = dout_mux;

    // CPU register and command state machine (qualified on BUS_CE)
    always @(posedge CLK_14M) begin
        hdd_read  <= 1'b0;
        hdd_write <= 1'b0;

        if (RESET) begin
            reg_status  <= 8'h00;
            reg_command <= 8'h00;
            reg_unit    <= 8'h00;
            reg_mem_l   <= 8'h00;
            reg_mem_h   <= 8'h00;
            reg_block_l <= 8'h00;
            reg_block_h <= 8'h00;
            sec_addr    <= 9'd0;
        end else if (BUS_CE && DEVICE_SELECT) begin
            if (RD) begin
                case (A[3:0])
                    4'h0: begin
                        sec_addr <= 9'd0;
                        case (reg_command)
                            PRODOS_COMMAND_STATUS: begin
                                reg_status <= unit_ok ? 8'h00 : 8'h01;
                            end
                            PRODOS_COMMAND_READ: begin
                                if (unit_ok) begin
                                    reg_status <= 8'h00;
                                    hdd_read   <= 1'b1;
                                end else begin
                                    reg_status <= 8'h01;
                                end
                            end
                            PRODOS_COMMAND_WRITE: begin
                                if (!unit_ok || hdd_protect) begin
                                    reg_status <= 8'h01;
                                end else begin
                                    reg_status <= 8'h00;
                                    hdd_write  <= 1'b1;
                                end
                            end
                            default: ;
                        endcase
                    end
                    4'h8: sec_addr <= sec_addr + 9'd1;
                    default: ;
                endcase
            end else begin
                case (A[3:0])
                    4'h2: begin
                        reg_command <= D_IN;
                        sec_addr    <= 9'd0;
                    end
                    4'h3: reg_unit    <= D_IN;
                    4'h4: reg_mem_l   <= D_IN;
                    4'h5: reg_mem_h   <= D_IN;
                    4'h6: reg_block_l <= D_IN;
                    4'h7: reg_block_h <= D_IN;
                    4'h8: sec_addr    <= sec_addr + 9'd1;
                    default: ;
                endcase
            end
        end
    end

endmodule
