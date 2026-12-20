// Reset-free synchronous Cyclone V M10K dual-port RAM.
// TRUE_DUAL_PORT=1: Port A R/W + Port B R/W (16 KB track buffers).
// TRUE_DUAL_PORT=0: Port A W   + Port B R   (4 KB WOZ metadata buffer).

module woz_bram #(
    parameter width_a = 8,
    parameter widthad_a = 14,
    parameter TRUE_DUAL_PORT = 1,
    parameter init_file = ""
) (
    input  wire                 clock_a,
    input  wire                 wren_a,
    input  wire [widthad_a-1:0] address_a,
    input  wire [width_a-1:0]   data_a,
    output wire [width_a-1:0]   q_a,

    input  wire                 clock_b,
    input  wire                 wren_b,
    input  wire [widthad_a-1:0] address_b,
    input  wire [width_a-1:0]   data_b,
    output wire [width_a-1:0]   q_b
);

    generate
        if (TRUE_DUAL_PORT != 0) begin : gen_tdp
`ifdef VERILATOR
            reg [width_a-1:0] mem [0:(1<<widthad_a)-1];
            reg [width_a-1:0] q_a_r;
            reg [width_a-1:0] q_b_r;
            wire unused_tdp = &{1'b0, clock_b};

            initial begin
                if (init_file != "")
                    $readmemh(init_file, mem);
            end

            always @(posedge clock_a) begin
                if (wren_a)
                    mem[address_a] <= data_a;
                else if (wren_b)
                    mem[address_b] <= data_b;
                q_a_r <= mem[address_a];
                q_b_r <= mem[address_b];
            end
            assign q_a = q_a_r;
            assign q_b = q_b_r;
`else
            altsyncram #(
                .operation_mode("BIDIR_DUAL_PORT"),
                .width_a(width_a),
                .widthad_a(widthad_a),
                .numwords_a(1 << widthad_a),
                .width_b(width_a),
                .widthad_b(widthad_a),
                .numwords_b(1 << widthad_a),
                .lpm_type("altsyncram"),
                .width_byteena_a(1),
                .width_byteena_b(1),
                .outdata_reg_a("UNREGISTERED"),
                .outdata_reg_b("UNREGISTERED"),
                .outdata_aclr_a("NONE"),
                .outdata_aclr_b("NONE"),
                .address_reg_b("CLOCK1"),
                .indata_reg_b("CLOCK1"),
                .wrcontrol_wraddress_reg_b("CLOCK1"),
                .init_file(init_file),
                .intended_device_family("Cyclone V"),
                .ram_block_type("M10K"),
                .read_during_write_mode_port_a("NEW_DATA_NO_NBE_READ"),
                .read_during_write_mode_port_b("NEW_DATA_NO_NBE_READ")
            ) ram_tdp (
                .clock0(clock_a),
                .clock1(clock_b),
                .wren_a(wren_a),
                .address_a(address_a),
                .data_a(data_a),
                .q_a(q_a),
                .wren_b(wren_b),
                .address_b(address_b),
                .data_b(data_b),
                .q_b(q_b),
                .aclr0(1'b0),
                .aclr1(1'b0),
                .addressstall_a(1'b0),
                .addressstall_b(1'b0),
                .byteena_a(1'b1),
                .byteena_b(1'b1),
                .clocken0(1'b1),
                .clocken1(1'b1),
                .clocken2(1'b1),
                .clocken3(1'b1),
                .eccstatus(),
                .rden_a(1'b1),
                .rden_b(1'b1)
            );
`endif
        end else begin : gen_sdp
            (* ramstyle = "M10K" *) reg [width_a-1:0] mem [0:(1<<widthad_a)-1];
            reg [width_a-1:0] q_b_r;
            wire unused_sdp = &{1'b0, clock_b, wren_b, data_b};

            initial begin
                if (init_file != "")
                    $readmemh(init_file, mem);
            end

            always @(posedge clock_a) begin
                if (wren_a)
                    mem[address_a] <= data_a;
                q_b_r <= mem[address_b];
            end
            assign q_a = {width_a{1'b0}};
            assign q_b = q_b_r;
        end
    endgenerate

endmodule
