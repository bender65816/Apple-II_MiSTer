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
    output reg  [width_a-1:0]   q_a,

    input  wire                 clock_b,
    input  wire                 wren_b,
    input  wire [widthad_a-1:0] address_b,
    input  wire [width_a-1:0]   data_b,
    output reg  [width_a-1:0]   q_b
);

    (* ramstyle = "M10K" *) reg [width_a-1:0] mem [0:(1<<widthad_a)-1];

    initial begin
        if (init_file != "")
            $readmemh(init_file, mem);
    end

    generate
        if (TRUE_DUAL_PORT != 0) begin : gen_tdp
            always @(posedge clock_a) begin
                if (wren_a)
                    mem[address_a] <= data_a;
                q_a <= mem[address_a];
            end

            always @(posedge clock_b) begin
                if (wren_b)
                    mem[address_b] <= data_b;
                q_b <= mem[address_b];
            end
        end else begin : gen_sdp
            wire unused_sdp = &{1'b0, clock_b, wren_b, data_b};
            always @(posedge clock_a) begin
                if (wren_a)
                    mem[address_a] <= data_a;
                q_a <= {width_a{1'b0}};
                q_b <= mem[address_b];
            end
        end
    endgenerate

endmodule
