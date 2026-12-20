// 5.25" bit-cell period in 14.31818 MHz clocks (integer clocks + thousandths),
// shared by flux_drive (read timing) and disk_ii_woz (write timing).
//
// Reference: Apple Disk II Controller (Jim Sather, Understanding the Apple IIe,
// Ch. 9) and WOZ 2.1 Disk Image Reference (INFO optimal_bit_timing in 125 ns ticks).
//
// For recorded bitstream tracks (45k..71k bits), cell = 2,863,636 / bit_count
// keeps each 300 RPM revolution at 200 ms and avoids integer CPU-cycle byte
// phase-lock on non-standard timing disks. When bit_count is absent or outside
// that window (unmapped or FLUX tracks), fallback uses timing * 7/4 + 0.5 clocks.

module woz_cell525 (
    input  wire        clk,
    input  wire [7:0]  timing,
    input  wire [31:0] bit_count,
    output reg  [5:0]  cell_base,
    output reg  [9:0]  cell_step,
    output reg  [5:0]  half_base,
    output reg  [9:0]  half_step
);

    wire        bits_ok    = (bit_count >= 32'd45000) && (bit_count <= 32'd71000);
    wire [5:0]  eff_timing = (timing >= 8'd16 && timing <= 8'd35) ? timing[5:0] : 6'd32;
    wire [8:0]  t7_plus2   = ({eff_timing, 3'b000} - {3'b000, eff_timing}) + 9'd2;
    wire [15:0] fb_q1024   = {t7_plus2[7:0], 8'd0};

    // Piecewise-linear Q7.10 reciprocal of 2,863,636 * 1024 / bit_count across
    // 2048-bit bins (bit_count[16:11] in 21..34), using 0-DSP shift-add interpolation.
    reg [16:0] q0_val;
    reg [7:0]  s_val;
    always @(*) begin
        case (bit_count[16:11])
            6'd21:   begin q0_val = 17'd68168; s_val = 8'd194; end
            6'd22:   begin q0_val = 17'd65069; s_val = 8'd177; end
            6'd23:   begin q0_val = 17'd62239; s_val = 8'd162; end
            6'd24:   begin q0_val = 17'd59645; s_val = 8'd149; end
            6'd25:   begin q0_val = 17'd57259; s_val = 8'd138; end
            6'd26:   begin q0_val = 17'd55056; s_val = 8'd128; end
            6'd27:   begin q0_val = 17'd53016; s_val = 8'd118; end
            6'd28:   begin q0_val = 17'd51122; s_val = 8'd110; end
            6'd29:   begin q0_val = 17'd49359; s_val = 8'd103; end
            6'd30:   begin q0_val = 17'd47713; s_val = 8'd96;  end
            6'd31:   begin q0_val = 17'd46174; s_val = 8'd90;  end
            6'd32:   begin q0_val = 17'd44730; s_val = 8'd85;  end
            6'd33:   begin q0_val = 17'd43374; s_val = 8'd80;  end
            default: begin q0_val = 17'd42098; s_val = 8'd75;  end
        endcase
    end

    wire [6:0]  dx7 = bit_count[10:4];
    wire [14:0] s_mul_dx = (dx7[0] ? {7'd0, s_val}       : 15'd0)
                         + (dx7[1] ? {6'd0, s_val, 1'b0} : 15'd0)
                         + (dx7[2] ? {5'd0, s_val, 2'd0} : 15'd0)
                         + (dx7[3] ? {4'd0, s_val, 3'd0} : 15'd0)
                         + (dx7[4] ? {3'd0, s_val, 4'd0} : 15'd0)
                         + (dx7[5] ? {2'd0, s_val, 5'd0} : 15'd0)
                         + (dx7[6] ? {1'd0, s_val, 6'd0} : 15'd0);

    wire [16:0] ph_raw   = q0_val - {5'd0, s_mul_dx[14:3]};
    // Cap at 62.999 clocks so +1 fractional carry fits in 6-bit bit_timer.
    wire [15:0] ph_q1024 = (ph_raw > 17'd64511) ? 16'd64511 : ph_raw[15:0];
    wire [15:0] q1024    = bits_ok ? ph_q1024 : fb_q1024;
    wire [15:0] hq1024   = {1'b0, q1024[15:1]};

    // Exact 1000/1024 = 125/128 = 1 - 3/128 fractional conversion to thousandths.
    wire [9:0]  f_cell    = q1024[9:0];
    wire [11:0] f_cell_x3 = {2'b00, f_cell} + {1'b0, f_cell, 1'b0};
    wire [9:0]  f_half    = hq1024[9:0];
    wire [11:0] f_half_x3 = {2'b00, f_half} + {1'b0, f_half, 1'b0};

    wire unused_ok = &{1'b0, t7_plus2[8], s_mul_dx[2:0], f_cell_x3[6:0], f_half_x3[6:0]};

    initial begin
        cell_base = 6'd56;
        cell_step = 10'd500;
        half_base = 6'd28;
        half_step = 10'd250;
    end

    always @(posedge clk) begin
        cell_base <= q1024[15:10];
        cell_step <= f_cell - {5'd0, f_cell_x3[11:7]};
        half_base <= hq1024[15:10];
        half_step <= f_half - {5'd0, f_half_x3[11:7]};
    end

endmodule
