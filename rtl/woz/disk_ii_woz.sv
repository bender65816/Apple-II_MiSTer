// Apple Disk II slot controller with shared dual-drive WOZ engine.
//
// Implements the Disk II $C0E0-$C0EF soft switches, 1 s motor-off holdover,
// P5A 16-sector slot boot PROM ($C600-$C6FF), and P6A Logic State Sequencer:
//
//   READ  (Q6=0, Q7=0) QA=0: shift each bit cell's flux pulse into LSB.
//                      QA=1: hold framed byte for one cell, arm on the next
//                            flux pulse, then reload {6'b0, 1'b1, bit} with
//                            an 8-clock bus hold matching sync-byte framing.
//   SENSE (Q6=1, Q7=0) shift write-protect sense into QA, discard flux pulses.
//   WRITE (Q7=1)       CPU write ($C0ED/$C0EF) loads shift register and starts
//                      write cell timer at half-cell phase; each cell boundary
//                      emits QA to the selected drive and shifts 0 into LSB.
//
// References:
// - Jim Sather, Understanding the Apple IIe, Ch. 9 (Disk II Controller, P5A/P6A)
// - WOZ 1.0 and WOZ 2.1 Disk Image Reference specifications

module disk_ii_woz (
    input  wire        CLK_14M,
    input  logic       DISK_CE,
    input  wire        RESET,          // Warm reset: soft switches + LSS
    input  wire        DD_RESET,       // Cold / OSD reset: drives + WOZ engine
    input  wire        PHASE_ZERO,     // 1 MHz PHI0 phase clock
    input  wire        IO_SELECT,      // $C600-$C6FF slot PROM select
    input  wire        DEVICE_SELECT,  // $C0E0-$C0EF soft-switch select
    input  wire        WE,             // CPU write enable
    input  wire [15:0] A,
    input  wire [7:0]  D_IN,
    output wire [7:0]  D_OUT,

    output wire        D1_ACTIVE,      // Motor active (with 1 s holdover), Drive 1
    output wire        D2_ACTIVE,      // Motor active (with 1 s holdover), Drive 2
    output wire        D1_MOTOR_ON,    // Immediate motor command tap, Drive 1
    output wire        D2_MOTOR_ON,    // Immediate motor command tap, Drive 2
    output wire        D1_STEP,        // Quarter-track head step pulse, Drive 1
    output wire        D2_STEP,        // Quarter-track head step pulse, Drive 2
    output wire        D1_TRACK0,      // Track-0 stopper pulse, Drive 1
    output wire        D2_TRACK0,      // Track-0 stopper pulse, Drive 2
    output wire        D1_IO,          // Read/write flux activity pulse, Drive 1
    output wire        D2_IO,          // Read/write flux activity pulse, Drive 2
    input  wire        D1_WP,          // OSD write-protect override, Drive 1
    input  wire        D2_WP,          // OSD write-protect override, Drive 2

    // HPS virtual SD block interfaces (Drive 0 = slot 0, Drive 1 = slot 2)
    output wire [31:0] SD_LBA0,
    output wire        SD_RD0,
    output wire        SD_WR0,
    input  wire        SD_ACK0,
    output wire [7:0]  SD_BUFF_DIN0,
    output wire [5:0]  SD_BLK_CNT0,
    output wire [31:0] SD_LBA1,
    output wire        SD_RD1,
    output wire        SD_WR1,
    input  wire        SD_ACK1,
    output wire [7:0]  SD_BUFF_DIN1,
    output wire [5:0]  SD_BLK_CNT1,
    input  wire [13:0] SD_BUFF_ADDR,
    input  wire [7:0]  SD_BUFF_DOUT,
    input  wire        SD_BUFF_WR,
    input  wire        IMG_MOUNTED0,
    input  wire        IMG_MOUNTED1,
    input  wire        IMG_READONLY,
    input  wire [63:0] IMG_SIZE
);

    //=========================================================================
    // Soft Switches ($C0E0-$C0EF), Gated on DISK_CE
    //=========================================================================
    reg [3:0] motor_phase;
    reg       drive_on;
    reg       drive2_select;
    reg       q6;
    reg       q7;
    reg       phase_zero_d;

    localparam [23:0] SPINUP_TIME   = 24'd1000;     // ~70 us glitch filter
    localparam [23:0] SPINDOWN_TIME = 24'd14000000; // ~1 s motor holdover

    reg        motor_spinning;
    reg        motor_spinup_done;
    reg [23:0] motor_counter;

    reg        write_bit;
    reg        write_strobe;
    reg [5:0]  cell_timer;
    reg [9:0]  cell_frac;
    reg [7:0]  sr;
    reg        seq_armed;
    reg [7:0]  sr_stall;
    reg [3:0]  stall_cnt;
    reg        flux_seen;
    reg        prev_flux;

    initial begin
        motor_phase       = 4'b0000;
        drive_on          = 1'b0;
        drive2_select     = 1'b0;
        q6                = 1'b0;
        q7                = 1'b0;
        phase_zero_d      = 1'b0;
        motor_spinning    = 1'b0;
        motor_spinup_done = 1'b0;
        motor_counter     = 24'd0;
        write_bit         = 1'b0;
        write_strobe      = 1'b0;
        cell_timer        = 6'd56;
        cell_frac         = 10'd0;
        sr                = 8'h00;
        seq_armed         = 1'b0;
        sr_stall          = 8'h00;
        stall_cnt         = 4'd0;
        flux_seen         = 1'b0;
        prev_flux         = 1'b0;
    end

    always @(posedge CLK_14M) begin
        if (RESET) begin
            motor_phase   <= 4'b0000;
            drive_on      <= 1'b0;
            drive2_select <= 1'b0;
            q6            <= 1'b0;
            q7            <= 1'b0;
            phase_zero_d  <= 1'b0;
        end else if (DISK_CE) begin
            phase_zero_d <= PHASE_ZERO;
            if (DEVICE_SELECT) begin
                if (!A[3]) begin
                    motor_phase[A[2:1]] <= A[0];      // $C0E0-$C0E7
                end else begin
                    case (A[2:1])
                        2'b00: drive_on      <= A[0]; // $C0E8/$C0E9
                        2'b01: drive2_select <= A[0]; // $C0EA/$C0EB
                        2'b10: q6            <= A[0]; // $C0EC/$C0ED
                        2'b11: q7            <= A[0]; // $C0EE/$C0EF
                    endcase
                end
            end
        end
    end

    wire cycle_end      = DISK_CE && phase_zero_d && !PHASE_ZERO;
    wire data_write_sel = DEVICE_SELECT && WE && (A[3:2] == 2'b11) && A[0];
    wire q7_now         = (DEVICE_SELECT && (A[3:1] == 3'b111)) ? A[0] : q7;
    wire data_load      = cycle_end && data_write_sel && q7_now;

    //=========================================================================
    // Motor Spin-Up Filter & 1 s Holdover Timer, Gated on DISK_CE
    //=========================================================================
    always @(posedge CLK_14M) begin
        if (DD_RESET) begin
            motor_spinning    <= 1'b0;
            motor_spinup_done <= 1'b0;
            motor_counter     <= 24'd0;
        end else if (DISK_CE) begin
            if (drive_on) begin
                if (!motor_spinup_done) begin
                    if (motor_counter >= SPINUP_TIME) begin
                        motor_spinning    <= 1'b1;
                        motor_spinup_done <= 1'b1;
                        motor_counter     <= SPINDOWN_TIME;
                    end else begin
                        motor_counter <= motor_counter + 24'd1;
                    end
                end else begin
                    motor_spinning <= 1'b1;
                    motor_counter  <= SPINDOWN_TIME;
                end
            end else begin
                motor_spinup_done <= 1'b0;
                if (motor_counter != 24'd0)
                    motor_counter <= motor_counter - 24'd1;
                else
                    motor_spinning <= 1'b0;
            end
        end
    end

    wire drive_real_on = drive_on || motor_spinning;
    assign D1_ACTIVE   = drive_real_on && !drive2_select;
    assign D2_ACTIVE   = drive_real_on &&  drive2_select;
    assign D1_MOTOR_ON = drive_on      && !drive2_select;
    assign D2_MOTOR_ON = drive_on      &&  drive2_select;

    //=========================================================================
    // Dual 5.25" Drives + Single Shared WOZ Floppy Controller
    //=========================================================================
    wire        flux0,      flux1;
    wire        wp0,        wp1;
    wire [8:0]  qtrack0,    qtrack1;
    wire [5:0]  bit_timer0, bit_timer1;
    wire [5:0]  cell_base0, cell_base1;
    wire [9:0]  cell_step0, cell_step1;
    wire [13:0] bram_addr0, bram_addr1;
    wire [7:0]  wr_byte0,   wr_byte1;
    wire        wr_we0,     wr_we1;
    wire [13:0] wr_addr0,   wr_addr1;

    wire        mounted0,   mounted1;
    wire [31:0] bit_count0, bit_count1;
    wire [7:0]  bit_data0,  bit_data1;
    wire        load_done0, load_done1;
    wire        is_flux0,   is_flux1;
    wire [31:0] flux_size0, flux_size1;
    wire        ctrl_wp0,   ctrl_wp1;
    wire [7:0]  timing0,    timing1;

    // Quarter-track phase 2 anchors TMAP[0] (whole Track 0)
    wire [7:0] track_id0 = (qtrack0 >= 9'd2) ? (qtrack0[7:0] - 8'd2) : 8'd0;
    wire [7:0] track_id1 = (qtrack1 >= 9'd2) ? (qtrack1[7:0] - 8'd2) : 8'd0;

    flux_drive u_drive0 (
        .CLK_14M             (CLK_14M),
        .DISK_CE             (DISK_CE),
        .RESET               (DD_RESET),
        .PHASES              (!drive2_select ? motor_phase : 4'b0000),
        .MOTOR_ON            (motor_spinning && mounted0 && !drive2_select),
        .DISK_MOUNTED        (mounted0),
        .DISK_WP             (ctrl_wp0 || D1_WP || !mounted0),
        .FLUX_TRANSITION     (flux0),
        .WRITE_PROTECT       (wp0),
        .STEP_EVENT          (D1_STEP),
        .TRACK0_EVENT        (D1_TRACK0),
        .HEAD_QTRACK         (qtrack0),
        .BIT_TIMER_OUT       (bit_timer0),
        .BIT_CELL_BASE_OUT   (cell_base0),
        .BIT_CELL_STEP_OUT   (cell_step0),
        .TRACK_BIT_COUNT     (bit_count0),
        .TRACK_LOADED        (mounted0),
        .TRACK_LOAD_COMPLETE (load_done0),
        .BRAM_ADDR           (bram_addr0),
        .BRAM_DATA           (bit_data0),
        .OPTIMAL_BIT_TIMING  (timing0),
        .IS_FLUX_TRACK       (is_flux0),
        .FLUX_DATA_SIZE      (flux_size0),
        .WRITE_BIT           (write_bit),
        .WRITE_STROBE        (write_strobe && !drive2_select),
        .WRITE_MODE          (q7 && !drive2_select),
        .WRITE_BYTE_OUT      (wr_byte0),
        .WRITE_WE_OUT        (wr_we0),
        .WRITE_ADDR_OUT      (wr_addr0)
    );

    flux_drive u_drive1 (
        .CLK_14M             (CLK_14M),
        .DISK_CE             (DISK_CE),
        .RESET               (DD_RESET),
        .PHASES              (drive2_select ? motor_phase : 4'b0000),
        .MOTOR_ON            (motor_spinning && mounted1 && drive2_select),
        .DISK_MOUNTED        (mounted1),
        .DISK_WP             (ctrl_wp1 || D2_WP || !mounted1),
        .FLUX_TRANSITION     (flux1),
        .WRITE_PROTECT       (wp1),
        .STEP_EVENT          (D2_STEP),
        .TRACK0_EVENT        (D2_TRACK0),
        .HEAD_QTRACK         (qtrack1),
        .BIT_TIMER_OUT       (bit_timer1),
        .BIT_CELL_BASE_OUT   (cell_base1),
        .BIT_CELL_STEP_OUT   (cell_step1),
        .TRACK_BIT_COUNT     (bit_count1),
        .TRACK_LOADED        (mounted1),
        .TRACK_LOAD_COMPLETE (load_done1),
        .BRAM_ADDR           (bram_addr1),
        .BRAM_DATA           (bit_data1),
        .OPTIMAL_BIT_TIMING  (timing1),
        .IS_FLUX_TRACK       (is_flux1),
        .FLUX_DATA_SIZE      (flux_size1),
        .WRITE_BIT           (write_bit),
        .WRITE_STROBE        (write_strobe && drive2_select),
        .WRITE_MODE          (q7 && drive2_select),
        .WRITE_BYTE_OUT      (wr_byte1),
        .WRITE_WE_OUT        (wr_we1),
        .WRITE_ADDR_OUT      (wr_addr1)
    );

    woz_floppy_controller u_fdc (
        .clk                   (CLK_14M),
        .disk_ce               (DISK_CE),
        .reset                 (DD_RESET),

        .sd_lba0               (SD_LBA0),
        .sd_rd0                (SD_RD0),
        .sd_wr0                (SD_WR0),
        .sd_ack0               (SD_ACK0),
        .sd_buff_din0          (SD_BUFF_DIN0),
        .sd_blk_cnt0           (SD_BLK_CNT0),

        .sd_lba1               (SD_LBA1),
        .sd_rd1                (SD_RD1),
        .sd_wr1                (SD_WR1),
        .sd_ack1               (SD_ACK1),
        .sd_buff_din1          (SD_BUFF_DIN1),
        .sd_blk_cnt1           (SD_BLK_CNT1),

        .sd_buff_addr          (SD_BUFF_ADDR[8:0]),
        .sd_buff_blk           (SD_BUFF_ADDR[13:9]),
        .sd_buff_dout          (SD_BUFF_DOUT),
        .sd_buff_wr            (SD_BUFF_WR),

        .img_mounted0          (IMG_MOUNTED0),
        .img_mounted1          (IMG_MOUNTED1),
        .img_readonly          (IMG_READONLY),
        .img_size              (IMG_SIZE),
        .prefer_drv1           (drive2_select),

        .track_id0             (track_id0),
        .active0               (motor_spinning && !drive2_select),
        .disk_mounted0         (mounted0),
        .bit_count0            (bit_count0),
        .bit_addr0             (bram_addr0),
        .bit_data0             (bit_data0),
        .bit_data_in0          (wr_byte0),
        .bit_we0               (wr_we0),
        .bit_wr_addr0          (wr_addr0),
        .track_load_complete0  (load_done0),
        .is_flux_track0        (is_flux0),
        .flux_data_size0       (flux_size0),
        .disk_write_protected0 (ctrl_wp0),
        .optimal_bit_timing0   (timing0),

        .track_id1             (track_id1),
        .active1               (motor_spinning && drive2_select),
        .disk_mounted1         (mounted1),
        .bit_count1            (bit_count1),
        .bit_addr1             (bram_addr1),
        .bit_data1             (bit_data1),
        .bit_data_in1          (wr_byte1),
        .bit_we1               (wr_we1),
        .bit_wr_addr1          (wr_addr1),
        .track_load_complete1  (load_done1),
        .is_flux_track1        (is_flux1),
        .flux_data_size1       (flux_size1),
        .disk_write_protected1 (ctrl_wp1),
        .optimal_bit_timing1   (timing1)
    );

    //=========================================================================
    // Selected Drive View & P6A Logic State Sequencer (Gated on DISK_CE)
    //=========================================================================
    wire       sel_flux      = drive2_select ? flux1      : flux0;
    wire       sel_wp        = drive2_select ? wp1        : wp0;
    wire [5:0] sel_bit_timer = drive2_select ? bit_timer1 : bit_timer0;
    wire [5:0] sel_cell_base = drive2_select ? cell_base1 : cell_base0;
    wire [9:0] sel_cell_step = drive2_select ? cell_step1 : cell_step0;
    wire       drv_cell_end  = (sel_bit_timer == 6'd1);

    assign D1_IO = DISK_CE && !drive2_select && ((flux0 && drive_real_on) || write_strobe);
    assign D2_IO = DISK_CE &&  drive2_select && ((flux1 && drive_real_on) || write_strobe);

    wire        flux_edge      = sel_flux && !prev_flux;
    wire        sense_mode     = !q7 && q6;
    wire [10:0] cell_frac_sum  = {1'b0, cell_frac} + {1'b0, sel_cell_step};
    wire        cell_frac_wrap = (cell_frac_sum >= 11'd1000);

    always @(posedge CLK_14M) begin
        if (RESET) begin
            prev_flux    <= 1'b0;
            write_strobe <= 1'b0;
            sr           <= 8'h00;
            seq_armed    <= 1'b0;
            sr_stall     <= 8'h00;
            stall_cnt    <= 4'd0;
            flux_seen    <= 1'b0;
            cell_timer   <= 6'd56;
            cell_frac    <= 10'd0;
            write_bit    <= 1'b0;
        end else if (DISK_CE) begin
            prev_flux    <= sel_flux;
            write_strobe <= 1'b0;

            if (stall_cnt != 4'd0)
                stall_cnt <= stall_cnt - 4'd1;

            if (flux_edge)
                flux_seen <= 1'b1;

            if (data_load) begin
                sr         <= D_IN;
                cell_timer <= {1'b0, sel_cell_base[5:1]};
                cell_frac  <= 10'd0;
                seq_armed  <= 1'b0;
            end else if (sense_mode) begin
                sr        <= {8{sel_wp}};
                seq_armed <= 1'b0;
                if (drv_cell_end)
                    flux_seen <= 1'b0;
            end else if (q7 ? (cell_timer == 6'd1) : drv_cell_end) begin
                flux_seen <= 1'b0;
                if (q7) begin
                    if (cell_frac_wrap) begin
                        cell_timer <= sel_cell_base + 6'd1;
                        cell_frac  <= cell_frac_sum[9:0] - 10'd1000;
                    end else begin
                        cell_timer <= sel_cell_base;
                        cell_frac  <= cell_frac_sum[9:0];
                    end
                    write_bit    <= sr[7];
                    write_strobe <= 1'b1;
                    sr           <= {sr[6:0], 1'b0};
                    seq_armed    <= 1'b0;
                end else if (sr[7]) begin
                    if (!seq_armed) begin
                        seq_armed <= (flux_seen || flux_edge);
                    end else begin
                        seq_armed <= 1'b0;
                        sr        <= {6'b000000, 1'b1, (flux_seen || flux_edge)};
                        sr_stall  <= sr;
                        stall_cnt <= 4'd8;
                    end
                end else begin
                    sr        <= {sr[6:0], (flux_seen || flux_edge)};
                    seq_armed <= 1'b0;
                end
            end else if (q7) begin
                cell_timer <= cell_timer - 6'd1;
            end
        end
    end

    //=========================================================================
    // P5A Slot Boot PROM ($C600-$C6FF) & Data Bus Mux
    //=========================================================================
    wire [7:0] rom_dout;
    disk_ii_rom u_rom (
        .clk  (CLK_14M),
        .addr (A[7:0]),
        .dout (rom_dout)
    );

    wire [7:0] data_reg_vis = (stall_cnt != 4'd0) ? sr_stall : sr;
    assign D_OUT = IO_SELECT ? rom_dout : data_reg_vis;

    wire unused_ok = &{1'b0, A[15:8], qtrack0[8], qtrack1[8], cell_frac_sum[10]};

endmodule
