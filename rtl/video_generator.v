`timescale 1ns / 1ps

//-----------------------------------------------------------------------------
//
// Apple II/e Video Generation Logic
//
// György Szombathelyi
//
// Original Apple II+ Video Generation Logic by
// Stephen A. Edwards, sedwards@cs.columbia.edu
//
// This takes data from memory and various mode switches to produce the
// lookup address in the video ROM, and the result is fed to the video shift
// register.
//
// Based on the book Understanding the Apple IIe by Jim Sather
//
//-----------------------------------------------------------------------------

module video_generator(
input wire        CLK_14M,    // 14.31818 MHz master clock
input wire        CLK_7M,
input wire        ALTCHAR,
input wire        ROMSWITCH,
input wire        GR2,
input wire        SEGA,
input wire        SEGB,
input wire        SEGC,
input wire        WNDW_N,
input wire [7:0]  DL,         // Data from RAM
input wire        LDPS_N,

// load different video roms
input wire [24:0] ioctl_addr,
input wire [7:0]  ioctl_data,
input wire        ioctl_wr,

input wire        FLASH_CLK,  // Low-frequency flashing text clock
output wire       VIDEO,
input wire [9:0]  ss_addr,
input wire [63:0] ss_wdata,
input wire        ss_wren,
input wire        machine_ce,
output wire [63:0] ss_rdata,
input wire [12:0] font_b_addr,
output reg [7:0]  font_b_dout
);

// IIe signals
wire [11:0] video_rom_addr;
wire [7:0]  video_rom_out;
reg  [7:0]  video_shiftreg;

wire [12:0] video_rom_input_addr;

  //---------------------------------------------------------------------------
  //
  // Apple II/e Video generator circuit
  //
  // Chapter 8 of Understanding the Apple II by Jim Sather
  //
  //---------------------------------------------------------------------------
  assign video_rom_addr = {GR2,
                           DL[7] | (~GR2 & DL[6] & FLASH_CLK & ~ALTCHAR),
                           DL[6] & (ALTCHAR | GR2 | DL[7]),
                           DL[5:0], SEGC, SEGB, SEGA};

  assign video_rom_input_addr = ioctl_wr ? ioctl_addr[12:0]
                                         : {ROMSWITCH, video_rom_addr};

  // Dual-port M10K video/character ROM (Port A: video scanout + ioctl load;
  // Port B: synchronous font lookup).
  (* ramstyle = "M10K" *) reg [7:0] video_rom [0:8191];
  reg [7:0] video_rom_raw;
  reg       video_rom_bypass;
  reg [7:0] video_rom_bypass_d;
  initial begin
    $readmemh("rtl/roms/video2.hex", video_rom);
    video_rom_bypass   = 1'b0;
    video_rom_bypass_d = 8'h00;
  end

  always @(posedge CLK_14M) begin
    if (machine_ce && ioctl_wr)
      video_rom[video_rom_input_addr] <= ioctl_data;
    video_rom_raw <= video_rom[video_rom_input_addr];
  end

  always @(posedge CLK_14M) begin
    video_rom_bypass   <= machine_ce && ioctl_wr;
    video_rom_bypass_d <= ioctl_data;
  end

  always @(posedge CLK_14M) begin
    font_b_dout <= video_rom[font_b_addr];
  end

  assign video_rom_out = video_rom_bypass ? video_rom_bypass_d : video_rom_raw;

  always @(posedge CLK_14M) begin
    if (ss_wren && (ss_addr == 10'd7)) begin
      video_shiftreg <= ss_wdata[15:8];
    end
    else if (machine_ce && CLK_7M == 1'b0) begin
      if (LDPS_N == 1'b0) begin
        // load
        if (WNDW_N == 1'b1) begin
          video_shiftreg <= {8{1'b1}};
        end
        else begin
          video_shiftreg <= video_rom_out;
        end
      end
      else begin
        // shift
        video_shiftreg <= {video_shiftreg[0], video_shiftreg[7:1]};
      end
    end
  end

  assign VIDEO = ~video_shiftreg[0];
  assign ss_rdata = (ss_addr == 10'd7) ?
                    {48'd0, video_shiftreg, 8'd0} : 64'd0;

  wire _unused_ok = &{1'b0, ioctl_addr[24:13], ss_wdata[63:16], ss_wdata[7:0]};

endmodule
