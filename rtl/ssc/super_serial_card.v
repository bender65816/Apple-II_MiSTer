// Apple II Super Serial Card (Slot 2)
// Reference: Apple II Super Serial Card Installation and Operating Manual
// (74LS279 $C800-$CFFF expansion ROM flip-flop, DIP SW1/SW2 readback at
// $C0n1/$C0n2, and R6551 ACIA at $C0n8-$C0nB).

/* verilator lint_off DECLFILENAME */
module superserial(
    input         IO_SELECT_N,
    input  [15:0] ADDRESS,
    input         RW_N,
    input         IO_STROBE_N,
    output        IRQ_N,
    input         RESET,
    input         CLK_50M,
    input         CLK_14M,
    input         CLK_2M,
    input         PH_2,
    input         BUS_CE,
    input         DEVICE_SELECT_N,
    input  [7:0]  DATA_IN,
    output [7:0]  DATA_OUT,
    output        ROM_EN,

    // serial pass through to the framework
    input         UART_RXD,
    output        UART_TXD,
    input         UART_CTS,
    output        UART_RTS,
    output        UART_DTR,
    input         UART_DSR
);

wire [7:0] DOA_C8S;
wire [7:0] DATA_SERIAL_OUT;
wire [7:0] SSC;
wire       SER_IRQ;

// $C0n1: DIP SW1 (9600 baud, SSC firmware mode)
// $C0n2: DIP SW2 (1 stop bit, 8 data bits, no parity, add LF, CTS on bit 0)
// $C0n8-$C0nF: R6551 ACIA registers
assign SSC =
    (ADDRESS[3:0] == 4'h1) ? 8'b11101100 :
    (ADDRESS[3:0] == 4'h2) ? {7'b0101000, UART_CTS} :
    (ADDRESS[3]   == 1'b1) ? DATA_SERIAL_OUT : 8'b11111111;

// 74LS279 $C800-$CFFF expansion ROM select latch:
// Sets on slot $C2xx access (~IO_SELECT_N during PH_2); clears on RESET or
// at the end of a $CFFF bus cycle (BUS_CE).
reg C8S2;
initial C8S2 = 1'b0;

always @(posedge CLK_14M) begin
    if (RESET)
        C8S2 <= 1'b0;
    else if (BUS_CE && (ADDRESS == 16'hCFFF))
        C8S2 <= 1'b0;
    else if (PH_2 && ~IO_SELECT_N)
        C8S2 <= 1'b1;
end

assign ROM_EN = C8S2 & ~IO_STROBE_N;

wire [10:0] ROM_ADDR = ~IO_STROBE_N ? ADDRESS[10:0] : {3'b111, ADDRESS[7:0]};
assign DATA_OUT = ~IO_SELECT_N ? DOA_C8S : ROM_EN ? DOA_C8S : SSC;

ssc_rom rom (
    .clk  (CLK_14M),
    .addr (ROM_ADDR),
    .data (DOA_C8S)
);

assign IRQ_N = SER_IRQ;

glb6551 COM2(
    .CLK_14M    (CLK_14M),
    .RESET_N    (~RESET),
    .BUS_CE     (BUS_CE),
    .DI         (DATA_IN),
    .DO         (DATA_SERIAL_OUT),
    .IRQ        (SER_IRQ),
    .CS         ({!ADDRESS[3], ~DEVICE_SELECT_N}),
    .RW_N       (RW_N),
    .RS         (ADDRESS[1:0]),
    .TXDATA_OUT (UART_TXD),
    .RXDATA_IN  (UART_RXD),
    .RTS        (UART_RTS),
    .CTS        (UART_CTS),
    .DCD        (1'b1),
    .DTR        (UART_DTR),
    .DSR        (UART_DSR)
);

wire _unused_ok = &{1'b0, CLK_50M, CLK_2M};

endmodule
/* verilator lint_on DECLFILENAME */
