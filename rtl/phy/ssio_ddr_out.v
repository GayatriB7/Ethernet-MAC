// rtl/phy/ssio_ddr_out.v
// Source-synchronous DDR output wrapper (Step 3)
// Wraps oddr.v for RGMII TXD[3:0] and TX_CTL signals.

module ssio_ddr_out #(
    parameter TARGET = "GENERIC",
    parameter WIDTH  = 1
)(
    input  wire             clk,
    input  wire [WIDTH-1:0] input_d1,
    input  wire [WIDTH-1:0] input_d2,
    output wire [WIDTH-1:0] output_q
);
    oddr #(
        .TARGET (TARGET),
        .WIDTH  (WIDTH)
    ) u_oddr (
        .clk (clk),
        .d1  (input_d1),
        .d2  (input_d2),
        .q   (output_q)
    );
endmodule
