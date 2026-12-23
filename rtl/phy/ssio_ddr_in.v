// rtl/phy/ssio_ddr_in.v
// Source-synchronous DDR input wrapper (Step 3)
// Wraps iddr.v for RGMII RXD[3:0] and RX_CTL signals.

module ssio_ddr_in #(
    parameter TARGET = "GENERIC",
    parameter WIDTH  = 1
)(
    input  wire             clk,
    input  wire [WIDTH-1:0] input_d,
    output wire [WIDTH-1:0] output_q1,
    output wire [WIDTH-1:0] output_q2
);
    iddr #(
        .TARGET (TARGET),
        .WIDTH  (WIDTH)
    ) u_iddr (
        .clk (clk),
        .d   (input_d),
        .q1  (output_q1),
        .q2  (output_q2)
    );
endmodule
