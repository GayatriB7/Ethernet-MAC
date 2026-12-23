// rtl/phy/oddr.v
// Generic / synthesizable DDR output register primitive (Step 3)
// Drives `d1` while clk == 1 (sampled at rising edge of 90-deg shifted TXC)
// Drives `d2` while clk == 0 (sampled at falling edge of 90-deg shifted TXC)
// Note: For FPGA targets, set TARGET="XILINX" and replace generate branch with ODDR.

module oddr #(
    parameter TARGET = "GENERIC",
    parameter WIDTH  = 1
)(
    input  wire             clk,
    input  wire [WIDTH-1:0] d1,
    input  wire [WIDTH-1:0] d2,
    output wire [WIDTH-1:0] q
);
    reg [WIDTH-1:0] d1_reg = {WIDTH{1'b0}};
    reg [WIDTH-1:0] d2_reg = {WIDTH{1'b0}};

    always @(posedge clk) begin
        d1_reg <= d1;
        d2_reg <= d2;
    end

    assign q = clk ? d1_reg : d2_reg;
endmodule
