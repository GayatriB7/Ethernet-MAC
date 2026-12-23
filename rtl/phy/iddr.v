// rtl/phy/iddr.v
// Generic / synthesizable DDR input register primitive (Step 3)
// SAME_EDGE_PIPELINED behavior:
//   - Captures `d` on posedge clk -> q1_r (RGMII rising-edge nibble / RX_DV)
//   - Captures `d` on negedge clk -> q2_r (RGMII falling-edge nibble / RX_DV^RX_ER)
//   - Presents aligned pair {q1, q2} on the following posedge clk

module iddr #(
    parameter TARGET = "GENERIC",
    parameter WIDTH  = 1
)(
    input  wire             clk,
    input  wire [WIDTH-1:0] d,
    output reg  [WIDTH-1:0] q1,
    output reg  [WIDTH-1:0] q2
);
    reg [WIDTH-1:0] q1_r = {WIDTH{1'b0}};
    reg [WIDTH-1:0] q2_r = {WIDTH{1'b0}};

    always @(posedge clk) begin
        q1_r <= d;
        q1   <= q1_r;
        q2   <= q2_r;
    end

    always @(negedge clk) begin
        q2_r <= d;
    end
endmodule
