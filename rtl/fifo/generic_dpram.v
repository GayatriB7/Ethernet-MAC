// rtl/fifo/generic_dpram.v
// Vendor-agnostic inferred True Dual-Port Block RAM
// Replaces legacy TECH/duram.v, TECH/xilinx/duram.v (RAMB16_S36_S36 512-entry limit),
// and TECH/altera/duram.v (altsyncram).
//
// Step 1 deliverable:
//   - Parameterized DATA_WIDTH (default 36: 32b data + 2b BE + 1b err + 1b eop)
//   - Parameterized ADDR_WIDTH (default 12: 4,096 entries = 16,384 bytes)
//   - Synchronous write & registered synchronous read on independent clocks
//   - Standard inference template supported by Vivado, Quartus, Yosys, Icarus, Verilator

module generic_dpram #(
    parameter DATA_WIDTH = 36,
    parameter ADDR_WIDTH = 12
)(
    // Port A
    input  wire                  clock_a,
    input  wire                  wren_a,
    input  wire [ADDR_WIDTH-1:0] address_a,
    input  wire [DATA_WIDTH-1:0] data_a,
    output reg  [DATA_WIDTH-1:0] q_a,
    // Port B
    input  wire                  clock_b,
    input  wire                  wren_b,
    input  wire [ADDR_WIDTH-1:0] address_b,
    input  wire [DATA_WIDTH-1:0] data_b,
    output reg  [DATA_WIDTH-1:0] q_b
);
    localparam DEPTH = (1 << ADDR_WIDTH);

    (* ram_style = "block" *)
    reg [DATA_WIDTH-1:0] mem [0:DEPTH-1];

    // Port A: synchronous write-first / read-old (standard BRAM inference)
    always @(posedge clock_a) begin
        if (wren_a)
            mem[address_a] <= data_a;
        q_a <= mem[address_a];
    end

    // Port B: synchronous write-first / read-old (standard BRAM inference)
    always @(posedge clock_b) begin
        if (wren_b)
            mem[address_b] <= data_b;
        q_b <= mem[address_b];
    end
endmodule

//-----------------------------------------------------------------------------
// Simple dual-port compatibility wrapper matching legacy OpenCores `duram`
// (Port A write-only, Port B read-only; ignores legacy vendor string params)
//-----------------------------------------------------------------------------
module duram #(
    parameter DATA_WIDTH = 36,
    parameter ADDR_WIDTH = 12,
    parameter BLK_RAM_TYPE = "AUTO",
    parameter DUAL_PORT_MODE = "DUAL_PORT"
)(
    input  wire [DATA_WIDTH-1:0] data_a,
    input  wire                  wren_a,
    input  wire [ADDR_WIDTH-1:0] address_a,
    input  wire [ADDR_WIDTH-1:0] address_b,
    input  wire                  clock_a,
    input  wire                  clock_b,
    output wire [DATA_WIDTH-1:0] q_b
);
    wire [DATA_WIDTH-1:0] unused_qa;

    generic_dpram #(
        .DATA_WIDTH(DATA_WIDTH),
        .ADDR_WIDTH(ADDR_WIDTH)
    ) u_dpram (
        .clock_a   (clock_a),
        .wren_a    (wren_a),
        .address_a (address_a),
        .data_a    (data_a),
        .q_a       (unused_qa),
        .clock_b   (clock_b),
        .wren_b    (1'b0),
        .address_b (address_b),
        .data_b    ({DATA_WIDTH{1'b0}}),
        .q_b       (q_b)
    );
endmodule
