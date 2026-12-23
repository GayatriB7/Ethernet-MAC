// rtl/bus/cdc_sync.v
// Reusable clock-domain-crossing (CDC) primitives for Tri-Mode Ethernet MAC
// Step 0 deliverable:
//   1) cdc_bit_sync       - 2-FF single-bit synchronizer (slow/static levels)
//   2) cdc_bus_sync       - 2-FF multi-bit synchronizer (static CSRs or Gray codes)
//   3) cdc_pulse_sync     - Open-loop toggle-based single-cycle pulse synchronizer
//   4) cdc_pulse_sync_ack - Closed-loop toggle pulse synchronizer with busy/ack
//   5) reset_sync         - Async-assert, sync-deassert active-low reset bridge
//
// Synthesis note: ASYNC_REG attributes guide FPGA placement to keep sync FFs
// in the same slice for maximum MTBF. Apply set_false_path / set_max_delay in XDC/SDC.

//----------------------------------------------------------
// 1) 2-FF bit synchronizer (for slow / static signals)
//----------------------------------------------------------
module cdc_bit_sync #(
    parameter RESET_VAL = 1'b0
)(
    input  wire clk_dst,
    input  wire rst_n,
    input  wire d_in,
    output wire d_out
);
    (* ASYNC_REG = "TRUE" *) reg ff1, ff2;

    always @(posedge clk_dst or negedge rst_n) begin
        if (!rst_n) begin
            ff1 <= RESET_VAL;
            ff2 <= RESET_VAL;
        end else begin
            ff1 <= d_in;   // may go metastable
            ff2 <= ff1;    // settled value
        end
    end

    assign d_out = ff2;
endmodule

//----------------------------------------------------------
// 2) 2-FF multi-bit synchronizer (for static configs or Gray-coded buses)
//    WARNING: Do NOT use on live multi-bit binary counters changing every cycle.
//----------------------------------------------------------
module cdc_bus_sync #(
    parameter WIDTH     = 8,
    parameter RESET_VAL = {WIDTH{1'b0}}
)(
    input  wire             clk_dst,
    input  wire             rst_n,
    input  wire [WIDTH-1:0] d_in,
    output wire [WIDTH-1:0] d_out
);
    (* ASYNC_REG = "TRUE" *) reg [WIDTH-1:0] ff1, ff2;

    always @(posedge clk_dst or negedge rst_n) begin
        if (!rst_n) begin
            ff1 <= RESET_VAL;
            ff2 <= RESET_VAL;
        end else begin
            ff1 <= d_in;
            ff2 <= ff1;
        end
    end

    assign d_out = ff2;
endmodule

//----------------------------------------------------------
// 3) Open-loop toggle pulse synchronizer
//    One-cycle pulse in clk_src -> one-cycle pulse in clk_dst
//    Requirement: consecutive source pulses separated by >= 3 clk_dst cycles.
//----------------------------------------------------------
module cdc_pulse_sync (
    input  wire clk_src,
    input  wire rst_src_n,
    input  wire pulse_in,
    input  wire clk_dst,
    input  wire rst_dst_n,
    output wire pulse_out
);
    reg toggle_src;
    (* ASYNC_REG = "TRUE" *) reg sync1, sync2;
    reg sync3;

    always @(posedge clk_src or negedge rst_src_n) begin
        if (!rst_src_n)
            toggle_src <= 1'b0;
        else if (pulse_in)
            toggle_src <= ~toggle_src;
    end

    always @(posedge clk_dst or negedge rst_dst_n) begin
        if (!rst_dst_n) begin
            sync1 <= 1'b0;
            sync2 <= 1'b0;
            sync3 <= 1'b0;
        end else begin
            sync1 <= toggle_src;
            sync2 <= sync1;
            sync3 <= sync2;
        end
    end

    assign pulse_out = sync2 ^ sync3;
endmodule

//----------------------------------------------------------
// 4) Closed-loop pulse synchronizer (toggle + return ack)
//    Safe even when clk_src is much faster than clk_dst.
//----------------------------------------------------------
module cdc_pulse_sync_ack (
    input  wire clk_src,
    input  wire rst_src_n,
    input  wire pulse_in,
    output wire busy,        // high until destination has received it
    input  wire clk_dst,
    input  wire rst_dst_n,
    output wire pulse_out
);
    reg toggle_src;
    (* ASYNC_REG = "TRUE" *) reg ack1, ack2;
    (* ASYNC_REG = "TRUE" *) reg sync1, sync2;
    reg sync3;

    assign busy = toggle_src ^ ack2;

    always @(posedge clk_src or negedge rst_src_n) begin
        if (!rst_src_n) begin
            toggle_src <= 1'b0;
            ack1       <= 1'b0;
            ack2       <= 1'b0;
        end else begin
            ack1 <= sync2;   // return path from destination domain
            ack2 <= ack1;
            if (pulse_in && !busy)
                toggle_src <= ~toggle_src;
        end
    end

    always @(posedge clk_dst or negedge rst_dst_n) begin
        if (!rst_dst_n) begin
            sync1 <= 1'b0;
            sync2 <= 1'b0;
            sync3 <= 1'b0;
        end else begin
            sync1 <= toggle_src;
            sync2 <= sync1;
            sync3 <= sync2;
        end
    end

    assign pulse_out = sync2 ^ sync3;
endmodule

//----------------------------------------------------------
// 5) Reset synchronizer
//    Asserts immediately (async), releases in sync with clk
//----------------------------------------------------------
module reset_sync (
    input  wire clk,
    input  wire arst_n,     // async active-low reset in
    output wire srst_n      // reset out, release synced to clk
);
    (* ASYNC_REG = "TRUE" *) reg ff1, ff2;

    always @(posedge clk or negedge arst_n) begin
        if (!arst_n) begin
            ff1 <= 1'b0;
            ff2 <= 1'b0;
        end else begin
            ff1 <= 1'b1;
            ff2 <= ff1;
        end
    end

    assign srst_n = ff2;
endmodule
