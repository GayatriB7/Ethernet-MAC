// rtl/fifo/frame_status_fifo.v
// Parallel 32-bit Sideband Frame Status FIFO (Step 4)
// Replaces legacy U_rx_pkg_lgth_fifo (16-bit length only) in MAC_top.v.
//
// 32-bit Sideband Frame Status Word layout (Section 2.4):
//   [13:0]  frame_len_bytes (0..16,383; excludes 4B FCS when rx_append_crc == 0)
//   [16:14] frame_type      (000=Ucast, 001=Mcast, 010=Bcast, 011=VLAN, 100=PAUSE, 101=Other)
//   [17]    err_crc
//   [18]    err_oversize
//   [19]    err_undersize
//   [20]    err_phy_rx
//   [21]    err_truncated
//   [22]    err_fifo_overrun
//   [23]    err_fifo_underrun
//   [30:24] reserved (7'b0)
//   [31]    status_valid    (always 1'b1)
//
// Wraps afifo.v with a 2-entry FWFT prefetch buffer on clk_axi so AXI reads of
// STATUS_FIFO_POP (0x0C00) return data immediately with zero extra wait cycles.

module frame_status_fifo #(
    parameter ADDR_WIDTH = 8               // 8 -> 256 entries, 9 -> 512 entries
)(
    // Write domain (rx_mac_clk)
    input  wire                  rst_rx,
    input  wire                  clk_rx,
    input  wire                  wr_valid,
    input  wire [13:0]           frame_len,
    input  wire [2:0]            frame_type,
    input  wire [6:0]            err_vec,      // {und, ovr, trnc, phy, usz, osz, crc}
    input  wire                  drop_bad_frames,
    // Read domain (ACLK)
    input  wire                  rst_axi,
    input  wire                  clk_axi,
    input  wire                  rd_en,
    output wire [31:0]           status_dout,
    output wire                  full,
    output wire                  empty,
    output wire [ADDR_WIDTH:0]   rd_words,
    input  wire [ADDR_WIDTH:0]   irq_thresh,
    output wire                  thresh_met
);
    localparam COUNT_W = ADDR_WIDTH + 1;

    wire [31:0]        status_word_in;
    wire               is_bad_frame;
    wire               afifo_wr_en;
    wire [31:0]        afifo_dout;
    wire               afifo_empty;
    wire               afifo_almost_full;
    wire [COUNT_W-1:0] afifo_wr_count;
    wire [COUNT_W-1:0] afifo_rd_count;
    wire               afifo_rd_ack;
    wire               afifo_wr_ack;
    wire               afifo_rst;
    wire               afifo_rd_en;

    // Pack exact Section 2.4 32-bit status word
    assign status_word_in = {1'b1, 7'b0, err_vec, frame_type, frame_len};
    assign is_bad_frame   = |err_vec;
    assign afifo_wr_en    = wr_valid && !(drop_bad_frames && is_bad_frame);
    assign afifo_rst      = rst_rx | rst_axi;

    //----------------------------------------------------------
    // Underlying dual-clock Gray-pointer async FIFO
    //----------------------------------------------------------
    afifo #(
        .DATA_WIDTH        (32),
        .ADDR_WIDTH        (ADDR_WIDTH),
        .COUNT_DATA_WIDTH  (COUNT_W),
        .ALMOST_FULL_DEPTH ((1 << ADDR_WIDTH) - 4)
    ) u_status_afifo (
        .din         (status_word_in),
        .wr_en       (afifo_wr_en),
        .wr_clk      (clk_rx),
        .rd_en       (afifo_rd_en),
        .rd_clk      (clk_axi),
        .ainit       (afifo_rst),
        .dout        (afifo_dout),
        .full        (full),
        .almost_full (afifo_almost_full),
        .empty       (afifo_empty),
        .wr_count    (afifo_wr_count),
        .rd_count    (afifo_rd_count),
        .rd_ack      (afifo_rd_ack),
        .wr_ack      (afifo_wr_ack)
    );

    //----------------------------------------------------------
    // 2-entry FWFT output stage on clk_axi (absorbs 1-cycle BRAM latency)
    //----------------------------------------------------------
    reg [31:0] buf_mem [0:1];
    reg        buf_wr_idx;
    reg        buf_rd_idx;
    reg [1:0]  buf_cnt;
    reg        rd_pending;

    wire [1:0] inflight_cnt;
    wire       pop_fire;

    assign inflight_cnt = buf_cnt + {1'b0, rd_pending};
    assign pop_fire     = rd_en && (buf_cnt != 2'd0);
    assign afifo_rd_en  = !afifo_empty &&
                          ((inflight_cnt < 2'd2) || (pop_fire && inflight_cnt == 2'd2));

    always @(posedge clk_axi or posedge rst_axi) begin
        if (rst_axi) begin
            buf_wr_idx <= 1'b0;
            buf_rd_idx <= 1'b0;
            buf_cnt    <= 2'd0;
            rd_pending <= 1'b0;
            buf_mem[0] <= 32'd0;
            buf_mem[1] <= 32'd0;
        end else begin
            rd_pending <= afifo_rd_en;

            if (rd_pending) begin
                buf_mem[buf_wr_idx] <= afifo_dout;
                buf_wr_idx          <= ~buf_wr_idx;
            end

            if (pop_fire)
                buf_rd_idx <= ~buf_rd_idx;

            case ({rd_pending, pop_fire})
                2'b10:   buf_cnt <= buf_cnt + 2'd1;
                2'b01:   buf_cnt <= buf_cnt - 2'd1;
                default: buf_cnt <= buf_cnt;
            endcase
        end
    end

    assign status_dout = buf_mem[buf_rd_idx];
    assign empty       = (buf_cnt == 2'd0);
    assign rd_words    = afifo_rd_count + {{(COUNT_W-2){1'b0}}, inflight_cnt};
    assign thresh_met  = (rd_words >= irq_thresh) && (irq_thresh != {COUNT_W{1'b0}});

endmodule
