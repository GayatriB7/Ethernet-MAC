// rtl/mac/mac_stats.v
// 32-bit APB-Readable Ethernet Statistics Counters (Step 6)
// Replaces legacy RMON.v, RMON_addr_gen.v, RMON_ctrl.v, and RMON_dpram.v
// (eliminates synthesis hazard `assign #2 Clkb = Clk` and slow CPU_rd_apply FSM).
//
// Register map (Section 2.2, 0x080 - 0x0B4):
//   0x080 stat_tx_good_frames
//   0x084 stat_tx_good_bytes
//   0x088 stat_tx_bad_frames
//   0x08C stat_tx_pause_sent
//   0x090 stat_rx_good_frames
//   0x094 stat_rx_good_bytes
//   0x098 stat_rx_crc_err
//   0x09C stat_rx_oversize
//   0x0A0 stat_rx_undersize
//   0x0A4 stat_rx_phy_err
//   0x0A8 stat_rx_filtered_drop
//   0x0AC stat_rx_fifo_overrun
//   0x0B0 stat_rx_pause_rcvd
//   0x0B4 stat_rx_truncated
//
// CDC strategy:
//   - Single-bit frame/error events cross into PCLK via cdc_pulse_sync.
//   - Frame byte counts (tx_pkt_len / rx_pkt_len) are latched in their native
//     MAC clock domain on frame completion and held stable while the paired
//     toggle pulse crosses into PCLK (safe because minimum frame spacing >= 64
//     MAC cycles, far exceeding the synchronizer latency).

module mac_stats (
    // APB / PCLK domain
    input  wire        pclk,
    input  wire        preset_n,
    input  wire        stats_saturate,      // 1 = clamp at 0xFFFF_FFFF, 0 = wrap
    input  wire        stats_clear,         // 1-cycle PCLK clear pulse
    // TX MAC clock domain
    input  wire        clk_tx,
    input  wire        rst_tx,
    input  wire        tx_done_pulse,
    input  wire [13:0] tx_pkt_len,
    input  wire [2:0]  tx_pkt_err_type,     // 3'b100 = OK, 3'b010 = underrun, 3'b011 = overflow
    input  wire        tx_fifo_underrun_pulse,
    input  wire        tx_pause_sent_pulse,
    input  wire        rx_pause_rcvd_pulse,
    // RX MAC clock domain
    input  wire        clk_rx,
    input  wire        rst_rx,
    input  wire        rx_status_valid,
    input  wire [13:0] rx_status_len,
    input  wire [6:0]  rx_status_err_vec,   // {und, ovr, trnc, phy, usz, osz, crc}
    input  wire        rx_filtered_drop_pulse,
    input  wire        rx_fifo_overrun_pulse,
    // 14 x 32-bit PCLK counter outputs
    output reg  [31:0] stat_tx_good_frames,
    output reg  [31:0] stat_tx_good_bytes,
    output reg  [31:0] stat_tx_bad_frames,
    output reg  [31:0] stat_tx_pause_sent,
    output reg  [31:0] stat_rx_good_frames,
    output reg  [31:0] stat_rx_good_bytes,
    output reg  [31:0] stat_rx_crc_err,
    output reg  [31:0] stat_rx_oversize,
    output reg  [31:0] stat_rx_undersize,
    output reg  [31:0] stat_rx_phy_err,
    output reg  [31:0] stat_rx_filtered_drop,
    output reg  [31:0] stat_rx_fifo_overrun,
    output reg  [31:0] stat_rx_pause_rcvd,
    output reg  [31:0] stat_rx_truncated
);
    wire rst_tx_n = ~rst_tx;
    wire rst_rx_n = ~rst_rx;

    //----------------------------------------------------------
    // Helper functions: saturating/wrapping increment & byte add
    //----------------------------------------------------------
    function [31:0] sat_inc;
        input [31:0] val;
        input        sat_en;
        begin
            if (sat_en && (val == 32'hFFFF_FFFF))
                sat_inc = 32'hFFFF_FFFF;
            else
                sat_inc = val + 32'd1;
        end
    endfunction

    function [31:0] sat_add14;
        input [31:0] val;
        input [13:0] add_b;
        input        sat_en;
        reg   [32:0] sum;
        begin
            sum = {1'b0, val} + {19'd0, add_b};
            if (sat_en && sum[32])
                sat_add14 = 32'hFFFF_FFFF;
            else
                sat_add14 = sum[31:0];
        end
    endfunction

    //----------------------------------------------------------
    // Native-domain latches for frame byte lengths & event qualifiers
    //----------------------------------------------------------
    reg [13:0] tx_len_lat;
    reg        tx_good_evt;
    reg        tx_bad_evt;

    always @(posedge clk_tx or posedge rst_tx) begin
        if (rst_tx) begin
            tx_len_lat  <= 14'd0;
            tx_good_evt <= 1'b0;
            tx_bad_evt  <= 1'b0;
        end else begin
            tx_good_evt <= 1'b0;
            tx_bad_evt  <= 1'b0;

            if (tx_done_pulse) begin
                if (tx_pkt_err_type == 3'b100) begin
                    tx_len_lat  <= tx_pkt_len;
                    tx_good_evt <= 1'b1;
                end else begin
                    tx_bad_evt <= 1'b1;
                end
            end else if (tx_fifo_underrun_pulse) begin
                tx_bad_evt <= 1'b1;
            end
        end
    end

    reg [13:0] rx_len_lat;
    reg        rx_good_evt;
    reg        rx_crc_evt;
    reg        rx_osz_evt;
    reg        rx_usz_evt;
    reg        rx_phy_evt;
    reg        rx_trnc_evt;
    reg        rx_ovr_evt;

    always @(posedge clk_rx or posedge rst_rx) begin
        if (rst_rx) begin
            rx_len_lat  <= 14'd0;
            rx_good_evt <= 1'b0;
            rx_crc_evt  <= 1'b0;
            rx_osz_evt  <= 1'b0;
            rx_usz_evt  <= 1'b0;
            rx_phy_evt  <= 1'b0;
            rx_trnc_evt <= 1'b0;
            rx_ovr_evt  <= 1'b0;
        end else begin
            rx_good_evt <= 1'b0;
            rx_crc_evt  <= 1'b0;
            rx_osz_evt  <= 1'b0;
            rx_usz_evt  <= 1'b0;
            rx_phy_evt  <= 1'b0;
            rx_trnc_evt <= 1'b0;
            rx_ovr_evt  <= rx_fifo_overrun_pulse;

            if (rx_status_valid) begin
                if (rx_status_err_vec == 7'd0) begin
                    rx_len_lat  <= rx_status_len;
                    rx_good_evt <= 1'b1;
                end else begin
                    rx_crc_evt  <= rx_status_err_vec[0];
                    rx_osz_evt  <= rx_status_err_vec[1];
                    rx_usz_evt  <= rx_status_err_vec[2];
                    rx_phy_evt  <= rx_status_err_vec[3];
                    rx_trnc_evt <= rx_status_err_vec[4];
                    rx_ovr_evt  <= rx_fifo_overrun_pulse | rx_status_err_vec[5];
                end
            end
        end
    end

    //----------------------------------------------------------
    // CDC pulse synchronizers into PCLK
    //----------------------------------------------------------
    wire tx_good_p, tx_bad_p, tx_pause_p, rx_pause_p;
    wire rx_good_p, rx_crc_p, rx_osz_p, rx_usz_p;
    wire rx_phy_p, rx_filt_p, rx_ovr_p, rx_trnc_p;

    (* ASYNC_REG = "TRUE" *) reg [13:0] tx_len_s1, tx_len_s2;
    (* ASYNC_REG = "TRUE" *) reg [13:0] rx_len_s1, rx_len_s2;

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            tx_len_s1 <= 14'd0;
            tx_len_s2 <= 14'd0;
            rx_len_s1 <= 14'd0;
            rx_len_s2 <= 14'd0;
        end else begin
            tx_len_s1 <= tx_len_lat;
            tx_len_s2 <= tx_len_s1;
            rx_len_s1 <= rx_len_lat;
            rx_len_s2 <= rx_len_s1;
        end
    end

    cdc_pulse_sync u_p_tx_good (.clk_src(clk_tx), .rst_src_n(rst_tx_n), .pulse_in(tx_good_evt),            .clk_dst(pclk), .rst_dst_n(preset_n), .pulse_out(tx_good_p));
    cdc_pulse_sync u_p_tx_bad  (.clk_src(clk_tx), .rst_src_n(rst_tx_n), .pulse_in(tx_bad_evt),             .clk_dst(pclk), .rst_dst_n(preset_n), .pulse_out(tx_bad_p));
    cdc_pulse_sync u_p_tx_pau  (.clk_src(clk_tx), .rst_src_n(rst_tx_n), .pulse_in(tx_pause_sent_pulse),    .clk_dst(pclk), .rst_dst_n(preset_n), .pulse_out(tx_pause_p));
    cdc_pulse_sync u_p_rx_pau  (.clk_src(clk_tx), .rst_src_n(rst_tx_n), .pulse_in(rx_pause_rcvd_pulse),    .clk_dst(pclk), .rst_dst_n(preset_n), .pulse_out(rx_pause_p));

    cdc_pulse_sync u_p_rx_good (.clk_src(clk_rx), .rst_src_n(rst_rx_n), .pulse_in(rx_good_evt),            .clk_dst(pclk), .rst_dst_n(preset_n), .pulse_out(rx_good_p));
    cdc_pulse_sync u_p_rx_crc  (.clk_src(clk_rx), .rst_src_n(rst_rx_n), .pulse_in(rx_crc_evt),             .clk_dst(pclk), .rst_dst_n(preset_n), .pulse_out(rx_crc_p));
    cdc_pulse_sync u_p_rx_osz  (.clk_src(clk_rx), .rst_src_n(rst_rx_n), .pulse_in(rx_osz_evt),             .clk_dst(pclk), .rst_dst_n(preset_n), .pulse_out(rx_osz_p));
    cdc_pulse_sync u_p_rx_usz  (.clk_src(clk_rx), .rst_src_n(rst_rx_n), .pulse_in(rx_usz_evt),             .clk_dst(pclk), .rst_dst_n(preset_n), .pulse_out(rx_usz_p));
    cdc_pulse_sync u_p_rx_phy  (.clk_src(clk_rx), .rst_src_n(rst_rx_n), .pulse_in(rx_phy_evt),             .clk_dst(pclk), .rst_dst_n(preset_n), .pulse_out(rx_phy_p));
    cdc_pulse_sync u_p_rx_filt (.clk_src(clk_rx), .rst_src_n(rst_rx_n), .pulse_in(rx_filtered_drop_pulse), .clk_dst(pclk), .rst_dst_n(preset_n), .pulse_out(rx_filt_p));
    cdc_pulse_sync u_p_rx_ovr  (.clk_src(clk_rx), .rst_src_n(rst_rx_n), .pulse_in(rx_ovr_evt),             .clk_dst(pclk), .rst_dst_n(preset_n), .pulse_out(rx_ovr_p));
    cdc_pulse_sync u_p_rx_trnc (.clk_src(clk_rx), .rst_src_n(rst_rx_n), .pulse_in(rx_trnc_evt),            .clk_dst(pclk), .rst_dst_n(preset_n), .pulse_out(rx_trnc_p));

    //----------------------------------------------------------
    // 14 x 32-bit PCLK statistics registers
    //----------------------------------------------------------
    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            stat_tx_good_frames   <= 32'd0;
            stat_tx_good_bytes    <= 32'd0;
            stat_tx_bad_frames    <= 32'd0;
            stat_tx_pause_sent    <= 32'd0;
            stat_rx_good_frames   <= 32'd0;
            stat_rx_good_bytes    <= 32'd0;
            stat_rx_crc_err       <= 32'd0;
            stat_rx_oversize      <= 32'd0;
            stat_rx_undersize     <= 32'd0;
            stat_rx_phy_err       <= 32'd0;
            stat_rx_filtered_drop <= 32'd0;
            stat_rx_fifo_overrun  <= 32'd0;
            stat_rx_pause_rcvd    <= 32'd0;
            stat_rx_truncated     <= 32'd0;
        end else if (stats_clear) begin
            stat_tx_good_frames   <= 32'd0;
            stat_tx_good_bytes    <= 32'd0;
            stat_tx_bad_frames    <= 32'd0;
            stat_tx_pause_sent    <= 32'd0;
            stat_rx_good_frames   <= 32'd0;
            stat_rx_good_bytes    <= 32'd0;
            stat_rx_crc_err       <= 32'd0;
            stat_rx_oversize      <= 32'd0;
            stat_rx_undersize     <= 32'd0;
            stat_rx_phy_err       <= 32'd0;
            stat_rx_filtered_drop <= 32'd0;
            stat_rx_fifo_overrun  <= 32'd0;
            stat_rx_pause_rcvd    <= 32'd0;
            stat_rx_truncated     <= 32'd0;
        end else begin
            if (tx_good_p) begin
                stat_tx_good_frames <= sat_inc(stat_tx_good_frames, stats_saturate);
                stat_tx_good_bytes  <= sat_add14(stat_tx_good_bytes, tx_len_s2, stats_saturate);
            end
            if (tx_bad_p)
                stat_tx_bad_frames <= sat_inc(stat_tx_bad_frames, stats_saturate);
            if (tx_pause_p)
                stat_tx_pause_sent <= sat_inc(stat_tx_pause_sent, stats_saturate);
            if (rx_pause_p)
                stat_rx_pause_rcvd <= sat_inc(stat_rx_pause_rcvd, stats_saturate);

            if (rx_good_p) begin
                stat_rx_good_frames <= sat_inc(stat_rx_good_frames, stats_saturate);
                stat_rx_good_bytes  <= sat_add14(stat_rx_good_bytes, rx_len_s2, stats_saturate);
            end
            if (rx_crc_p)
                stat_rx_crc_err <= sat_inc(stat_rx_crc_err, stats_saturate);
            if (rx_osz_p)
                stat_rx_oversize <= sat_inc(stat_rx_oversize, stats_saturate);
            if (rx_usz_p)
                stat_rx_undersize <= sat_inc(stat_rx_undersize, stats_saturate);
            if (rx_phy_p)
                stat_rx_phy_err <= sat_inc(stat_rx_phy_err, stats_saturate);
            if (rx_filt_p)
                stat_rx_filtered_drop <= sat_inc(stat_rx_filtered_drop, stats_saturate);
            if (rx_ovr_p)
                stat_rx_fifo_overrun <= sat_inc(stat_rx_fifo_overrun, stats_saturate);
            if (rx_trnc_p)
                stat_rx_truncated <= sat_inc(stat_rx_truncated, stats_saturate);
        end
    end

endmodule
