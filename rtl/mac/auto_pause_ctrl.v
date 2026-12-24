// rtl/mac/auto_pause_ctrl.v
// Automatic Watermark Hysteresis TX PAUSE Controller (Step 5)
//
// Monitors live RX FIFO occupancy (rx_fifo_words_mac[12:0]) synchronously in
// the rx_mac_clk domain to avoid multi-bit binary CDC hazards, then crosses
// single-cycle XOFF/XON trigger pulses safely into tx_mac_clk via cdc_pulse_sync.
//
// Hysteresis FSM:
//   ST_IDLE (2'd0):
//     auto_pause_en && (rx_fifo_words_mac >= rx_high_watermark)
//       -> emit 1-cycle XOFF request pulse, enter ST_XOFF_ACTIVE
//   ST_XOFF_ACTIVE (2'd1):
//     !auto_pause_en || (rx_fifo_words_mac <= rx_low_watermark)
//       -> emit 1-cycle XON request pulse, enter ST_IDLE

module auto_pause_ctrl (
    // RX clock domain (rx_fifo_words_mac is native here)
    input  wire        clk_rx,
    input  wire        rst_rx,
    input  wire [12:0] rx_fifo_words_mac,
    // Config inputs (synchronized to rx_mac_clk)
    input  wire        auto_pause_en,
    input  wire [12:0] rx_high_watermark,
    input  wire [12:0] rx_low_watermark,
    // TX clock domain (connects to flow_ctrl)
    input  wire        clk_tx,
    input  wire        rst_tx,
    output wire        auto_xoff_pulse,
    output wire        auto_xon_pulse,
    // Debug / status outputs (tx_mac_clk domain)
    output wire [1:0]  auto_pause_state,
    output wire        auto_xoff_active
);
    localparam ST_IDLE        = 2'd0;
    localparam ST_XOFF_ACTIVE = 2'd1;

    reg [1:0] state_rx;
    reg       xoff_req_rx;
    reg       xon_req_rx;

    wire rst_rx_n = ~rst_rx;
    wire rst_tx_n = ~rst_tx;

    always @(posedge clk_rx or posedge rst_rx) begin
        if (rst_rx) begin
            state_rx    <= ST_IDLE;
            xoff_req_rx <= 1'b0;
            xon_req_rx  <= 1'b0;
        end else begin
            xoff_req_rx <= 1'b0;
            xon_req_rx  <= 1'b0;

            case (state_rx)
                ST_IDLE: begin
                    if (auto_pause_en && (rx_fifo_words_mac >= rx_high_watermark)) begin
                        xoff_req_rx <= 1'b1;
                        state_rx    <= ST_XOFF_ACTIVE;
                    end
                end

                ST_XOFF_ACTIVE: begin
                    if (!auto_pause_en || (rx_fifo_words_mac <= rx_low_watermark)) begin
                        xon_req_rx <= 1'b1;
                        state_rx   <= ST_IDLE;
                    end
                end

                default: begin
                    state_rx <= ST_IDLE;
                end
            endcase
        end
    end

    //----------------------------------------------------------
    // Safe CDC of trigger pulses & debug state into clk_tx
    //----------------------------------------------------------
    cdc_pulse_sync u_sync_xoff (
        .clk_src   (clk_rx),
        .rst_src_n (rst_rx_n),
        .pulse_in  (xoff_req_rx),
        .clk_dst   (clk_tx),
        .rst_dst_n (rst_tx_n),
        .pulse_out (auto_xoff_pulse)
    );

    cdc_pulse_sync u_sync_xon (
        .clk_src   (clk_rx),
        .rst_src_n (rst_rx_n),
        .pulse_in  (xon_req_rx),
        .clk_dst   (clk_tx),
        .rst_dst_n (rst_tx_n),
        .pulse_out (auto_xon_pulse)
    );

    cdc_bit_sync #(
        .RESET_VAL (1'b0)
    ) u_sync_xoff_active (
        .clk_dst (clk_tx),
        .rst_n   (rst_tx_n),
        .d_in    (state_rx == ST_XOFF_ACTIVE),
        .d_out   (auto_xoff_active)
    );

    assign auto_pause_state = {1'b0, auto_xoff_active};

endmodule
