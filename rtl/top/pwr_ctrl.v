// rtl/top/pwr_ctrl.v
// Safe FSM-Quiesce Power-Down & Clock Gating Controller (Step 6)
// Runs in the PCLK domain and coordinates with MAC_tx, MAC_rx, and rgmii_clk_ctrl.
//
// Sequence on power_down_req = 1:
//   1. PWR_ACTIVE -> PWR_WAIT_IDLE: assert tx_halt_req & rx_halt_req so no new
//      frame begins while active frames finish cleanly.
//   2. Once both TX and RX FSMs report IDLE (4'd0, 2-FF synced into PCLK),
//      transition to PWR_GATED, assert gate_tx_clk / gate_rx_clk (masked by
//      gate_tx_clk_en / gate_rx_clk_en), and raise power_down_ack = 1.
//
// Sequence on wake-up (power_down_req = 0):
//   1. PWR_GATED -> PWR_WAKE: deassert gate_tx_clk / gate_rx_clk FIRST so
//      MAC clocks stabilize before releasing halt requests.
//   2. After 4 PCLK settle cycles, deassert tx_halt_req / rx_halt_req and
//      power_down_ack, returning to PWR_ACTIVE.

module pwr_ctrl (
    input  wire       pclk,
    input  wire       preset_n,
    // APB PWR_CTRL register interface (PCLK domain)
    input  wire       power_down_req,
    input  wire       gate_tx_clk_en,
    input  wire       gate_rx_clk_en,
    output reg        power_down_ack,
    // FSM state inputs from MAC domains (StateIdle = 4'd0)
    input  wire [3:0] tx_fsm_state,
    input  wire [3:0] rx_fsm_state,
    // Clock gating outputs to rgmii_clk_ctrl
    output reg        gate_tx_clk,
    output reg        gate_rx_clk,
    // Halt request outputs (level, PCLK origin; sync to MAC domains as needed)
    output reg        tx_halt_req,
    output reg        rx_halt_req
);
    localparam PWR_ACTIVE    = 2'd0;
    localparam PWR_WAIT_IDLE = 2'd1;
    localparam PWR_GATED     = 2'd2;
    localparam PWR_WAKE      = 2'd3;

    reg [1:0] state;
    reg [2:0] wake_cnt;

    wire tx_idle_raw = (tx_fsm_state == 4'd0);
    wire rx_idle_raw = (rx_fsm_state == 4'd0);
    wire tx_idle_sync;
    wire rx_idle_sync;

    cdc_bit_sync #(.RESET_VAL(1'b1)) u_sync_tx_idle (
        .clk_dst (pclk),
        .rst_n   (preset_n),
        .d_in    (tx_idle_raw),
        .d_out   (tx_idle_sync)
    );

    cdc_bit_sync #(.RESET_VAL(1'b1)) u_sync_rx_idle (
        .clk_dst (pclk),
        .rst_n   (preset_n),
        .d_in    (rx_idle_raw),
        .d_out   (rx_idle_sync)
    );

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            state          <= PWR_ACTIVE;
            wake_cnt       <= 3'd0;
            power_down_ack <= 1'b0;
            gate_tx_clk    <= 1'b0;
            gate_rx_clk    <= 1'b0;
            tx_halt_req    <= 1'b0;
            rx_halt_req    <= 1'b0;
        end else begin
            case (state)
                PWR_ACTIVE: begin
                    power_down_ack <= 1'b0;
                    gate_tx_clk    <= 1'b0;
                    gate_rx_clk    <= 1'b0;
                    tx_halt_req    <= 1'b0;
                    rx_halt_req    <= 1'b0;
                    wake_cnt       <= 3'd0;
                    if (power_down_req) begin
                        tx_halt_req <= 1'b1;
                        rx_halt_req <= 1'b1;
                        state       <= PWR_WAIT_IDLE;
                    end
                end

                PWR_WAIT_IDLE: begin
                    if (!power_down_req) begin
                        tx_halt_req <= 1'b0;
                        rx_halt_req <= 1'b0;
                        state       <= PWR_ACTIVE;
                    end else if (tx_idle_sync && rx_idle_sync) begin
                        gate_tx_clk    <= gate_tx_clk_en;
                        gate_rx_clk    <= gate_rx_clk_en;
                        power_down_ack <= 1'b1;
                        state          <= PWR_GATED;
                    end
                end

                PWR_GATED: begin
                    gate_tx_clk    <= gate_tx_clk_en;
                    gate_rx_clk    <= gate_rx_clk_en;
                    power_down_ack <= 1'b1;
                    if (!power_down_req) begin
                        gate_tx_clk <= 1'b0;
                        gate_rx_clk <= 1'b0;
                        wake_cnt    <= 3'd0;
                        state       <= PWR_WAKE;
                    end
                end

                PWR_WAKE: begin
                    // Allow clocks to settle before clearing halt & ack
                    if (wake_cnt == 3'd3) begin
                        tx_halt_req    <= 1'b0;
                        rx_halt_req    <= 1'b0;
                        power_down_ack <= 1'b0;
                        state          <= PWR_ACTIVE;
                    end else begin
                        wake_cnt <= wake_cnt + 3'd1;
                    end
                end

                default: begin
                    state <= PWR_ACTIVE;
                end
            endcase
        end
    end

endmodule
