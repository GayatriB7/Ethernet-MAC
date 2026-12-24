// rtl/bus/axi_data_slave.v
// 32-bit AMBA AXI4 / AXI4-Lite Slave Data Plane Bridge (Step 7)
//
// STRICT NO-DMA RULE:
//   Strictly a 32-bit AXI Slave (CPU-driven). NO M_AXI, NO scatter-gather DMA,
//   NO descriptor fetch FSM anywhere in this module.
//
// Address Map (Section 2.3, ACLK / ARESETn domain):
//   0x0000 - 0x03FF : TX_DATA_FIFO (WO)    - Push 32-bit payload word (addr[9:2] ignored)
//   0x0400          : TX_DATA_EOP (WO)     - Push final word + Tx_mac_eop=1 (WSTRB -> BE)
//   0x0404          : TX_FRAME_CTRL (RW)   - [0] use_wlast_eop, [1] tx_frame_abort (WO self-clr)
//   0x0800 - 0x0BFF : RX_DATA_FIFO (RO)    - Pop 32-bit payload word from MAC_rx_FF FWFT
//   0x0C00          : STATUS_FIFO_POP (RO) - Pop 32-bit Sideband Frame Status Word (no swap!)
//   0x0C04          : FIFO_STATUS_FAST (RO)- Zero-wait read of fifo_status_word[31:0]
//
// Endianness (Option A: LITTLE_ENDIAN = 1, default):
//   OpenCores MAC_tx_FF / MAC_rx_FF store the first wire byte (DA[0]) in [31:24]
//   (big-endian word packing). When LITTLE_ENDIAN = 1:
//     - TX path swaps s_axi_wdata: {d[7:0], d[15:8], d[23:16], d[31:24]}
//     - RX path swaps rx_fifo_dout[31:0]: {d[7:0], d[15:8], d[23:16], d[31:24]}
//     - Little-endian WSTRB -> big-endian MAC_tx_FF Tx_mac_BE[1:0]:
//         4'b1111 -> 2'b00 (4 valid bytes)
//         4'b0001 -> 2'b01 (1 valid byte:  wdata[7:0]  -> tx_fifo_data[31:24])
//         4'b0011 -> 2'b10 (2 valid bytes: wdata[15:0] -> tx_fifo_data[31:16])
//         4'b0111 -> 2'b11 (3 valid bytes: wdata[23:0] -> tx_fifo_data[31:8])
//         other   -> BRESP = SLVERR (word is NOT pushed)
//   STATUS_FIFO_POP (0x0C00) and FIFO_STATUS_FAST (0x0C04) are structured 32-bit
//   control words and are NEVER byte-swapped.
//
// fifo_status_word[31:0] recommended top-level packing (Section 2.3):
//   {tx_fifo_words[12:0], rx_fifo_words[12:0],
//    status_fifo_empty, rx_fifo_almost_empty, rx_fifo_empty,
//    tx_fifo_empty, tx_fifo_almost_full, tx_fifo_full}

module axi_data_slave #(
    parameter ID_WIDTH      = 4,
    parameter ADDR_WIDTH    = 12,
    parameter LITTLE_ENDIAN = 1             // 1 = byte-swap LE AXI <-> BE MAC, 0 = raw BE
)(
    input  wire                  ACLK,
    input  wire                  ARESETn,

    //----------------------------------------------------------
    // AXI4 / AXI4-Lite Slave Write Address Channel (AW)
    //----------------------------------------------------------
    input  wire [ID_WIDTH-1:0]   s_axi_awid,
    input  wire [ADDR_WIDTH-1:0] s_axi_awaddr,
    input  wire [7:0]            s_axi_awlen,
    input  wire [2:0]            s_axi_awsize,
    input  wire [1:0]            s_axi_awburst,
    input  wire                  s_axi_awvalid,
    output wire                  s_axi_awready,

    //----------------------------------------------------------
    // AXI4 / AXI4-Lite Slave Write Data Channel (W)
    //----------------------------------------------------------
    input  wire [31:0]           s_axi_wdata,
    input  wire [3:0]            s_axi_wstrb,
    input  wire                  s_axi_wlast,
    input  wire                  s_axi_wvalid,
    output wire                  s_axi_wready,

    //----------------------------------------------------------
    // AXI4 / AXI4-Lite Slave Write Response Channel (B)
    //----------------------------------------------------------
    output reg  [ID_WIDTH-1:0]   s_axi_bid,
    output reg  [1:0]            s_axi_bresp,
    output reg                   s_axi_bvalid,
    input  wire                  s_axi_bready,

    //----------------------------------------------------------
    // AXI4 / AXI4-Lite Slave Read Address Channel (AR)
    //----------------------------------------------------------
    input  wire [ID_WIDTH-1:0]   s_axi_arid,
    input  wire [ADDR_WIDTH-1:0] s_axi_araddr,
    input  wire [7:0]            s_axi_arlen,
    input  wire [2:0]            s_axi_arsize,
    input  wire [1:0]            s_axi_arburst,
    input  wire                  s_axi_arvalid,
    output wire                  s_axi_arready,

    //----------------------------------------------------------
    // AXI4 / AXI4-Lite Slave Read Data Channel (R)
    //----------------------------------------------------------
    output reg  [ID_WIDTH-1:0]   s_axi_rid,
    output reg  [31:0]           s_axi_rdata,
    output reg  [1:0]            s_axi_rresp,
    output reg                   s_axi_rlast,
    output reg                   s_axi_rvalid,
    input  wire                  s_axi_rready,

    //----------------------------------------------------------
    // TX Data FIFO Interface (to MAC_tx / MAC_tx_FF)
    //----------------------------------------------------------
    output reg                   tx_fifo_wr_en,
    output reg  [31:0]           tx_fifo_data,
    output reg  [1:0]            tx_fifo_be,
    output reg                   tx_fifo_sop,
    output reg                   tx_fifo_eop,
    input  wire                  tx_fifo_full,
    input  wire                  tx_fifo_almost_full,
    output reg                   tx_frame_abort_pulse,

    //----------------------------------------------------------
    // RX Data FIFO FWFT Interface (from MAC_rx / MAC_rx_FF)
    //----------------------------------------------------------
    output wire                  rx_fifo_rd_en,
    input  wire [35:0]           rx_fifo_dout,
    input  wire                  rx_fifo_empty,

    //----------------------------------------------------------
    // Sideband Status FIFO FWFT Interface (from frame_status_fifo)
    //----------------------------------------------------------
    output wire                  status_fifo_rd_en,
    input  wire [31:0]           status_fifo_dout,
    input  wire                  status_fifo_empty,

    //----------------------------------------------------------
    // Fast Status Word (0x0C04) & Debug FSM State
    //----------------------------------------------------------
    input  wire [31:0]           fifo_status_word,
    output wire [3:0]            axi_fsm_state_dbg
);
    // AXI response encodings
    localparam RESP_OKAY   = 2'b00;
    localparam RESP_SLVERR = 2'b10;

    // Address offsets / windows
    localparam [ADDR_WIDTH-1:0] ADDR_TX_EOP      = 12'h400;
    localparam [ADDR_WIDTH-1:0] ADDR_TX_FRM_CTRL = 12'h404;
    localparam [ADDR_WIDTH-1:0] ADDR_STATUS_POP  = 12'hC00;
    localparam [ADDR_WIDTH-1:0] ADDR_FIFO_STAT   = 12'hC04;

    // Write FSM states
    localparam WR_IDLE = 2'd0;
    localparam WR_DATA = 2'd1;
    localparam WR_RESP = 2'd2;

    // Read FSM states
    localparam RD_IDLE = 2'd0;
    localparam RD_DATA = 2'd1;

    // Byte-swap helper for LE AXI <-> BE MAC
    function [31:0] bswap32;
        input [31:0] d;
        begin
            bswap32 = {d[7:0], d[15:8], d[23:16], d[31:24]};
        end
    endfunction

    // Keep unused AXI metadata quiet in strict lint
    wire [2:0] _unused_awsize  = s_axi_awsize;
    wire [1:0] _unused_awburst = s_axi_awburst;
    wire [2:0] _unused_arsize  = s_axi_arsize;
    wire [1:0] _unused_arburst = s_axi_arburst;
    wire       _unused_tx_af   = tx_fifo_almost_full;

    //==========================================================
    // WRITE CHANNEL (AW / W / B)
    //==========================================================
    reg [1:0]            wr_state;
    reg [ID_WIDTH-1:0]   aw_id_reg;
    reg [ADDR_WIDTH-1:0] aw_addr_reg;
    reg [7:0]            aw_len_reg;
    reg [7:0]            aw_beat_cnt;
    reg [1:0]            wr_resp_acc;

    // TX framing state
    reg tx_in_frame;
    reg use_wlast_eop;

    // Decode write target address
    wire aw_is_tx_data  = (aw_addr_reg[11:10] == 2'b00);           // 0x000-0x3FF
    wire aw_is_tx_eop   = (aw_addr_reg == ADDR_TX_EOP);            // 0x400
    wire aw_is_tx_ctrl  = (aw_addr_reg == ADDR_TX_FRM_CTRL);       // 0x404
    wire aw_is_valid    = aw_is_tx_data || aw_is_tx_eop || aw_is_tx_ctrl;
    wire aw_needs_fifo  = aw_is_tx_data || aw_is_tx_eop;

    // Decode WSTRB -> BE (valid contiguous low-byte masks in LE, high-byte in BE)
    reg [1:0] wstrb_be;
    reg       wstrb_valid;

    always @(*) begin
        if (LITTLE_ENDIAN != 0) begin
            case (s_axi_wstrb)
                4'b1111: begin wstrb_be = 2'b00; wstrb_valid = 1'b1; end // 4 bytes
                4'b0001: begin wstrb_be = 2'b01; wstrb_valid = 1'b1; end // 1 byte
                4'b0011: begin wstrb_be = 2'b10; wstrb_valid = 1'b1; end // 2 bytes
                4'b0111: begin wstrb_be = 2'b11; wstrb_valid = 1'b1; end // 3 bytes
                default: begin wstrb_be = 2'b00; wstrb_valid = 1'b0; end
            endcase
        end else begin
            case (s_axi_wstrb)
                4'b1111: begin wstrb_be = 2'b00; wstrb_valid = 1'b1; end // 4 bytes
                4'b1000: begin wstrb_be = 2'b01; wstrb_valid = 1'b1; end // 1 byte
                4'b1100: begin wstrb_be = 2'b10; wstrb_valid = 1'b1; end // 2 bytes
                4'b1110: begin wstrb_be = 2'b11; wstrb_valid = 1'b1; end // 3 bytes
                default: begin wstrb_be = 2'b00; wstrb_valid = 1'b0; end
            endcase
        end
    end

    wire [31:0] tx_wdata_aligned = (LITTLE_ENDIAN != 0) ? bswap32(s_axi_wdata) : s_axi_wdata;
    wire        wr_last_beat     = (aw_beat_cnt == aw_len_reg) || s_axi_wlast;

    // Handshakes: backpressure WREADY whenever target is TX FIFO and FIFO is full
    assign s_axi_awready = (wr_state == WR_IDLE) && !s_axi_bvalid;
    assign s_axi_wready  = (wr_state == WR_DATA) && (!aw_needs_fifo || !tx_fifo_full);

    wire w_fire = s_axi_wvalid && s_axi_wready;

    always @(posedge ACLK or negedge ARESETn) begin
        if (!ARESETn) begin
            wr_state             <= WR_IDLE;
            aw_id_reg            <= {ID_WIDTH{1'b0}};
            aw_addr_reg          <= {ADDR_WIDTH{1'b0}};
            aw_len_reg           <= 8'd0;
            aw_beat_cnt          <= 8'd0;
            wr_resp_acc          <= RESP_OKAY;
            s_axi_bid            <= {ID_WIDTH{1'b0}};
            s_axi_bresp          <= RESP_OKAY;
            s_axi_bvalid         <= 1'b0;
            tx_in_frame          <= 1'b0;
            use_wlast_eop        <= 1'b0;
            tx_fifo_wr_en        <= 1'b0;
            tx_fifo_data         <= 32'd0;
            tx_fifo_be           <= 2'b00;
            tx_fifo_sop          <= 1'b0;
            tx_fifo_eop          <= 1'b0;
            tx_frame_abort_pulse <= 1'b0;
        end else begin
            // Default single-cycle FIFO write / abort pulses
            tx_fifo_wr_en        <= 1'b0;
            tx_fifo_sop          <= 1'b0;
            tx_fifo_eop          <= 1'b0;
            tx_frame_abort_pulse <= 1'b0;

            // Clear BVALID once accepted by master
            if (s_axi_bvalid && s_axi_bready)
                s_axi_bvalid <= 1'b0;

            case (wr_state)
                WR_IDLE: begin
                    if (s_axi_awvalid && s_axi_awready) begin
                        aw_id_reg   <= s_axi_awid;
                        aw_addr_reg <= s_axi_awaddr;
                        aw_len_reg  <= s_axi_awlen;
                        aw_beat_cnt <= 8'd0;
                        wr_resp_acc <= RESP_OKAY;
                        wr_state    <= WR_DATA;
                    end
                end

                WR_DATA: begin
                    if (w_fire) begin
                        if (!aw_is_valid) begin
                            wr_resp_acc <= RESP_SLVERR;
                        end else if (aw_is_tx_ctrl) begin
                            // TX_FRAME_CTRL (0x404)
                            if (s_axi_wstrb[0]) begin
                                use_wlast_eop <= s_axi_wdata[0];
                                if (s_axi_wdata[1]) begin
                                    tx_in_frame          <= 1'b0;
                                    tx_frame_abort_pulse <= 1'b1;
                                end
                            end
                        end else if (aw_is_tx_data) begin
                            // TX_DATA_FIFO (0x000 - 0x3FF)
                            if (use_wlast_eop && wr_last_beat) begin
                                if (wstrb_valid) begin
                                    tx_fifo_wr_en <= 1'b1;
                                    tx_fifo_data  <= tx_wdata_aligned;
                                    tx_fifo_be    <= wstrb_be;
                                    tx_fifo_sop   <= ~tx_in_frame;
                                    tx_fifo_eop   <= 1'b1;
                                    tx_in_frame   <= 1'b0;
                                end else begin
                                    wr_resp_acc <= RESP_SLVERR;
                                end
                            end else begin
                                if (s_axi_wstrb == 4'b1111) begin
                                    tx_fifo_wr_en <= 1'b1;
                                    tx_fifo_data  <= tx_wdata_aligned;
                                    tx_fifo_be    <= 2'b00;
                                    tx_fifo_sop   <= ~tx_in_frame;
                                    tx_fifo_eop   <= 1'b0;
                                    tx_in_frame   <= 1'b1;
                                end else begin
                                    wr_resp_acc <= RESP_SLVERR;
                                end
                            end
                        end else if (aw_is_tx_eop) begin
                            // TX_DATA_EOP (0x400)
                            if (wstrb_valid) begin
                                tx_fifo_wr_en <= 1'b1;
                                tx_fifo_data  <= tx_wdata_aligned;
                                tx_fifo_be    <= wstrb_be;
                                tx_fifo_sop   <= ~tx_in_frame;
                                tx_fifo_eop   <= 1'b1;
                                tx_in_frame   <= 1'b0;
                            end else begin
                                wr_resp_acc <= RESP_SLVERR;
                            end
                        end

                        if (wr_last_beat) begin
                            s_axi_bid    <= aw_id_reg;
                            s_axi_bresp  <= (!aw_is_valid ||
                                             (aw_is_tx_eop && !wstrb_valid) ||
                                             (aw_is_tx_data && use_wlast_eop && wr_last_beat && !wstrb_valid) ||
                                             (aw_is_tx_data && !(use_wlast_eop && wr_last_beat) && s_axi_wstrb != 4'b1111))
                                            ? RESP_SLVERR : wr_resp_acc;
                            s_axi_bvalid <= 1'b1;
                            wr_state     <= WR_RESP;
                        end else begin
                            aw_beat_cnt <= aw_beat_cnt + 8'd1;
                        end
                    end
                end

                WR_RESP: begin
                    if (s_axi_bvalid && s_axi_bready)
                        wr_state <= WR_IDLE;
                end

                default: begin
                    wr_state <= WR_IDLE;
                end
            endcase
        end
    end

    //==========================================================
    // READ CHANNEL (AR / R) WITH 1-DEEP R SKID/HOLD REGISTER
    //==========================================================
    reg [1:0]            rd_state;
    reg [ID_WIDTH-1:0]   ar_id_reg;
    reg [ADDR_WIDTH-1:0] ar_addr_reg;
    reg [7:0]            ar_len_reg;
    reg [7:0]            ar_beat_cnt;

    wire ar_is_rx_data    = (ar_addr_reg[11:10] == 2'b10);         // 0x800-0xBFF
    wire ar_is_status_pop = (ar_addr_reg == ADDR_STATUS_POP);      // 0xC00
    wire ar_is_fifo_stat  = (ar_addr_reg == ADDR_FIFO_STAT);       // 0xC04
    wire ar_is_tx_ctrl    = (ar_addr_reg == ADDR_TX_FRM_CTRL);     // 0x404

    // Accept next read beat into R output register only when it is free
    // or being consumed this cycle (prevents any dropped/duplicated FIFO pops!)
    wire r_can_load = (rd_state == RD_DATA) && (!s_axi_rvalid || s_axi_rready);

    assign s_axi_arready     = (rd_state == RD_IDLE);
    assign rx_fifo_rd_en     = r_can_load && ar_is_rx_data && !rx_fifo_empty;
    assign status_fifo_rd_en = r_can_load && ar_is_status_pop && !status_fifo_empty;

    wire [31:0] rx_rdata_aligned = (LITTLE_ENDIAN != 0) ? bswap32(rx_fifo_dout[31:0]) : rx_fifo_dout[31:0];

    always @(posedge ACLK or negedge ARESETn) begin
        if (!ARESETn) begin
            rd_state     <= RD_IDLE;
            ar_id_reg    <= {ID_WIDTH{1'b0}};
            ar_addr_reg  <= {ADDR_WIDTH{1'b0}};
            ar_len_reg   <= 8'd0;
            ar_beat_cnt  <= 8'd0;
            s_axi_rid    <= {ID_WIDTH{1'b0}};
            s_axi_rdata  <= 32'd0;
            s_axi_rresp  <= RESP_OKAY;
            s_axi_rlast  <= 1'b0;
            s_axi_rvalid <= 1'b0;
        end else begin
            // Clear RVALID when handshake completes without reloading
            if (s_axi_rvalid && s_axi_rready)
                s_axi_rvalid <= 1'b0;

            case (rd_state)
                RD_IDLE: begin
                    if (s_axi_arvalid && s_axi_arready) begin
                        ar_id_reg   <= s_axi_arid;
                        ar_addr_reg <= s_axi_araddr;
                        ar_len_reg  <= s_axi_arlen;
                        ar_beat_cnt <= 8'd0;
                        rd_state    <= RD_DATA;
                    end
                end

                RD_DATA: begin
                    if (r_can_load) begin
                        s_axi_rid    <= ar_id_reg;
                        s_axi_rvalid <= 1'b1;
                        s_axi_rlast  <= (ar_beat_cnt == ar_len_reg);

                        if (ar_is_rx_data) begin
                            if (!rx_fifo_empty) begin
                                s_axi_rdata <= rx_rdata_aligned;
                                s_axi_rresp <= RESP_OKAY;
                            end else begin
                                s_axi_rdata <= 32'd0;
                                s_axi_rresp <= RESP_SLVERR;
                            end
                        end else if (ar_is_status_pop) begin
                            if (!status_fifo_empty) begin
                                s_axi_rdata <= status_fifo_dout; // structured word: NO byte-swap
                                s_axi_rresp <= RESP_OKAY;
                            end else begin
                                s_axi_rdata <= 32'd0;
                                s_axi_rresp <= RESP_SLVERR;
                            end
                        end else if (ar_is_fifo_stat) begin
                            s_axi_rdata <= fifo_status_word;     // structured word: NO byte-swap
                            s_axi_rresp <= RESP_OKAY;
                        end else if (ar_is_tx_ctrl) begin
                            s_axi_rdata <= {31'd0, use_wlast_eop};
                            s_axi_rresp <= RESP_OKAY;
                        end else begin
                            s_axi_rdata <= 32'd0;
                            s_axi_rresp <= RESP_SLVERR;
                        end

                        if (ar_beat_cnt == ar_len_reg)
                            rd_state <= RD_IDLE;
                        else
                            ar_beat_cnt <= ar_beat_cnt + 8'd1;
                    end
                end

                default: begin
                    rd_state <= RD_IDLE;
                end
            endcase
        end
    end

    // Export combined FSM state for APB DBG_FSM_STATES[11:8]
    assign axi_fsm_state_dbg = {rd_state, wr_state};

endmodule
