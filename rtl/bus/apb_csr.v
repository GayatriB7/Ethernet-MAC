// rtl/bus/apb_csr.v
// 32-bit AMBA APB3/APB4 Control & Status Register Block (Step 6)
// Replaces legacy 16-bit reg_int.v (CSB/WRB/CA/CD_in/out).
//
// Implements the exact frozen register map from docs/register_map.md (0x000-0x108):
//   0x000 MAC_CTRL            0x038 TX_WATERMARK_CFG    0x080-0x0B4 STAT_* (14 x 32b)
//   0x004 PWR_CTRL            0x03C STATUS_FIFO_CFG     0x0B8-0x0BC reserved (RO 0)
//   0x008 FRAME_LEN_CFG       0x040 MDIO_CTRL           0x100 DBG_FSM_STATES
//   0x00C IFG_CFG             0x044 MDIO_WDATA          0x104 DBG_FIFO_LEVELS
//   0x010 TX_MAC_ADDR_LO      0x048 MDIO_RDATA_STAT     0x108 DBG_STATUS_LAST_ERR
//   0x014 TX_MAC_ADDR_HI      0x050 IRQ_STATUS (W1C)
//   0x018 RX_MAC_ADDR_LO      0x054 IRQ_ENABLE
//   0x01C RX_MAC_ADDR_HI
//   0x020 RX_FILTER_CTRL
//   0x024 MCAST_HASH_LO
//   0x028 MCAST_HASH_HI
//   0x02C VLAN_ETHERTYPE_CFG
//   0x030 FLOW_CTRL_CFG
//   0x034 RX_WATERMARK_CFG
//
// Note on register_map.md reset defaults:
//   - MAC_CTRL resets to documented hex 32'h0000_0051 (and RX_FILTER_CTRL to 32'h0000_0005).
//     If your integration expects speed=2'b10, stats_saturate=1, or drop_pause_frames=1
//     out of reset, update the localparams below or program via APB during bring-up.
//
// Clock domains:
//   - APB slave, eth_miim, irq_ctrl, mac_stats, and pwr_ctrl share PCLK (zero CDC).
//   - All control outputs crossing into tx_mac_clk, rx_mac_clk, and ACLK are
//     synchronized via cdc_sync.v primitives instantiated inside this module.

module apb_csr (
    //----------------------------------------------------------
    // AMBA APB3/APB4 Slave Interface (PCLK / PRESETn)
    //----------------------------------------------------------
    input  wire        PCLK,
    input  wire        PRESETn,
    input  wire        PSEL,
    input  wire        PENABLE,
    input  wire        PWRITE,
    input  wire [11:0] PADDR,
    input  wire [31:0] PWDATA,
    input  wire [3:0]  PSTRB,       // APB4 byte strobes (tie 4'hF for APB3)
    output reg  [31:0] PRDATA,
    output wire        PREADY,
    output reg         PSLVERR,

    //----------------------------------------------------------
    // Destination Clock Domains & Active-High Resets (for CDC)
    //----------------------------------------------------------
    input  wire        clk_tx,
    input  wire        rst_tx,
    input  wire        clk_rx,
    input  wire        rst_rx,
    input  wire        clk_axi,
    input  wire        rst_axi,

    //----------------------------------------------------------
    // PCLK-domain controls to pwr_ctrl / mac_stats / irq_ctrl
    //----------------------------------------------------------
    output wire        power_down_req,
    output wire        gate_tx_clk_en,
    output wire        gate_rx_clk_en,
    input  wire        power_down_ack,
    output wire        stats_saturate,
    output reg         stats_clear_pulse,
    output reg         irq_status_w1c_en,
    output reg  [11:0] irq_status_w1c_data,
    output reg         irq_enable_wr_en,
    output reg  [11:0] irq_enable_wr_data,
    input  wire [11:0] irq_status_in,
    input  wire [11:0] irq_enable_in,

    //----------------------------------------------------------
    // Clause 22 MDIO Master Interface (eth_miim, PCLK domain)
    //----------------------------------------------------------
    output wire [7:0]  miim_divider,
    output wire [4:0]  miim_fiad,
    output wire [4:0]  miim_rgad,
    output wire        miim_nopre,
    output wire [15:0] miim_ctrldata,
    output reg         miim_wctrldata,
    output reg         miim_rstat,
    output wire        miim_scanstat,
    input  wire        miim_busy,
    input  wire        miim_link_fail,
    input  wire        miim_nvalid,
    input  wire [15:0] miim_prsd,
    input  wire        miim_wctrldata_start,
    input  wire        miim_rstat_start,
    input  wire        miim_update_rx_data,
    output wire        mdio_done_pulse,

    //----------------------------------------------------------
    // Synchronized Outputs -> tx_mac_clk domain
    //----------------------------------------------------------
    output wire        tx_en_sync,
    output wire [1:0]  speed_tx_sync,
    output wire        tx_src_mac_ins_en_sync,
    output wire        loopback_int_en_sync,
    output wire        loopback_ext_en_sync,
    output wire [5:0]  tx_ifg_set_sync,
    output wire [47:0] tx_mac_addr_sync,
    output wire        rx_pause_honor_en_sync,
    output wire        tx_pause_manual_en_sync,
    output wire        tx_pause_auto_en_sync,
    output wire        xoff_cpu_pulse_sync,
    output wire        xon_cpu_pulse_sync,
    output wire [15:0] tx_pause_quanta_set_sync,

    //----------------------------------------------------------
    // Synchronized Outputs -> rx_mac_clk domain
    //----------------------------------------------------------
    output wire        rx_en_sync,
    output wire [1:0]  speed_rx_sync,
    output wire        crc_chk_en_sync,
    output wire        rx_append_crc_sync,
    output wire        drop_bad_rx_frames_sync,
    output wire [6:0]  rx_min_length_sync,
    output wire [13:0] rx_max_length_sync,
    output wire [5:0]  rx_ifg_set_sync,
    output wire [47:0] rx_mac_addr_sync,
    output wire        promiscuous_en_sync,
    output wire        ucast_match_en_sync,
    output wire        bcast_en_sync,
    output wire        mcast_hash_en_sync,
    output wire        mcast_all_en_sync,
    output wire [63:0] mcast_hash_table_sync,
    output wire        vlan_filter_en_sync,
    output wire        ethertype_filter_en_sync,
    output wire [11:0] vlan_id_match_sync,
    output wire [15:0] ethertype_match_sync,
    output wire        drop_pause_frames_sync,
    output wire [12:0] rx_high_wm_rx_sync,
    output wire [12:0] rx_low_wm_rx_sync,
    output wire        tx_pause_auto_en_rx_sync,

    //----------------------------------------------------------
    // Synchronized Outputs -> ACLK domain
    //----------------------------------------------------------
    output wire [12:0] tx_hwmark_axi_sync,
    output wire [12:0] tx_lwmark_axi_sync,
    output wire [12:0] rx_hwmark_axi_sync,
    output wire [12:0] rx_lwmark_axi_sync,
    output wire [8:0]  status_irq_thresh_axi_sync,

    //----------------------------------------------------------
    // 14 x 32-bit Statistics Inputs (from mac_stats, PCLK)
    //----------------------------------------------------------
    input  wire [31:0] stat_tx_good_frames,
    input  wire [31:0] stat_tx_good_bytes,
    input  wire [31:0] stat_tx_bad_frames,
    input  wire [31:0] stat_tx_pause_sent,
    input  wire [31:0] stat_rx_good_frames,
    input  wire [31:0] stat_rx_good_bytes,
    input  wire [31:0] stat_rx_crc_err,
    input  wire [31:0] stat_rx_oversize,
    input  wire [31:0] stat_rx_undersize,
    input  wire [31:0] stat_rx_phy_err,
    input  wire [31:0] stat_rx_filtered_drop,
    input  wire [31:0] stat_rx_fifo_overrun,
    input  wire [31:0] stat_rx_pause_rcvd,
    input  wire [31:0] stat_rx_truncated,

    //----------------------------------------------------------
    // Debug Telemetry Inputs (native source domains; synced here)
    //----------------------------------------------------------
    input  wire [3:0]  tx_fsm_state,
    input  wire [3:0]  rx_fsm_state,
    input  wire [3:0]  axi_fsm_state,
    input  wire [1:0]  auto_pause_state,
    input  wire        tx_paused_by_rx,
    input  wire        auto_xoff_active,
    input  wire [12:0] tx_fifo_words,
    input  wire [12:0] rx_fifo_words,
    input  wire        tx_full,
    input  wire        rx_empty,
    input  wire        status_empty,
    input  wire [8:0]  status_fifo_words,
    input  wire        rx_status_valid_rx,
    input  wire [6:0]  rx_status_err_vec_rx,
    input  wire [2:0]  rx_status_type_rx
);
    //----------------------------------------------------------
    // Register Address Map (Section 2.2)
    //----------------------------------------------------------
    localparam ADDR_MAC_CTRL           = 12'h000;
    localparam ADDR_PWR_CTRL           = 12'h004;
    localparam ADDR_FRAME_LEN_CFG      = 12'h008;
    localparam ADDR_IFG_CFG            = 12'h00C;
    localparam ADDR_TX_MAC_ADDR_LO     = 12'h010;
    localparam ADDR_TX_MAC_ADDR_HI     = 12'h014;
    localparam ADDR_RX_MAC_ADDR_LO     = 12'h018;
    localparam ADDR_RX_MAC_ADDR_HI     = 12'h01C;
    localparam ADDR_RX_FILTER_CTRL     = 12'h020;
    localparam ADDR_MCAST_HASH_LO      = 12'h024;
    localparam ADDR_MCAST_HASH_HI      = 12'h028;
    localparam ADDR_VLAN_ETHERTYPE_CFG = 12'h02C;
    localparam ADDR_FLOW_CTRL_CFG      = 12'h030;
    localparam ADDR_RX_WATERMARK_CFG   = 12'h034;
    localparam ADDR_TX_WATERMARK_CFG   = 12'h038;
    localparam ADDR_STATUS_FIFO_CFG    = 12'h03C;
    localparam ADDR_MDIO_CTRL          = 12'h040;
    localparam ADDR_MDIO_WDATA         = 12'h044;
    localparam ADDR_MDIO_RDATA_STAT    = 12'h048;
    localparam ADDR_IRQ_STATUS         = 12'h050;
    localparam ADDR_IRQ_ENABLE         = 12'h054;
    localparam ADDR_STAT_TX_GOOD_FRM   = 12'h080;
    localparam ADDR_STAT_TX_GOOD_BYTE  = 12'h084;
    localparam ADDR_STAT_TX_BAD_FRM    = 12'h088;
    localparam ADDR_STAT_TX_PAUSE_SENT = 12'h08C;
    localparam ADDR_STAT_RX_GOOD_FRM   = 12'h090;
    localparam ADDR_STAT_RX_GOOD_BYTE  = 12'h094;
    localparam ADDR_STAT_RX_CRC_ERR    = 12'h098;
    localparam ADDR_STAT_RX_OVERSIZE   = 12'h09C;
    localparam ADDR_STAT_RX_UNDERSIZE  = 12'h0A0;
    localparam ADDR_STAT_RX_PHY_ERR    = 12'h0A4;
    localparam ADDR_STAT_RX_FILTERED   = 12'h0A8;
    localparam ADDR_STAT_RX_FIFO_OVR   = 12'h0AC;
    localparam ADDR_STAT_RX_PAUSE_RCVD = 12'h0B0;
    localparam ADDR_STAT_RX_TRUNCATED  = 12'h0B4;
    localparam ADDR_STAT_RSVD_0B8      = 12'h0B8;
    localparam ADDR_STAT_RSVD_0BC      = 12'h0BC;
    localparam ADDR_DBG_FSM_STATES     = 12'h100;
    localparam ADDR_DBG_FIFO_LEVELS    = 12'h104;
    localparam ADDR_DBG_STATUS_ERR     = 12'h108;

    // Documented reset constants
    localparam MAC_CTRL_RST           = 32'h0000_0051;
    localparam PWR_CTRL_RST           = 32'h0000_0000;
    localparam FRAME_LEN_CFG_RST      = 32'h28B4_0040;
    localparam IFG_CFG_RST            = 32'h000C_000C;
    localparam RX_FILTER_CTRL_RST     = 32'h0000_0005;
    localparam VLAN_ETHERTYPE_CFG_RST = 32'h8100_0000;
    localparam FLOW_CTRL_CFG_RST      = 32'hFFFF_0000;
    localparam RX_WATERMARK_CFG_RST   = 32'h0E00_0400;
    localparam TX_WATERMARK_CFG_RST   = 32'h0F00_0100;
    localparam STATUS_FIFO_CFG_RST    = 32'h0000_0001;
    localparam MDIO_CTRL_RST          = 32'h0000_0032;

    // Helper for APB4 byte-lane write merge
    function [31:0] apply_pstrb;
        input [31:0] old_val;
        input [31:0] new_val;
        input [3:0]  strb;
        begin
            apply_pstrb[7:0]   = strb[0] ? new_val[7:0]   : old_val[7:0];
            apply_pstrb[15:8]  = strb[1] ? new_val[15:8]  : old_val[15:8];
            apply_pstrb[23:16] = strb[2] ? new_val[23:16] : old_val[23:16];
            apply_pstrb[31:24] = strb[3] ? new_val[31:24] : old_val[31:24];
        end
    endfunction

    //----------------------------------------------------------
    // Internal CSR Storage (PCLK domain)
    //----------------------------------------------------------
    reg [31:0] reg_mac_ctrl;
    reg [2:0]  reg_pwr_ctrl;         // [2] gate_rx_clk_en, [1] gate_tx_clk_en, [0] power_down_req
    reg [31:0] reg_frame_len_cfg;
    reg [31:0] reg_ifg_cfg;
    reg [31:0] reg_tx_mac_addr_lo;
    reg [15:0] reg_tx_mac_addr_hi;
    reg [31:0] reg_rx_mac_addr_lo;
    reg [15:0] reg_rx_mac_addr_hi;
    reg [7:0]  reg_rx_filter_ctrl;
    reg [31:0] reg_mcast_hash_lo;
    reg [31:0] reg_mcast_hash_hi;
    reg [31:0] reg_vlan_ethertype_cfg;
    reg [31:0] reg_flow_ctrl_cfg;    // [4:3] WO self-clearing pulses
    reg [31:0] reg_rx_watermark_cfg;
    reg [31:0] reg_tx_watermark_cfg;
    reg [8:0]  reg_status_fifo_cfg;
    reg [21:0] reg_mdio_ctrl;        // [20:19] wired to miim_rstat/miim_wctrldata
    reg [15:0] reg_mdio_wdata;
    reg [15:0] mdio_prsd_lat;
    reg        miim_busy_d1;

    reg        xoff_cpu_pulse_pclk;
    reg        xon_cpu_pulse_pclk;

    wire       apb_access  = PSEL && PENABLE;
    wire       apb_wr      = apb_access && PWRITE && (PADDR[1:0] == 2'b00);
    wire       apb_rd      = apb_access && !PWRITE && (PADDR[1:0] == 2'b00);
    wire [31:0] wdata_merged_mac_ctrl = apply_pstrb(reg_mac_ctrl, PWDATA, PSTRB);

    assign PREADY          = 1'b1;
    assign power_down_req  = reg_pwr_ctrl[0];
    assign gate_tx_clk_en  = reg_pwr_ctrl[1];
    assign gate_rx_clk_en  = reg_pwr_ctrl[2];
    assign stats_saturate  = reg_mac_ctrl[10];

    assign miim_divider    = reg_mdio_ctrl[7:0];
    assign miim_fiad       = reg_mdio_ctrl[12:8];
    assign miim_rgad       = reg_mdio_ctrl[17:13];
    assign miim_nopre      = reg_mdio_ctrl[18];
    assign miim_scanstat   = reg_mdio_ctrl[21];
    assign miim_ctrldata   = reg_mdio_wdata;
    assign mdio_done_pulse = miim_busy_d1 & ~miim_busy;

    //----------------------------------------------------------
    // APB Write Logic & MDIO Handshake (PCLK domain)
    //----------------------------------------------------------
    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            reg_mac_ctrl           <= MAC_CTRL_RST;
            reg_pwr_ctrl           <= PWR_CTRL_RST[2:0];
            reg_frame_len_cfg      <= FRAME_LEN_CFG_RST;
            reg_ifg_cfg            <= IFG_CFG_RST;
            reg_tx_mac_addr_lo     <= 32'd0;
            reg_tx_mac_addr_hi     <= 16'd0;
            reg_rx_mac_addr_lo     <= 32'd0;
            reg_rx_mac_addr_hi     <= 16'd0;
            reg_rx_filter_ctrl     <= RX_FILTER_CTRL_RST[7:0];
            reg_mcast_hash_lo      <= 32'd0;
            reg_mcast_hash_hi      <= 32'd0;
            reg_vlan_ethertype_cfg <= VLAN_ETHERTYPE_CFG_RST;
            reg_flow_ctrl_cfg      <= FLOW_CTRL_CFG_RST;
            reg_rx_watermark_cfg   <= RX_WATERMARK_CFG_RST;
            reg_tx_watermark_cfg   <= TX_WATERMARK_CFG_RST;
            reg_status_fifo_cfg    <= STATUS_FIFO_CFG_RST[8:0];
            reg_mdio_ctrl          <= MDIO_CTRL_RST[21:0];
            reg_mdio_wdata         <= 16'd0;
            mdio_prsd_lat          <= 16'd0;
            miim_busy_d1           <= 1'b0;
            miim_wctrldata         <= 1'b0;
            miim_rstat             <= 1'b0;
            stats_clear_pulse      <= 1'b0;
            xoff_cpu_pulse_pclk    <= 1'b0;
            xon_cpu_pulse_pclk     <= 1'b0;
            irq_status_w1c_en      <= 1'b0;
            irq_status_w1c_data    <= 12'd0;
            irq_enable_wr_en       <= 1'b0;
            irq_enable_wr_data     <= 12'd0;
        end else begin
            // Default single-cycle self-clearing pulses
            stats_clear_pulse   <= 1'b0;
            xoff_cpu_pulse_pclk <= 1'b0;
            xon_cpu_pulse_pclk  <= 1'b0;
            irq_status_w1c_en   <= 1'b0;
            irq_enable_wr_en    <= 1'b0;
            reg_mac_ctrl[11]    <= 1'b0;
            reg_flow_ctrl_cfg[3]<= 1'b0;
            reg_flow_ctrl_cfg[4]<= 1'b0;
            reg_mdio_ctrl[19]   <= 1'b0;
            reg_mdio_ctrl[20]   <= 1'b0;

            // Track eth_miim completion & latch RX data
            miim_busy_d1 <= miim_busy;
            if (miim_wctrldata_start)
                miim_wctrldata <= 1'b0;
            if (miim_rstat_start)
                miim_rstat <= 1'b0;
            if (miim_update_rx_data)
                mdio_prsd_lat <= miim_prsd;

            if (apb_wr) begin
                case (PADDR)
                    ADDR_MAC_CTRL: begin
                        reg_mac_ctrl[10:0] <= wdata_merged_mac_ctrl[10:0];
                        if (PSTRB[1] && PWDATA[11])
                            stats_clear_pulse <= 1'b1;
                    end
                    ADDR_PWR_CTRL: begin
                        if (PSTRB[0])
                            reg_pwr_ctrl <= PWDATA[2:0];
                    end
                    ADDR_FRAME_LEN_CFG: begin
                        reg_frame_len_cfg <= apply_pstrb(reg_frame_len_cfg, PWDATA, PSTRB);
                    end
                    ADDR_IFG_CFG: begin
                        reg_ifg_cfg <= apply_pstrb(reg_ifg_cfg, PWDATA, PSTRB);
                    end
                    ADDR_TX_MAC_ADDR_LO: begin
                        reg_tx_mac_addr_lo <= apply_pstrb(reg_tx_mac_addr_lo, PWDATA, PSTRB);
                    end
                    ADDR_TX_MAC_ADDR_HI: begin
                        if (PSTRB[0]) reg_tx_mac_addr_hi[7:0]  <= PWDATA[7:0];
                        if (PSTRB[1]) reg_tx_mac_addr_hi[15:8] <= PWDATA[15:8];
                    end
                    ADDR_RX_MAC_ADDR_LO: begin
                        reg_rx_mac_addr_lo <= apply_pstrb(reg_rx_mac_addr_lo, PWDATA, PSTRB);
                    end
                    ADDR_RX_MAC_ADDR_HI: begin
                        if (PSTRB[0]) reg_rx_mac_addr_hi[7:0]  <= PWDATA[7:0];
                        if (PSTRB[1]) reg_rx_mac_addr_hi[15:8] <= PWDATA[15:8];
                    end
                    ADDR_RX_FILTER_CTRL: begin
                        if (PSTRB[0]) reg_rx_filter_ctrl <= PWDATA[7:0];
                    end
                    ADDR_MCAST_HASH_LO: begin
                        reg_mcast_hash_lo <= apply_pstrb(reg_mcast_hash_lo, PWDATA, PSTRB);
                    end
                    ADDR_MCAST_HASH_HI: begin
                        reg_mcast_hash_hi <= apply_pstrb(reg_mcast_hash_hi, PWDATA, PSTRB);
                    end
                    ADDR_VLAN_ETHERTYPE_CFG: begin
                        reg_vlan_ethertype_cfg <= apply_pstrb(reg_vlan_ethertype_cfg, PWDATA, PSTRB);
                    end
                    ADDR_FLOW_CTRL_CFG: begin
                        if (PSTRB[0]) begin
                            reg_flow_ctrl_cfg[2:0] <= PWDATA[2:0];
                            if (PWDATA[3]) xoff_cpu_pulse_pclk <= 1'b1;
                            if (PWDATA[4]) xon_cpu_pulse_pclk  <= 1'b1;
                        end
                        if (PSTRB[2]) reg_flow_ctrl_cfg[23:16] <= PWDATA[23:16];
                        if (PSTRB[3]) reg_flow_ctrl_cfg[31:24] <= PWDATA[31:24];
                    end
                    ADDR_RX_WATERMARK_CFG: begin
                        reg_rx_watermark_cfg <= apply_pstrb(reg_rx_watermark_cfg, PWDATA, PSTRB);
                    end
                    ADDR_TX_WATERMARK_CFG: begin
                        reg_tx_watermark_cfg <= apply_pstrb(reg_tx_watermark_cfg, PWDATA, PSTRB);
                    end
                    ADDR_STATUS_FIFO_CFG: begin
                        if (PSTRB[0]) reg_status_fifo_cfg[7:0] <= PWDATA[7:0];
                        if (PSTRB[1]) reg_status_fifo_cfg[8]   <= PWDATA[8];
                    end
                    ADDR_MDIO_CTRL: begin
                        if (PSTRB[0]) reg_mdio_ctrl[7:0]   <= PWDATA[7:0];
                        if (PSTRB[1]) reg_mdio_ctrl[15:8]  <= PWDATA[15:8];
                        if (PSTRB[2]) begin
                            reg_mdio_ctrl[18:16] <= PWDATA[18:16];
                            reg_mdio_ctrl[21]    <= PWDATA[21];
                            if (PWDATA[19]) miim_wctrldata <= 1'b1;
                            if (PWDATA[20]) miim_rstat     <= 1'b1;
                        end
                    end
                    ADDR_MDIO_WDATA: begin
                        if (PSTRB[0]) reg_mdio_wdata[7:0]  <= PWDATA[7:0];
                        if (PSTRB[1]) reg_mdio_wdata[15:8] <= PWDATA[15:8];
                    end
                    ADDR_IRQ_STATUS: begin
                        irq_status_w1c_en   <= 1'b1;
                        irq_status_w1c_data <= {
                            (PSTRB[1] ? PWDATA[11:8] : 4'd0),
                            (PSTRB[0] ? PWDATA[7:0]  : 8'd0)
                        };
                    end
                    ADDR_IRQ_ENABLE: begin
                        irq_enable_wr_en   <= 1'b1;
                        irq_enable_wr_data <= {
                            (PSTRB[1] ? PWDATA[11:8] : irq_enable_in[11:8]),
                            (PSTRB[0] ? PWDATA[7:0]  : irq_enable_in[7:0])
                        };
                    end
                    default: begin
                        // Read-only or unmapped offset
                    end
                endcase
            end
        end
    end

    //----------------------------------------------------------
    // Debug Telemetry CDC into PCLK
    //----------------------------------------------------------
    reg [6:0] last_rx_err_rx;
    reg [2:0] last_rx_type_rx;

    always @(posedge clk_rx or posedge rst_rx) begin
        if (rst_rx) begin
            last_rx_err_rx  <= 7'd0;
            last_rx_type_rx <= 3'd0;
        end else if (rx_status_valid_rx) begin
            last_rx_err_rx  <= rx_status_err_vec_rx;
            last_rx_type_rx <= rx_status_type_rx;
        end
    end

    wire [3:0]  tx_fsm_dbg_s, rx_fsm_dbg_s, axi_fsm_dbg_s;
    wire [1:0]  auto_pause_dbg_s;
    wire        tx_paused_dbg_s, auto_xoff_dbg_s;
    wire [12:0] tx_words_dbg_s, rx_words_dbg_s;
    wire        tx_full_dbg_s, rx_empty_dbg_s, status_empty_dbg_s;
    wire [8:0]  status_words_dbg_s;
    wire [6:0]  last_rx_err_s;
    wire [2:0]  last_rx_type_s;

    cdc_bus_sync #(.WIDTH(4))  u_dbg_tx_fsm   (.clk_dst(PCLK), .rst_n(PRESETn), .d_in(tx_fsm_state),      .d_out(tx_fsm_dbg_s));
    cdc_bus_sync #(.WIDTH(4))  u_dbg_rx_fsm   (.clk_dst(PCLK), .rst_n(PRESETn), .d_in(rx_fsm_state),      .d_out(rx_fsm_dbg_s));
    cdc_bus_sync #(.WIDTH(4))  u_dbg_axi_fsm  (.clk_dst(PCLK), .rst_n(PRESETn), .d_in(axi_fsm_state),     .d_out(axi_fsm_dbg_s));
    cdc_bus_sync #(.WIDTH(2))  u_dbg_ap_st    (.clk_dst(PCLK), .rst_n(PRESETn), .d_in(auto_pause_state),  .d_out(auto_pause_dbg_s));
    cdc_bit_sync               u_dbg_tx_pau   (.clk_dst(PCLK), .rst_n(PRESETn), .d_in(tx_paused_by_rx),   .d_out(tx_paused_dbg_s));
    cdc_bit_sync               u_dbg_axoff    (.clk_dst(PCLK), .rst_n(PRESETn), .d_in(auto_xoff_active),  .d_out(auto_xoff_dbg_s));
    cdc_bus_sync #(.WIDTH(13)) u_dbg_tx_words (.clk_dst(PCLK), .rst_n(PRESETn), .d_in(tx_fifo_words),     .d_out(tx_words_dbg_s));
    cdc_bus_sync #(.WIDTH(13)) u_dbg_rx_words (.clk_dst(PCLK), .rst_n(PRESETn), .d_in(rx_fifo_words),     .d_out(rx_words_dbg_s));
    cdc_bit_sync               u_dbg_tx_full  (.clk_dst(PCLK), .rst_n(PRESETn), .d_in(tx_full),           .d_out(tx_full_dbg_s));
    cdc_bit_sync #(.RESET_VAL(1'b1)) u_dbg_rx_emp (.clk_dst(PCLK), .rst_n(PRESETn), .d_in(rx_empty),      .d_out(rx_empty_dbg_s));
    cdc_bit_sync #(.RESET_VAL(1'b1)) u_dbg_st_emp (.clk_dst(PCLK), .rst_n(PRESETn), .d_in(status_empty),  .d_out(status_empty_dbg_s));
    cdc_bus_sync #(.WIDTH(9))  u_dbg_st_words (.clk_dst(PCLK), .rst_n(PRESETn), .d_in(status_fifo_words), .d_out(status_words_dbg_s));
    cdc_bus_sync #(.WIDTH(7))  u_dbg_last_err (.clk_dst(PCLK), .rst_n(PRESETn), .d_in(last_rx_err_rx),    .d_out(last_rx_err_s));
    cdc_bus_sync #(.WIDTH(3))  u_dbg_last_typ (.clk_dst(PCLK), .rst_n(PRESETn), .d_in(last_rx_type_rx),   .d_out(last_rx_type_s));

    //----------------------------------------------------------
    // APB Read Mux & PSLVERR Decode (combinational, single-cycle)
    //----------------------------------------------------------
    always @(*) begin
        PRDATA  = 32'd0;
        PSLVERR = 1'b0;

        if (apb_access) begin
            if (PADDR[1:0] != 2'b00) begin
                PSLVERR = 1'b1;
            end else begin
                case (PADDR)
                    ADDR_MAC_CTRL:           PRDATA = reg_mac_ctrl;
                    ADDR_PWR_CTRL:           PRDATA = {15'd0, power_down_ack, 13'd0, reg_pwr_ctrl};
                    ADDR_FRAME_LEN_CFG:      PRDATA = {2'd0, reg_frame_len_cfg[29:16], 9'd0, reg_frame_len_cfg[6:0]};
                    ADDR_IFG_CFG:            PRDATA = {10'd0, reg_ifg_cfg[21:16], 10'd0, reg_ifg_cfg[5:0]};
                    ADDR_TX_MAC_ADDR_LO:     PRDATA = reg_tx_mac_addr_lo;
                    ADDR_TX_MAC_ADDR_HI:     PRDATA = {16'd0, reg_tx_mac_addr_hi};
                    ADDR_RX_MAC_ADDR_LO:     PRDATA = reg_rx_mac_addr_lo;
                    ADDR_RX_MAC_ADDR_HI:     PRDATA = {16'd0, reg_rx_mac_addr_hi};
                    ADDR_RX_FILTER_CTRL:     PRDATA = {24'd0, reg_rx_filter_ctrl};
                    ADDR_MCAST_HASH_LO:      PRDATA = reg_mcast_hash_lo;
                    ADDR_MCAST_HASH_HI:      PRDATA = reg_mcast_hash_hi;
                    ADDR_VLAN_ETHERTYPE_CFG: PRDATA = {reg_vlan_ethertype_cfg[31:16], 4'd0, reg_vlan_ethertype_cfg[11:0]};
                    ADDR_FLOW_CTRL_CFG:      PRDATA = {reg_flow_ctrl_cfg[31:16], 13'd0, reg_flow_ctrl_cfg[2:0]};
                    ADDR_RX_WATERMARK_CFG:   PRDATA = {3'd0, reg_rx_watermark_cfg[28:16], 3'd0, reg_rx_watermark_cfg[12:0]};
                    ADDR_TX_WATERMARK_CFG:   PRDATA = {3'd0, reg_tx_watermark_cfg[28:16], 3'd0, reg_tx_watermark_cfg[12:0]};
                    ADDR_STATUS_FIFO_CFG:    PRDATA = {23'd0, reg_status_fifo_cfg};
                    ADDR_MDIO_CTRL:          PRDATA = {10'd0, reg_mdio_ctrl[21], miim_rstat, miim_wctrldata, reg_mdio_ctrl[18:0]};
                    ADDR_MDIO_WDATA:         PRDATA = {16'd0, reg_mdio_wdata};
                    ADDR_MDIO_RDATA_STAT:    PRDATA = {13'd0, miim_nvalid, miim_link_fail, miim_busy, mdio_prsd_lat};
                    ADDR_IRQ_STATUS:         PRDATA = {20'd0, irq_status_in};
                    ADDR_IRQ_ENABLE:         PRDATA = {20'd0, irq_enable_in};
                    ADDR_STAT_TX_GOOD_FRM:   PRDATA = stat_tx_good_frames;
                    ADDR_STAT_TX_GOOD_BYTE:  PRDATA = stat_tx_good_bytes;
                    ADDR_STAT_TX_BAD_FRM:    PRDATA = stat_tx_bad_frames;
                    ADDR_STAT_TX_PAUSE_SENT: PRDATA = stat_tx_pause_sent;
                    ADDR_STAT_RX_GOOD_FRM:   PRDATA = stat_rx_good_frames;
                    ADDR_STAT_RX_GOOD_BYTE:  PRDATA = stat_rx_good_bytes;
                    ADDR_STAT_RX_CRC_ERR:    PRDATA = stat_rx_crc_err;
                    ADDR_STAT_RX_OVERSIZE:   PRDATA = stat_rx_oversize;
                    ADDR_STAT_RX_UNDERSIZE:  PRDATA = stat_rx_undersize;
                    ADDR_STAT_RX_PHY_ERR:    PRDATA = stat_rx_phy_err;
                    ADDR_STAT_RX_FILTERED:   PRDATA = stat_rx_filtered_drop;
                    ADDR_STAT_RX_FIFO_OVR:   PRDATA = stat_rx_fifo_overrun;
                    ADDR_STAT_RX_PAUSE_RCVD: PRDATA = stat_rx_pause_rcvd;
                    ADDR_STAT_RX_TRUNCATED:  PRDATA = stat_rx_truncated;
                    ADDR_STAT_RSVD_0B8:      PRDATA = 32'd0;
                    ADDR_STAT_RSVD_0BC:      PRDATA = 32'd0;
                    ADDR_DBG_FSM_STATES:     PRDATA = {13'd0, power_down_ack, auto_xoff_dbg_s, tx_paused_dbg_s,
                                                       2'd0, auto_pause_dbg_s, axi_fsm_dbg_s, rx_fsm_dbg_s, tx_fsm_dbg_s};
                    ADDR_DBG_FIFO_LEVELS:    PRDATA = {status_empty_dbg_s, rx_empty_dbg_s, tx_full_dbg_s,
                                                       rx_words_dbg_s, 3'd0, tx_words_dbg_s};
                    ADDR_DBG_STATUS_ERR:     PRDATA = {5'd0, last_rx_type_s, 1'b0, last_rx_err_s, 7'd0, status_words_dbg_s};
                    default:                 PSLVERR = 1'b1;
                endcase
            end
        end
    end

    //----------------------------------------------------------
    // CDC Synchronizers for Outgoing Configs (tx_mac_clk, rx_mac_clk, ACLK)
    //----------------------------------------------------------
    wire rst_tx_n  = ~rst_tx;
    wire rst_rx_n  = ~rst_rx;
    wire rst_axi_n = ~rst_axi;

    // -> tx_mac_clk
    cdc_bit_sync #(.RESET_VAL(MAC_CTRL_RST[0]))  u_tx_en      (.clk_dst(clk_tx), .rst_n(rst_tx_n), .d_in(reg_mac_ctrl[0]),          .d_out(tx_en_sync));
    cdc_bus_sync #(.WIDTH(2),  .RESET_VAL(MAC_CTRL_RST[3:2])) u_tx_spd (.clk_dst(clk_tx), .rst_n(rst_tx_n), .d_in(reg_mac_ctrl[3:2]), .d_out(speed_tx_sync));
    cdc_bit_sync #(.RESET_VAL(MAC_CTRL_RST[6]))  u_tx_sains   (.clk_dst(clk_tx), .rst_n(rst_tx_n), .d_in(reg_mac_ctrl[6]),          .d_out(tx_src_mac_ins_en_sync));
    cdc_bit_sync #(.RESET_VAL(MAC_CTRL_RST[7]))  u_tx_lpint   (.clk_dst(clk_tx), .rst_n(rst_tx_n), .d_in(reg_mac_ctrl[7]),          .d_out(loopback_int_en_sync));
    cdc_bit_sync #(.RESET_VAL(MAC_CTRL_RST[8]))  u_tx_lpext   (.clk_dst(clk_tx), .rst_n(rst_tx_n), .d_in(reg_mac_ctrl[8]),          .d_out(loopback_ext_en_sync));
    cdc_bus_sync #(.WIDTH(6),  .RESET_VAL(IFG_CFG_RST[5:0])) u_tx_ifg (.clk_dst(clk_tx), .rst_n(rst_tx_n), .d_in(reg_ifg_cfg[5:0]), .d_out(tx_ifg_set_sync));
    cdc_bus_sync #(.WIDTH(48)) u_tx_addr (.clk_dst(clk_tx), .rst_n(rst_tx_n), .d_in({reg_tx_mac_addr_hi, reg_tx_mac_addr_lo}),      .d_out(tx_mac_addr_sync));
    cdc_bit_sync #(.RESET_VAL(FLOW_CTRL_CFG_RST[0])) u_rx_phn (.clk_dst(clk_tx), .rst_n(rst_tx_n), .d_in(reg_flow_ctrl_cfg[0]),     .d_out(rx_pause_honor_en_sync));
    cdc_bit_sync #(.RESET_VAL(FLOW_CTRL_CFG_RST[1])) u_tx_pmn (.clk_dst(clk_tx), .rst_n(rst_tx_n), .d_in(reg_flow_ctrl_cfg[1]),     .d_out(tx_pause_manual_en_sync));
    cdc_bit_sync #(.RESET_VAL(FLOW_CTRL_CFG_RST[2])) u_tx_pat (.clk_dst(clk_tx), .rst_n(rst_tx_n), .d_in(reg_flow_ctrl_cfg[2]),     .d_out(tx_pause_auto_en_sync));
    cdc_bus_sync #(.WIDTH(16), .RESET_VAL(FLOW_CTRL_CFG_RST[31:16])) u_tx_pq (.clk_dst(clk_tx), .rst_n(rst_tx_n), .d_in(reg_flow_ctrl_cfg[31:16]), .d_out(tx_pause_quanta_set_sync));
    cdc_pulse_sync u_tx_xoff (.clk_src(PCLK), .rst_src_n(PRESETn), .pulse_in(xoff_cpu_pulse_pclk), .clk_dst(clk_tx), .rst_dst_n(rst_tx_n), .pulse_out(xoff_cpu_pulse_sync));
    cdc_pulse_sync u_tx_xon  (.clk_src(PCLK), .rst_src_n(PRESETn), .pulse_in(xon_cpu_pulse_pclk),  .clk_dst(clk_tx), .rst_dst_n(rst_tx_n), .pulse_out(xon_cpu_pulse_sync));

    // -> rx_mac_clk
    cdc_bit_sync #(.RESET_VAL(MAC_CTRL_RST[1]))  u_rx_en      (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_mac_ctrl[1]),          .d_out(rx_en_sync));
    cdc_bus_sync #(.WIDTH(2),  .RESET_VAL(MAC_CTRL_RST[3:2])) u_rx_spd (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_mac_ctrl[3:2]), .d_out(speed_rx_sync));
    cdc_bit_sync #(.RESET_VAL(MAC_CTRL_RST[4]))  u_rx_crcchk  (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_mac_ctrl[4]),          .d_out(crc_chk_en_sync));
    cdc_bit_sync #(.RESET_VAL(MAC_CTRL_RST[5]))  u_rx_appcrc  (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_mac_ctrl[5]),          .d_out(rx_append_crc_sync));
    cdc_bit_sync #(.RESET_VAL(MAC_CTRL_RST[9]))  u_rx_dropbad (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_mac_ctrl[9]),          .d_out(drop_bad_rx_frames_sync));
    cdc_bus_sync #(.WIDTH(7),  .RESET_VAL(FRAME_LEN_CFG_RST[6:0]))   u_rx_minl (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_frame_len_cfg[6:0]),   .d_out(rx_min_length_sync));
    cdc_bus_sync #(.WIDTH(14), .RESET_VAL(FRAME_LEN_CFG_RST[29:16])) u_rx_maxl (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_frame_len_cfg[29:16]), .d_out(rx_max_length_sync));
    cdc_bus_sync #(.WIDTH(6),  .RESET_VAL(IFG_CFG_RST[21:16]))       u_rx_ifg  (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_ifg_cfg[21:16]),       .d_out(rx_ifg_set_sync));
    cdc_bus_sync #(.WIDTH(48)) u_rx_addr (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in({reg_rx_mac_addr_hi, reg_rx_mac_addr_lo}), .d_out(rx_mac_addr_sync));
    cdc_bit_sync #(.RESET_VAL(RX_FILTER_CTRL_RST[0])) u_flt_prm (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_rx_filter_ctrl[0]), .d_out(promiscuous_en_sync));
    cdc_bit_sync #(.RESET_VAL(RX_FILTER_CTRL_RST[1])) u_flt_uc  (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_rx_filter_ctrl[1]), .d_out(ucast_match_en_sync));
    cdc_bit_sync #(.RESET_VAL(RX_FILTER_CTRL_RST[2])) u_flt_bc  (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_rx_filter_ctrl[2]), .d_out(bcast_en_sync));
    cdc_bit_sync #(.RESET_VAL(RX_FILTER_CTRL_RST[3])) u_flt_mh  (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_rx_filter_ctrl[3]), .d_out(mcast_hash_en_sync));
    cdc_bit_sync #(.RESET_VAL(RX_FILTER_CTRL_RST[4])) u_flt_ma  (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_rx_filter_ctrl[4]), .d_out(mcast_all_en_sync));
    cdc_bit_sync #(.RESET_VAL(RX_FILTER_CTRL_RST[5])) u_flt_vl  (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_rx_filter_ctrl[5]), .d_out(vlan_filter_en_sync));
    cdc_bit_sync #(.RESET_VAL(RX_FILTER_CTRL_RST[6])) u_flt_et  (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_rx_filter_ctrl[6]), .d_out(ethertype_filter_en_sync));
    cdc_bit_sync #(.RESET_VAL(RX_FILTER_CTRL_RST[7])) u_flt_dp  (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_rx_filter_ctrl[7]), .d_out(drop_pause_frames_sync));
    cdc_bus_sync #(.WIDTH(64)) u_flt_mht (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in({reg_mcast_hash_hi, reg_mcast_hash_lo}), .d_out(mcast_hash_table_sync));
    cdc_bus_sync #(.WIDTH(12), .RESET_VAL(VLAN_ETHERTYPE_CFG_RST[11:0]))  u_flt_vid (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_vlan_ethertype_cfg[11:0]),  .d_out(vlan_id_match_sync));
    cdc_bus_sync #(.WIDTH(16), .RESET_VAL(VLAN_ETHERTYPE_CFG_RST[31:16])) u_flt_ety (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_vlan_ethertype_cfg[31:16]), .d_out(ethertype_match_sync));
    cdc_bus_sync #(.WIDTH(13), .RESET_VAL(RX_WATERMARK_CFG_RST[28:16]))   u_rx_hwm_rx (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_rx_watermark_cfg[28:16]), .d_out(rx_high_wm_rx_sync));
    cdc_bus_sync #(.WIDTH(13), .RESET_VAL(RX_WATERMARK_CFG_RST[12:0]))    u_rx_lwm_rx (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_rx_watermark_cfg[12:0]),  .d_out(rx_low_wm_rx_sync));
    cdc_bit_sync #(.RESET_VAL(FLOW_CTRL_CFG_RST[2]))                      u_rx_pat    (.clk_dst(clk_rx), .rst_n(rst_rx_n), .d_in(reg_flow_ctrl_cfg[2]),          .d_out(tx_pause_auto_en_rx_sync));

    // -> ACLK
    cdc_bus_sync #(.WIDTH(13), .RESET_VAL(TX_WATERMARK_CFG_RST[28:16])) u_tx_hwm_ax (.clk_dst(clk_axi), .rst_n(rst_axi_n), .d_in(reg_tx_watermark_cfg[28:16]), .d_out(tx_hwmark_axi_sync));
    cdc_bus_sync #(.WIDTH(13), .RESET_VAL(TX_WATERMARK_CFG_RST[12:0]))  u_tx_lwm_ax (.clk_dst(clk_axi), .rst_n(rst_axi_n), .d_in(reg_tx_watermark_cfg[12:0]),  .d_out(tx_lwmark_axi_sync));
    cdc_bus_sync #(.WIDTH(13), .RESET_VAL(RX_WATERMARK_CFG_RST[28:16])) u_rx_hwm_ax (.clk_dst(clk_axi), .rst_n(rst_axi_n), .d_in(reg_rx_watermark_cfg[28:16]), .d_out(rx_hwmark_axi_sync));
    cdc_bus_sync #(.WIDTH(13), .RESET_VAL(RX_WATERMARK_CFG_RST[12:0]))  u_rx_lwm_ax (.clk_dst(clk_axi), .rst_n(rst_axi_n), .d_in(reg_rx_watermark_cfg[12:0]),  .d_out(rx_lwmark_axi_sync));
    cdc_bus_sync #(.WIDTH(9),  .RESET_VAL(STATUS_FIFO_CFG_RST[8:0]))    u_st_thr_ax (.clk_dst(clk_axi), .rst_n(rst_axi_n), .d_in(reg_status_fifo_cfg),           .d_out(status_irq_thresh_axi_sync));

    // Unused read-enable signal lint guard
    wire _unused_apb_rd = apb_rd;

endmodule
