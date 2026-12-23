2. Frozen Interface & Register Contracts (Step 0 Reference)
2.1 Clock & Reset Domain Matrix
Domain
Clock Signal
Reset Signal
Frequency
Modules Owned
APB Control
PCLK
PRESETn (active-low → rst_apb sync)
e.g. 50–100 MHz
apb_csr, eth_miim, irq_ctrl, mac_stats, pwr_ctrl
AXI Data
ACLK
ARESETn (active-low → rst_axi sync)
e.g. 100–150 MHz
axi_data_slave, read side of MAC_rx_FF & frame_status_fifo, write side of MAC_tx_FF
MAC TX
tx_mac_clk (gated 125 / 25 / 2.5 MHz or 125 MHz + tx_clk_en)
rst_tx (sync to tx_mac_clk)
125 / 25 / 2.5 MHz
MAC_tx_Ctrl, CRC_gen, flow_ctrl, auto_pause_ctrl, read side of MAC_tx_FF, RGMII TX
MAC RX
rx_mac_clk (rgmii_rxc or muxed tx_mac_clk in int-loopback)
rst_rx (sync to rx_mac_clk)
125 / 25 / 2.5 MHz
MAC_rx_ctrl, CRC_chk, rx_pkt_filter, write side of MAC_rx_FF & frame_status_fifo, RGMII RX
2.2 Frozen 32-bit AMBA APB3/APB4 Register Map (PADDR[11:0])
All accesses are 32-bit aligned (PADDR[1:0] == 2'b00). Out-of-range offsets return PSLVERR = 1 (optional decode). PREADY = 1 for single-cycle CSRs.
Offset
Name
Width
Reset
Access
Bit-Fields
Target Domain & CDC

0x000
MAC_CTRL
32
0x0000_0051
RW
[0] tx_en (1), [1] rx_en (0), [3:2] speed (2'b00=10M, 2'b01=100M, 2'b10=1G; init 2'b10 or match Speed), [4] crc_chk_en (1), [5] rx_append_crc (0), [6] tx_src_mac_ins_en (0), [7] loopback_int_en (0), [8] loopback_ext_en (0), [9] drop_bad_rx_frames (0), [10] stats_saturate (1), [11] stats_clear (self-clr pulse)
tx_mac_clk, rx_mac_clk (2-FF static sync; pulse sync for stats_clear)

0x004
PWR_CTRL
32
0x0000_0000
RW/RO
[0] power_down_req (RW), [1] gate_tx_clk_en (RW), [2] gate_rx_clk_en (RW), [16] power_down_ack (RO: 1 when TX & RX FSMs idle & clocks gated)
pwr_ctrl ↔ tx_mac_clk/rx_mac_clk (req/ack handshake)

0x008
FRAME_LEN_CFG
32
0x28B4_0040
RW
[6:0] rx_min_length (7'd64), [29:16] rx_max_length (14'd10420 = 0x28B4; programmable up to 14'd16383)
rx_mac_clk (2-FF static)

0x00C
IFG_CFG
32
0x000C_000C
RW
[5:0] tx_ifg_set (6'd12), [21:16] rx_ifg_set (6'd12)
tx_mac_clk, rx_mac_clk (2-FF static)

0x010
TX_MAC_ADDR_LO
32
0x0000_0000
RW
[31:0] tx_mac_addr[31:0] (bytes 2..5 of SA)
tx_mac_clk (2-FF static)

0x014
TX_MAC_ADDR_HI
32
0x0000_0000
RW
[15:0] tx_mac_addr[47:32] (bytes 0..1 of SA)
tx_mac_clk (2-FF static)

0x018
RX_MAC_ADDR_LO
32
0x0000_0000
RW
[31:0] rx_mac_addr[31:0] (Unicast DA match bytes 2..5)
rx_mac_clk (2-FF static)

0x01C
RX_MAC_ADDR_HI
32
0x0000_0000
RW
[15:0] rx_mac_addr[47:32] (Unicast DA match bytes 0..1)
rx_mac_clk (2-FF static)

0x020
RX_FILTER_CTRL
32
0x0000_0005
RW
[0] promiscuous_en (1), [1] ucast_match_en (0), [2] bcast_en (1), [3] mcast_hash_en (0), [4] mcast_all_en (0), [5] vlan_filter_en (0), [6] ethertype_filter_en (0), [7] drop_pause_frames (1)
rx_mac_clk (2-FF static)

0x024
MCAST_HASH_LO
32
0x0000_0000
RW
[31:0] 64-bit Multicast Hash Table lower 32 bits
rx_mac_clk (2-FF static)

0x028
MCAST_HASH_HI
32
0x0000_0000
RW
[31:0] 64-bit Multicast Hash Table upper 32 bits
rx_mac_clk (2-FF static)

0x02C
VLAN_ETHERTYPE_CFG
32
0x8100_0000
RW
[11:0] vlan_id_match, [31:16] ethertype_match (default 16'h8100)
rx_mac_clk (2-FF static)

0x030
FLOW_CTRL_CFG
32
0xFFFF_0000
RW
[0] rx_pause_honor_en, [1] tx_pause_manual_en, [2] tx_pause_auto_en, [3] xoff_cpu_pulse (WO self-clr), [4] xon_cpu_pulse (WO self-clr), [31:16] tx_pause_quanta_set (16'hFFFF)
tx_mac_clk (2-FF static + toggle-pulse for xoff/xon)

0x034
RX_WATERMARK_CFG
32
0x0E00_0400
RW
[12:0] rx_low_watermark (in 32-bit words, e.g. 1024), [28:16] rx_high_watermark (e.g. 3584)
ACLK / rx_mac_clk → tx_mac_clk

0x038
TX_WATERMARK_CFG
32
0x0F00_0100
RW
[12:0] tx_lwmark (almost-empty words), [28:16] tx_hwmark (almost-full words)
ACLK / tx_mac_clk

0x03C
STATUS_FIFO_CFG
32
0x0000_0001
RW
[8:0] status_fifo_irq_thresh (triggers IRQ when status_words >= thresh)
ACLK → PCLK

0x040
MDIO_CTRL
32
0x0000_0032
RW/WO
[7:0] divider (init 50), [12:8] fiad (PHY addr), [17:13] rgad (Reg addr), [18] nopre, [19] wctrldata_go (WO pulse), [20] rstat_go (WO pulse), [21] scanstat
PCLK (same clock as eth_miim — zero CDC!)

0x044
MDIO_WDATA
32
0x0000_0000
RW
[15:0] ctrldata (data to write to PHY register)
PCLK

0x048
MDIO_RDATA_STAT
32
0x0000_0000
RO
[15:0] prsd (latched read data), [16] busy, [17] link_fail, [18] nvalid
PCLK

0x050
IRQ_STATUS
32
0x0000_0000
W1C
[0] tx_done, [1] rx_frame_ready, [2] status_thresh, [3] tx_fifo_overrun, [4] tx_fifo_underrun, [5] rx_fifo_overrun, [6] rx_crc_err, [7] rx_len_err (oversize/undersize), [8] rx_phy_err, [9] rx_pause_rcvd, [10] tx_pause_sent, [11] mdio_done
irq_ctrl (PCLK domain via toggle-pulse / level CDC)

0x054
IRQ_ENABLE
32
0x0000_0000
RW
[11:0] 1-to-1 mask matching IRQ_STATUS; `irq =
(IRQ_STATUS & IRQ_ENABLE)`
PCLK
0x080–0x0BC
STAT_* (16 × 32-bit)
32
0x0000_0000
RO
0x080 TX Good Frames, 0x084 TX Good Bytes, 0x088 TX Underrun/Bad, 0x08C TX PAUSE Sent, 0x090 RX Good Frames, 0x094 RX Good Bytes, 0x098 RX CRC Errors, 0x09C RX Oversize, 0x0A0 RX Undersize, 0x0A4 RX PHY Errors, 0x0A8 RX Filtered/Dropped, 0x0AC RX FIFO Overruns, 0x0B0 RX PAUSE Rcvd, 0x0B4 RX Truncated
PCLK (CDC pulse-incremented from MAC domains)

0x100
DBG_FSM_STATES
32
0x0000_0000
RO
[3:0] tx_fsm_state, [7:4] rx_fsm_state, [11:8] axi_fsm_state, [13:12] auto_pause_state, [16] tx_paused_by_rx, [17] auto_xoff_active, [18] power_down_ack
PCLK (Gray/2-FF sampled)

0x104
DBG_FIFO_LEVELS
32
0x0000_0000
RO
[12:0] tx_fifo_words, [28:16] rx_fifo_words, [29] tx_full, [30] rx_empty, [31] status_empty
PCLK (2-FF sampled from ACLK counts)

0x108
DBG_STATUS_LAST_ERR
32
0x0000_0000
RO
[8:0] status_fifo_words, [23:16] last_rx_err_flags[7:0], [31:24] last_rx_frame_type
PCLK

2.3 Frozen 32-bit AMBA AXI4 / AXI4-Lite Data Window (ACLK, ARESETn)
Strictly 32-bit AXI Slave — CPU-driven, NO DMA, NO M_AXI.
Offset Window
Name
Access
Burst / Protocol & Backpressure Behavior
0x0000–0x03FF
TX_DATA_FIFO
WO
Pushes 32-bit payload words into MAC_tx_FF (address LSBs [9:2] ignored so INCR bursts work cleanly). Backpressures AWREADY/WREADY when tx_fifo_full (or tx_almost_full if bursting). Sets Tx_mac_sop=1 automatically on first word after reset/previous EOP.
0x0400
TX_DATA_EOP
WO
Pushes the final word of a frame and asserts Tx_mac_eop=1. WSTRB[3:0] converts to Tx_mac_BE[1:0]: 4'b1111->2'b00 (4B), 4'b0001->2'b01 (1B), 4'b0011->2'b10 (2B), 4'b0111->2'b11 (3B) (assuming little-endian byte order—align endianness with MAC_tx_FF byte extraction [31:24]..[7:0], see Step 7!). Non-contiguous WSTRB returns BRESP = SLVERR.
0x0404
TX_FRAME_CTRL
RW/WO
Alternative for single-burst AXI4 transfers using WLAST: [0] use_wlast_eop (when 1, WLAST on 0x0000–0x03FF asserts Tx_mac_eop), [1] tx_frame_abort (resets in_frame / drops partial frame), [15:2] reserved.
0x0800–0x0BFF
RX_DATA_FIFO
RO
Pops 32-bit payload words from MAC_rx_FF (FWFT stage + 1-deep R skid buffer handles BRAM 1-cycle latency under !RREADY stalls). Supports AXI4 ARLEN bursts (RLAST on final beat). If read when rx_fifo_empty, returns 0x0000_0000 with RRESP = SLVERR (prevents bus deadlock!).
0x0C00
STATUS_FIFO_POP
RO
Pops one 32-bit Sideband Frame Status Word from frame_status_fifo. Read when status_fifo_empty returns 0x0000_0000 + RRESP = SLVERR.
0x0C04
FIFO_STATUS_FAST
RO
Zero-wait read of [0] tx_full, [1] tx_almost_full, [2] tx_empty, [3] rx_empty, [4] rx_almost_empty, [5] status_empty, [18:6] rx_fifo_words[12:0], [31:19] tx_fifo_words[12:0].
2.4 Frozen 32-bit Sideband Frame Status Word Layout
Written into frame_status_fifo once per received frame at eop (MAC_rx_ctrl → ACLK):
 31   30         24   23        22        21         20        19         18        17     16    14  13                0
+----+-------------+---------+---------+----------+---------+----------+---------+------+---------+-------------------+
|VAL |  RESERVED   | ERR_UND | ERR_OVR | ERR_TRNC | ERR_PHY | ERR_USZ  | ERR_OSZ | CRC  |  TYPE   |  FRAME_LEN_BYTES  |
| 1b |     7b      |   1b    |   1b    |    1b    |   1b    |    1b    |   1b    |  1b  |   3b    |        14b        |
+----+-------------+---------+---------+----------+---------+----------+---------+------+---------+-------------------+
    • [13:0] frame_len_bytes: Exact byte count (0..16383, supports 64 B to 10,420 B). Excludes 4-byte FCS when rx_append_crc == 0. 
    • [16:14] frame_type: 3'b000 Unicast, 3'b001 Multicast, 3'b010 Broadcast, 3'b011 VLAN-tagged (0x8100/0x88A8), 3'b100 PAUSE/Control (0x8808), 3'b101 Other/Data. 
    • [17] err_crc: CRC-32 check failure (CRC_chk.CRC_err). 
    • [18] err_oversize: Length exceeded rx_max_length (Too_long). 
    • [19] err_undersize: Length below rx_min_length (Too_short). 
    • [20] err_phy_rx: MRxErr / RGMII RX_CTL error asserted during frame. 
    • [21] err_truncated: Carrier dropped prematurely in preamble/SFD or mid-byte abort. 
    • [22] err_fifo_overrun: MAC_rx_FF hit Full/Almost_full mid-frame (State_FFFullErrEnd). 
    • [23] err_fifo_underrun: Reserved 0 on RX (available if TX sideband status is enabled later). 
    • [31] status_valid: Always 1'b1 on valid popped entries. 
