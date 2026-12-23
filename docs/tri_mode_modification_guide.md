# Tri-Mode Ethernet MAC (10/100/1000 Mbps): Execution-Ready RTL Modification Playbook

**Target Specification:** [tri_mode_ethernet_mac_readme.md](file:///home/niranjan/Desktop/tri_mode_ethernet_mac_readme.md)  
**Baseline Repository:** [ethernet_tri_mode](file:///home/niranjan/Desktop/ethernet_tri_mode) (`OpenCores 10_100_1000 Mbps Tri-Mode Ethernet MAC`)  
**Sprint Duration:** 7 Days (Steps 0–8)  
**Architecture Rule:** **CPU-Driven, NO DMA.** Control plane = **32-bit AMBA APB3/APB4 Slave** (`PCLK`/`PRESETn`); Data plane = **32-bit AMBA AXI4 / AXI4-Lite Slave** (`ACLK`/`ARESETn`) + parallel **Sideband Status FIFO**; PHY = **4-bit DDR RGMII** + **Clause 22 MDIO Master**.

---

## 0. Non-Negotiable Architecture Rules & No-DMA Enforcement

1. **Strict No-DMA Rule:**
   - **NEVER** instantiate an AXI Master (`M_AXI`), scatter-gather DMA descriptor ring, descriptor fetch FSM, or AXI-DMA bridge.
   - **Discard legacy EDK wrapper:** [edk_user_repository.tar.gz](file:///home/niranjan/Desktop/ethernet_tri_mode/EDK/edk_user_repository.tar.gz) contains legacy Xilinx XPS/EDK PLB/OPB pcore files (`opencore_tri_mac_v1_00_a`)—do **not** extract, reference, or port any DMA/PLB/OPB logic from it.
   - All TX/RX frame data moves exclusively via host CPU writes/reads to the **32-bit AXI4/AXI4-Lite Slave** data windows (`TX_DATA`, `TX_COMMIT/EOP`, `RX_DATA`, `STATUS_FIFO`, `FIFO_STATUS`).
2. **Full-Duplex Only:**
   - IEEE 802.3-2018 Full-Duplex only. Strip all half-duplex CSMA/CD (`CRS`, `Col`, jam, backoff, retry, `Ramdon_gen.v`).
3. **Open-Source Integration Policy (Prefer MIT-Licensed Modules):**
   - **PHY RGMII DDR (`ODDR`/`IDDR`):** Replace `Phy_int.v` / `Clk_ctrl.v` with **`alexforencich/verilog-ethernet`** (MIT License): `rtl/rgmii_phy_if.v`, `rtl/oddr.v`, `rtl/iddr.v`, `rtl/ssio_ddr_in.v`, `rtl/ssio_ddr_out.v`.
   - **AXI4 / AXI4-Lite Slave Protocol Skeleton:** Borrow handshake/burst FSM patterns from **`alexforencich/verilog-axi`** (MIT License, e.g., `rtl/axil_reg_if.v` / `rtl/axi_ram.v`) — *note: replace + simple edit is NOT enough; custom Ethernet framing & FIFO glue (~180–250 lines) is required.* (Alternative: `ZipCPU/wb2axip`, Apache-2.0/GPLv3 — avoid GPL files if keeping IP permissive).
   - **Clause 22 MDIO Master:** **Keep** existing [eth_miim.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/eth_miim.v) + [miim/](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/miim) (already proven OpenCores LGPL Clause 22 engine); wire to the new APB CSRs and add top-level `IOBUF`.
   - **CRC-32 Engines:** **Keep** [CRC_gen.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_tx/CRC_gen.v) and [CRC_chk.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_rx/CRC_chk.v) unchanged (only tap `CRC_chk.CRC_reg` for multicast hash).
   - **Custom RTL Required (Must Write Ourselves):** 32-bit APB CSR decoder & CDC, AXI-to-FIFO framing glue, 32-bit Sideband Status FIFO packer, Pre-FIFO RX Packet Filter (`rx_pkt_filter.v`), Auto-PAUSE watermark hysteresis controller (`auto_pause_ctrl.v`), W1C `irq` controller, 32-bit statistics counters, Power-Down clock gating, and RO Debug CSRs.

---

## 1. Master File Disposition Matrix

| Existing Path (in `ethernet_tri_mode/rtl/verilog/`) | Target Path (New Layout) | Action | Summary of Change |
| :--- | :--- | :--- | :--- |
| `MAC_top.v` | `rtl/top/MAC_top.v` | **MODIFY (Heavy)** | Replace custom host/user/GMII ports with APB3/APB4 Slave, AXI4/AXI4-Lite Slave, RGMII DDR, MDIO (`IOBUF`), `irq`. Remove `U_rx_pkg_lgth_fifo` 16-bit logic. |
| `header.v` | `rtl/top/header.v` | **MODIFY** | Set `MAC_TX_FF_DEPTH 12`, `MAC_RX_FF_DEPTH 12` (4,096 × 32-bit = 16,384 B $\ge$ 10,420 B). Remove obsolete filter `ifdef`s if always enabled via APB. |
| `reg_int.v` | `rtl/bus/apb_csr.v` | **REPLACE** | Replace 16-bit `CSB`/`WRB`/`CA`/`CD_in/out` with 32-bit APB3/APB4 Slave, wire MDIO ports, add W1C IRQ, stats, power-down, debug CSRs, CDC. |
| *(none)* | `rtl/bus/axi_data_slave.v` | **NEW** | 32-bit AXI4 / AXI4-Lite Slave (`ACLK`, `ARESETn`) bridging `AW`/`W`/`B`/`AR`/`R` to TX FIFO, RX FIFO, Status FIFO, and quick status CSR. |
| *(none)* | `rtl/bus/cdc_sync.v` | **NEW** | Reusable 2-FF level sync, toggle-pulse sync, and reset bridge primitives (`reset_sync`, `pulse_sync`, `bus_sync`). |
| `Phy_int.v` | `rtl/phy/rgmii_phy_if.v` (+ `oddr.v`, `iddr.v`, `ssio_ddr_*.v`) | **REPLACE** | Pull `alexforencich/verilog-ethernet` RGMII DDR + add `loopback_int_en` mux (`MTxD`/`MTxEn` $\rightarrow$ `MRxD`/`MCrs_dv`). Fixes line 139 `!MTxD_dl1` bug by full replacement. |
| `Clk_ctrl.v`, `TECH/CLK_DIV2.v`, `TECH/CLK_SWITCH.v`, `TECH/xilinx/CLK_*`, `TECH/altera/CLK_*` | `rtl/phy/rgmii_clk_ctrl.v` | **REPLACE / DELETE** | Eliminate ripple `CLK_DIV2` & simulation `CLK_SWITCH`. Add glitch-free 125/25/2.5 MHz clock/enable gen, 90° `rgmii_txc`, RX/TX loopback mux, power-down `BUFGCE`/ICG. |
| `eth_miim.v`, `miim/eth_clockgen.v`, `miim/eth_outputcontrol.v`, `miim/eth_shiftreg.v`, `miim/timescale.v` | `rtl/phy/` | **KEEP** | Keep existing Clause 22 MDIO master; clock from `PCLK`; expose `Mdo`, `MdoEn`, `Mdi`, `Mdc` via APB CSRs + top-level `IOBUF`. |
| `TECH/duram.v`, `TECH/xilinx/duram.v`, `TECH/altera/duram.v` | `rtl/fifo/generic_dpram.v` | **REPLACE** | Replace 512×36 `RAMB16_S36_S36` / `altsyncram` with parameterized inferred true dual-port BRAM (`ADDR_WIDTH=12`). |
| `afifo.v` | `rtl/fifo/afifo.v` | **MODIFY** | Upgrade 1-FF Gray sync (`Add_rd_gray_dl1`, `Add_wr_gray_dl1`) to 2-FF (`_dl1`, `_dl2`), fix blocking `=` in clocked blocks, parameterize for Status FIFO. |
| `MAC_tx/MAC_tx_FF.v` | `rtl/fifo/MAC_tx_FF.v` | **MODIFY (Heavy)** | Fix `` `MAC_RX_FF_DEPTH `` bug $\rightarrow$ `` `MAC_TX_FF_DEPTH ``, remove `$finish(2)` & half-duplex retry, widen count/watermarks to 13-bit (`[12:0]`), export `full`/`empty`/`almost_*`/underrun. |
| `MAC_rx/MAC_rx_FF.v` | `rtl/fifo/MAC_rx_FF.v` | **MODIFY (Heavy)** | Widen `Fifo_data_count`/`Rx_Hwmark`/`Rx_Lwmark` to 13-bit (`[12:0]`), add FWFT read stage, export `full`/`empty`/`almost_*`/overrun + occupancy for auto-PAUSE. |
| *(none)* | `rtl/fifo/frame_status_fifo.v` | **NEW** | Replaces `U_rx_pkg_lgth_fifo`. 32-bit × 256/512 async FIFO storing `[13:0]` len, `[16:14]` type, `[23:17]` 7 error flags on every frame `eop`. |
| `MAC_tx.v`, `MAC_tx/MAC_tx_Ctrl.v` | `rtl/mac/MAC_tx.v`, `rtl/mac/MAC_tx_Ctrl.v` | **MODIFY** | Strip `FullDuplex`, `CRS`, `MaxRetry`, `StateJam`, `StateBackOff`, `StateJamDrop`, `Fifo_rd_retry`; 14-bit jumbo length limit; fix `TxD_tmp=2'b0` width; export `tx_done` & `tx_fsm_state`. |
| `MAC_tx/Ramdon_gen.v` | *(delete)* | **DELETE** | Half-duplex exponential backoff LFSR — obsolete in Full-Duplex spec. |
| `MAC_tx/flow_ctrl.v` | `rtl/mac/flow_ctrl.v` + `rtl/mac/auto_pause_ctrl.v` | **MODIFY + NEW** | Keep RX PAUSE & manual `xoff_cpu`/`xon_cpu`; add `auto_pause_ctrl.v` hysteresis comparator on `rx_fifo_occ` vs. `rx_high_watermark` / `rx_low_watermark`. |
| `MAC_tx/CRC_gen.v`, `MAC_rx/CRC_chk.v` | `rtl/mac/` | **KEEP** | Keep IEEE 802.3 CRC-32 unchanged; tap `CRC_chk.CRC_reg[31:26]` (or `[5:0]`) at DA byte 6 for multicast hash. |
| `MAC_tx/MAC_tx_addr_add.v` | `rtl/mac/MAC_tx_addr_add.v` | **MODIFY (Optional)** | Simplify 8-entry `duram` PROM write to direct 48-bit `tx_mac_addr[47:0]` bus from APB CSRs (clean, zero PROM-write sequence needed). |
| `MAC_rx.v`, `MAC_rx/MAC_rx_ctrl.v` | `rtl/mac/MAC_rx.v`, `rtl/mac/MAC_rx_ctrl.v` | **MODIFY** | Clamp/widen length checks to 14-bit (`64..10420` B), export explicit 32-bit status metadata (`len`, `type`, 7 error bits) on `eop`, integrate `filter_drop` pre-FIFO abort & `rx_fsm_state`. |
| `MAC_rx/MAC_rx_add_chk.v`, `MAC_rx/Broadcast_filter.v` | `rtl/mac/rx_pkt_filter.v` | **REPLACE** | Unified pre-FIFO filter: promiscuous, 48-bit unicast match, 64-bit multicast hash table, broadcast enable, VLAN/EtherType match. |
| `RMON.v`, `RMON/RMON_addr_gen.v`, `RMON/RMON_ctrl.v`, `RMON/RMON_dpram.v` | `rtl/mac/mac_stats.v` | **REPLACE** | Remove `RMON_dpram.v` (`assign #2 Clkb=Clk;` synthesis hazard) and slow `CPU_rd_apply`/`grant` FSM; replace with clean 32-bit APB-readable CDC pulse counters (saturating/wrap + clear). |
| *(none)* | `rtl/bus/irq_ctrl.v`, `rtl/top/pwr_ctrl.v` | **NEW** | 32-bit W1C interrupt controller + safe FSM-quiesce Power-Down clock gating controller. |

---

## 2. Frozen Interface & Register Contracts (Step 0 Reference)

### 2.1 Clock & Reset Domain Matrix

| Domain | Clock Signal | Reset Signal | Frequency | Modules Owned |
| :--- | :--- | :--- | :--- | :--- |
| **APB Control** | `PCLK` | `PRESETn` (active-low $\rightarrow$ `rst_apb` sync) | e.g. 50–100 MHz | `apb_csr`, `eth_miim`, `irq_ctrl`, `mac_stats`, `pwr_ctrl` |
| **AXI Data** | `ACLK` | `ARESETn` (active-low $\rightarrow$ `rst_axi` sync) | e.g. 100–150 MHz | `axi_data_slave`, read side of `MAC_rx_FF` & `frame_status_fifo`, write side of `MAC_tx_FF` |
| **MAC TX** | `tx_mac_clk` (gated `125 / 25 / 2.5 MHz` or `125 MHz` + `tx_clk_en`) | `rst_tx` (sync to `tx_mac_clk`) | 125 / 25 / 2.5 MHz | `MAC_tx_Ctrl`, `CRC_gen`, `flow_ctrl`, `auto_pause_ctrl`, read side of `MAC_tx_FF`, RGMII TX |
| **MAC RX** | `rx_mac_clk` (`rgmii_rxc` or muxed `tx_mac_clk` in int-loopback) | `rst_rx` (sync to `rx_mac_clk`) | 125 / 25 / 2.5 MHz | `MAC_rx_ctrl`, `CRC_chk`, `rx_pkt_filter`, write side of `MAC_rx_FF` & `frame_status_fifo`, RGMII RX |

### 2.2 Frozen 32-bit AMBA APB3/APB4 Register Map (`PADDR[11:0]`)

All accesses are 32-bit aligned (`PADDR[1:0] == 2'b00`). Out-of-range offsets return `PSLVERR = 1` (optional decode). `PREADY = 1` for single-cycle CSRs.

| Offset | Name | Width | Reset | Access | Bit-Fields | Target Domain & CDC |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `0x000` | `MAC_CTRL` | 32 | `0x0000_0051` | RW | `[0]` `tx_en` (1), `[1]` `rx_en` (0), `[3:2]` `speed` (`2'b00`=10M, `2'b01`=100M, `2'b10`=1G; init `2'b10` or match `Speed`), `[4]` `crc_chk_en` (1), `[5]` `rx_append_crc` (0), `[6]` `tx_src_mac_ins_en` (0), `[7]` `loopback_int_en` (0), `[8]` `loopback_ext_en` (0), `[9]` `drop_bad_rx_frames` (0), `[10]` `stats_saturate` (1), `[11]` `stats_clear` (self-clr pulse) | `tx_mac_clk`, `rx_mac_clk` (2-FF static sync; pulse sync for `stats_clear`) |
| `0x004` | `PWR_CTRL` | 32 | `0x0000_0000` | RW/RO | `[0]` `power_down_req` (RW), `[1]` `gate_tx_clk_en` (RW), `[2]` `gate_rx_clk_en` (RW), `[16]` `power_down_ack` (RO: 1 when TX & RX FSMs idle & clocks gated) | `pwr_ctrl` $\leftrightarrow$ `tx_mac_clk`/`rx_mac_clk` (req/ack handshake) |
| `0x008` | `FRAME_LEN_CFG` | 32 | `0x28B4_0040` | RW | `[6:0]` `rx_min_length` (`7'd64`), `[29:16]` `rx_max_length` (`14'd10420` = `0x28B4`; programmable up to `14'd16383`) | `rx_mac_clk` (2-FF static) |
| `0x00C` | `IFG_CFG` | 32 | `0x000C_000C` | RW | `[5:0]` `tx_ifg_set` (`6'd12`), `[21:16]` `rx_ifg_set` (`6'd12`) | `tx_mac_clk`, `rx_mac_clk` (2-FF static) |
| `0x010` | `TX_MAC_ADDR_LO` | 32 | `0x0000_0000` | RW | `[31:0]` `tx_mac_addr[31:0]` (bytes 2..5 of SA) | `tx_mac_clk` (2-FF static) |
| `0x014` | `TX_MAC_ADDR_HI` | 32 | `0x0000_0000` | RW | `[15:0]` `tx_mac_addr[47:32]` (bytes 0..1 of SA) | `tx_mac_clk` (2-FF static) |
| `0x018` | `RX_MAC_ADDR_LO` | 32 | `0x0000_0000` | RW | `[31:0]` `rx_mac_addr[31:0]` (Unicast DA match bytes 2..5) | `rx_mac_clk` (2-FF static) |
| `0x01C` | `RX_MAC_ADDR_HI` | 32 | `0x0000_0000` | RW | `[15:0]` `rx_mac_addr[47:32]` (Unicast DA match bytes 0..1) | `rx_mac_clk` (2-FF static) |
| `0x020` | `RX_FILTER_CTRL` | 32 | `0x0000_0005` | RW | `[0]` `promiscuous_en` (1), `[1]` `ucast_match_en` (0), `[2]` `bcast_en` (1), `[3]` `mcast_hash_en` (0), `[4]` `mcast_all_en` (0), `[5]` `vlan_filter_en` (0), `[6]` `ethertype_filter_en` (0), `[7]` `drop_pause_frames` (1) | `rx_mac_clk` (2-FF static) |
| `0x024` | `MCAST_HASH_LO` | 32 | `0x0000_0000` | RW | `[31:0]` 64-bit Multicast Hash Table lower 32 bits | `rx_mac_clk` (2-FF static) |
| `0x028` | `MCAST_HASH_HI` | 32 | `0x0000_0000` | RW | `[31:0]` 64-bit Multicast Hash Table upper 32 bits | `rx_mac_clk` (2-FF static) |
| `0x02C` | `VLAN_ETHERTYPE_CFG` | 32 | `0x8100_0000` | RW | `[11:0]` `vlan_id_match`, `[31:16]` `ethertype_match` (default `16'h8100`) | `rx_mac_clk` (2-FF static) |
| `0x030` | `FLOW_CTRL_CFG` | 32 | `0xFFFF_0000` | RW | `[0]` `rx_pause_honor_en`, `[1]` `tx_pause_manual_en`, `[2]` `tx_pause_auto_en`, `[3]` `xoff_cpu_pulse` (WO self-clr), `[4]` `xon_cpu_pulse` (WO self-clr), `[31:16]` `tx_pause_quanta_set` (`16'hFFFF`) | `tx_mac_clk` (2-FF static + toggle-pulse for `xoff`/`xon`) |
| `0x034` | `RX_WATERMARK_CFG` | 32 | `0x0E00_0400` | RW | `[12:0]` `rx_low_watermark` (in 32-bit words, e.g. `1024`), `[28:16]` `rx_high_watermark` (e.g. `3584`) | `ACLK` / `rx_mac_clk` $\rightarrow$ `tx_mac_clk` |
| `0x038` | `TX_WATERMARK_CFG` | 32 | `0x0F00_0100` | RW | `[12:0]` `tx_lwmark` (almost-empty words), `[28:16]` `tx_hwmark` (almost-full words) | `ACLK` / `tx_mac_clk` |
| `0x03C` | `STATUS_FIFO_CFG` | 32 | `0x0000_0001` | RW | `[8:0]` `status_fifo_irq_thresh` (triggers IRQ when `status_words >= thresh`) | `ACLK` $\rightarrow$ `PCLK` |
| `0x040` | `MDIO_CTRL` | 32 | `0x0000_0032` | RW/WO | `[7:0]` `divider` (init `50`), `[12:8]` `fiad` (PHY addr), `[17:13]` `rgad` (Reg addr), `[18]` `nopre`, `[19]` `wctrldata_go` (WO pulse), `[20]` `rstat_go` (WO pulse), `[21]` `scanstat` | `PCLK` (same clock as `eth_miim` — **zero CDC!**) |
| `0x044` | `MDIO_WDATA` | 32 | `0x0000_0000` | RW | `[15:0]` `ctrldata` (data to write to PHY register) | `PCLK` |
| `0x048` | `MDIO_RDATA_STAT` | 32 | `0x0000_0000` | RO | `[15:0]` `prsd` (latched read data), `[16]` `busy`, `[17]` `link_fail`, `[18]` `nvalid` | `PCLK` |
| `0x050` | `IRQ_STATUS` | 32 | `0x0000_0000` | **W1C** | `[0]` `tx_done`, `[1]` `rx_frame_ready`, `[2]` `status_thresh`, `[3]` `tx_fifo_overrun`, `[4]` `tx_fifo_underrun`, `[5]` `rx_fifo_overrun`, `[6]` `rx_crc_err`, `[7]` `rx_len_err` (oversize/undersize), `[8]` `rx_phy_err`, `[9]` `rx_pause_rcvd`, `[10]` `tx_pause_sent`, `[11]` `mdio_done` | `irq_ctrl` (`PCLK` domain via toggle-pulse / level CDC) |
| `0x054` | `IRQ_ENABLE` | 32 | `0x0000_0000` | RW | `[11:0]` 1-to-1 mask matching `IRQ_STATUS`; `irq = |(IRQ_STATUS & IRQ_ENABLE)` | `PCLK` |
| `0x080`–`0x0BC` | `STAT_*` (16 × 32-bit) | 32 | `0x0000_0000` | RO | `0x080` TX Good Frames, `0x084` TX Good Bytes, `0x088` TX Underrun/Bad, `0x08C` TX PAUSE Sent, `0x090` RX Good Frames, `0x094` RX Good Bytes, `0x098` RX CRC Errors, `0x09C` RX Oversize, `0x0A0` RX Undersize, `0x0A4` RX PHY Errors, `0x0A8` RX Filtered/Dropped, `0x0AC` RX FIFO Overruns, `0x0B0` RX PAUSE Rcvd, `0x0B4` RX Truncated | `PCLK` (CDC pulse-incremented from MAC domains) |
| `0x100` | `DBG_FSM_STATES` | 32 | `0x0000_0000` | RO | `[3:0]` `tx_fsm_state`, `[7:4]` `rx_fsm_state`, `[11:8]` `axi_fsm_state`, `[13:12]` `auto_pause_state`, `[16]` `tx_paused_by_rx`, `[17]` `auto_xoff_active`, `[18]` `power_down_ack` | `PCLK` (Gray/2-FF sampled) |
| `0x104` | `DBG_FIFO_LEVELS` | 32 | `0x0000_0000` | RO | `[12:0]` `tx_fifo_words`, `[28:16]` `rx_fifo_words`, `[29]` `tx_full`, `[30]` `rx_empty`, `[31]` `status_empty` | `PCLK` (2-FF sampled from `ACLK` counts) |
| `0x108` | `DBG_STATUS_LAST_ERR` | 32 | `0x0000_0000` | RO | `[8:0]` `status_fifo_words`, `[23:16]` `last_rx_err_flags[7:0]`, `[31:24]` `last_rx_frame_type` | `PCLK` |

### 2.3 Frozen 32-bit AMBA AXI4 / AXI4-Lite Data Window (`ACLK`, `ARESETn`)

*Strictly 32-bit AXI Slave — CPU-driven, NO DMA, NO `M_AXI`.*

| Offset Window | Name | Access | Burst / Protocol & Backpressure Behavior |
| :--- | :--- | :--- | :--- |
| `0x0000`–`0x03FF` | `TX_DATA_FIFO` | WO | Pushes 32-bit payload words into `MAC_tx_FF` (address LSBs `[9:2]` ignored so `INCR` bursts work cleanly). Backpressures `AWREADY`/`WREADY` when `tx_fifo_full` (or `tx_almost_full` if bursting). Sets `Tx_mac_sop=1` automatically on first word after reset/previous `EOP`. |
| `0x0400` | `TX_DATA_EOP` | WO | Pushes the **final word** of a frame and asserts `Tx_mac_eop=1`. `WSTRB[3:0]` converts to `Tx_mac_BE[1:0]`: `4'b1111->2'b00` (4B), `4'b0001->2'b01` (1B), `4'b0011->2'b10` (2B), `4'b0111->2'b11` (3B) *(assuming little-endian byte order—align endianness with `MAC_tx_FF` byte extraction `[31:24]..[7:0]`, see Step 7!)*. Non-contiguous `WSTRB` returns `BRESP = SLVERR`. |
| `0x0404` | `TX_FRAME_CTRL` | RW/WO | Alternative for single-burst AXI4 transfers using `WLAST`: `[0]` `use_wlast_eop` (when `1`, `WLAST` on `0x0000–0x03FF` asserts `Tx_mac_eop`), `[1]` `tx_frame_abort` (resets `in_frame` / drops partial frame), `[15:2]` `reserved`. |
| `0x0800`–`0x0BFF` | `RX_DATA_FIFO` | RO | Pops 32-bit payload words from `MAC_rx_FF` (FWFT stage + 1-deep `R` skid buffer handles BRAM 1-cycle latency under `!RREADY` stalls). Supports AXI4 `ARLEN` bursts (`RLAST` on final beat). If read when `rx_fifo_empty`, returns `0x0000_0000` with `RRESP = SLVERR` (prevents bus deadlock!). |
| `0x0C00` | `STATUS_FIFO_POP` | RO | Pops one 32-bit Sideband Frame Status Word from `frame_status_fifo`. Read when `status_fifo_empty` returns `0x0000_0000` + `RRESP = SLVERR`. |
| `0x0C04` | `FIFO_STATUS_FAST` | RO | Zero-wait read of `[0]` `tx_full`, `[1]` `tx_almost_full`, `[2]` `tx_empty`, `[3]` `rx_empty`, `[4]` `rx_almost_empty`, `[5]` `status_empty`, `[18:6]` `rx_fifo_words[12:0]`, `[31:19]` `tx_fifo_words[12:0]`. |

### 2.4 Frozen 32-bit Sideband Frame Status Word Layout

Written into `frame_status_fifo` once per received frame at `eop` (`MAC_rx_ctrl` $\rightarrow$ `ACLK`):

```text
 31   30         24   23        22        21         20        19         18        17     16    14  13                0
+----+-------------+---------+---------+----------+---------+----------+---------+------+---------+-------------------+
|VAL |  RESERVED   | ERR_UND | ERR_OVR | ERR_TRNC | ERR_PHY | ERR_USZ  | ERR_OSZ | CRC  |  TYPE   |  FRAME_LEN_BYTES  |
| 1b |     7b      |   1b    |   1b    |    1b    |   1b    |    1b    |   1b    |  1b  |   3b    |        14b        |
+----+-------------+---------+---------+----------+---------+----------+---------+------+---------+-------------------+
```

* `[13:0]` `frame_len_bytes`: Exact byte count (`0..16383`, supports `64 B` to `10,420 B`). Excludes 4-byte FCS when `rx_append_crc == 0`.
* `[16:14]` `frame_type`: `3'b000` Unicast, `3'b001` Multicast, `3'b010` Broadcast, `3'b011` VLAN-tagged (`0x8100`/`0x88A8`), `3'b100` PAUSE/Control (`0x8808`), `3'b101` Other/Data.
* `[17]` `err_crc`: CRC-32 check failure (`CRC_chk.CRC_err`).
* `[18]` `err_oversize`: Length exceeded `rx_max_length` (`Too_long`).
* `[19]` `err_undersize`: Length below `rx_min_length` (`Too_short`).
* `[20]` `err_phy_rx`: `MRxErr` / RGMII `RX_CTL` error asserted during frame.
* `[21]` `err_truncated`: Carrier dropped prematurely in preamble/SFD or mid-byte abort.
* `[22]` `err_fifo_overrun`: `MAC_rx_FF` hit `Full`/`Almost_full` mid-frame (`State_FFFullErrEnd`).
* `[23]` `err_fifo_underrun`: Reserved `0` on RX (available if TX sideband status is enabled later).
* `[31]` `status_valid`: Always `1'b1` on valid popped entries.

---

## 3. Step-by-Step RTL Modification Playbook (Steps 0–8)

### Step 0: Freeze Docs, Directory Tree & Baseline Toolchain Check
* **Target Files:**
  * **CREATE:** `docs/register_map.md` (copy Section 2 tables above), `rtl/top/`, `rtl/bus/`, `rtl/mac/`, `rtl/fifo/`, `rtl/phy/`, `tb/unit/`, `tb/top/`, `constraints/`.
  * **CREATE:** `rtl/bus/cdc_sync.v` (2-FF `cdc_bit_sync`, `cdc_pulse_sync` toggle handshake, `reset_sync`).
* **Exact Code Action:** Copy existing `rtl/verilog/*` into the organized subdirs (or update `syn/`/`sim/` filelists) and commit a clean `baseline-frozen` git tag before editing RTL. Verify baseline `tb_top.v` compiles untouched.
* **Verification Gate (`Step 0`):**
  * **TB:** Existing [tb_top.v](file:///home/niranjan/Desktop/ethernet_tri_mode/bench/verilog/tb_top.v) + [host_sim.v](file:///home/niranjan/Desktop/ethernet_tri_mode/bench/verilog/host_sim.v) + [User_int_sim.v](file:///home/niranjan/Desktop/ethernet_tri_mode/bench/verilog/User_int_sim.v) + [Phy_sim.v](file:///home/niranjan/Desktop/ethernet_tri_mode/bench/verilog/Phy_sim.v).
  * **Cases:** Baseline 1000M TX-to-RX loop in `Phy_sim` using existing `1000Mbps_duplex.vec`.
  * **Pass Criterion:** Zero compile errors in `iverilog`; baseline packet passes in simulation; `verilator --lint-only` report archived as baseline delta.

---

### Step 1: Fix Baseline RTL Bugs & Replace BRAM / FIFO Primitives
* **Target Files & Modules:**
  * **MODIFY:** [header.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/header.v) (lines 4–5)
  * **REPLACE:** [TECH/duram.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/TECH/duram.v), [TECH/xilinx/duram.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/TECH/xilinx/duram.v), [TECH/altera/duram.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/TECH/altera/duram.v) $\rightarrow$ **NEW:** `rtl/fifo/generic_dpram.v` (module `duram` or `generic_dpram`).
  * **MODIFY:** [MAC_tx_FF.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_tx/MAC_tx_FF.v) (lines 144–162, 308–309, 332–333, 429–431, 596–597, 613–614, 762–769, 781).
  * **MODIFY:** [afifo.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/afifo.v) (lines 84–98, 224–238).
* **Exact Code Action:**
  1. `header.v:4-5`: Change `` `define MAC_TX_FF_DEPTH 9 `` and `` `define MAC_RX_FF_DEPTH 9 `` $\rightarrow$ `12` (4,096 × 32-bit = 16,384 bytes).
  2. `generic_dpram.v`: **Write clean inferred BRAM** (or adapt `alexforencich/verilog-ethernet` RAM inference pattern) preserving port interface `(data_a, data_b, wren_a, wren_b, address_a, address_b, clock_a, clock_b, q_a, q_b)` with `parameter DATA_WIDTH=36, ADDR_WIDTH=12` and `reg [DATA_WIDTH-1:0] mem [0:(1<<ADDR_WIDTH)-1];` (registered read `q_b <= mem[address_b]` on `posedge clock_b`). Eliminates `RAMB16_S36_S36` 512-entry hard limit.
  3. `MAC_tx_FF.v`:
     - Replace every `` `MAC_RX_FF_DEPTH `` with `` `MAC_TX_FF_DEPTH `` (18 occurrences across lines 144–162, 308–333, 429–431, 596–614).
     - Delete lines 762–767 (`always @(posedge Clk_MAC) if (Current_state_MAC_reg==MAC_FF_Err) $finish(2); ...`) and replace with `output reg tx_fifo_underrun_err`.
     - Remove non-UTF8 byte on line 769 comment.
  4. `afifo.v`:
     - Add second sync register `Add_rd_gray_dl2` (lines 84–88) and `Add_wr_gray_dl2` (lines 224–228); decode Gray-to-binary in combinational `always @(*)` blocks (`Add_rd_ungray`, `Add_wr_ungray`) instead of blocking `=` inside `posedge clk` blocks.
* **Verification Gate (`Step 1`):**
  * **TB:** `tb/unit/tb_dpram_afifo.v` (new).
  * **Cases:** Write/read all 4,096 addresses of `generic_dpram #(36,12)` under asymmetric clocks (100 MHz / 125 MHz); fill `afifo` to `full`, drain to `empty`, test simultaneous R/W across clock ratios (125/25/2.5 MHz vs 100 MHz).
  * **Pass Criterion:** 100% data integrity across 4,096 entries, zero X-propagation, zero `verilator --lint-only` width/blocking errors.

---

### Step 2: Strip Half-Duplex CSMA/CD & Upgrade Core MAC Framing
* **Target Files & Modules:**
  * **DELETE:** [Ramdon_gen.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_tx/Ramdon_gen.v)
  * **MODIFY:** [MAC_tx.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_tx.v) (lines 59, 78–79, 102–104, 118, 140–143, 157, 164, 178–179, 255–261)
  * **MODIFY:** [MAC_tx_Ctrl.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_tx/MAC_tx_Ctrl.v) (lines 66–69, 83, 90, 104–105, 170–175, 233, 266–382, 430–457, 506, 510, 534–572)
  * **MODIFY:** [MAC_rx_ctrl.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_rx/MAC_rx_ctrl.v) (lines 125–126, 159–161, 335–401)
  * **MODIFY:** [MAC_tx_addr_add.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_tx/MAC_tx_addr_add.v)
* **Exact Code Action:**
  1. `MAC_tx.v` & `MAC_tx_Ctrl.v` (**Edit**):
     - Remove ports `FullDuplex`, `CRS`, `MaxRetry`, `Fifo_rd_retry`, `Random_init`, `RetryCnt`, `Random_time_meet`. Delete `U_Ramdon_gen` instantiation (`MAC_tx.v:255-261`).
     - In `MAC_tx_Ctrl.v`: delete `Collision` (`line 233`), `StateJam` (`4'd08`), `StateBackOff` (`4'd09`), `StateJamDrop` (`4'd10`), `JamCounter`, `RetryCnt`. Simplify `StateDefer` (`lines 267-271`) to unconditionally enter `StateIFG`; remove `!FullDuplex` and `Collision` checks across lines 272–363; remove `Fifo_rd_retry` (`lines 453-457`). Fix `line 510`: `TxD_tmp = 2'b0;` $\rightarrow$ `8'h00;`.
     - Add `input [13:0] TX_MAX_LENGTH`, `output reg tx_done_pulse`, `output [3:0] tx_fsm_state_dbg`.
  2. `MAC_rx_ctrl.v` (**Edit**):
     - Narrow `RX_MAX_LENGTH` & `Frame_length_counter` to `[13:0]` (`lines 125, 159`). Default `RX_MAX_LENGTH = 14'd10420`.
     - Add explicit output ports at frame completion (`eop`): `output reg rx_status_valid`, `output reg [13:0] rx_status_len`, `output reg [2:0] rx_status_type`, `output reg [6:0] rx_status_err_vec` (`{err_underrun, err_overrun, err_trunc, err_phy, err_undersize, err_oversize, err_crc}`), `output [3:0] rx_fsm_state_dbg`.
     - Latch `err_phy` if `RxErr` seen anywhere in `State_preamble`/`State_SFD`/`State_data`; latch `err_trunc` on premature `!Crs_dv` in `State_preamble`/`State_SFD`; latch `err_oversize` on `Too_long`; latch `err_undersize` on `Too_short`; latch `err_overrun` on `State_FFFullErrEnd`; latch `err_crc` on `State_CRCErrEnd`.
  3. `MAC_tx_addr_add.v` (**Edit**): Replace 8-byte `duram` PROM write interface (`MAC_add_prom_data/add/wr`) with `input [47:0] tx_mac_addr` muxed by `add_rd[2:0]` (`0..5`).
* **Verification Gate (`Step 2`):**
  * **TB:** `tb/unit/tb_mac_jumbo_fullduplex.v` (new).
  * **Cases:** Send/receive frames of sizes `64 B`, `1518 B`, `9600 B`, `10240 B`, `10420 B`, `10421 B` (oversize), `63 B` (undersize), bad CRC, and `MRxErr=1` mid-frame.
  * **Pass Criterion:** Exact `rx_status_len` matches payload+header bytes; `err_oversize=1` at `10421 B`, `err_undersize=1` at `63 B`, `err_crc=1` on corrupted FCS, `err_phy=1` on `MRxErr`; zero half-duplex stalls.

---

### Step 3: Replace PHY Layer (4-bit DDR RGMII + Clocking + MDIO Wiring)
* **Target Files & Modules:**
  * **REPLACE:** [Phy_int.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/Phy_int.v) $\rightarrow$ **NEW (Open-Source + Glue):** `rtl/phy/rgmii_phy_if.v`, `rtl/phy/oddr.v`, `rtl/phy/iddr.v`, `rtl/phy/ssio_ddr_in.v`, `rtl/phy/ssio_ddr_out.v`
  * **REPLACE / DELETE:** [Clk_ctrl.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/Clk_ctrl.v), `TECH/CLK_DIV2.v`, `TECH/CLK_SWITCH.v`, `TECH/*/CLK_*` $\rightarrow$ **NEW:** `rtl/phy/rgmii_clk_ctrl.v`
  * **KEEP:** [eth_miim.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/eth_miim.v) + `miim/*.v` (add top-level `IOBUF` in Step 8).
* **Exact Code Action:**
  1. **Pull from `https://github.com/alexforencich/verilog-ethernet` (MIT License):**
     - Copy `rtl/rgmii_phy_if.v`, `rtl/oddr.v`, `rtl/iddr.v`, `rtl/ssio_ddr_in.v`, `rtl/ssio_ddr_out.v` into `rtl/phy/`.
     - Set parameter `TARGET = "GENERIC"` for simulation (or `"XILINX"` for FPGA synthesis) and `USE_CLK90 = "TRUE"`.
     - **Edit/Wrap:** `rgmii_phy_if.v` exposes standard GMII (`mac_gmii_txd[7:0]`, `mac_gmii_tx_en`, `mac_gmii_tx_er`, `mac_gmii_rxd[7:0]`, `mac_gmii_rx_dv`, `mac_gmii_rx_er`, `mac_gmii_tx_clk`, `mac_gmii_rx_clk`, `mac_gmii_tx_clk_en`, `mac_gmii_rx_clk_en`). Connect directly to `MAC_tx.MTxD`/`MTxEn` and `MAC_rx.MRxD`/`MCrs_dv`/`MRxErr`!
     - Add **Internal Loopback Mux** (`input loopback_int_en`): when `1`, force `MRxD = MTxD`, `MCrs_dv = MTxEn`, `MRxErr = 1'b0`, and hold `rgmii_tx_ctl = 0` (quiet pins).
  2. **Write `rtl/phy/rgmii_clk_ctrl.v` (Custom, ~90 lines):**
     - Ports: `(input rst_n, input gtx_clk_125m, input gtx_clk90_125m, input rgmii_rxc, input [1:0] speed, input loopback_int_en, input gate_tx_clk, input gate_rx_clk, output tx_mac_clk, output tx_clk_en, output rx_mac_clk, output rx_clk_en, output rgmii_txc)`.
     - **1000M (`2'b10`):** `tx_clk_en = 1` at 125 MHz; **100M (`2'b01`):** 25 MHz enable/divided clock; **10M (`2'b00`):** 2.5 MHz enable/divided clock (use `BUFGCE`/`MMCM` for FPGA, or synchronous enable divider for generic sim—**never** ripple `always @(posedge IN) OUT <= !OUT;` feeding clock nets!).
     - Mux `rx_mac_clk`: `loopback_int_en ? tx_mac_clk : rgmii_rxc_buf`.
* **Verification Gate (`Step 3`):**
  * **TB:** `tb/unit/tb_rgmii_mdio.v` (new, with behavioral DDR RGMII PHY loopback + Clause 22 MDIO slave model).
  * **Cases:** (1) TX $\rightarrow$ RGMII DDR pins $\rightarrow$ external RX loopback at 1000M (125 MHz), 100M (25 MHz), and 10M (2.5 MHz); (2) Internal loopback with `rgmii_rxc` tied to `0`; (3) MDIO Clause 22 read/write (BMCR `0x00`, BMSR `0x01`) verifying `Mdc`, `Mdo`, `MdoEn`, `Prsd`.
  * **Pass Criterion:** Rising/falling DDR nibbles match transmitted GMII bytes at all 3 speeds; internal loopback succeeds with dead `rgmii_rxc`; MDIO reads back written PHY register value.

---

### Step 4: Upgrade TX/RX Data FIFOs & Build Parallel Sideband Status FIFO
* **Target Files & Modules:**
  * **MODIFY:** [MAC_tx_FF.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_tx/MAC_tx_FF.v) $\rightarrow$ `rtl/fifo/MAC_tx_FF.v`
  * **MODIFY:** [MAC_rx_FF.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_rx/MAC_rx_FF.v) $\rightarrow$ `rtl/fifo/MAC_rx_FF.v`
  * **NEW:** `rtl/fifo/frame_status_fifo.v` (replaces `U_rx_pkg_lgth_fifo` in `MAC_top.v:278-316`)
* **Exact Code Action:**
  1. `MAC_tx_FF.v` (**Edit**):
     - Remove `FullDuplex` (`line 107`), `Fifo_rd_retry` (`line 93`), `MAC_retry` (`line 118`), `Add_rd_reg` (`line 151`), `Add_rd_jump*` (`lines 201-204, 651-711`).
     - Widen `Tx_Hwmark`, `Tx_Lwmark` (`lines 108-109, 199-200`) and `Fifo_data_count` (`line 183`) from `[4:0]` to `[12:0]`, computing exact difference `Add_wr - Add_rd_ungray` (using `(1<<12)` wrap bit, i.e., 13-bit pointers `[12:0]` where `[11:0]` addresses RAM and `[12]` distinguishes full vs. empty!).
     - Export `output tx_fifo_full`, `output tx_fifo_almost_full`, `output tx_fifo_empty`, `output [12:0] tx_fifo_words`, `output reg tx_fifo_overrun_pulse`.
  2. `MAC_rx_FF.v` (**Edit**):
     - Widen `Rx_Hwmark`, `Rx_Lwmark` (`lines 99-100, 190-191`) and `Fifo_data_count` (`line 184`) to `[12:0]` using 13-bit pointers `[12:0]`.
     - Add clean **FWFT / prefetch** read port `(rx_fifo_rd_en, rx_fifo_dout[35:0], rx_fifo_empty, rx_fifo_almost_empty, rx_fifo_words[12:0])` so `axi_data_slave` sees data immediately on `rx_fifo_rd_en && !rx_fifo_empty` without the old `SYS_idle`/`SYS_read` multi-cycle stall.
     - Export `rx_fifo_words_mac[12:0]` (write-side occupancy in `rx_mac_clk`) and `rx_fifo_overrun_pulse` (`Almost_full` hit mid-frame).
  3. `rtl/fifo/frame_status_fifo.v` (**New Custom Wrapper around `afifo`**, ~110 lines):
     - Ports: `(input rst_rx, input clk_rx, input wr_valid, input [13:0] frame_len, input [2:0] frame_type, input [6:0] err_vec, input drop_bad_frames, input rst_axi, input clk_axi, input rd_en, output [31:0] status_dout, output full, output empty, output [8:0] rd_words, input [8:0] irq_thresh, output thresh_met)`.
     - Packs `{1'b1, 7'b0, err_vec[6:0], frame_type[2:0], frame_len[13:0]}` and writes `afifo #(32, 8)` (256-deep, or `ADDR_WIDTH=9` for 512-deep).
* **Verification Gate (`Step 4`):**
  * **TB:** `tb/unit/tb_fifos_status.v` (new).
  * **Cases:** Push 10,420-byte frame (`2,605` 32-bit words) into `MAC_tx_FF` & `MAC_rx_FF`; verify `full` never asserts before 4,095 words; push good + bad frames into `frame_status_fifo` and verify exact 32-bit status word pop order, `thresh_met`, and `rx_fifo_words` accuracy.
  * **Pass Criterion:** 10,420 B frame fits cleanly in single FIFO pass; 1-to-1 correspondence between RX frames and Status FIFO words.

---

### Step 5: Pre-FIFO RX Packet Filter & Automatic Watermark TX PAUSE
* **Target Files & Modules:**
  * **REPLACE:** [MAC_rx_add_chk.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_rx/MAC_rx_add_chk.v) & [Broadcast_filter.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_rx/Broadcast_filter.v) $\rightarrow$ **NEW:** `rtl/mac/rx_pkt_filter.v`
  * **MODIFY:** [MAC_rx.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_rx.v), [MAC_rx_ctrl.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_rx/MAC_rx_ctrl.v) (hook `filter_drop` & `pkt_type`)
  * **MODIFY:** [flow_ctrl.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_tx/flow_ctrl.v) + **NEW:** `rtl/mac/auto_pause_ctrl.v`
* **Exact Code Action:**
  1. `rtl/mac/rx_pkt_filter.v` (**New Custom RTL**, ~180 lines):
     - Ports: `clk`, `rst`, `sfd_pulse`, `byte_en`, `byte_idx[13:0]`, `rx_byte[7:0]`, `crc_reg[31:0]`, config inputs (`promiscuous_en`, `ucast_match_en`, `rx_mac_addr[47:0]`, `bcast_en`, `mcast_hash_en`, `mcast_all_en`, `mcast_hash_table[63:0]`, `vlan_filter_en`, `ethertype_filter_en`, `vlan_id_match[11:0]`, `ethertype_match[15:0]`, `drop_pause_frames`), outputs (`filter_drop`, `detected_pkt_type[2:0]`, `filtered_drop_pulse`).
     - Logic: At bytes 1..6 (DA): check `is_bcast` (`&DA == FF:FF..`), `is_mcast` (`DA[0][0] == 1 && !is_bcast`), `is_ucast_match` (`DA == rx_mac_addr`), `is_pause_da` (`01:80:C2:00:00:01`). At byte 6, sample 6 bits of `CRC_chk` (`crc_reg[31:26]`) to test `mcast_hash_table[hash_idx]`. At bytes 13..18 check EtherType (`0x8100`/`0x88A8` sets VLAN type) and VLAN ID (`[11:0]`) or EtherType match.
     - In `MAC_rx_ctrl.v:245`: include `filter_drop` in `State_drop` transition so `MAC_rx_FF` rewinds `Add_wr <= Add_wr_reg` without committing the frame to RX Data FIFO or Status FIFO (only increments `stat_rx_filtered_drop`).
  2. `rtl/mac/auto_pause_ctrl.v` (**New Custom RTL**, ~70 lines) + `flow_ctrl.v` (**Edit**):
     - Sync `rx_fifo_words_mac[12:0]` (or `rx_fifo_words_axi[12:0]`) to `tx_mac_clk` (or compare in `rx_mac_clk` and sync `xoff_req`/`xon_req` via `cdc_pulse_sync`).
     - State machine (`ST_IDLE`, `ST_XOFF_ACTIVE`):
       - `ST_IDLE` + `auto_pause_en && (rx_fifo_words >= rx_high_watermark)`: pulse `auto_xoff_pulse`, go to `ST_XOFF_ACTIVE`.
       - `ST_XOFF_ACTIVE` + `(rx_fifo_words <= rx_low_watermark) || !auto_pause_en`: pulse `auto_xon_pulse`, go to `ST_IDLE`.
     - In `flow_ctrl.v:168-183`: OR `auto_xoff_pulse` with synced `xoff_cpu` (and `auto_xon_pulse` with `xon_cpu`); export `tx_pause_sent_pulse` and `auto_xoff_active` debug flag.
* **Verification Gate (`Step 5`):**
  * **TB:** `tb/unit/tb_filter_autopause.v` (new).
  * **Cases:** Send matching unicast, non-matching unicast (dropped when `!promisc`), broadcast (`bcast_en=0/1`), multicast matching & non-matching hash bits, VLAN `0x8100`, and fill RX FIFO past `rx_high_watermark` then drain below `rx_low_watermark`.
  * **Pass Criterion:** Non-matching frames never appear in `MAC_rx_FF` or `frame_status_fifo`; crossing `rx_high_watermark` emits exactly one `XOFF` PAUSE frame with `tx_pause_quanta_set`; draining below `rx_low_watermark` emits one zero-quanta `XON` PAUSE frame.

---

### Step 6: 32-bit APB3/APB4 Control Plane, W1C IRQ, Stats, Power-Down & Debug
* **Target Files & Modules:**
  * **REPLACE:** [reg_int.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/reg_int.v) $\rightarrow$ **NEW:** `rtl/bus/apb_csr.v`
  * **REPLACE:** [RMON.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/RMON.v), [RMON_addr_gen.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/RMON/RMON_addr_gen.v), [RMON_ctrl.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/RMON/RMON_ctrl.v), [RMON_dpram.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/RMON/RMON_dpram.v) $\rightarrow$ **NEW:** `rtl/mac/mac_stats.v`
  * **NEW:** `rtl/bus/irq_ctrl.v`, `rtl/top/pwr_ctrl.v`
* **Exact Code Action:**
  1. `rtl/bus/apb_csr.v` (**New Custom RTL**, ~350 lines):
     - Standard 32-bit APB3/APB4 Slave (`PCLK`, `PRESETn`, `PSEL`, `PENABLE`, `PWRITE`, `PADDR[11:0]`, `PWDATA[31:0]`, `PRDATA[31:0]`, `PREADY`, `PSLVERR`).
     - Implements exact register map from **Section 2.2** (`0x000`–`0x108`).
     - Directly drives `eth_miim` ports (`Divider`, `Fiad`, `Rgad`, `NoPre`, `CtrlData`, `WCtrlData`, `RStat`, `ScanStat`) and reads `Busy`, `LinkFail`, `Nvalid`, `Prsd`, clearing `WCtrlData`/`RStat` when `WCtrlDataStart`/`RStatStart` asserts and latching `Prsd` on `UpdateMIIRX_DATAReg`.
     - Instantiates `cdc_sync` wrappers for all cross-domain configs (`MAC_tx`, `MAC_rx`, `MAC_rx_FF`, `MAC_tx_FF`).
  2. `rtl/bus/irq_ctrl.v` (**New Custom RTL**, ~100 lines):
     - Syncs pulse events (`tx_done`, `rx_frame_ready` on Status FIFO push, `tx_fifo_overrun`, `tx_fifo_underrun`, `rx_fifo_overrun`, `rx_crc_err`, `rx_len_err`, `rx_phy_err`, `rx_pause_rcvd`, `tx_pause_sent`) via `cdc_pulse_sync` into `PCLK`, plus `mdio_done` (`busy_d1 & ~busy`) and `status_thresh`.
     - Implements `IRQ_STATUS` (W1C) and `IRQ_ENABLE`, driving `output irq`.
  3. `rtl/mac/mac_stats.v` (**New Custom RTL**, ~220 lines):
     - Eliminates `RMON_dpram.v` (`assign #2 Clkb=Clk;`) and `RMON_ctrl.v`.
     - Uses `cdc_pulse_sync` for event pulses and byte-count accumulators (or `tx_pkt_len` / `rx_pkt_len` latched with toggle-handshake) into 14 × 32-bit `PCLK` registers with `stats_saturate` (`32'hFFFF_FFFF` clamp) and `stats_clear`.
  4. `rtl/top/pwr_ctrl.v` (**New Custom RTL**, ~70 lines):
     - On `power_down_req=1`: signals `tx_halt_req`/`rx_halt_req` $\rightarrow$ waits for `tx_fsm_state == IDLE && rx_fsm_state == IDLE` $\rightarrow$ asserts `gate_tx_clk_en` / `gate_rx_clk_en` to `rgmii_clk_ctrl` $\rightarrow$ sets `power_down_ack = 1`. Reverses sequence on wake-up.
* **Verification Gate (`Step 6`):**
  * **TB:** `tb/unit/tb_apb_irq_pwr.v` (new).
  * **Cases:** R/W sweep of all `0x000`–`0x108` registers; MDIO transaction via APB `0x040`–`0x048` + `mdio_done` IRQ; W1C clear test (`write 1` clears only targeted bit); `stats_saturate` & `stats_clear`; `power_down_req` mid-frame waits for frame boundary before `power_down_ack=1`, then clean wake-up.
  * **Pass Criterion:** Zero APB protocol violations, `irq` asserts/clears cleanly, MDIO works via APB, clocks gate only after active frame completes.

---

### Step 7: 32-bit AMBA AXI4 / AXI4-Lite Slave Data Bridge (NO DMA)
* **Target Files & Modules:**
  * **NEW:** `rtl/bus/axi_data_slave.v` (adapted from `alexforencich/verilog-axi` slave skeleton + custom Ethernet FIFO glue)
* **Exact Code Action:**
  1. **Pull Reference Skeleton from `https://github.com/alexforencich/verilog-axi` (MIT License):**
     - Use `rtl/axi_ram.v` (for AXI4 burst `AW`/`W`/`B`/`AR`/`R` state machine & `awlen`/`arlen` counters) or `rtl/axil_reg_if.v` (for AXI4-Lite) as structural reference for compliant AXI handshaking.
  2. **Write Custom FIFO & Framing Glue (`rtl/bus/axi_data_slave.v`, ~230 lines):**
     - Ports: AXI4/AXI4-Lite Slave (`ACLK`, `ARESETn`, `s_axi_awid`, `awaddr`, `awlen`, `awsize`, `awburst`, `awvalid`, `awready`, `wdata`, `wstrb`, `wlast`, `wvalid`, `wready`, `bid`, `bresp`, `bvalid`, `bready`, `arid`, `araddr`, `arlen`, `arsize`, `arburst`, `arvalid`, `arready`, `rid`, `rdata`, `rresp`, `rlast`, `rvalid`, `rready`) + FIFO ports (`tx_fifo_wr_en`, `tx_fifo_data[31:0]`, `tx_fifo_be[1:0]`, `tx_fifo_sop`, `tx_fifo_eop`, `tx_fifo_full`, `tx_fifo_almost_full`, `rx_fifo_rd_en`, `rx_fifo_dout[35:0]`, `rx_fifo_empty`, `status_fifo_rd_en`, `status_fifo_dout[31:0]`, `status_fifo_empty`, `fifo_status_word[31:0]`).
     - **Endianness Alignment Check (CRITICAL!):** Inspect [MAC_tx_FF.v:718-725](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_tx/MAC_tx_FF.v) and [MAC_rx_FF.v:391-397](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_rx/MAC_rx_FF.v): the OpenCores MAC packs first wire byte (DA[0]) into `Din[31:24]` (big-endian word order!). Ensure `axi_data_slave` either documents big-endian word packing OR performs an optional byte-swap (`{wdata[7:0], wdata[15:8], wdata[23:16], wdata[31:24]}` when little-endian AXI CPU mode is selected) so `WSTRB` and `Tx_mac_BE` match!
     - **Write Channel (`AW`/`W`/`B`):** Backpressure `WREADY` when `tx_fifo_full`; decode `0x0000–0x03FF` vs `0x0400` (`TX_DATA_EOP`) vs `0x0404` (`TX_FRAME_CTRL`); track `tx_in_frame` to generate `Tx_mac_sop` on beat 0 and `Tx_mac_eop` on `0x0400` (or `WLAST` when `use_wlast_eop=1`).
     - **Read Channel (`AR`/`R`):** 1-deep `R` skid buffer holding `rdata`/`rresp`/`rlast` cleanly across `!RREADY` stalls; pop `MAC_rx_FF` on `0x0800–0x0BFF` and `frame_status_fifo` on `0x0C00`. Return `SLVERR` on empty-FIFO underflow or invalid address.
* **Verification Gate (`Step 7`):**
  * **TB:** `tb/unit/tb_axi_data_slave.v` (new).
  * **Cases:** (1) Single-beat AXI4-Lite writes (`0x0000` + `0x0400` EOP with 1/2/3/4 valid bytes via `WSTRB`); (2) Multi-beat AXI4 `INCR` burst TX (`AWLEN=15`, `WLAST`); (3) RX burst read with random `RREADY=0` backpressure stalls; (4) TX full backpressure (`WREADY=0`) and empty RX/Status FIFO `SLVERR` check.
  * **Pass Criterion:** Zero dropped/duplicated beats under random `AWVALID`/`WVALID`/`BREADY`/`ARVALID`/`RREADY` stalls; exact byte-length & `BE` alignment at MAC TX output.

---

### Step 8: Top-Level Integration, Constraints & Full System Verification
* **Target Files & Modules:**
  * **MODIFY:** [MAC_top.v](file:///home/niranjan/Desktop/ethernet_tri_mode/rtl/verilog/MAC_top.v) $\rightarrow$ `rtl/top/MAC_top.v`
  * **NEW:** `constraints/rgmii_clocks.xdc` (Xilinx) and/or `constraints/rgmii_clocks.sdc` (Intel/generic)
  * **NEW:** `tb/top/tb_tri_mode_mac_sys.v` (replaces legacy [tb_top.v](file:///home/niranjan/Desktop/ethernet_tri_mode/bench/verilog/tb_top.v) for new verification)
* **Exact Code Action:**
  1. `rtl/top/MAC_top.v` (**Rewrite Top Wiring**):
     - Expose ONLY target ports: `PCLK`, `PRESETn`, APB3/APB4 Slave; `ACLK`, `ARESETn`, AXI4/AXI4-Lite Slave; `gtx_clk_125m`, `gtx_clk90_125m`, `irq`; RGMII (`rgmii_txc`, `rgmii_tx_ctl`, `rgmii_txd[3:0]`, `rgmii_rxc`, `rgmii_rx_ctl`, `rgmii_rxd[3:0]`); MDIO (`mdc`, `mdio_i`, `mdio_o`, `mdio_t` + optional `IOBUF` wrapper).
     - Instantiate `apb_csr`, `axi_data_slave`, `irq_ctrl`, `pwr_ctrl`, `mac_stats`, `MAC_tx`, `MAC_rx`, `frame_status_fifo`, `auto_pause_ctrl`, `rgmii_phy_if`, `rgmii_clk_ctrl`, `eth_miim`.
     - **Double-check:** Zero `M_AXI` / DMA ports anywhere in top module.
  2. `constraints/rgmii_clocks.xdc`:
     - `create_clock` for `PCLK`, `ACLK`, `gtx_clk_125m` (8.0 ns), `rgmii_rxc` (8.0 ns).
     - `create_generated_clock` on `rgmii_txc` (90° shifted).
     - `set_input_delay` / `set_output_delay` (`-clock_fall` + rising) for 125 MHz DDR RGMII setup/hold windows.
     - `set_max_delay -datapath_only` on async Gray pointers in `MAC_tx_FF`, `MAC_rx_FF`, `frame_status_fifo`; `set_false_path` on static CSR CDC 2-FF inputs.
* **Verification Gate (`Step 8` — Final System Sign-Off):**
  * **TB:** `tb/top/tb_tri_mode_mac_sys.v` (self-checking scoreboard driving APB BFM + AXI4/AXI4-Lite BFM + RGMII PHY BFM + MDIO PHY BFM).
  * **Cases:** All 8 checklist items from [tri_mode_ethernet_mac_readme.md](file:///home/niranjan/Desktop/tri_mode_ethernet_mac_readme.md#L103-L112): APB R/W, AXI burst & single-beat under backpressure, dynamic `10M / 100M / 1000M` switching, frame sweep (`64 B`, `65 B`, `1518 B`, `9600 B`, `10240 B`, `10420 B`, `10421 B` oversize), MDIO R/W, manual + auto watermark `XOFF`/`XON` + RX PAUSE honor, RX filter matrix (promisc/unicast/multicast hash/broadcast/VLAN), W1C `irq`, 32-bit stats cross-check, power-down wake-up, debug CSR readback, internal & external loopback.
  * **Pass Criterion:** 100% scoreboard match, zero unexpected errors/X-states, clean lint & timing closure.

---

## 4. Day-1 Execution Split (Start Today Without Getting Blocked)

### Environment Status & Immediate Tool Install
Checked on this host (`/home/niranjan`): `python3` and `libreoffice` are installed; `iverilog` and `verilator` are **not** installed yet (available in Ubuntu `apt`). Run this first:

```bash
sudo apt update && sudo apt install -y iverilog verilator gtkwave git
```

### Today's Concrete Checklist (Step 0 + Step 1 + Day-1 Demo Slice)

- [ ] **D1.1 — Clone Open-Source Reference Repos (for Steps 3 & 7, outside `ethernet_tri_mode` or in `vendor/`):**
  ```bash
  mkdir -p ~/Desktop/eth_refs && cd ~/Desktop/eth_refs
  git clone --depth 1 https://github.com/alexforencich/verilog-ethernet.git
  git clone --depth 1 https://github.com/alexforencich/verilog-axi.git
  ```
- [ ] **D1.2 — Compile & Lint Baseline Repo Untouched (Step 0 Gate):**
  ```bash
  cd ~/Desktop/ethernet_tri_mode
  mkdir -p build
  iverilog -g2005 -I rtl/verilog -o build/baseline_sim.vvp \
    rtl/verilog/header.v rtl/verilog/MAC_top.v rtl/verilog/MAC_tx.v rtl/verilog/MAC_rx.v \
    rtl/verilog/Phy_int.v rtl/verilog/Clk_ctrl.v rtl/verilog/reg_int.v rtl/verilog/eth_miim.v \
    rtl/verilog/afifo.v rtl/verilog/RMON.v \
    rtl/verilog/MAC_tx/*.v rtl/verilog/MAC_rx/*.v rtl/verilog/RMON/*.v \
    rtl/verilog/miim/*.v rtl/verilog/TECH/duram.v rtl/verilog/TECH/CLK_DIV2.v rtl/verilog/TECH/CLK_SWITCH.v \
    bench/verilog/tb_top.v bench/verilog/Phy_sim.v bench/verilog/host_sim.v bench/verilog/User_int_sim.v
  ```
  *(Note: `TECH/duram.v` uses Altera `altsyncram`, which requires `bench/verilog/altera_mf.v` in simulation! Add `bench/verilog/altera_mf.v` for baseline sim, or move immediately to `D1.4` to replace `duram.v`.)*
- [ ] **D1.3 — Freeze Spec & Create New Directory Structure:**
  ```bash
  cd ~/Desktop/ethernet_tri_mode
  mkdir -p rtl/{top,bus,mac,fifo,phy} tb/{unit,top} constraints docs
  cp ~/Desktop/tri_mode_ethernet_mac_readme.md docs/
  cp ~/Desktop/tri_mode_modification_guide.md docs/
  ```
- [ ] **D1.4 — Execute Step 1 (Fix `header.v`, `MAC_tx_FF.v`, `afifo.v`, & Replace `duram.v` with `generic_dpram.v`):**
  - Edit `header.v` (`DEPTH = 12`).
  - Write `rtl/fifo/generic_dpram.v` (drop-in replacement for `duram`).
  - Patch `MAC_tx_FF.v` (fix `` `MAC_RX_FF_DEPTH `` $\rightarrow$ `` `MAC_TX_FF_DEPTH ``, remove `$finish(2)`).
  - Patch `afifo.v` (2-FF Gray sync).
  - **Lint & Run `tb_dpram_afifo.v`:**
    ```bash
    verilator --lint-only -Wall -Irtl/top rtl/fifo/generic_dpram.v rtl/fifo/afifo.v
    iverilog -g2005 -I rtl/top -o build/step1.vvp rtl/fifo/generic_dpram.v rtl/fifo/afifo.v tb/unit/tb_dpram_afifo.v && vvp build/step1.vvp
    ```
- [ ] **D1.5 — Day-1 Quick-Win Demo Slice (14-bit Jumbo Limit + APB-to-MDIO Bring-Up):**
  - Clamp `RX_MAX_LENGTH` / `Frame_length_counter` to 14-bit (`10,420 B`) in `MAC_rx_ctrl.v`.
  - Prototype minimal `apb_csr.v` containing `0x000 MAC_CTRL`, `0x008 FRAME_LEN_CFG`, and `0x040–0x048 MDIO_*` wired directly to `eth_miim.v`.
  - **Run Day-1 Demo TB (`tb_day1_apb_mdio.v`):**
    ```bash
    iverilog -g2005 -I rtl/phy -o build/day1_mdio.vvp \
      rtl/bus/apb_csr.v rtl/phy/eth_miim.v rtl/phy/eth_clockgen.v \
      rtl/phy/eth_outputcontrol.v rtl/phy/eth_shiftreg.v tb/unit/tb_day1_apb_mdio.v
    vvp build/day1_mdio.vvp
    ```
  - **Day-1 Done Check:** APB writes `0x008` (`10420`), executes a Clause 22 MDIO write + read to a behavioral PHY model via `0x040`–`0x048`, and `step1.vvp` passes 4,096-entry BRAM/FIFO verification.
