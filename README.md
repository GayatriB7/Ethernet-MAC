# Tri-Mode Ethernet MAC (10/100/1000 Mbps) — Steps 0–4 Change Log & Learning Guide

This workspace contains the completed RTL and unit testbenches for **Steps 0–4** of [tri_mode_modification_guide.md](file:///home/niranjan/Desktop/tri_mode_modification_guide.md), built from the baseline OpenCores repository in [ethernet_tri_mode](file:///home/niranjan/Desktop/ethernet_tri_mode).

> **Scope Completed:** Steps **0, 1, 2, 3, and 4**  
> **Architecture:** Full-Duplex Only, CPU-Driven (**NO DMA**), 14-bit Jumbo Frames (up to `10,420 B` default / `16,383 B` programmable), 4-bit DDR RGMII + Clause 22 MDIO, 32-bit Sideband Frame Status FIFO.  
> **Remaining Steps (not yet executed):** Step 5 (`rx_pkt_filter.v`, `auto_pause_ctrl.v`), Step 6 (`apb_csr.v`, `irq_ctrl.v`, `mac_stats.v`, `pwr_ctrl.v`), Step 7 (`axi_data_slave.v`), Step 8 (`MAC_top.v`, XDC/SDC, system TB).

---

## 1. Directory Map & Disposition vs. Baseline

```text
tri_mode_eth_mac/
├── docs/
│   ├── register_map.md                  # Frozen APB / AXI / Status Word contract (Step 0)
│   ├── tri_mode_ethernet_mac_readme.md  # Target specification snapshot (Step 0)
│   └── tri_mode_modification_guide.md   # Full Steps 0–8 playbook snapshot (Step 0)
├── rtl/
│   ├── top/
│   │   └── header.v                     # MODIFIED (Steps 0 & 1): DEPTH = 12, frame-len macros
│   ├── bus/
│   │   └── cdc_sync.v                   # NEW/EXPANDED (Step 0): 2-FF, bus, pulse, ack, reset sync
│   ├── fifo/
│   │   ├── generic_dpram.v              # NEW (Step 1): replaces TECH/*/duram.v + compat wrapper
│   │   ├── afifo.v                      # MODIFIED (Step 1): 2-FF Gray sync, (N+1)-bit ptrs, comb ungray
│   │   ├── MAC_tx_FF.v                  # MODIFIED (Steps 1 & 4): depth bug fix, no $finish, 13-bit ptrs
│   │   ├── MAC_rx_FF.v                  # MODIFIED (Step 4): 13-bit ptrs, commit-on-EOP CDC, 2-deep FWFT
│   │   └── frame_status_fifo.v          # NEW (Step 4): 32-bit x 256 Sideband Status FIFO + FWFT
│   ├── mac/
│   │   ├── CRC_gen.v                    # KEPT unchanged (IEEE 802.3 CRC-32)
│   │   ├── CRC_chk.v                    # KEPT unchanged (IEEE 802.3 CRC-32)
│   │   ├── flow_ctrl.v                  # KEPT baseline (Step 5 adds auto_pause_ctrl.v)
│   │   ├── MAC_tx_addr_add.v            # MODIFIED (Step 2): direct 48-bit tx_mac_addr bus
│   │   ├── MAC_tx_Ctrl.v                # MODIFIED (Step 2): Full-Duplex only, 14-bit len, bug fixes
│   │   ├── MAC_tx.v                     # MODIFIED (Steps 2 & 4): no Ramdon_gen, 13-bit watermarks
│   │   ├── MAC_rx_ctrl.v                # MODIFIED (Step 2): 14-bit len, exact bounds, status word
│   │   └── MAC_rx.v                     # MODIFIED (Steps 2 & 4): FWFT + status + filter_drop hook
│   └── phy/
│       ├── oddr.v                       # NEW (Step 3): generic DDR output register
│       ├── iddr.v                       # NEW (Step 3): generic SAME_EDGE_PIPELINED DDR input reg
│       ├── ssio_ddr_out.v               # NEW (Step 3): width-parameterized DDR output wrapper
│       ├── ssio_ddr_in.v                # NEW (Step 3): width-parameterized DDR input wrapper
│       ├── rgmii_phy_if.v               # NEW (Step 3): 4-bit DDR RGMII + internal loopback mux
│       ├── rgmii_clk_ctrl.v             # NEW (Step 3): glitch-free ICG gate + sync clk_en dividers
│       ├── eth_miim.v                   # KEPT unchanged (Clause 22 MDIO master)
│       ├── eth_clockgen.v               # KEPT unchanged (from baseline miim/)
│       ├── eth_outputcontrol.v          # KEPT unchanged (from baseline miim/)
│       ├── eth_shiftreg.v               # KEPT unchanged (from baseline miim/)
│       └── timescale.v                  # KEPT unchanged (from baseline miim/)
├── tb/
│   ├── unit/
│   │   ├── tb_dpram_afifo.v             # Step 1 verification gate TB
│   │   ├── tb_mac_jumbo_fullduplex.v    # Step 2 verification gate TB
│   │   ├── tb_rgmii_mdio.v              # Step 3 verification gate TB
│   │   └── tb_fifos_status.v            # Step 4 verification gate TB
│   └── top/                             # Ready for Step 8 system TB
└── constraints/                         # Ready for Step 8 XDC/SDC timing constraints
```

**Deleted / Excluded from Baseline:**
- `MAC_tx/Ramdon_gen.v` (half-duplex CSMA/CD exponential backoff LFSR — obsolete in Full-Duplex)
- `TECH/duram.v`, `TECH/xilinx/duram.v`, `TECH/altera/duram.v` (replaced by `rtl/fifo/generic_dpram.v`)
- `TECH/CLK_DIV2.v`, `TECH/CLK_SWITCH.v`, `Clk_ctrl.v` (replaced by `rtl/phy/rgmii_clk_ctrl.v`)
- `Phy_int.v` (replaced by `rtl/phy/rgmii_phy_if.v`)

---

## 2. Step-by-Step Side-by-Side Walkthrough

### Step 0 — Freeze Docs, Directory Tree & CDC Primitives

**Files:**
- Reference specs copied into [docs/](file:///home/niranjan/Desktop/tri_mode_eth_mac/docs) (`register_map.md`, `tri_mode_ethernet_mac_readme.md`, `tri_mode_modification_guide.md`).
- Moved stray root `header.v` into [rtl/top/header.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/top/header.v) to match the target layout.
- Expanded [rtl/bus/cdc_sync.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/bus/cdc_sync.v).
- Copied kept baseline engines: [CRC_gen.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/mac/CRC_gen.v), [CRC_chk.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/mac/CRC_chk.v), [eth_miim.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/phy/eth_miim.v) (+ `eth_clockgen.v`, `eth_outputcontrol.v`, `eth_shiftreg.v`, `timescale.v`).

**What to Learn in `cdc_sync.v`:**

| Module | Use Case | Why It Works |
| :--- | :--- | :--- |
| `cdc_bit_sync` | Single-bit slow/static level (e.g. `tx_en`) | 2 FFs tagged `(* ASYNC_REG = "TRUE" *)` let metastability settle before logic uses `d_out`. |
| `cdc_bus_sync` | Multi-bit static CSR or Gray-coded bus | Safe **only** when at most 1 bit changes per clock (Gray) or signal is quasi-static. |
| `cdc_pulse_sync` | Open-loop 1-cycle event pulse | Converts a pulse into a level toggle so a slower destination clock never misses it; `sync2 ^ sync3` detects the edge. |
| `cdc_pulse_sync_ack` | Closed-loop pulse (fast → slow safe) | Feeds `sync2` back to source to generate `busy` until the destination has observed the toggle. |
| `reset_sync` | Async-assert, sync-deassert active-low reset | Reset takes effect immediately even if the clock is stopped, and releases cleanly on `posedge clk`. |

---

### Step 1 — Fix Baseline RTL Bugs & Replace BRAM / FIFO Primitives

**Compare Side-by-Side:**

| Baseline (`ethernet_tri_mode/rtl/verilog/`) | New (`tri_mode_eth_mac/`) | Exact Changes & Bugs Fixed |
| :--- | :--- | :--- |
| `header.v` | [rtl/top/header.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/top/header.v) | Raised `MAC_TX_FF_DEPTH` and `MAC_RX_FF_DEPTH` from `9` (512 × 32b = 2,048 B) to `12` (4,096 × 32b = **16,384 B**), so a 10,420 B jumbo frame (2,605 words) fits in one pass. Added `MAC_STATUS_FF_DEPTH = 8`, `MAC_MIN_FRAME_LEN = 7'd64`, `MAC_MAX_FRAME_LEN = 14'd10420`. |
| `TECH/duram.v`, `TECH/xilinx/duram.v`, `TECH/altera/duram.v` | [rtl/fifo/generic_dpram.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/fifo/generic_dpram.v) | Vendor-agnostic inferred true dual-port BRAM (`(* ram_style = "block" *)`). Eliminates Xilinx `RAMB16_S36_S36` 512-entry hard limit and Altera `altsyncram` simulation dependency. Also includes a thin `duram` compatibility wrapper tying `wren_b = 0`. |
| `afifo.v` | [rtl/fifo/afifo.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/fifo/afifo.v) | 1) Upgraded 1-FF Gray sync (`_dl1`) to **2-FF** (`_dl1`, `_dl2`) with `ASYNC_REG`.<br>2) Moved Gray-to-binary decode out of `posedge` blocks (fixing blocking `=` inside sequential logic) into combinational `always @(*)`.<br>3) Widened pointers from `ADDR_WIDTH` to **`ADDR_WIDTH+1`** bits and implemented the textbook Cummings full/empty check — all `2^ADDR_WIDTH` entries are now usable with exact counts.<br>4) Registered Gray pointers from next binary value (glitch-free CDC).<br>5) Gated RAM write enable with `wr_en && !full`.<br>6) Replaced `ALMOST_FULL_DEPTH[...]` slice with a sized `localparam` for strict Verilog-2001/2005 portability. |
| `MAC_tx/MAC_tx_FF.v` | [rtl/fifo/MAC_tx_FF.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/fifo/MAC_tx_FF.v) | 1) Fixed all **18 copy-paste bugs** where `` `MAC_RX_FF_DEPTH `` was used instead of `` `MAC_TX_FF_DEPTH ``.<br>2) Removed simulation-only `$finish(2);` in `MAC_FF_Err` and replaced it with synthesizable `tx_fifo_underrun_err` + clean FSM recovery to `MAC_idle`.<br>3) Stripped legacy non-UTF8 comment bytes on line 769. |

**Key Concept to Study — Why `(N+1)`-bit Gray Pointers?**  
With `N`-bit pointers, `wr_ptr == rd_ptr` means *both* empty and full — forcing old `afifo.v` to waste a slot and break occupancy subtraction when full. Adding 1 wrap bit (`N+1` bits) makes:
- **Empty:** `rd_gray_next == wr_gray_sync` (all bits equal)
- **Full:** `wr_gray_next == {~rd_gray_sync[N:N-1], rd_gray_sync[N-2:0]}` (top 2 Gray bits inverted, rest equal)
- **Exact occupancy:** `wr_bin - rd_bin_ungray` works across wrap-around without special cases.

---

### Step 2 — Strip Half-Duplex CSMA/CD & Upgrade Core MAC Framing

**Compare Side-by-Side:**

| Baseline (`ethernet_tri_mode/rtl/verilog/`) | New (`tri_mode_eth_mac/`) | Exact Changes & Bugs Fixed |
| :--- | :--- | :--- |
| `MAC_tx/Ramdon_gen.v` | *(removed)* | Half-duplex exponential backoff LFSR deleted. |
| `MAC_tx/MAC_tx_addr_add.v` | [rtl/mac/MAC_tx_addr_add.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/mac/MAC_tx_addr_add.v) | Replaced 8-byte `duram` + CPU PROM write handshake (`MAC_add_prom_*`) with a direct 48-bit `tx_mac_addr[47:0]` bus muxed by `add_rd[2:0]`. Output is **registered** to preserve the exact 1-cycle latency that `MAC_tx_ctrl` expects (bytes 6..11 of TX frame). |
| `MAC_tx/MAC_tx_Ctrl.v` | [rtl/mac/MAC_tx_Ctrl.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/mac/MAC_tx_Ctrl.v) | Stripped `FullDuplex`, `CRS`, `MaxRetry`, `Collision`, `StateJam`, `StateBackOff`, `StateJamDrop`, `JamCounter`, `RetryCnt`, `Random_init`, `Random_time_meet`, `Fifo_rd_retry`. `StateDefer` goes unconditionally to `StateIFG`. Added 14-bit `TX_MAX_LENGTH` (`TxByteCounter[13:0]`), safe `IFGset < 4` guard, `tx_done_pulse`, `tx_fsm_state_dbg[3:0]`, and fixed default `TxD_tmp = 8'h00` (was `2'b0`). Also shifted `MAC_tx_addr_rd` window from `4..9` to `5..10` to compensate for `MAC_tx_addr_add`'s 1-cycle registered read latency so `SA[0..5]` align exactly on frame bytes `6..11`. |
| `MAC_tx.v` | [rtl/mac/MAC_tx.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/mac/MAC_tx.v) | Removed half-duplex ports & `U_Ramdon_gen`; wired `tx_mac_addr[47:0]`, `TX_MAX_LENGTH[13:0]`, 13-bit watermarks, and TX FIFO status/error outputs. |
| `MAC_rx/MAC_rx_ctrl.v` | [rtl/mac/MAC_rx_ctrl.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/mac/MAC_rx_ctrl.v) | 1) Narrowed `RX_MAX_LENGTH` & `Frame_length_counter` to 14-bit (`[13:0]`, default `10,420 B`).<br>2) **Fixed off-by-one bug in `Too_short`/`Too_long` & `rx_status_len`:** gated `Frame_length_counter` increment on `Current_state == State_data && Crs_dv` and set `frame_len_actual = Frame_length_counter` so the counter holds the exact wire byte count (`63` for 63 B → `Too_short=1`, `64` for 64 B → OK, `10,420` → OK, `10,421` → `Too_long=1`).<br>3) Added sticky per-frame error latches (`err_phy`, `err_trunc`, `err_oversize`, `err_undersize`, `err_overrun`, `err_crc`) and frame-type classification (Unicast `000`, Multicast `001`, Broadcast `010`, VLAN `011`, PAUSE `100`).<br>4) Emits 1-cycle `rx_status_valid` with `rx_status_len` (excludes 4B FCS when `rx_append_crc == 0`), `rx_status_type`, `rx_status_err_vec`, and `rx_fsm_state_dbg`.<br>5) Fixed `da_all_ff` initialization (`0` in both reset and idle, not `1`) so truncated preamble frames aren't mislabeled Broadcast.<br>6) Fixed blocking `=` in combinational `MAC_add_en` block (baseline used `<=`).<br>7) Added `filter_drop` input hook ready for Step 5 `rx_pkt_filter.v`. |
| `MAC_rx.v` | [rtl/mac/MAC_rx.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/mac/MAC_rx.v) | Wired updated `MAC_rx_ctrl`, `MAC_rx_FF`, and kept `CRC_chk`. Exposed `rx_byte_out`, `rx_byte_en`, `MAC_add_en`, `CRC_init`, `broadcast_ptr`, `filter_drop` for Step 5 drop-in filter integration. |

---

### Step 3 — Replace PHY Layer (4-bit DDR RGMII + Clocking + MDIO)

> **Implementation note:** Because `iverilog`/`verilator` were not installed and no external `eth_refs` clone existed on disk, self-contained generic/synthesizable DDR primitives (`oddr.v`, `iddr.v`, `ssio_ddr_out.v`, `ssio_ddr_in.v`, `rgmii_phy_if.v`) were authored cleanly matching the exact port contract in Step 3 of the playbook (no external dependency required).

**Compare Side-by-Side:**

| Baseline | New (`tri_mode_eth_mac/rtl/phy/`) | Exact Changes & Design Details |
| :--- | :--- | :--- |
| `Phy_int.v` *(had `!MTxD_dl1` bug on line 139)* | [oddr.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/phy/oddr.v), [iddr.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/phy/iddr.v), [ssio_ddr_out.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/phy/ssio_ddr_out.v), [ssio_ddr_in.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/phy/ssio_ddr_in.v), [rgmii_phy_if.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/phy/rgmii_phy_if.v) | Full RGMII v2.0 4-bit DDR interface:<br>• **1000M (`2'b10`):** Rising edge = `txd[3:0]` / `tx_en`; falling edge = `txd[7:4]` / `tx_en ^ tx_er`.<br>• **10/100M (`2'b00`/`2'b01`):** Low/high nibbles serialized across two cycles and duplicated on both DDR edges.<br>• **Internal Loopback Mux (`loopback_int_en=1`):** Routes `MTxD/MTxEn` directly to `MRxD/MCrs_dv`, forces `MRxErr=0`, and clamps external `rgmii_txd=0`, `rgmii_tx_ctl=0`.<br>• `iddr` uses `SAME_EDGE_PIPELINED` capture so downstream MAC sees both nibbles aligned to `posedge rx_mac_clk`. |
| `Clk_ctrl.v`, `TECH/CLK_DIV2.v`, `TECH/CLK_SWITCH.v` | [rgmii_clk_ctrl.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/phy/rgmii_clk_ctrl.v) | Eliminated ripple dividers and simulation-only clock muxes:<br>• Synchronous clock-enable dividers from 125 MHz: `div=0` (125 MHz / 1G), `div=4` (25 MHz / 100M), `div=49` (2.5 MHz / 10M).<br>• Glitch-free latch-based clock-gating (ICG model) for `gate_tx_clk` and `gate_rx_clk` (Power-Down ready).<br>• 2-FF synchronized `speed` into `rx_clk_src` domain.<br>• Internal loopback mux switches `rx_clk_src` to `gtx_clk_125m` so loopback works even when `rgmii_rxc` is dead (`0`).<br>• **FPGA note:** swap generic ICG/mux for `BUFGCE`/`BUFGMUX_CTRL` during Xilinx synthesis. |
| `eth_miim.v`, `miim/*.v` | [rtl/phy/eth_miim.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/phy/eth_miim.v) (+ helpers) | Kept proven OpenCores Clause 22 MDIO master untouched; runs directly on `PCLK` (zero CDC needed when wired to APB CSRs in Step 6). |

---

### Step 4 — Upgrade TX/RX Data FIFOs & Build Parallel Sideband Status FIFO

**Compare Side-by-Side:**

| Baseline | New (`tri_mode_eth_mac/rtl/fifo/`) | Exact Changes & Design Details |
| :--- | :--- | :--- |
| `MAC_tx/MAC_tx_FF.v` | [MAC_tx_FF.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/fifo/MAC_tx_FF.v) | • Removed `FullDuplex`, `Fifo_rd_retry`, `MAC_retry`, `Add_rd_reg`, `Add_rd_jump*`.<br>• 13-bit pointers (`[12:0]`) & 13-bit `Tx_Hwmark`/`Tx_Lwmark`/`tx_fifo_words`.<br>• Fixed 1-word frame edge case in `SYS_SOP` (`Tx_mac_wr_dl1 && Tx_mac_eop_dl1`) **and** `Packet_number_add`.<br>• Preserved big-endian byte extraction (`MAC_byte3 -> [31:24]`, ..., `MAC_byte0 -> [7:0]`).<br>• Exported `tx_fifo_full`, `tx_fifo_almost_full`, `tx_fifo_empty`, `tx_fifo_words[12:0]`, `tx_fifo_overrun_pulse`, `tx_fifo_underrun_err`. |
| `MAC_rx/MAC_rx_FF.v` | [MAC_rx_FF.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/fifo/MAC_rx_FF.v) | • 13-bit pointers (`[12:0]`) & 13-bit `Rx_Hwmark`/`Rx_Lwmark`/`rx_fifo_words`/`rx_fifo_words_mac`.<br>• **Commit-on-EOP CDC:** `Add_wr_commit_gray` only advances 2 cycles after a *good* frame finishes (`State_be0..3`). Bad/filtered frames rewind `Add_wr <= Add_wr_reg` locally in `Clk_MAC` — **eliminating backward Gray-code jumps across the clock boundary.**<br>• **2-entry FWFT prefetch buffer** on `Clk_SYS` absorbs 1-cycle BRAM read latency for continuous 1-word/cycle AXI burst reads (`rx_fifo_rd_en`, `rx_fifo_dout`, `rx_fifo_empty`, `rx_fifo_almost_empty`, `rx_fifo_words`).<br>• Legacy `Rx_mac_*` outputs share the same FWFT pop path (no dual-reader conflict).<br>• Exported `rx_fifo_words_mac[12:0]` (for Step 5 auto-PAUSE) and `rx_fifo_overrun_pulse`. |
| `MAC_top.v` `U_rx_pkg_lgth_fifo` (16-bit) | [frame_status_fifo.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/fifo/frame_status_fifo.v) | Wraps `afifo #(32, 8)` (256 × 32-bit, parameterizable to 512) with a **2-entry FWFT output stage** on `clk_axi`. Drops bad frames when `drop_bad_frames && (|err_vec)`. Exports `thresh_met` when `rd_words >= irq_thresh`. *(Declared `afifo_rd_en` before `u_status_afifo` instantiation for strict Verilog-2005 compliance.)* |

**32-bit Sideband Frame Status Word Format (`frame_status_fifo`):**

```text
 31   30         24   23    22    21     20    19    18    17     16    14  13                0
+----+-------------+-----+-----+------+-----+-----+-----+------+---------+-------------------+
|VAL |  RESERVED   | UND | OVR | TRNC | PHY | USZ | OSZ | CRC  |  TYPE   |  FRAME_LEN_BYTES  |
| 1b |     7b      | 1b  | 1b  |  1b  | 1b  | 1b  | 1b  |  1b  |   3b    |        14b        |
+----+-------------+-----+-----+------+-----+-----+-----+------+---------+-------------------+
```

---

## 3. Verification Status & How to Run the Testbenches

### Static Structural Audit & Manual Review Fixes (Completed on This Host)
`iverilog` and `verilator` are **not currently installed** on this machine (and `sudo` requires a password). In addition to the Python static structural audit across all **26 RTL files** and **4 unit testbenches**, a cycle-accurate manual RTL review caught and fixed **5 real bugs**:
1. **[frame_status_fifo.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/fifo/frame_status_fifo.v):** `afifo_rd_en` was used in `u_status_afifo` before its `wire` declaration (strict Verilog-2005 error) — moved declaration above instantiation.
2. **[MAC_rx_ctrl.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/mac/MAC_rx_ctrl.v):** `Frame_length_counter` was incremented on the `!Crs_dv` exit cycle while `frame_len_actual` subtracted 1 — causing 64 B to falsely flag `Too_short` and 10,421 B to miss `Too_long`. Fixed by gating the increment on `&& Crs_dv` and setting `frame_len_actual = Frame_length_counter`. Also aligned `da_all_ff` reset value to `1'b0`.
3. **[MAC_tx_Ctrl.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/mac/MAC_tx_Ctrl.v):** `MAC_tx_addr_rd` window (`4..9`) was 1 cycle early for `MAC_tx_addr_add`'s registered output (would emit `SA[1..5]` starting at byte 6). Shifted window to `5..10` so `SA[0..5]` land cleanly on bytes `6..11`.
4. **[MAC_tx_FF.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/rtl/fifo/MAC_tx_FF.v):** `Packet_number_add` missed the 1-word frame path (`SYS_SOP` with `Tx_mac_wr_dl1 && Tx_mac_eop_dl1`). Added it.
5. **[tb_dpram_afifo.v](file:///home/niranjan/Desktop/tri_mode_eth_mac/tb/unit/tb_dpram_afifo.v):** Added `#1;` before sampling `dout` after `@(posedge clk_a)` so the registered BRAM read NBA settles before comparison.

*(Integration note for Step 8: in 10/100 Mbps modes, align `rgmii_phy_if.v`'s `tx_odd_nibble` nibble rate with the MAC TX byte-rate `tx_clk_en` so each byte gets two nibble cycles.)*

- **UTF-8 encoding:** Clean (legacy non-UTF8 bytes eliminated)
- **Balanced keywords & parens:** `module/endmodule`, `begin/end`, `case/endcase`, `function/endfunction`, `()` — **0 mismatches**
- **Hygiene rules:** Zero `$finish` in `rtl/`, zero `MAC_RX_FF_DEPTH` references in `MAC_tx_FF.v`, zero leftover half-duplex symbols (`FullDuplex`, `CRS`, `MaxRetry`, `StateJam`, `StateBackOff`, `StateJamDrop`, `Fifo_rd_retry`, `Ramdon_gen`, `MAC_retry`) in `MAC_tx*`
- **Port matching:** Every module instantiation in RTL and TBs matches 100% of declared target ports — **0 errors**

### Install Simulators & Run All 4 Gate Testbenches
Once you install `iverilog`, `verilator`, and `gtkwave`:

```bash
sudo apt update && sudo apt install -y iverilog verilator gtkwave
cd ~/Desktop/tri_mode_eth_mac
mkdir -p build

# Step 1 gate: generic_dpram (4,096 entries) + afifo (256 entries)
iverilog -g2005 -I rtl/top -o build/step1.vvp \
  rtl/fifo/generic_dpram.v rtl/fifo/afifo.v tb/unit/tb_dpram_afifo.v && vvp build/step1.vvp

# Step 2 gate: MAC_rx jumbo & error-flag sweep (63 B .. 10,421 B, bad CRC, MRxErr)
iverilog -g2005 -I rtl/top -o build/step2.vvp \
  rtl/fifo/generic_dpram.v rtl/fifo/MAC_rx_FF.v \
  rtl/mac/CRC_chk.v rtl/mac/MAC_rx_ctrl.v rtl/mac/MAC_rx.v \
  tb/unit/tb_mac_jumbo_fullduplex.v && vvp build/step2.vvp

# Step 3 gate: RGMII DDR loopback + dead-rxc internal loopback + Clause 22 MDIO
iverilog -g2005 -I rtl/top -I rtl/phy -o build/step3.vvp \
  rtl/phy/oddr.v rtl/phy/iddr.v rtl/phy/ssio_ddr_out.v rtl/phy/ssio_ddr_in.v \
  rtl/phy/rgmii_clk_ctrl.v rtl/phy/rgmii_phy_if.v \
  rtl/phy/eth_miim.v rtl/phy/eth_clockgen.v rtl/phy/eth_outputcontrol.v rtl/phy/eth_shiftreg.v \
  tb/unit/tb_rgmii_mdio.v && vvp build/step3.vvp

# Step 4 gate: 10,420 B frame (2,605 words) in MAC_tx_FF + Sideband frame_status_fifo
iverilog -g2005 -I rtl/top -o build/step4.vvp \
  rtl/fifo/generic_dpram.v rtl/fifo/afifo.v rtl/fifo/MAC_tx_FF.v rtl/fifo/frame_status_fifo.v \
  tb/unit/tb_fifos_status.v && vvp build/step4.vvp

# Optional Verilator lint pass across Steps 0–4 RTL
verilator --lint-only -Wall -Irtl/top -Irtl/phy \
  rtl/bus/cdc_sync.v rtl/fifo/*.v rtl/mac/*.v rtl/phy/*.v
```

*(Note: When running Step 3's `tb_rgmii_mdio.v`, `eth_miim.v` has `` `timescale 1ns/10ps ``; check that your MDIO slave model's turnaround bit count aligns with `eth_shiftreg.v` if you expand it for full BMSR/PHY-ID tests.)*
