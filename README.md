# Tri-Mode Ethernet MAC (10/100/1000 Mbps) — Steps 0–7 Change Log & Learning Guide

This workspace contains the completed RTL for **Steps 0–7** (plus unit testbenches from **Steps 0–4**) of [tri_mode_modification_guide.md](docs/tri_mode_modification_guide.md), built from the baseline OpenCores `ethernet_tri_mode` repository.

> **Scope Completed:** Steps **0, 1, 2, 3, and 4** (RTL + unit TBs) and Steps **5, 6, and 7** (**RTL only** — no new testbenches or simulation runs added).  
> **Architecture:** Full-Duplex Only, CPU-Driven (**NO DMA**, zero `M_AXI`), 14-bit Jumbo Frames (up to `10,420 B` default / `16,383 B` programmable), 4-bit DDR RGMII + Clause 22 MDIO, 32-bit Sideband Frame Status FIFO, 32-bit APB3/APB4 Control Plane, 32-bit AXI4/AXI4-Lite Slave Data Plane (**Option A:** little-endian AXI ↔ big-endian MAC byte-swap, `LITTLE_ENDIAN = 1`).  
> **Remaining Steps (not yet executed):** Steps 5–7 verification testbenches/lint/sim, Step 8 (`rtl/top/MAC_top.v`, XDC/SDC timing constraints, full system TB `tb/top/tb_tri_mode_mac_sys.v`).

---

## 1. Directory Map & Disposition vs. Baseline

```text
Ethernet-MAC/
├── docs/
│   ├── register_map.md                  # Frozen APB / AXI / Status Word contract (Step 0)
│   ├── tri_mode_ethernet_mac_readme.md  # Target specification snapshot (Step 0)
│   └── tri_mode_modification_guide.md   # Full Steps 0–8 playbook snapshot (Step 0)
├── rtl/                                 # 33 Verilog RTL files total
│   ├── top/
│   │   ├── header.v                     # MODIFIED (Steps 0 & 1): DEPTH = 12, frame-len macros
│   │   └── pwr_ctrl.v                   # NEW (Step 6): FSM-quiesce power-down & clock gating ctrl
│   ├── bus/
│   │   ├── cdc_sync.v                   # NEW/EXPANDED (Step 0): 2-FF, bus, pulse, ack, reset sync
│   │   ├── apb_csr.v                    # NEW (Step 6): 32-bit APB3/APB4 CSRs (0x000–0x108) + MDIO + CDC
│   │   ├── irq_ctrl.v                   # NEW (Step 6): 12-bit W1C interrupt controller with CDC
│   │   └── axi_data_slave.v             # NEW (Step 7): 32-bit AXI4/AXI4-Lite slave data bridge (NO DMA)
│   ├── fifo/
│   │   ├── generic_dpram.v              # NEW (Step 1): replaces TECH/*/duram.v + compat wrapper
│   │   ├── afifo.v                      # MODIFIED (Step 1): 2-FF Gray sync, (N+1)-bit ptrs, comb ungray
│   │   ├── MAC_tx_FF.v                  # MODIFIED (Steps 1 & 4): depth bug fix, no $finish, 13-bit ptrs
│   │   ├── MAC_rx_FF.v                  # MODIFIED (Step 4): 13-bit ptrs, commit-on-EOP CDC, 2-deep FWFT
│   │   └── frame_status_fifo.v          # NEW (Step 4): 32-bit x 256 Sideband Status FIFO + FWFT
│   ├── mac/
│   │   ├── CRC_gen.v                    # KEPT unchanged (IEEE 802.3 CRC-32)
│   │   ├── CRC_chk.v                    # MODIFIED (Step 5): exposed crc_reg[31:0] tap for mcast hash
│   │   ├── flow_ctrl.v                  # MODIFIED (Step 5): auto-PAUSE + manual en + stat/debug pulses
│   │   ├── auto_pause_ctrl.v            # NEW (Step 5): watermark hysteresis XOFF/XON ctrl + CDC pulses
│   │   ├── rx_pkt_filter.v              # NEW (Step 5): pre-FIFO DA/mcast-hash/VLAN/EtherType filter
│   │   ├── mac_stats.v                  # NEW (Step 6): 14 x 32-bit APB-readable CDC stat counters
│   │   ├── MAC_tx_addr_add.v            # MODIFIED (Step 2): direct 48-bit tx_mac_addr bus
│   │   ├── MAC_tx_Ctrl.v                # MODIFIED (Step 2): Full-Duplex only, 14-bit len, bug fixes
│   │   ├── MAC_tx.v                     # MODIFIED (Steps 2, 4 & 5): no Ramdon_gen, auto-PAUSE & status ports
│   │   ├── MAC_rx_ctrl.v                # MODIFIED (Steps 2 & 5): 14-bit len, status word, filter/PAUSE drop
│   │   └── MAC_rx.v                     # MODIFIED (Steps 2, 4 & 5): instantiates rx_pkt_filter + FWFT/status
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
│   │   ├── tb_mac_jumbo_fullduplex.v    # Step 2 verification gate TB (needs Step 5 port tie-offs; see Sec. 3)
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
- `MAC_rx/MAC_rx_add_chk.v`, `MAC_rx/Broadcast_filter.v` (replaced by `rtl/mac/rx_pkt_filter.v` in Step 5)
- `reg_int.v` (replaced by `rtl/bus/apb_csr.v` in Step 6)
- `RMON.v`, `RMON/RMON_addr_gen.v`, `RMON/RMON_ctrl.v`, `RMON/RMON_dpram.v` (replaced by `rtl/mac/mac_stats.v` in Step 6)

---

## 2. Step-by-Step Side-by-Side Walkthrough

### Step 0 — Freeze Docs, Directory Tree & CDC Primitives

**Files:**
- Reference specs copied into [docs/](docs/) (`register_map.md`, `tri_mode_ethernet_mac_readme.md`, `tri_mode_modification_guide.md`).
- Moved stray root `header.v` into [rtl/top/header.v](rtl/top/header.v) to match the target layout.
- Expanded [rtl/bus/cdc_sync.v](rtl/bus/cdc_sync.v).
- Copied kept baseline engines: [CRC_gen.v](rtl/mac/CRC_gen.v), [CRC_chk.v](rtl/mac/CRC_chk.v), [eth_miim.v](rtl/phy/eth_miim.v) (+ `eth_clockgen.v`, `eth_outputcontrol.v`, `eth_shiftreg.v`, `timescale.v`).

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

| Baseline (`ethernet_tri_mode/rtl/verilog/`) | New (`Ethernet-MAC/`) | Exact Changes & Bugs Fixed |
| :--- | :--- | :--- |
| `header.v` | [rtl/top/header.v](rtl/top/header.v) | Raised `MAC_TX_FF_DEPTH` and `MAC_RX_FF_DEPTH` from `9` (512 × 32b = 2,048 B) to `12` (4,096 × 32b = **16,384 B**), so a 10,420 B jumbo frame (2,605 words) fits in one pass. Added `MAC_STATUS_FF_DEPTH = 8`, `MAC_MIN_FRAME_LEN = 7'd64`, `MAC_MAX_FRAME_LEN = 14'd10420`. |
| `TECH/duram.v`, `TECH/xilinx/duram.v`, `TECH/altera/duram.v` | [rtl/fifo/generic_dpram.v](rtl/fifo/generic_dpram.v) | Vendor-agnostic inferred true dual-port BRAM (`(* ram_style = "block" *)`). Eliminates Xilinx `RAMB16_S36_S36` 512-entry hard limit and Altera `altsyncram` simulation dependency. Also includes a thin `duram` compatibility wrapper tying `wren_b = 0`. |
| `afifo.v` | [rtl/fifo/afifo.v](rtl/fifo/afifo.v) | 1) Upgraded 1-FF Gray sync (`_dl1`) to **2-FF** (`_dl1`, `_dl2`) with `ASYNC_REG`.<br>2) Moved Gray-to-binary decode out of `posedge` blocks (fixing blocking `=` inside sequential logic) into combinational `always @(*)`.<br>3) Widened pointers from `ADDR_WIDTH` to **`ADDR_WIDTH+1`** bits and implemented the textbook Cummings full/empty check — all `2^ADDR_WIDTH` entries are now usable with exact counts.<br>4) Registered Gray pointers from next binary value (glitch-free CDC).<br>5) Gated RAM write enable with `wr_en && !full`.<br>6) Replaced `ALMOST_FULL_DEPTH[...]` slice with a sized `localparam` for strict Verilog-2001/2005 portability. |
| `MAC_tx/MAC_tx_FF.v` | [rtl/fifo/MAC_tx_FF.v](rtl/fifo/MAC_tx_FF.v) | 1) Fixed all **18 copy-paste bugs** where `` `MAC_RX_FF_DEPTH `` was used instead of `` `MAC_TX_FF_DEPTH ``.<br>2) Removed simulation-only `$finish(2);` in `MAC_FF_Err` and replaced it with synthesizable `tx_fifo_underrun_err` + clean FSM recovery to `MAC_idle`.<br>3) Stripped legacy non-UTF8 comment bytes on line 769. |

**Key Concept to Study — Why `(N+1)`-bit Gray Pointers?**  
With `N`-bit pointers, `wr_ptr == rd_ptr` means *both* empty and full — forcing old `afifo.v` to waste a slot and break occupancy subtraction when full. Adding 1 wrap bit (`N+1` bits) makes:
- **Empty:** `rd_gray_next == wr_gray_sync` (all bits equal)
- **Full:** `wr_gray_next == {~rd_gray_sync[N:N-1], rd_gray_sync[N-2:0]}` (top 2 Gray bits inverted, rest equal)
- **Exact occupancy:** `wr_bin - rd_bin_ungray` works across wrap-around without special cases.

---

### Step 2 — Strip Half-Duplex CSMA/CD & Upgrade Core MAC Framing

**Compare Side-by-Side:**

| Baseline (`ethernet_tri_mode/rtl/verilog/`) | New (`Ethernet-MAC/`) | Exact Changes & Bugs Fixed |
| :--- | :--- | :--- |
| `MAC_tx/Ramdon_gen.v` | *(removed)* | Half-duplex exponential backoff LFSR deleted. |
| `MAC_tx/MAC_tx_addr_add.v` | [rtl/mac/MAC_tx_addr_add.v](rtl/mac/MAC_tx_addr_add.v) | Replaced 8-byte `duram` + CPU PROM write handshake (`MAC_add_prom_*`) with a direct 48-bit `tx_mac_addr[47:0]` bus muxed by `add_rd[2:0]`. Output is **registered** to preserve the exact 1-cycle latency that `MAC_tx_ctrl` expects (bytes 6..11 of TX frame). |
| `MAC_tx/MAC_tx_Ctrl.v` | [rtl/mac/MAC_tx_Ctrl.v](rtl/mac/MAC_tx_Ctrl.v) | Stripped `FullDuplex`, `CRS`, `MaxRetry`, `Collision`, `StateJam`, `StateBackOff`, `StateJamDrop`, `JamCounter`, `RetryCnt`, `Random_init`, `Random_time_meet`, `Fifo_rd_retry`. `StateDefer` goes unconditionally to `StateIFG`. Added 14-bit `TX_MAX_LENGTH` (`TxByteCounter[13:0]`), safe `IFGset < 4` guard, `tx_done_pulse`, `tx_fsm_state_dbg[3:0]`, and fixed default `TxD_tmp = 8'h00` (was `2'b0`). Also shifted `MAC_tx_addr_rd` window from `4..9` to `5..10` to compensate for `MAC_tx_addr_add`'s 1-cycle registered read latency so `SA[0..5]` align exactly on frame bytes `6..11`. |
| `MAC_tx.v` | [rtl/mac/MAC_tx.v](rtl/mac/MAC_tx.v) | Removed half-duplex ports & `U_Ramdon_gen`; wired `tx_mac_addr[47:0]`, `TX_MAX_LENGTH[13:0]`, 13-bit watermarks, and TX FIFO status/error outputs. |
| `MAC_rx/MAC_rx_ctrl.v` | [rtl/mac/MAC_rx_ctrl.v](rtl/mac/MAC_rx_ctrl.v) | 1) Narrowed `RX_MAX_LENGTH` & `Frame_length_counter` to 14-bit (`[13:0]`, default `10,420 B`).<br>2) **Fixed off-by-one bug in `Too_short`/`Too_long` & `rx_status_len`:** gated `Frame_length_counter` increment on `Current_state == State_data && Crs_dv` and set `frame_len_actual = Frame_length_counter` so the counter holds the exact wire byte count (`63` for 63 B → `Too_short=1`, `64` for 64 B → OK, `10,420` → OK, `10,421` → `Too_long=1`).<br>3) Added sticky per-frame error latches (`err_phy`, `err_trunc`, `err_oversize`, `err_undersize`, `err_overrun`, `err_crc`) and frame-type classification (Unicast `000`, Multicast `001`, Broadcast `010`, VLAN `011`, PAUSE `100`).<br>4) Emits 1-cycle `rx_status_valid` with `rx_status_len` (excludes 4B FCS when `rx_append_crc == 0`), `rx_status_type`, `rx_status_err_vec`, and `rx_fsm_state_dbg`.<br>5) Fixed `da_all_ff` initialization (`0` in both reset and idle, not `1`) so truncated preamble frames aren't mislabeled Broadcast.<br>6) Fixed blocking `=` in combinational `MAC_add_en` block (baseline used `<=`).<br>7) Added `filter_drop` input hook (wired in Step 5). |
| `MAC_rx.v` | [rtl/mac/MAC_rx.v](rtl/mac/MAC_rx.v) | Wired updated `MAC_rx_ctrl`, `MAC_rx_FF`, and `CRC_chk`. Exposed `rx_byte_out`, `rx_byte_en`, `MAC_add_en`, `CRC_init`, `broadcast_ptr`, `filter_drop` (connected to `rx_pkt_filter.v` in Step 5). |

---

### Step 3 — Replace PHY Layer (4-bit DDR RGMII + Clocking + MDIO)

> **Implementation note:** Because `iverilog`/`verilator` were not installed and no external `eth_refs` clone existed on disk, self-contained generic/synthesizable DDR primitives (`oddr.v`, `iddr.v`, `ssio_ddr_out.v`, `ssio_ddr_in.v`, `rgmii_phy_if.v`) were authored cleanly matching the exact port contract in Step 3 of the playbook (no external dependency required).

**Compare Side-by-Side:**

| Baseline | New (`Ethernet-MAC/rtl/phy/`) | Exact Changes & Design Details |
| :--- | :--- | :--- |
| `Phy_int.v` *(had `!MTxD_dl1` bug on line 139)* | [oddr.v](rtl/phy/oddr.v), [iddr.v](rtl/phy/iddr.v), [ssio_ddr_out.v](rtl/phy/ssio_ddr_out.v), [ssio_ddr_in.v](rtl/phy/ssio_ddr_in.v), [rgmii_phy_if.v](rtl/phy/rgmii_phy_if.v) | Full RGMII v2.0 4-bit DDR interface:<br>• **1000M (`2'b10`):** Rising edge = `txd[3:0]` / `tx_en`; falling edge = `txd[7:4]` / `tx_en ^ tx_er`.<br>• **10/100M (`2'b00`/`2'b01`):** Low/high nibbles serialized across two cycles and duplicated on both DDR edges.<br>• **Internal Loopback Mux (`loopback_int_en=1`):** Routes `MTxD/MTxEn` directly to `MRxD/MCrs_dv`, forces `MRxErr=0`, and clamps external `rgmii_txd=0`, `rgmii_tx_ctl=0`.<br>• `iddr` uses `SAME_EDGE_PIPELINED` capture so downstream MAC sees both nibbles aligned to `posedge rx_mac_clk`. |
| `Clk_ctrl.v`, `TECH/CLK_DIV2.v`, `TECH/CLK_SWITCH.v` | [rgmii_clk_ctrl.v](rtl/phy/rgmii_clk_ctrl.v) | Eliminated ripple dividers and simulation-only clock muxes:<br>• Synchronous clock-enable dividers from 125 MHz: `div=0` (125 MHz / 1G), `div=4` (25 MHz / 100M), `div=49` (2.5 MHz / 10M).<br>• Glitch-free latch-based clock-gating (ICG model) for `gate_tx_clk` and `gate_rx_clk` (Power-Down ready).<br>• 2-FF synchronized `speed` into `rx_clk_src` domain.<br>• Internal loopback mux switches `rx_clk_src` to `gtx_clk_125m` so loopback works even when `rgmii_rxc` is dead (`0`).<br>• **FPGA note:** swap generic ICG/mux for `BUFGCE`/`BUFGMUX_CTRL` during Xilinx synthesis. |
| `eth_miim.v`, `miim/*.v` | [rtl/phy/eth_miim.v](rtl/phy/eth_miim.v) (+ helpers) | Kept proven OpenCores Clause 22 MDIO master untouched; runs directly on `PCLK` (zero CDC needed with `apb_csr.v` from Step 6). |

---

### Step 4 — Upgrade TX/RX Data FIFOs & Build Parallel Sideband Status FIFO

**Compare Side-by-Side:**

| Baseline | New (`Ethernet-MAC/rtl/fifo/`) | Exact Changes & Design Details |
| :--- | :--- | :--- |
| `MAC_tx/MAC_tx_FF.v` | [MAC_tx_FF.v](rtl/fifo/MAC_tx_FF.v) | • Removed `FullDuplex`, `Fifo_rd_retry`, `MAC_retry`, `Add_rd_reg`, `Add_rd_jump*`.<br>• 13-bit pointers (`[12:0]`) & 13-bit `Tx_Hwmark`/`Tx_Lwmark`/`tx_fifo_words`.<br>• Fixed 1-word frame edge case in `SYS_SOP` (`Tx_mac_wr_dl1 && Tx_mac_eop_dl1`) **and** `Packet_number_add`.<br>• Preserved big-endian byte extraction (`MAC_byte3 -> [31:24]`, ..., `MAC_byte0 -> [7:0]`).<br>• Exported `tx_fifo_full`, `tx_fifo_almost_full`, `tx_fifo_empty`, `tx_fifo_words[12:0]`, `tx_fifo_overrun_pulse`, `tx_fifo_underrun_err`. |
| `MAC_rx/MAC_rx_FF.v` | [MAC_rx_FF.v](rtl/fifo/MAC_rx_FF.v) | • 13-bit pointers (`[12:0]`) & 13-bit `Rx_Hwmark`/`Rx_Lwmark`/`rx_fifo_words`/`rx_fifo_words_mac`.<br>• **Commit-on-EOP CDC:** `Add_wr_commit_gray` only advances 2 cycles after a *good* frame finishes (`State_be0..3`). Bad/filtered frames rewind `Add_wr <= Add_wr_reg` locally in `Clk_MAC` — **eliminating backward Gray-code jumps across the clock boundary.**<br>• **2-entry FWFT prefetch buffer** on `Clk_SYS` absorbs 1-cycle BRAM read latency for continuous 1-word/cycle AXI burst reads (`rx_fifo_rd_en`, `rx_fifo_dout`, `rx_fifo_empty`, `rx_fifo_almost_empty`, `rx_fifo_words`).<br>• Legacy `Rx_mac_*` outputs share the same FWFT pop path (no dual-reader conflict).<br>• Exported `rx_fifo_words_mac[12:0]` (used by Step 5 `auto_pause_ctrl`) and `rx_fifo_overrun_pulse`. |
| `MAC_top.v` `U_rx_pkg_lgth_fifo` (16-bit) | [frame_status_fifo.v](rtl/fifo/frame_status_fifo.v) | Wraps `afifo #(32, 8)` (256 × 32-bit, parameterizable to 512) with a **2-entry FWFT output stage** on `clk_axi`. Drops bad frames when `drop_bad_frames && (|err_vec)`. Exports `thresh_met` when `rd_words >= irq_thresh`. *(Declared `afifo_rd_en` before `u_status_afifo` instantiation for strict Verilog-2005 compliance.)* |

**32-bit Sideband Frame Status Word Format (`frame_status_fifo`):**

```text
 31   30         24   23    22    21     20    19    18    17     16    14  13                0
+----+-------------+-----+-----+------+-----+-----+-----+------+---------+-------------------+
|VAL |  RESERVED   | UND | OVR | TRNC | PHY | USZ | OSZ | CRC  |  TYPE   |  FRAME_LEN_BYTES  |
| 1b |     7b      | 1b  | 1b  |  1b  | 1b  | 1b  | 1b  |  1b  |   3b    |        14b        |
+----+-------------+-----+-----+------+-----+-----+-----+------+---------+-------------------+
```

---

### Step 5 — Pre-FIFO RX Packet Filter & Automatic Watermark TX PAUSE *(RTL Only)*

**Compare Side-by-Side:**

| Baseline / Prior Step | New / Modified (`Ethernet-MAC/rtl/mac/`) | Exact Changes & Design Details |
| :--- | :--- | :--- |
| `MAC_rx/CRC_chk.v` | [CRC_chk.v](rtl/mac/CRC_chk.v) | Added `output wire [31:0] crc_reg` (`assign crc_reg = CRC_reg;`) so `rx_pkt_filter` taps the multicast CRC-32 hash without hierarchical references. |
| `MAC_rx_add_chk.v`, `Broadcast_filter.v` | [rx_pkt_filter.v](rtl/mac/rx_pkt_filter.v) *(NEW)* | Unified pre-FIFO filter in `rx_mac_clk`:<br>• Promiscuous bypass, 48-bit unicast DA match (network big-endian order: `[47:40] = DA[0]`), broadcast enable (`FF:FF:FF:FF:FF:FF`), multicast accept-all & 64-bit CRC-32 hash table lookup.<br>• **Multicast hash timing:** `CRC_chk.CRC_reg` has absorbed all 6 DA bytes (`DA[0..5]`) on the cycle *after* byte 6, so `crc_reg[31:26]` is sampled at `byte_idx == 14'd7`.<br>• IEEE 802.1Q / 802.1ad VLAN detection (`0x8100` / `0x88A8`) & 12-bit `vlan_id_match` filter at bytes 15..16, plus programmable 16-bit `ethertype_match` filter at bytes 13..14.<br>• Classifies `detected_pkt_type[2:0]` and emits a 1-cycle `filtered_drop_pulse` per dropped frame. |
| `MAC_rx_ctrl.v` (Step 2) | [MAC_rx_ctrl.v](rtl/mac/MAC_rx_ctrl.v) | • Added `byte_idx[13:0]`, `drop_pause_frames`, `pause_dropped_pulse`, and sticky per-frame `filter_drop_lat`.<br>• Filtered frames assert `Fifo_data_err` (rewind in `MAC_rx_FF`) and suppress `rx_status_valid` in `State_ErrEnd` so non-matching frames **never** appear in `MAC_rx_FF` or `frame_status_fifo`.<br>• **Deferred PAUSE drop:** PAUSE frames (`01:80:C2:00:00:01` + `0x8808`) are *not* aborted mid-frame by `rx_pkt_filter` so `MAC_rx_ctrl` still extracts `pause_quanta` and verifies CRC-32. When `drop_pause_frames == 1`, `State_OkEnd` honors `pause_quanta_val` for `flow_ctrl` while asserting `Fifo_data_err`, suppressing `rx_status_valid`, and pulsing `pause_dropped_pulse`. |
| `MAC_rx.v` (Steps 2 & 4) | [MAC_rx.v](rtl/mac/MAC_rx.v) | Instantiated `rx_pkt_filter u_rx_pkt_filter`, wired `crc_reg`, `byte_idx`, `drop_pause_frames`, `detected_pkt_type`, and `filtered_drop_pulse` (`filter_drop_pulse_int \| pause_dropped_pulse`). Kept existing external `filter_drop` port OR'd with `filter_drop_int`. |
| *(none)* | [auto_pause_ctrl.v](rtl/mac/auto_pause_ctrl.v) *(NEW)* | Watermark hysteresis FSM (`ST_IDLE`, `ST_XOFF_ACTIVE`):<br>• Runs the comparator **synchronously in `rx_mac_clk`** against `rx_fifo_words_mac[12:0]` (avoids multi-bit binary CDC hazards).<br>• Crosses single-cycle `auto_xoff_pulse` / `auto_xon_pulse` into `tx_mac_clk` via `cdc_pulse_sync`, and `auto_xoff_active` via `cdc_bit_sync`.<br>• Disabling `auto_pause_en` while in `ST_XOFF_ACTIVE` emits one XON pulse and returns to `ST_IDLE`. |
| `MAC_tx/flow_ctrl.v` (baseline) | [flow_ctrl.v](rtl/mac/flow_ctrl.v), [MAC_tx.v](rtl/mac/MAC_tx.v) | OR'd `auto_xoff_pulse` / `auto_xon_pulse` with `tx_pause_manual_en`-gated CPU `xoff_cpu` / `xon_cpu`. Exported `tx_pause_sent_pulse`, `rx_pause_rcvd_pulse`, and `tx_paused_by_rx` (`pause_apply`). Exposed matching ports on `MAC_tx.v`. |

---

### Step 6 — 32-bit APB3/APB4 Control Plane, W1C IRQ, Stats & Power-Down *(RTL Only)*

**Compare Side-by-Side:**

| Baseline | New (`Ethernet-MAC/rtl/`) | Exact Changes & Design Details |
| :--- | :--- | :--- |
| `reg_int.v` (16-bit host bus) | [rtl/bus/apb_csr.v](rtl/bus/apb_csr.v) *(NEW)* | • 32-bit AMBA APB3/APB4 slave (`PREADY = 1'b1`, APB4 `PSTRB[3:0]` byte-lane merge, tie `4'hF` for APB3; `PSLVERR = 1` on unaligned or unmapped offsets).<br>• Implements exact frozen register map `0x000–0x108` from [register_map.md](docs/register_map.md) (including RO reserved `0x0B8–0x0BC` to cover the full 16-word stats block).<br>• Direct zero-CDC `PCLK` handshake to `eth_miim` (`0x040–0x048`): auto-clears `miim_wctrldata`/`miim_rstat` on `*_start`, latches `miim_prsd` on `UpdateMIIRX_DATAReg`, generates `mdio_done_pulse = busy_d1 & ~busy`.<br>• Instantiates `cdc_sync.v` wrappers for all cross-domain configs (`tx_mac_clk`, `rx_mac_clk` including `tx_pause_auto_en_rx_sync`, and `ACLK`) plus debug telemetry readbacks (`0x100–0x108`). |
| *(none)* | [rtl/bus/irq_ctrl.v](rtl/bus/irq_ctrl.v) *(NEW)* | 12-bit W1C `IRQ_STATUS` (`0x050`) / RW `IRQ_ENABLE` (`0x054`) in `PCLK`:<br>• Syncs all cross-domain event pulses via `cdc_pulse_sync` (`tx_done`, `rx_frame_ready`, `tx_fifo_overrun`, `tx_fifo_underrun`, `rx_fifo_overrun`, `rx_crc_err`, `rx_len_err`, `rx_phy_err`, `rx_pause_rcvd`, `tx_pause_sent`).<br>• Syncs `status_thresh` level via `cdc_bit_sync` with rising-edge latch; `mdio_done` is native `PCLK`.<br>• **Set wins over W1C** on same-cycle collision so no interrupt is ever lost. `irq = \|(irq_status & irq_enable)`. |
| `RMON.v`, `RMON/*` *(had `assign #2 Clkb=Clk` synthesis hazard)* | [rtl/mac/mac_stats.v](rtl/mac/mac_stats.v) *(NEW)* | Replaces legacy RMON DPRAM + `CPU_rd_apply/grant` FSM with 14 × 32-bit `PCLK` counters (`0x080–0x0B4`): TX good frames/bytes/bad/PAUSE sent, RX good frames/bytes/CRC/oversize/undersize/PHY err/filtered drop/FIFO overrun/PAUSE rcvd/truncated.<br>• Supports `stats_saturate` (`32'hFFFF_FFFF` clamp vs. wrap) and single-cycle `stats_clear`.<br>• Frame byte counts (`14-bit`) are latched in their native MAC clock domain on frame completion and held stable while paired `cdc_pulse_sync` pulses cross into `PCLK`. |
| *(none)* | [rtl/top/pwr_ctrl.v](rtl/top/pwr_ctrl.v) *(NEW)* | Safe FSM-quiesce controller in `PCLK` (`PWR_ACTIVE` → `PWR_WAIT_IDLE` → `PWR_GATED` → `PWR_WAKE`):<br>• On `power_down_req = 1`, asserts `tx_halt_req`/`rx_halt_req` and waits for 2-FF synced `tx_fsm_state == IDLE && rx_fsm_state == IDLE` before asserting `gate_tx_clk`/`gate_rx_clk` (masked by `gate_*_clk_en`) and `power_down_ack = 1`.<br>• On wake-up (`0`), deasserts clock gates **first**, waits 4 `PCLK` settle cycles, then releases halt requests and `power_down_ack`. |

---

### Step 7 — 32-bit AMBA AXI4 / AXI4-Lite Slave Data Bridge (NO DMA) *(RTL Only)*

**New File:** [rtl/bus/axi_data_slave.v](rtl/bus/axi_data_slave.v) *(parameters: `ID_WIDTH = 4`, `ADDR_WIDTH = 12`, `LITTLE_ENDIAN = 1`)*

Strictly a **32-bit AXI Slave** (CPU-driven — zero `M_AXI`, zero DMA, zero descriptor FSM):

| Offset Window | Name | Access | Behavior |
| :--- | :--- | :--- | :--- |
| `0x0000–0x03FF` | `TX_DATA_FIFO` | WO | Pushes 32-bit payload words into `MAC_tx_FF` (`addr[9:2]` ignored for INCR bursts). Tracks `tx_in_frame` to assert `tx_fifo_sop` on beat 0. Backpressures `s_axi_wready = 0` when `tx_fifo_full`. Supports `use_wlast_eop` (`WLAST` asserts `tx_fifo_eop`). |
| `0x0400` | `TX_DATA_EOP` | WO | Pushes final frame word with `tx_fifo_eop = 1` (`tx_fifo_sop = !tx_in_frame` for 1-word frames). Validates `WSTRB` → `tx_fifo_be`; invalid/non-contiguous `WSTRB` returns `BRESP = SLVERR` without pushing. |
| `0x0404` | `TX_FRAME_CTRL` | RW/WO | `[0] use_wlast_eop` (RW), `[1] tx_frame_abort` (WO self-clearing: resets `tx_in_frame` & pulses `tx_frame_abort_pulse`). |
| `0x0800–0x0BFF` | `RX_DATA_FIFO` | RO | Pops 32-bit words from `MAC_rx_FF` FWFT port with AXI4 `ARLEN`/`RLAST` burst support. Registered R-channel hold buffer stalls `rx_fifo_rd_en` when `RVALID && !RREADY` (zero dropped/duplicated beats). Empty FIFO read returns `0` + `RRESP = SLVERR` without deadlocking bursts. |
| `0x0C00` | `STATUS_FIFO_POP` | RO | Pops one 32-bit Sideband Frame Status Word (**no byte-swap**). Empty FIFO read returns `0` + `RRESP = SLVERR`. |
| `0x0C04` | `FIFO_STATUS_FAST` | RO | Zero-wait read of `fifo_status_word[31:0]` (**no byte-swap**). |

**Option A Endianness Alignment (`LITTLE_ENDIAN = 1`, default):**  
OpenCores `MAC_tx_FF` / `MAC_rx_FF` pack the first wire byte (`DA[0]`) into `[31:24]` (big-endian). `axi_data_slave` byte-swaps TX/RX payload data via `{d[7:0], d[15:8], d[23:16], d[31:24]}` and maps little-endian `WSTRB` to big-endian `Tx_mac_BE`:

| `s_axi_wstrb` (LE) | `tx_fifo_be` (BE MAC) | Valid Bytes (Wire Order) |
| :--- | :--- | :--- |
| `4'b1111` | `2'b00` | 4 B (`wdata[7:0]`, `[15:8]`, `[23:16]`, `[31:24]` → `[31:24]..[7:0]`) |
| `4'b0001` | `2'b01` | 1 B (`wdata[7:0]` → `tx_fifo_data[31:24]`) |
| `4'b0011` | `2'b10` | 2 B (`wdata[15:0]` → `tx_fifo_data[31:16]`) |
| `4'b0111` | `2'b11` | 3 B (`wdata[23:0]` → `tx_fifo_data[31:8]`) |
| other | *(rejected)* | `BRESP = SLVERR` (word is NOT written to FIFO) |

*(Setting `LITTLE_ENDIAN = 0` disables byte-swapping and expects big-endian `WSTRB`: `1111`/`1000`/`1100`/`1110`.)*

---

## 3. Verification Status & Integration Notes

### Current Status (Steps 0–7)
- **Steps 0–4:** Earlier static structural audit + cycle-accurate manual review fixed 5 bugs across `frame_status_fifo.v`, `MAC_rx_ctrl.v`, `MAC_tx_Ctrl.v`, `MAC_tx_FF.v`, and `tb_dpram_afifo.v`. Unit testbenches exist in `tb/unit/`.
- **Steps 5–7 (RTL only — no verification performed yet):**
  - No new testbenches or simulation scripts were created, and no simulation was run (`iverilog` and `verilator` are not installed on this host).
  - Static structural checks passed across all 12 new/modified Step 5–7 files:
    - Balanced `module/endmodule`, `begin/end`, `case/endcase`, `function/endfunction`, and parentheses
    - Zero `M_AXI` / DMA references
    - 100% port-name match across all module instantiations (zero missing/extra ports, zero duplicate instance names)

### Important Notes for Step 8 (`MAC_top.v`) & Future Verification
1. **Step 2 TB port tie-off:** [tb_mac_jumbo_fullduplex.v](tb/unit/tb_mac_jumbo_fullduplex.v) was left untouched during Steps 5–7; tie off the new `MAC_rx` filter config inputs (`promiscuous_en = 1'b1`, `drop_pause_frames = 1'b1`, etc.) before re-running Step 2 simulation.
2. **`register_map.md` reset-value discrepancy:** [apb_csr.v](rtl/bus/apb_csr.v) uses the exact hex values from the Reset column of [register_map.md](docs/register_map.md) (`MAC_CTRL = 32'h0000_0051`, `RX_FILTER_CTRL = 32'h0000_0005`), whereas inline bit descriptions also note `speed = 2'b10`, `stats_saturate = 1`, and `drop_pause_frames = 1`. Reconcile the `*_RST` localparams or `register_map.md` before Step 8 sign-off.
3. **`MAC_top.v` (Step 8) wiring:**
   - Connect `MAC_tx.pause_frame_send_en = tx_pause_manual_en_sync | tx_pause_auto_en_sync`.
   - Pack `axi_data_slave.fifo_status_word = {tx_fifo_words, rx_fifo_words, status_empty, rx_almost_empty, rx_empty, tx_empty, tx_almost_full, tx_full}`.
   - Connect `auto_pause_ctrl.auto_pause_en` to `apb_csr.tx_pause_auto_en_rx_sync`.
   - In 10/100 Mbps modes, align `rgmii_phy_if.v`'s `tx_odd_nibble` nibble rate with the MAC TX byte-rate `tx_clk_en`.

### Run Existing Steps 0–4 Gate Testbenches (Once Tools Are Installed)
```bash
sudo apt update && sudo apt install -y iverilog verilator gtkwave
mkdir -p build

# Step 1 gate: generic_dpram (4,096 entries) + afifo (256 entries)
iverilog -g2005 -I rtl/top -o build/step1.vvp \
  rtl/fifo/generic_dpram.v rtl/fifo/afifo.v tb/unit/tb_dpram_afifo.v && vvp build/step1.vvp

# Step 2 gate: MAC_rx jumbo & error-flag sweep (after tying off Step 5 filter ports in TB)
iverilog -g2005 -I rtl/top -o build/step2.vvp \
  rtl/fifo/generic_dpram.v rtl/fifo/MAC_rx_FF.v \
  rtl/mac/CRC_chk.v rtl/mac/MAC_rx_ctrl.v rtl/mac/rx_pkt_filter.v rtl/mac/MAC_rx.v \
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

# Optional Verilator lint pass across all Steps 0–7 RTL
verilator --lint-only -Wall -Irtl/top -Irtl/phy \
  rtl/top/pwr_ctrl.v rtl/bus/*.v rtl/fifo/*.v rtl/mac/*.v rtl/phy/*.v
```

*(Note: When running Step 3's `tb_rgmii_mdio.v`, `eth_miim.v` has `` `timescale 1ns/10ps ``; check that your MDIO slave model's turnaround bit count aligns with `eth_shiftreg.v` if you expand it for full BMSR/PHY-ID tests.)*
