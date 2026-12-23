# 10/100/1000 Mbps Tri-Mode Ethernet MAC IP Core

A synthesizable, IEEE 802.3-compliant **10/100/1000 Mbps Tri-Mode Ethernet MAC** designed for CPU-driven SoC/FPGA integration (no DMA), featuring **32-bit AMBA APB** control/status registers, a **32-bit AMBA AXI4/AXI4-Lite Slave** data interface with sideband per-frame Status FIFOs, **DDR RGMII** PHY data interface, and an integrated **Clause 22 MDIO Master**.

---

## 1. Architecture Overview

The MAC decouples the control plane, data plane, and PHY layer into clean clock and bus domains:

* **Control & Observability Plane (32-bit AMBA APB3/APB4 Slave):** Configures operating speed, flow control watermarks, RX packet filters, internal/external loopback, power-down modes, W1C interrupts, Clause 22 MDIO transactions, and reads 32-bit hardware statistics and live debug registers.
* **Data Plane (32-bit AMBA AXI4 / AXI4-Lite Slave — CPU-Driven, No DMA):** Directly accessed by the host CPU to push TX Ethernet frames into the TX Data FIFO, pull RX Ethernet frames from the RX Data FIFO, and pop per-frame metadata from a parallel **Sideband Status FIFO**. *(Note: No AXI Master or DMA descriptor engine is implemented.)*
* **Core MAC & Framing Engine:** Strictly full-duplex IEEE 802.3 MAC supporting dynamic 10/100/1000 Mbps switching, automatic CRC-32 generation/checking, manual and watermark-driven automatic IEEE 802.3x PAUSE flow control, pre-FIFO hardware RX packet filtering, and jumbo frames up to **10,240 / 10,420 bytes**.
* **PHY Interface (RGMII + MDIO):** 4-bit Double Data Rate (DDR) RGMII (`125 MHz` / `25 MHz` / `2.5 MHz`) paired with an APB-driven IEEE 802.3 Clause 22 serial MDIO master for external Gigabit PHY configuration.

---

## 2. Target Specifications

### Protocol & Framing
* **Standard:** IEEE 802.3-2018 compliant, **Full-Duplex only** (half-duplex CSMA/CD collision/backoff logic omitted).
* **Data Rates:** Dynamic **10 Mbps**, **100 Mbps**, and **1000 Mbps (1 Gbps)** operation via APB configuration or PHY link status.
* **Frame Integrity:** Automatic 32-bit FCS (`CRC-32`) generation/appending on TX and validation/flagging on RX.
* **Jumbo Frames:** Supports frames from **64 bytes** (with automatic TX padding) up to **10,240 / 10,420 bytes** using 14-bit frame byte counters and programmable max-length thresholds.
* **Flow Control (Manual & Automatic):**
  * **RX PAUSE:** Parses incoming IEEE 802.3x PAUSE frames and halts TX for the specified pause quanta.
  * **Manual TX PAUSE:** Software-triggered PAUSE frame generation with programmable quanta.
  * **Automatic TX PAUSE:** Hardware comparator triggers `XOFF` PAUSE frames when RX FIFO occupancy exceeds `rx_high_watermark` and releases (`XON` zero-quanta PAUSE) below `rx_low_watermark`.

### Host, Data & PHY Interfaces
* **32-Bit APB Slave (`PCLK`, `PRESETn`):** `PSEL`, `PENABLE`, `PWRITE`, `PADDR`, `PWDATA`, `PRDATA`, `PREADY`, `PSLVERR`.
* **32-Bit AXI4 / AXI4-Lite Slave (`ACLK`, `ARESETn`):** `AW`, `W`, `B`, `AR`, `R` channels mapped to TX Data FIFO write, RX Data FIFO read, and Status FIFO read ports (CPU-driven, no DMA).
* **TX / RX Data FIFOs:** Deep enough to buffer at least one full maximum jumbo frame ($\ge 10,420\text{ bytes} = 2,605 \times 32\text{-bit words}$) with `full`, `empty`, `almost_full`, and `almost_empty` flags.
* **Sideband Frame Status FIFO:** Captures per-frame metadata at end-of-frame (`eop`/`tlast`):
  * **Frame Length:** Exact 14-bit byte count (covers up to $10,420\text{ bytes}$).
  * **Frame Type:** Unicast, multicast, broadcast, VLAN-tagged, PAUSE/control, or standard data frame.
  * **Error Flags:** CRC-32 error, oversize/undersize error, PHY/RGMII RX error, truncation, and FIFO overrun/underrun.
* **RGMII Interface:** 4-bit DDR `TXD[3:0]`, `RXD[3:0]`, `TX_CTL`, `RX_CTL`, `TXC`, `RXC` operating at `125 MHz` (1000M), `25 MHz` (100M), and `2.5 MHz` (10M) using `ODDR`/`IDDR` primitives and clock/data skew alignment.
* **MDIO Master:** IEEE 802.3 Clause 22 serial interface (`MDC`, `MDIO_I`, `MDIO_O`, `MDIO_T` with top-level `IOBUF`).

### Filtering, Control, Observability & Diagnostics
* **Configurable RX Packet Filtering:** Pre-FIFO hardware filter supporting promiscuous mode, individual unicast MAC matching, multicast hash table, broadcast enable/disable, and optional VLAN/EtherType filtering.
* **Loopback Modes:**
  * **Internal Loopback:** Loops TX MAC output directly to RX MAC input inside the core.
  * **External Loopback:** Round-trip traffic through RGMII pins and external PHY loopback (configured via MDIO).
* **Interrupts:** 32-bit Write-1-to-Clear (`W1C`) Interrupt Status Register + Enable/Mask Register driving a single `irq` output (TX done, RX frame ready, Status FIFO threshold, FIFO overrun/underrun, frame/CRC errors, PAUSE events, MDIO done).
* **Hardware Statistics Counters:** Free-running or saturating 32-bit APB-readable counters for good/bad TX & RX frames, total bytes, CRC errors, oversize/undersize frames, filtered/dropped frames, FIFO overruns, and PAUSE frames.
* **Power-Down & Debug Modes:**
  * **Power-Down:** Safely idles TX/RX FSMs and gates non-essential MAC clocks while keeping APB alive.
  * **Debug Registers:** Read-only APB registers exposing live TX/RX FSM states, FIFO occupancy counts, active control/flow-control flags, and last-captured frame error codes.

---

## 3. Baseline Open-Source Delta (OpenCores vs. Target Spec)

If adapting from the OpenCores `10_100_1000 Mbps Tri-Mode Ethernet MAC` baseline, the following architectural upgrades are required:

| Subsystem | OpenCores Baseline | Target Specification |
| :--- | :--- | :--- |
| **Control Bus** | Custom 16-bit host (`CSB`, `WRB`, `CA`, `CD_in/out`) | Standard 32-bit AMBA APB3/APB4 Slave |
| **Data Bus** | Custom 32-bit FIFO handshake | 32-bit AMBA AXI4 / AXI4-Lite Slave (CPU-driven, no DMA) |
| **Frame Metadata** | Inline end-of-packet error flag | Parallel Sideband Status FIFO (14-bit length, type, errors) |
| **PHY Data** | 8-bit SDR GMII / 4-bit MII | 4-bit DDR RGMII (`125 / 25 / 2.5 MHz`) |
| **PHY Management** | Not present | Built-in Clause 22 MDIO Master via APB |
| **Max Frame Size** | Up to 9,600 bytes | Up to 10,240 / 10,420 bytes (14-bit counters) |
| **Duplex** | Full & Half Duplex (CSMA/CD) | Full Duplex only |
| **Flow Control** | Manual TX PAUSE + RX PAUSE | Manual + Automatic RX watermark TX PAUSE |
| **Interrupts / Debug** | Polling only; no debug/power registers | 32-bit W1C `irq`, Power-Down gating, APB Debug FSM/FIFO registers |

---

## 4. Repository Structure (Recommended Layout)

```text
├── rtl/
│   ├── top/                # Top-level MAC wrapper + top-level IOBUF / DDR I/O
│   ├── bus/                # 32-bit APB slave register file & 32-bit AXI slave FIFO bridge
│   ├── mac/                # TX/RX MAC engines, CRC-32, PAUSE flow control, RX packet filter
│   ├── fifo/               # Async/sync TX Data FIFO, RX Data FIFO, and Sideband Status FIFO
│   └── phy/                # GMII-to-RGMII DDR adapter & Clause 22 MDIO master
├── tb/
│   ├── unit/               # Directed unit testbenches (APB, AXI, MDIO, RGMII, Filter)
│   └── top/                # Self-checking system verification suite (10/100/1000M, jumbo, errors)
├── constraints/            # FPGA DDR & 125 MHz RGMII timing constraints (.xdc / .sdc)
├── docs/                   # Frozen APB register map & Status Word bit-field specification
└── README.md
```

---

## 5. Implementation & Verification Roadmap (7-Day Sprint)

1. **Day 1 — Spec Freeze, Baseline Bring-Up & First Quick Wins:** Lock APB register map and Status Word layout; confirm no-DMA architecture; compile baseline RTL; extend jumbo frame byte counters/limits to 14 bits (`10,240`/`10,420` bytes) and prototype APB + Clause 22 MDIO master.
2. **Day 2 — PHY Layer (RGMII + MDIO):** Complete 4-bit DDR RGMII interface (`125 / 25 / 2.5 MHz` with `ODDR`/`IDDR`) and verify APB-driven Clause 22 MDIO read/write transactions.
3. **Day 3 — Core MAC Framing & FIFOs:** Strip half-duplex CSMA/CD logic, size TX/RX data FIFOs ($\ge 2,605 \times 32\text{-bit words}$), and implement the parallel Sideband Status FIFO.
4. **Day 4 — AMBA APB & AXI Slave Integration:** Finalize the 32-bit APB register decoder and 32-bit AXI4/AXI4-Lite slave bridge to TX, RX, and Status FIFOs.
5. **Day 5 — Packet Filtering, Auto PAUSE & Loopbacks:** Implement pre-FIFO RX header filtering, automatic watermark-based TX PAUSE generation, and internal/external loopback datapaths.
6. **Day 6 — Interrupts, Counters, Power-Down & Debug:** Wire 32-bit W1C interrupt registers (`irq`), 32-bit hardware statistics counters, clock-gated power-down mode, and read-only APB debug registers.
7. **Day 7 — Full Verification & Timing Closure:** Run end-to-end self-checking simulations across all speeds, frame sizes (`64 B` to `10,420 B`), error injections, and apply `.xdc`/`.sdc` DDR timing constraints.

---

## 6. Verification Checklist

- [ ] **APB Control:** Read/write verification across all configuration, mask, and status addresses.
- [ ] **AXI CPU Data Transfers:** Burst and single-beat TX pushes, RX pulls, and Status FIFO reads under backpressure.
- [ ] **Tri-Mode Speeds:** Dynamic switching and line-rate framing at `10 Mbps`, `100 Mbps`, and `1000 Mbps`.
- [ ] **Jumbo & Boundary Frames:** `64 B`, `1518 B`, `9600 B`, `10240 B`, `10420 B`, and oversize (`> max`) error flagging.
- [ ] **MDIO Master:** Clause 22 read/write frames verified against a behavioral PHY model.
- [ ] **Flow Control:** Manual TX PAUSE, automatic RX watermark `XOFF`/`XON`, and RX PAUSE quanta honor.
- [ ] **RX Filtering:** Promiscuous, unicast match, multicast hash, broadcast drop, and VLAN/EtherType rules.
- [ ] **Observability & Diagnostics:** W1C `irq` assertion/clearing, 32-bit statistics accuracy, power-down wake-up, debug FSM/FIFO readback, and internal/external loopbacks.