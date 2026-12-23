// rtl/top/header.v
// Global configuration macros for Tri-Mode Ethernet MAC (10/100/1000 Mbps)
// Modified from OpenCores ethernet_tri_mode/rtl/verilog/header.v (Step 1)
//
// FIFO depth upgraded from 9 (512 x 32b = 2,048 B) to 12 (4,096 x 32b = 16,384 B)
// so a single max jumbo frame (10,420 B = 2,605 words) fits completely inside
// both TX and RX FIFOs with headroom for back-to-back traffic.

`define MAC_TX_FF_DEPTH 12
`define MAC_RX_FF_DEPTH 12
`define MAC_STATUS_FF_DEPTH 8   // 256 x 32-bit Sideband Frame Status FIFO entries

// Optional compile-time enables retained for compatibility during migration.
// Runtime filtering & SA insertion are always controlled via APB CSRs.
`define MAC_SOURCE_REPLACE_EN   1
`define MAC_TARGET_CHECK_EN     1
`define MAC_BROADCAST_FILTER_EN 1

// Default Ethernet frame length bounds (bytes, excluding preamble/SFD;
// RX_MAX_LENGTH matches APB FRAME_LEN_CFG reset value 0x28B4_0040)
`define MAC_MIN_FRAME_LEN       7'd64
`define MAC_MAX_FRAME_LEN       14'd10420
