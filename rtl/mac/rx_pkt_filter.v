// rtl/mac/rx_pkt_filter.v
// Unified Pre-FIFO RX Packet Filter (Step 5)
// Replaces legacy MAC_rx_add_chk.v and Broadcast_filter.v.
//
// Evaluates every incoming RX frame in the rx_mac_clk domain before it is
// committed to MAC_rx_FF or frame_status_fifo:
//   - Promiscuous bypass
//   - 48-bit Unicast DA match (big-endian network order: [47:40] = DA[0])
//   - Broadcast enable (FF:FF:FF:FF:FF:FF)
//   - Multicast accept-all and 64-bit CRC-32 hash table lookup
//   - IEEE 802.1Q / 802.1ad VLAN EtherType (0x8100 / 0x88A8) & VID[11:0] filter
//   - Programmable EtherType filter
//   - IEEE 802.3 PAUSE frame classification (01:80:C2:00:00:01, 0x8808)
//
// Note on PAUSE frames:
//   PAUSE frames are NOT aborted mid-frame via filter_drop here, so that
//   MAC_rx_ctrl can still extract pause_quanta (bytes 17..18) and verify CRC-32
//   in State_OkEnd. When drop_pause_frames == 1, MAC_rx_ctrl suppresses the
//   FIFO commit and status write after validating the PAUSE frame, while still
//   honoring pause_quanta_val in flow_ctrl.
//
// Timing note (aligned to MAC_rx_ctrl + CRC_chk):
//   byte_idx is 1-based (byte 1 = DA[0], ..., byte 6 = DA[5],
//   bytes 13..14 = EtherType, bytes 15..16 = VLAN TCI).
//   CRC_chk.CRC_reg reflects DA[0..5] on the cycle following byte 6, i.e.
//   at byte_idx == 14'd7, where the 6-bit multicast hash crc_reg[31:26] is sampled.

module rx_pkt_filter (
    input  wire        clk,
    input  wire        rst,
    // Per-frame streaming interface from MAC_rx_ctrl / CRC_chk
    input  wire        sfd_pulse,
    input  wire        byte_en,
    input  wire [13:0] byte_idx,
    input  wire [7:0]  rx_byte,
    input  wire [31:0] crc_reg,
    // Configuration inputs (synchronized to rx_mac_clk)
    input  wire        promiscuous_en,
    input  wire        ucast_match_en,
    input  wire [47:0] rx_mac_addr,         // [47:32]=bytes 0..1, [31:0]=bytes 2..5
    input  wire        bcast_en,
    input  wire        mcast_hash_en,
    input  wire        mcast_all_en,
    input  wire [63:0] mcast_hash_table,
    input  wire        vlan_filter_en,
    input  wire        ethertype_filter_en,
    input  wire [11:0] vlan_id_match,
    input  wire [15:0] ethertype_match,
    input  wire        drop_pause_frames,
    // Filter outputs
    output reg         filter_drop,
    output reg  [2:0]  detected_pkt_type,   // 000=Ucast, 001=Mcast, 010=Bcast, 011=VLAN, 100=PAUSE, 101=Other
    output reg         filtered_drop_pulse
);
    // Internal per-frame latches
    reg [47:0] da_buf;
    reg [7:0]  et_hi_buf;
    reg [3:0]  tci_hi_buf;
    reg        is_bcast;
    reg        is_mcast;
    reg        is_ucast_match;
    reg        is_pause_da;
    reg        is_vlan;
    reg        is_pause_frame;
    reg        drop_pulse_sent;

    wire [5:0] mcast_hash_idx;
    wire       mcast_hash_hit;
    wire       da_accept;
    wire [15:0] rx_ethertype;
    wire [11:0] rx_vlan_id;

    // 6-bit hash index tapped from CRC_chk.CRC_reg after DA[0..5]
    assign mcast_hash_idx = crc_reg[31:26];
    assign mcast_hash_hit = mcast_hash_table[mcast_hash_idx];

    // DA classification evaluated at byte_idx == 7 (full 48-bit da_buf valid)
    wire da_is_bcast_w       = (da_buf == 48'hFFFF_FFFF_FFFF);
    wire da_is_mcast_w       = da_buf[40] && !da_is_bcast_w;
    wire da_is_ucast_w       = !da_buf[40];
    wire da_is_ucast_match_w = da_is_ucast_w && (da_buf == rx_mac_addr);
    wire da_is_pause_w       = (da_buf == 48'h0180_C200_0001);

    assign da_accept = promiscuous_en ||
                       (da_is_bcast_w && bcast_en) ||
                       (da_is_mcast_w && (mcast_all_en || (mcast_hash_en && mcast_hash_hit))) ||
                       (da_is_ucast_w && ucast_match_en && da_is_ucast_match_w);

    assign rx_ethertype = {et_hi_buf, rx_byte};
    assign rx_vlan_id   = {tci_hi_buf, rx_byte};

    // Keep unused input quiet in strict lint (drop_pause_frames handled in MAC_rx_ctrl)
    wire _unused_drop_pause = drop_pause_frames;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            da_buf              <= 48'd0;
            et_hi_buf           <= 8'd0;
            tci_hi_buf          <= 4'd0;
            is_bcast            <= 1'b0;
            is_mcast            <= 1'b0;
            is_ucast_match      <= 1'b0;
            is_pause_da         <= 1'b0;
            is_vlan             <= 1'b0;
            is_pause_frame      <= 1'b0;
            drop_pulse_sent     <= 1'b0;
            filter_drop         <= 1'b0;
            detected_pkt_type   <= 3'b000;
            filtered_drop_pulse <= 1'b0;
        end else if (sfd_pulse) begin
            da_buf              <= 48'd0;
            et_hi_buf           <= 8'd0;
            tci_hi_buf          <= 4'd0;
            is_bcast            <= 1'b0;
            is_mcast            <= 1'b0;
            is_ucast_match      <= 1'b0;
            is_pause_da         <= 1'b0;
            is_vlan             <= 1'b0;
            is_pause_frame      <= 1'b0;
            drop_pulse_sent     <= 1'b0;
            filter_drop         <= 1'b0;
            detected_pkt_type   <= 3'b000;
            filtered_drop_pulse <= 1'b0;
        end else begin
            // Default: single-cycle stat pulse
            filtered_drop_pulse <= 1'b0;

            if (byte_en) begin
                // Bytes 1..6: Shift in 48-bit Destination MAC Address (DA[0] first)
                if (byte_idx >= 14'd1 && byte_idx <= 14'd6) begin
                    da_buf <= {da_buf[39:0], rx_byte};
                end

                // Byte 7: DA complete AND CRC_chk.CRC_reg has absorbed DA[0..5]
                if (byte_idx == 14'd7) begin
                    is_bcast       <= da_is_bcast_w;
                    is_mcast       <= da_is_mcast_w;
                    is_ucast_match <= da_is_ucast_match_w;
                    is_pause_da    <= da_is_pause_w;

                    if (da_is_bcast_w)
                        detected_pkt_type <= 3'b010; // Broadcast
                    else if (da_is_mcast_w)
                        detected_pkt_type <= 3'b001; // Multicast
                    else
                        detected_pkt_type <= 3'b000; // Unicast

                    // Allow IEEE 802.3 PAUSE DA through byte 14 so MAC_rx_ctrl
                    // can confirm EtherType 0x8808 and honor pause_quanta.
                    if (!da_accept && !da_is_pause_w) begin
                        filter_drop <= 1'b1;
                        if (!drop_pulse_sent) begin
                            filtered_drop_pulse <= 1'b1;
                            drop_pulse_sent     <= 1'b1;
                        end
                    end
                end

                // Byte 13: EtherType MSB
                if (byte_idx == 14'd13) begin
                    et_hi_buf <= rx_byte;
                end

                // Byte 14: EtherType LSB — VLAN, PAUSE, and EtherType filtering
                if (byte_idx == 14'd14) begin
                    if (is_pause_da && rx_ethertype == 16'h8808) begin
                        is_pause_frame    <= 1'b1;
                        detected_pkt_type <= 3'b100; // PAUSE / Control
                        // Actual FIFO drop (if drop_pause_frames==1) is deferred
                        // to MAC_rx_ctrl State_OkEnd so pause_quanta is still honored.
                    end else begin
                        // If a frame had PAUSE DA but was NOT EtherType 0x8808,
                        // enforce normal DA acceptance now.
                        if (is_pause_da && !promiscuous_en &&
                            !(mcast_all_en || (mcast_hash_en && mcast_hash_hit))) begin
                            filter_drop <= 1'b1;
                            if (!drop_pulse_sent) begin
                                filtered_drop_pulse <= 1'b1;
                                drop_pulse_sent     <= 1'b1;
                            end
                        end

                        if (rx_ethertype == 16'h8100 || rx_ethertype == 16'h88A8) begin
                            is_vlan           <= 1'b1;
                            detected_pkt_type <= 3'b011; // VLAN-tagged
                        end else if (vlan_filter_en && !promiscuous_en) begin
                            // VLAN filter active, frame is not VLAN-tagged
                            filter_drop <= 1'b1;
                            if (!drop_pulse_sent) begin
                                filtered_drop_pulse <= 1'b1;
                                drop_pulse_sent     <= 1'b1;
                            end
                        end

                        if (ethertype_filter_en && !promiscuous_en &&
                            (rx_ethertype != ethertype_match)) begin
                            filter_drop <= 1'b1;
                            if (!drop_pulse_sent) begin
                                filtered_drop_pulse <= 1'b1;
                                drop_pulse_sent     <= 1'b1;
                            end
                        end
                    end
                end

                // Byte 15: VLAN TCI MSB (PCP[2:0], DEI[0], VID[11:8])
                if (byte_idx == 14'd15) begin
                    tci_hi_buf <= rx_byte[3:0];
                end

                // Byte 16: VLAN TCI LSB (VID[7:0])
                if (byte_idx == 14'd16 && is_vlan && !is_pause_frame) begin
                    if (vlan_filter_en && !promiscuous_en && (rx_vlan_id != vlan_id_match)) begin
                        filter_drop <= 1'b1;
                        if (!drop_pulse_sent) begin
                            filtered_drop_pulse <= 1'b1;
                            drop_pulse_sent     <= 1'b1;
                        end
                    end
                end
            end
        end
    end

endmodule
