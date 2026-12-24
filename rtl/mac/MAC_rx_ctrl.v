// rtl/mac/MAC_rx_ctrl.v
// Tri-Mode Ethernet MAC RX Controller with 14-bit Jumbo & Sideband Status (Step 2)
// Modified from OpenCores ethernet_tri_mode/rtl/verilog/MAC_rx/MAC_rx_ctrl.v:
//   - Narrowed RX_MAX_LENGTH & Frame_length_counter to 14-bit ([13:0], up to 16,383 B)
//   - Fixed off-by-1 Too_short / Too_long boundary check (exact 63/64 and 10420/10421)
//   - Added explicit sideband status outputs at frame completion (eop):
//       rx_status_valid, rx_status_len[13:0], rx_status_type[2:0], rx_status_err_vec[6:0]
//       where err_vec = {err_underrun, err_overrun, err_trunc, err_phy,
//                        err_undersize, err_oversize, err_crc}
//   - Added rx_fsm_state_dbg[3:0] and filter_drop hook (for Step 5 rx_pkt_filter)
//   - Fixed blocking assignment in combinational MAC_add_en block

module MAC_rx_ctrl (
    input  wire        Reset,
    input  wire        Clk,
    // GMII / RGMII PHY interface
    input  wire        MCrs_dv,
    input  wire [7:0]  MRxD,
    input  wire        MRxErr,
    // CRC_chk interface
    output reg         CRC_en,
    output reg         CRC_init,
    input  wire        CRC_err,
    // MAC_rx_add_chk / rx_pkt_filter interface
    output reg         MAC_add_en,
    input  wire        MAC_rx_add_chk_err,
    input  wire        filter_drop,
    input  wire        drop_pause_frames,
    output wire [13:0] byte_idx,
    output reg         pause_dropped_pulse,
    // broadcast_filter
    output reg         broadcast_ptr,
    input  wire        broadcast_drop,
    // flow_control signals
    output reg  [15:0] pause_quanta,
    output reg         pause_quanta_val,
    // MAC_rx_FF interface
    output wire [7:0]  Fifo_data,
    output reg         Fifo_data_en,
    output reg         Fifo_data_err,
    output reg         Fifo_data_end,
    input  wire        Fifo_full,
    // RMON / legacy stats interface
    output wire [13:0] Rx_pkt_length_rmon,
    output reg         Rx_apply_rmon,
    output reg  [2:0]  Rx_pkt_err_type_rmon,
    output reg  [2:0]  Rx_pkt_type_rmon,
    // Sideband Status FIFO interface (Step 2/4)
    output reg         rx_status_valid,
    output reg  [13:0] rx_status_len,
    output reg  [2:0]  rx_status_type,
    output reg  [6:0]  rx_status_err_vec, // {und, ovr, trunc, phy, usz, osz, crc}
    output wire [3:0]  rx_fsm_state_dbg,
    // CPU / CSR Configuration
    input  wire        rx_append_crc,
    input  wire [5:0]  RX_IFG_SET,
    input  wire [13:0] RX_MAX_LENGTH,     // default 14'd10420
    input  wire [6:0]  RX_MIN_LENGTH      // default 7'd64
);
    //----------------------------------------------------------
    // FSM states
    //----------------------------------------------------------
    localparam State_idle         = 4'd00;
    localparam State_preamble     = 4'd01;
    localparam State_SFD          = 4'd02;
    localparam State_data         = 4'd03;
    localparam State_checkCRC     = 4'd04;
    localparam State_OkEnd        = 4'd07;
    localparam State_drop         = 4'd08;
    localparam State_ErrEnd       = 4'd09;
    localparam State_CRCErrEnd    = 4'd10;
    localparam State_FFFullDrop   = 4'd11;
    localparam State_FFFullErrEnd = 4'd12;
    localparam State_IFG          = 4'd13;

    localparam Pause_idle         = 4'd0;
    localparam Pause_pre_syn      = 4'd1;
    localparam Pause_quanta_hi    = 4'd2;
    localparam Pause_quanta_lo    = 4'd3;
    localparam Pause_syn          = 4'd4;

    reg [3:0]  Current_state;
    reg [3:0]  Next_state;
    reg [3:0]  Pause_current;
    reg [3:0]  Pause_next;
    reg [5:0]  IFG_counter;
    reg        Crs_dv;
    reg [7:0]  RxD;
    reg [7:0]  RxD_dl1;
    reg        RxErr;
    reg [13:0] Frame_length_counter;
    reg        Too_long;
    reg        Too_short;
    reg        Rx_apply_rmon_tmp;
    reg        Rx_apply_rmon_tmp_pl1;
    reg [7:0]  pause_quanta_h;
    reg        pause_quanta_val_tmp;
    reg        pause_frame_ptr;

    // Sticky per-frame error & type latches
    reg        err_phy_lat;
    reg        err_trunc_lat;
    reg        err_oversize_lat;
    reg        err_undersize_lat;
    reg        err_overrun_lat;
    reg        is_vlan_lat;
    reg [7:0]  ethertype_hi_lat;
    reg [1:0]  da_type_lat;       // 00=unicast, 01=multicast, 11=broadcast
    reg        da_all_ff;
    reg        filter_drop_lat;

    wire [13:0] frame_len_actual;
    wire [5:0]  rx_ifg_target;

    assign frame_len_actual   = Frame_length_counter;
    assign byte_idx           = Frame_length_counter;
    assign Rx_pkt_length_rmon = frame_len_actual;
    assign rx_fsm_state_dbg   = Current_state;
    assign rx_ifg_target      = (RX_IFG_SET > 6'd4) ? (RX_IFG_SET - 6'd4) : 6'd0;
    assign Fifo_data          = RxD_dl1;

    //----------------------------------------------------------
    // Input delay pipeline
    //----------------------------------------------------------
    always @(posedge Clk or posedge Reset) begin
        if (Reset) begin
            Crs_dv  <= 1'b0;
            RxD     <= 8'h00;
            RxErr   <= 1'b0;
            RxD_dl1 <= 8'h00;
        end else begin
            Crs_dv  <= MCrs_dv;
            RxD     <= MRxD;
            RxErr   <= MRxErr;
            RxD_dl1 <= RxD;
        end
    end

    //----------------------------------------------------------
    // Receive FSM
    //----------------------------------------------------------
    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            Current_state <= State_idle;
        else
            Current_state <= Next_state;
    end

    always @(*) begin
        case (Current_state)
            State_idle:
                if (Crs_dv && RxD == 8'h55)
                    Next_state = State_preamble;
                else
                    Next_state = State_idle;

            State_preamble:
                if (!Crs_dv)
                    Next_state = State_ErrEnd;
                else if (RxErr)
                    Next_state = State_drop;
                else if (RxD == 8'hD5)
                    Next_state = State_SFD;
                else if (RxD == 8'h55)
                    Next_state = State_preamble;
                else
                    Next_state = State_drop;

            State_SFD:
                if (!Crs_dv)
                    Next_state = State_ErrEnd;
                else if (RxErr)
                    Next_state = State_drop;
                else
                    Next_state = State_data;

            State_data:
                if (!Crs_dv && !Too_short && !Too_long)
                    Next_state = State_checkCRC;
                else if (!Crs_dv && (Too_short || Too_long))
                    Next_state = State_ErrEnd;
                else if (Fifo_full)
                    Next_state = State_FFFullErrEnd;
                else if (RxErr || MAC_rx_add_chk_err || Too_long || broadcast_drop || filter_drop)
                    Next_state = State_drop;
                else
                    Next_state = State_data;

            State_checkCRC:
                if (CRC_err)
                    Next_state = State_CRCErrEnd;
                else
                    Next_state = State_OkEnd;

            State_drop:
                if (!Crs_dv)
                    Next_state = State_ErrEnd;
                else
                    Next_state = State_drop;

            State_OkEnd:
                Next_state = State_IFG;

            State_ErrEnd:
                Next_state = State_IFG;

            State_CRCErrEnd:
                Next_state = State_IFG;

            State_FFFullDrop:
                if (!Crs_dv)
                    Next_state = State_IFG;
                else
                    Next_state = State_FFFullDrop;

            State_FFFullErrEnd:
                Next_state = State_FFFullDrop;

            State_IFG:
                if (IFG_counter >= rx_ifg_target)
                    Next_state = State_idle;
                else
                    Next_state = State_IFG;

            default:
                Next_state = State_idle;
        endcase
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            IFG_counter <= 6'd0;
        else if (Current_state != State_IFG)
            IFG_counter <= 6'd0;
        else
            IFG_counter <= IFG_counter + 6'd1;
    end

    //----------------------------------------------------------
    // FIFO & CRC control signals
    //----------------------------------------------------------
    always @(*) begin
        Fifo_data_en  = (Current_state == State_data);
        Fifo_data_end = (Current_state == State_ErrEnd   ||
                         Current_state == State_OkEnd    ||
                         Current_state == State_CRCErrEnd ||
                         Current_state == State_FFFullErrEnd);
        Fifo_data_err = (Current_state == State_ErrEnd   ||
                         Current_state == State_CRCErrEnd ||
                         Current_state == State_FFFullErrEnd ||
                         (Current_state == State_OkEnd && pause_frame_ptr && drop_pause_frames));
        CRC_en        = (Current_state == State_data);
        CRC_init      = (Current_state == State_SFD);
        MAC_add_en    = (Frame_length_counter >= 14'd1 && Frame_length_counter <= 14'd6)
                        ? Fifo_data_en : 1'b0;
    end

    //----------------------------------------------------------
    // Frame length counter & exact min/max bounds
    //----------------------------------------------------------
    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            Frame_length_counter <= 14'd0;
        else if (Current_state == State_SFD)
            Frame_length_counter <= 14'd1;
        else if (Current_state == State_data && Crs_dv && Frame_length_counter != 14'h3FFF)
            Frame_length_counter <= Frame_length_counter + 14'd1;
    end

    always @(*) begin
        // Exact frame byte count check (fixed legacy off-by-one bug)
        Too_short = (frame_len_actual < {7'd0, RX_MIN_LENGTH});
        Too_long  = (frame_len_actual > RX_MAX_LENGTH);
    end

    //----------------------------------------------------------
    // Sticky per-frame error flag & frame type tracking
    //----------------------------------------------------------
    always @(posedge Clk or posedge Reset) begin
        if (Reset) begin
            err_phy_lat       <= 1'b0;
            err_trunc_lat     <= 1'b0;
            err_oversize_lat  <= 1'b0;
            err_undersize_lat <= 1'b0;
            err_overrun_lat   <= 1'b0;
            is_vlan_lat       <= 1'b0;
            ethertype_hi_lat  <= 8'h00;
            da_type_lat         <= 2'b00;
            da_all_ff           <= 1'b0;
            filter_drop_lat     <= 1'b0;
        end else if (Current_state == State_idle) begin
            err_phy_lat         <= 1'b0;
            err_trunc_lat       <= 1'b0;
            err_oversize_lat    <= 1'b0;
            err_undersize_lat   <= 1'b0;
            err_overrun_lat     <= 1'b0;
            is_vlan_lat         <= 1'b0;
            ethertype_hi_lat    <= 8'h00;
            da_type_lat         <= 2'b00;
            da_all_ff           <= 1'b0;
            filter_drop_lat     <= 1'b0;
        end else begin
            // Latch pre-FIFO filter drop so State_ErrEnd suppresses status push
            if (Current_state == State_data && filter_drop)
                filter_drop_lat <= 1'b1;

            // PHY RX error anywhere in preamble / SFD / data
            if (RxErr && (Current_state == State_preamble ||
                          Current_state == State_SFD      ||
                          Current_state == State_data))
                err_phy_lat <= 1'b1;

            // Premature carrier drop / malformed preamble-SFD
            if ((Current_state == State_preamble && (!Crs_dv || (RxD != 8'h55 && RxD != 8'hD5))) ||
                (Current_state == State_SFD && !Crs_dv))
                err_trunc_lat <= 1'b1;

            // Oversize / undersize / FIFO overrun
            if (Current_state == State_data && Too_long)
                err_oversize_lat <= 1'b1;
            if (Current_state == State_data && !Crs_dv && Too_short)
                err_undersize_lat <= 1'b1;
            if (Current_state == State_FFFullErrEnd)
                err_overrun_lat <= 1'b1;

            // Reset sticky flags when leaving idle
            if (Current_state == State_preamble)
                da_all_ff <= 1'b0;

            // Capture DA unicast/multicast/broadcast classification
            if (Current_state == State_SFD && Next_state == State_data) begin
                da_type_lat[0] <= RxD[0]; // IEEE 802.3 I/G bit (LSB of first DA byte)
                da_all_ff      <= (RxD == 8'hFF);
            end else if (Current_state == State_data &&
                         Frame_length_counter >= 14'd2 &&
                         Frame_length_counter <= 14'd6) begin
                if (RxD_dl1 != 8'hFF)
                    da_all_ff <= 1'b0;
                if (Frame_length_counter == 14'd6)
                    da_type_lat[1] <= da_all_ff && (RxD_dl1 == 8'hFF);
            end

            // Detect VLAN EtherType (0x8100 or 0x88A8) at bytes 13..14
            if (Current_state == State_data && Frame_length_counter == 14'd13)
                ethertype_hi_lat <= RxD_dl1;
            if (Current_state == State_data && Frame_length_counter == 14'd14) begin
                if ({ethertype_hi_lat, RxD_dl1} == 16'h8100 ||
                    {ethertype_hi_lat, RxD_dl1} == 16'h88A8)
                    is_vlan_lat <= 1'b1;
            end
        end
    end

    //----------------------------------------------------------
    // Sideband Frame Status Word generation (emitted on eop)
    //----------------------------------------------------------
    always @(posedge Clk or posedge Reset) begin
        if (Reset) begin
            rx_status_valid     <= 1'b0;
            rx_status_len       <= 14'd0;
            rx_status_type      <= 3'b000;
            rx_status_err_vec   <= 7'd0;
            pause_dropped_pulse <= 1'b0;
        end else begin
            pause_dropped_pulse <= (Current_state == State_OkEnd && pause_frame_ptr && drop_pause_frames);

            if ((Current_state == State_OkEnd && !(pause_frame_ptr && drop_pause_frames)) ||
                Current_state == State_CRCErrEnd  ||
                (Current_state == State_ErrEnd && !filter_drop_lat) ||
                Current_state == State_FFFullErrEnd) begin
                rx_status_valid <= 1'b1;
                rx_status_len   <= (rx_append_crc || frame_len_actual < 14'd4)
                                   ? frame_len_actual
                                   : (frame_len_actual - 14'd4);

                // Frame type classification (Section 2.4)
                if (pause_frame_ptr)
                    rx_status_type <= 3'b100; // PAUSE / Control
                else if (is_vlan_lat)
                    rx_status_type <= 3'b011; // VLAN-tagged
                else if (da_all_ff)
                    rx_status_type <= 3'b010; // Broadcast
                else if (da_type_lat[0])
                    rx_status_type <= 3'b001; // Multicast
                else
                    rx_status_type <= 3'b000; // Unicast

                // err_vec = {underrun, overrun, trunc, phy, undersize, oversize, crc}
                rx_status_err_vec <= {
                    1'b0,
                    (err_overrun_lat || Current_state == State_FFFullErrEnd),
                    err_trunc_lat,
                    err_phy_lat,
                    err_undersize_lat,
                    err_oversize_lat,
                    (Current_state == State_CRCErrEnd)
                };
            end else begin
                rx_status_valid <= 1'b0;
            end
        end
    end

    //----------------------------------------------------------
    // Legacy RMON signals
    //----------------------------------------------------------
    always @(posedge Clk or posedge Reset) begin
        if (Reset) begin
            Rx_apply_rmon_tmp     <= 1'b0;
            Rx_apply_rmon_tmp_pl1 <= 1'b0;
            Rx_apply_rmon         <= 1'b0;
        end else begin
            Rx_apply_rmon_tmp <= (Current_state == State_OkEnd      ||
                                  Current_state == State_ErrEnd     ||
                                  Current_state == State_CRCErrEnd  ||
                                  Current_state == State_FFFullErrEnd);
            Rx_apply_rmon_tmp_pl1 <= Rx_apply_rmon_tmp;
            if (Current_state == State_OkEnd      ||
                Current_state == State_ErrEnd     ||
                Current_state == State_CRCErrEnd  ||
                Current_state == State_FFFullErrEnd)
                Rx_apply_rmon <= 1'b1;
            else if (Rx_apply_rmon_tmp_pl1)
                Rx_apply_rmon <= 1'b0;
        end
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            Rx_pkt_err_type_rmon <= 3'b000;
        else if (Current_state == State_CRCErrEnd)
            Rx_pkt_err_type_rmon <= 3'b001;
        else if (Current_state == State_FFFullErrEnd)
            Rx_pkt_err_type_rmon <= 3'b010;
        else if (Current_state == State_ErrEnd)
            Rx_pkt_err_type_rmon <= 3'b011;
        else if (Current_state == State_OkEnd)
            Rx_pkt_err_type_rmon <= 3'b100;
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            Rx_pkt_type_rmon <= 3'b000;
        else if (Current_state == State_OkEnd && pause_frame_ptr)
            Rx_pkt_type_rmon <= 3'b100;
        else if (Current_state == State_SFD && Next_state == State_data)
            Rx_pkt_type_rmon <= {1'b0, MRxD[7:6]};
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            broadcast_ptr <= 1'b0;
        else if (Current_state == State_IFG)
            broadcast_ptr <= 1'b0;
        else if (Current_state == State_SFD && Next_state == State_data && MRxD[7:6] == 2'b11)
            broadcast_ptr <= 1'b1;
    end

    //----------------------------------------------------------
    // RX PAUSE frame detector (01:80:C2:00:00:01, type 0x8808, op 0x0001)
    //----------------------------------------------------------
    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            Pause_current <= Pause_idle;
        else
            Pause_current <= Pause_next;
    end

    always @(*) begin
        case (Pause_current)
            Pause_idle:
                if (Current_state == State_SFD)
                    Pause_next = Pause_pre_syn;
                else
                    Pause_next = Pause_idle;

            Pause_pre_syn:
                case (Frame_length_counter)
                    14'd1:   Pause_next = (RxD_dl1 == 8'h01) ? Pause_current : Pause_idle;
                    14'd2:   Pause_next = (RxD_dl1 == 8'h80) ? Pause_current : Pause_idle;
                    14'd3:   Pause_next = (RxD_dl1 == 8'hC2) ? Pause_current : Pause_idle;
                    14'd4:   Pause_next = (RxD_dl1 == 8'h00) ? Pause_current : Pause_idle;
                    14'd5:   Pause_next = (RxD_dl1 == 8'h00) ? Pause_current : Pause_idle;
                    14'd6:   Pause_next = (RxD_dl1 == 8'h01) ? Pause_current : Pause_idle;
                    14'd13:  Pause_next = (RxD_dl1 == 8'h88) ? Pause_current : Pause_idle;
                    14'd14:  Pause_next = (RxD_dl1 == 8'h08) ? Pause_current : Pause_idle;
                    14'd15:  Pause_next = (RxD_dl1 == 8'h00) ? Pause_current : Pause_idle;
                    14'd16:  Pause_next = (RxD_dl1 == 8'h01) ? Pause_quanta_hi : Pause_idle;
                    default: Pause_next = Pause_current;
                endcase

            Pause_quanta_hi:
                Pause_next = Pause_quanta_lo;

            Pause_quanta_lo:
                Pause_next = Pause_syn;

            Pause_syn:
                Pause_next = (Current_state == State_IFG) ? Pause_idle : Pause_syn;

            default:
                Pause_next = Pause_idle;
        endcase
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset) begin
            pause_quanta_h       <= 8'h00;
            pause_quanta         <= 16'd0;
            pause_quanta_val_tmp <= 1'b0;
            pause_quanta_val     <= 1'b0;
            pause_frame_ptr      <= 1'b0;
        end else begin
            if (Pause_current == Pause_quanta_hi)
                pause_quanta_h <= RxD_dl1;
            if (Pause_current == Pause_quanta_lo)
                pause_quanta <= {pause_quanta_h, RxD_dl1};

            pause_quanta_val_tmp <= (Current_state == State_OkEnd && Pause_current == Pause_syn);
            pause_quanta_val     <= (Current_state == State_OkEnd && Pause_current == Pause_syn) ||
                                    pause_quanta_val_tmp;
            pause_frame_ptr      <= (Pause_current == Pause_syn);
        end
    end

endmodule
