// rtl/mac/MAC_tx_Ctrl.v
// Full-Duplex Only Tri-Mode Ethernet MAC TX Controller (Step 2)
// Modified from OpenCores ethernet_tri_mode/rtl/verilog/MAC_tx/MAC_tx_Ctrl.v:
//   - Stripped all half-duplex CSMA/CD logic: FullDuplex, CRS, MaxRetry,
//     Collision, StateJam, StateBackOff, StateJamDrop, JamCounter, RetryCnt,
//     Random_init, Random_time_meet, and Fifo_rd_retry.
//   - Added 14-bit jumbo length limit (TX_MAX_LENGTH, default 10,420 B).
//   - Fixed width bug: default TxD_tmp = 8'h00 (was 2'b0).
//   - Fixed IFG underflow guard when IFGset < 4.
//   - Added explicit tx_done_pulse and tx_fsm_state_dbg outputs for IRQ/Debug.

module MAC_tx_ctrl (
    input  wire        Reset,
    input  wire        Clk,
    // CRC_gen Interface
    output reg         CRC_init,
    output wire [7:0]  Frame_data,
    output reg         Data_en,
    output reg         CRC_rd,
    input  wire        CRC_end,
    input  wire [7:0]  CRC_out,
    // Flow control
    input  wire        pause_apply,
    output reg         pause_quanta_sub,
    input  wire        xoff_gen,
    output reg         xoff_gen_complete,
    input  wire        xon_gen,
    output reg         xon_gen_complete,
    // MAC_tx_FF Interface
    input  wire [7:0]  Fifo_data,
    output reg         Fifo_rd,
    input  wire        Fifo_eop,
    input  wire        Fifo_da,
    output reg         Fifo_rd_finish,
    input  wire        Fifo_ra,
    input  wire        Fifo_data_err_empty,
    input  wire        Fifo_data_err_full,
    // GMII / RGMII PHY Interface
    output reg  [7:0]  TxD,
    output reg         TxEn,
    // MAC_tx_addr_add
    output reg         MAC_tx_addr_init,
    output reg         MAC_tx_addr_rd,
    input  wire [7:0]  MAC_tx_addr_data,
    // Stats / RMON interface
    output reg  [2:0]  Tx_pkt_type_rmon,
    output reg  [13:0] Tx_pkt_length_rmon,
    output reg         Tx_apply_rmon,
    output reg  [2:0]  Tx_pkt_err_type_rmon,
    // Status / Debug outputs
    output reg         tx_done_pulse,
    output wire [3:0]  tx_fsm_state_dbg,
    // CPU / CSR Configuration
    input  wire        pause_frame_send_en,
    input  wire [15:0] pause_quanta_set,
    input  wire        MAC_tx_add_en,
    input  wire [5:0]  IFGset,
    input  wire [13:0] TX_MAX_LENGTH
);
    //----------------------------------------------------------
    // FSM states (half-duplex Jam / BackOff / JamDrop removed)
    //----------------------------------------------------------
    localparam StateIdle           = 4'd00;
    localparam StatePreamble       = 4'd01;
    localparam StateSFD            = 4'd02;
    localparam StateData           = 4'd03;
    localparam StatePause          = 4'd04;
    localparam StatePAD            = 4'd05;
    localparam StateFCS            = 4'd06;
    localparam StateIFG            = 4'd07;
    localparam StateFFEmptyDrop    = 4'd11;
    localparam StateSwitchNext     = 4'd12;
    localparam StateDefer          = 4'd13;
    localparam StateSendPauseFrame = 4'd14;

    reg [3:0]  Current_state;
    reg [3:0]  Next_state;
    reg [5:0]  IFG_counter;
    reg [4:0]  Preamble_counter;
    reg [7:0]  TxD_tmp;
    reg        TxEn_tmp;
    reg        Tx_apply_rmon_tmp;
    reg        Tx_apply_rmon_tmp_pl1;
    reg        MAC_header_slot;
    reg        MAC_header_slot_tmp;
    reg        Src_MAC_ptr;
    reg [7:0]  IPLengthCounter;    // tracks up to 60 bytes for minimum frame PAD
    reg [13:0] TxByteCounter;      // tracks full jumbo frame length up to 16,383 B
    reg        PktDrpEvenPtr;
    reg [7:0]  pause_counter;
    reg        pause_frame_send_en_dl1;
    reg [15:0] pause_quanta_set_dl1;

    wire [5:0] ifg_target;
    assign ifg_target       = (IFGset > 6'd4) ? (IFGset - 6'd4) : 6'd0;
    assign tx_fsm_state_dbg = Current_state;
    assign Frame_data       = TxD_tmp;

    //----------------------------------------------------------
    // Boundary signal registering
    //----------------------------------------------------------
    always @(posedge Clk or posedge Reset) begin
        if (Reset) begin
            pause_frame_send_en_dl1 <= 1'b0;
            pause_quanta_set_dl1    <= 16'd0;
        end else begin
            pause_frame_send_en_dl1 <= pause_frame_send_en;
            pause_quanta_set_dl1    <= pause_quanta_set;
        end
    end

    //----------------------------------------------------------
    // Counters
    //----------------------------------------------------------
    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            pause_counter <= 8'd0;
        else if (Current_state != StatePause)
            pause_counter <= 8'd0;
        else
            pause_counter <= pause_counter + 8'd1;
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            IPLengthCounter <= 8'd0;
        else if (Current_state == StateDefer)
            IPLengthCounter <= 8'd0;
        else if (IPLengthCounter != 8'hFF &&
                 (Current_state == StateData ||
                  Current_state == StateSendPauseFrame ||
                  Current_state == StatePAD))
            IPLengthCounter <= IPLengthCounter + 8'd1;
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            TxByteCounter <= 14'd0;
        else if (Current_state == StateSFD)
            TxByteCounter <= 14'd0;
        else if (Current_state == StateData ||
                 Current_state == StateSendPauseFrame ||
                 Current_state == StatePAD)
            TxByteCounter <= TxByteCounter + 14'd1;
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            IFG_counter <= 6'd0;
        else if (Current_state != StateIFG)
            IFG_counter <= 6'd0;
        else
            IFG_counter <= IFG_counter + 6'd1;
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            Preamble_counter <= 5'd0;
        else if (Current_state != StatePreamble)
            Preamble_counter <= 5'd0;
        else
            Preamble_counter <= Preamble_counter + 5'd1;
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            PktDrpEvenPtr <= 1'b0;
        else if (Current_state == StateFFEmptyDrop)
            PktDrpEvenPtr <= ~PktDrpEvenPtr;
    end

    //----------------------------------------------------------
    // Full-Duplex Transmit FSM
    //----------------------------------------------------------
    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            Current_state <= StateDefer;
        else
            Current_state <= Next_state;
    end

    always @(*) begin
        case (Current_state)
            StateDefer:
                // Full-duplex only: always proceed straight to IFG
                Next_state = StateIFG;

            StateIFG:
                if (IFG_counter >= ifg_target)
                    Next_state = StateIdle;
                else
                    Next_state = StateIFG;

            StateIdle:
                if (pause_apply)
                    Next_state = StatePause;
                else if (Fifo_ra || (pause_frame_send_en_dl1 && (xoff_gen || xon_gen)))
                    Next_state = StatePreamble;
                else
                    Next_state = StateIdle;

            StatePause:
                if (pause_counter == 8'd64) // 512 bit-times / 8 bits per byte
                    Next_state = StateDefer;
                else
                    Next_state = StatePause;

            StatePreamble:
                if (Preamble_counter == 5'd6)
                    Next_state = StateSFD;
                else
                    Next_state = StatePreamble;

            StateSFD:
                if (pause_frame_send_en_dl1 && (xoff_gen || xon_gen))
                    Next_state = StateSendPauseFrame;
                else
                    Next_state = StateData;

            StateSendPauseFrame:
                if (IPLengthCounter == 8'd17)
                    Next_state = StatePAD;
                else
                    Next_state = StateSendPauseFrame;

            StateData:
                if (Fifo_data_err_empty)
                    Next_state = StateFFEmptyDrop;
                else if ((Fifo_eop || (TxByteCounter >= (TX_MAX_LENGTH - 14'd1))) &&
                         (IPLengthCounter >= 8'd59))
                    Next_state = StateFCS;
                else if (Fifo_eop)
                    Next_state = StatePAD;
                else
                    Next_state = StateData;

            StatePAD:
                if (IPLengthCounter >= 8'd59)
                    Next_state = StateFCS;
                else
                    Next_state = StatePAD;

            StateFCS:
                if (CRC_end)
                    Next_state = StateSwitchNext;
                else
                    Next_state = StateFCS;

            StateFFEmptyDrop:
                if (Fifo_eop)
                    Next_state = StateSwitchNext;
                else
                    Next_state = StateFFEmptyDrop;

            StateSwitchNext:
                Next_state = StateDefer;

            default:
                Next_state = StateDefer;
        endcase
    end

    //----------------------------------------------------------
    // CRC_gen control
    //----------------------------------------------------------
    always @(*) begin
        CRC_init = (Current_state == StateSFD);
        Data_en  = (Current_state == StateData ||
                    Current_state == StateSendPauseFrame ||
                    Current_state == StatePAD);
        CRC_rd   = (Current_state == StateFCS);
    end

    //----------------------------------------------------------
    // MAC_tx_FF read control
    //----------------------------------------------------------
    always @(*) begin
        if (Current_state == StateData ||
            (Current_state == StateSFD && !(pause_frame_send_en_dl1 && (xoff_gen || xon_gen))) ||
            (Current_state == StateFFEmptyDrop && PktDrpEvenPtr))
            Fifo_rd = 1'b1;
        else
            Fifo_rd = 1'b0;

        Fifo_rd_finish = (Current_state == StateSwitchNext);
    end

    //----------------------------------------------------------
    // TX data & enable generation
    //----------------------------------------------------------
    always @(*) begin
        TxEn_tmp = (Current_state == StatePreamble ||
                    Current_state == StateSFD      ||
                    Current_state == StateData     ||
                    Current_state == StateSendPauseFrame ||
                    Current_state == StateFCS      ||
                    Current_state == StatePAD);
    end

    always @(*) begin
        case (Current_state)
            StatePreamble:
                TxD_tmp = 8'h55;

            StateSFD:
                TxD_tmp = 8'hD5;

            StateData:
                if (Src_MAC_ptr && MAC_tx_add_en)
                    TxD_tmp = MAC_tx_addr_data;
                else
                    TxD_tmp = Fifo_data;

            StateSendPauseFrame:
                if (Src_MAC_ptr && MAC_tx_add_en)
                    TxD_tmp = MAC_tx_addr_data;
                else begin
                    case (IPLengthCounter)
                        8'd0:    TxD_tmp = 8'h01;
                        8'd1:    TxD_tmp = 8'h80;
                        8'd2:    TxD_tmp = 8'hC2;
                        8'd3:    TxD_tmp = 8'h00;
                        8'd4:    TxD_tmp = 8'h00;
                        8'd5:    TxD_tmp = 8'h01;
                        8'd12:   TxD_tmp = 8'h88; // EtherType 0x8808 (MAC Control)
                        8'd13:   TxD_tmp = 8'h08;
                        8'd14:   TxD_tmp = 8'h00; // Opcode 0x0001 (PAUSE)
                        8'd15:   TxD_tmp = 8'h01;
                        8'd16:   TxD_tmp = xon_gen ? 8'h00 : pause_quanta_set_dl1[15:8];
                        8'd17:   TxD_tmp = xon_gen ? 8'h00 : pause_quanta_set_dl1[7:0];
                        default: TxD_tmp = 8'h00;
                    endcase
                end

            StatePAD:
                TxD_tmp = 8'h00;

            StateFCS:
                TxD_tmp = CRC_out;

            default:
                TxD_tmp = 8'h00; // fixed width (was 2'b0)
        endcase
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset) begin
            TxD  <= 8'h00;
            TxEn <= 1'b0;
        end else begin
            TxD  <= TxD_tmp;
            TxEn <= TxEn_tmp;
        end
    end

    //----------------------------------------------------------
    // Stats / RMON & tx_done_pulse
    //----------------------------------------------------------
    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            Tx_pkt_length_rmon <= 14'd0;
        else if (Current_state == StateSFD)
            Tx_pkt_length_rmon <= 14'd0;
        else if (Current_state == StateData ||
                 Current_state == StateSendPauseFrame ||
                 Current_state == StatePAD ||
                 Current_state == StateFCS)
            Tx_pkt_length_rmon <= Tx_pkt_length_rmon + 14'd1;
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            tx_done_pulse <= 1'b0;
        else
            tx_done_pulse <= (Current_state == StateFCS && CRC_end);
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            Tx_apply_rmon_tmp <= 1'b0;
        else if ((Fifo_eop && Current_state == StateFFEmptyDrop) || CRC_end)
            Tx_apply_rmon_tmp <= 1'b1;
        else
            Tx_apply_rmon_tmp <= 1'b0;
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            Tx_apply_rmon_tmp_pl1 <= 1'b0;
        else
            Tx_apply_rmon_tmp_pl1 <= Tx_apply_rmon_tmp;
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            Tx_apply_rmon <= 1'b0;
        else if ((Fifo_eop && Current_state == StateFFEmptyDrop) || CRC_end)
            Tx_apply_rmon <= 1'b1;
        else if (Tx_apply_rmon_tmp_pl1)
            Tx_apply_rmon <= 1'b0;
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            Tx_pkt_err_type_rmon <= 3'b000;
        else if (Fifo_eop && Current_state == StateFFEmptyDrop)
            Tx_pkt_err_type_rmon <= 3'b010; // underrun
        else if (Fifo_eop && Fifo_data_err_full)
            Tx_pkt_err_type_rmon <= 3'b011; // overflow
        else if (CRC_end)
            Tx_pkt_err_type_rmon <= 3'b100; // normal OK
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            MAC_header_slot_tmp <= 1'b0;
        else
            MAC_header_slot_tmp <= (Current_state == StateSFD && Next_state == StateData);
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            MAC_header_slot <= 1'b0;
        else
            MAC_header_slot <= MAC_header_slot_tmp;
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            Tx_pkt_type_rmon <= 3'b000;
        else if (Current_state == StateSendPauseFrame)
            Tx_pkt_type_rmon <= 3'b100;
        else if (MAC_header_slot)
            Tx_pkt_type_rmon <= {1'b0, TxD[7:6]};
    end

    // Source MAC address byte slot tracking (bytes 6..11)
    always @(*) begin
        Src_MAC_ptr      = (Tx_pkt_length_rmon >= 14'd6 && Tx_pkt_length_rmon <= 14'd11);
        MAC_tx_addr_init = (Tx_pkt_length_rmon == 14'd3) && Fifo_rd;
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset)
            MAC_tx_addr_rd <= 1'b0;
        else if ((Tx_pkt_length_rmon >= 14'd5 && Tx_pkt_length_rmon <= 14'd10) &&
                 (MAC_tx_add_en || Current_state == StateSendPauseFrame))
            MAC_tx_addr_rd <= 1'b1;
        else
            MAC_tx_addr_rd <= 1'b0;
    end

    //----------------------------------------------------------
    // Flow control handshakes
    //----------------------------------------------------------
    always @(posedge Clk or posedge Reset) begin
        if (Reset) begin
            pause_quanta_sub  <= 1'b0;
            xoff_gen_complete <= 1'b0;
            xon_gen_complete  <= 1'b0;
        end else begin
            pause_quanta_sub  <= (pause_counter == 8'd64);
            xoff_gen_complete <= (Current_state == StateDefer && xoff_gen);
            xon_gen_complete  <= (Current_state == StateDefer && xon_gen);
        end
    end

endmodule
