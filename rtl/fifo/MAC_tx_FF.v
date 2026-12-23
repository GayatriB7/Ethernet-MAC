// rtl/fifo/MAC_tx_FF.v
// Upgraded Full-Duplex TX Data FIFO (Steps 1 & 4)
// Modified from OpenCores ethernet_tri_mode/rtl/verilog/MAC_tx/MAC_tx_FF.v:
//   Step 1 fixes:
//     - Fixed ALL 18 occurrences of `MAC_RX_FF_DEPTH -> `MAC_TX_FF_DEPTH (12 -> 4,096 x 32b)
//     - Removed $finish(2) simulation kill & non-UTF8 comment byte
//     - Upgraded Gray-code CDC synchronizers to 2-FF (* ASYNC_REG = "TRUE" *)
//     - Moved Gray-to-binary decode into combinational always @(*) blocks
//     - Replaced legacy `duram` with vendor-agnostic `generic_dpram`
//   Step 4 upgrades:
//     - Removed half-duplex ports/logic: FullDuplex, Fifo_rd_retry, MAC_retry,
//       Add_rd_reg, Add_rd_jump*
//     - Upgraded pointers to (DEPTH+1) = 13-bit ([12:0]) for full 4,096-word usage
//     - Widened Tx_Hwmark, Tx_Lwmark, tx_fifo_words to 13-bit ([12:0])
//     - Exported tx_fifo_full, tx_fifo_almost_full, tx_fifo_empty, tx_fifo_words,
//       tx_fifo_overrun_pulse, tx_fifo_underrun_err
//
// Byte order (big-endian word packing, matches legacy MAC_tx_FF):
//   MAC_byte3 -> Dout_data[31:24] (first wire byte, DA[0])
//   MAC_byte2 -> Dout_data[23:16]
//   MAC_byte1 -> Dout_data[15:8]
//   MAC_byte0 -> Dout_data[7:0]

`ifndef MAC_TX_FF_DEPTH
`define MAC_TX_FF_DEPTH 12
`endif

module MAC_tx_FF (
    input  wire        Reset,
    input  wire        Clk_MAC,
    input  wire        Clk_SYS,
    // MAC_tx_ctrl interface
    output reg  [7:0]  Fifo_data,
    input  wire        Fifo_rd,
    input  wire        Fifo_rd_finish,
    output reg         Fifo_eop,
    output reg         Fifo_da,
    output reg         Fifo_ra,
    output reg         Fifo_data_err_empty,
    output wire        Fifo_data_err_full,
    // User / AXI-bridge write interface (Clk_SYS)
    output reg         Tx_mac_wa,
    input  wire        Tx_mac_wr,
    input  wire [31:0] Tx_mac_data,
    input  wire [1:0]  Tx_mac_BE,           // big-endian byte enable
    input  wire        Tx_mac_sop,
    input  wire        Tx_mac_eop,
    // Host / APB watermark config (Clk_SYS)
    input  wire [12:0] Tx_Hwmark,
    input  wire [12:0] Tx_Lwmark,
    // Explicit status & error flags (Step 4)
    output reg         tx_fifo_full,
    output reg         tx_fifo_almost_full,
    output reg         tx_fifo_empty,
    output wire [12:0] tx_fifo_words,
    output reg         tx_fifo_overrun_pulse,
    output reg         tx_fifo_underrun_err
);
    localparam DEPTH     = `MAC_TX_FF_DEPTH; // 12 -> 4,096 words (16,384 bytes)
    localparam PTR_WIDTH = DEPTH + 1;        // 13-bit pointers [12:0]

    // MAC-side FSM states (MAC_retry removed)
    localparam MAC_byte3        = 4'd00;
    localparam MAC_byte2        = 4'd01;
    localparam MAC_byte1        = 4'd02;
    localparam MAC_byte0        = 4'd03;
    localparam MAC_wait_finish  = 4'd04;
    localparam MAC_idle         = 4'd09;
    localparam MAC_FFEmpty      = 4'd10;
    localparam MAC_FFEmpty_drop = 4'd11;
    localparam MAC_pkt_sub      = 4'd12;
    localparam MAC_FF_Err       = 4'd13;

    // SYS-side FSM states
    localparam SYS_idle    = 4'd0;
    localparam SYS_SOP     = 4'd2;
    localparam SYS_MOP     = 4'd3;
    localparam SYS_DROP    = 4'd4;
    localparam SYS_EOP_ok  = 4'd5;
    localparam SYS_EOP_err = 4'd7;
    localparam SYS_SOP_err = 4'd8;

    //----------------------------------------------------------
    // Binary <-> Gray conversion helpers
    //----------------------------------------------------------
    function [PTR_WIDTH-1:0] bin2gray;
        input [PTR_WIDTH-1:0] b;
        begin
            bin2gray = (b >> 1) ^ b;
        end
    endfunction

    function [PTR_WIDTH-1:0] gray2bin;
        input [PTR_WIDTH-1:0] g;
        integer k;
        begin
            gray2bin[PTR_WIDTH-1] = g[PTR_WIDTH-1];
            for (k = PTR_WIDTH - 2; k >= 0; k = k - 1)
                gray2bin[k] = gray2bin[k+1] ^ g[k];
        end
    endfunction

    //----------------------------------------------------------
    // Internal signals
    //----------------------------------------------------------
    reg [3:0] Current_state_MAC;
    reg [3:0] Current_state_MAC_reg;
    reg [3:0] Next_state_MAC;

    reg [3:0] Current_state_SYS;
    reg [3:0] Next_state_SYS;

    // 13-bit pointers for full 4,096-word depth
    reg  [PTR_WIDTH-1:0] Add_wr;
    wire [PTR_WIDTH-1:0] Add_wr_next;
    reg  [PTR_WIDTH-1:0] Add_wr_gray;
    (* ASYNC_REG = "TRUE" *) reg [PTR_WIDTH-1:0] Add_wr_gray_dl1;
    (* ASYNC_REG = "TRUE" *) reg [PTR_WIDTH-1:0] Add_wr_gray_dl2;
    reg  [PTR_WIDTH-1:0] Add_wr_ungray;

    reg  [PTR_WIDTH-1:0] Add_rd;
    wire [PTR_WIDTH-1:0] Add_rd_next;
    reg  [PTR_WIDTH-1:0] Add_rd_gray;
    (* ASYNC_REG = "TRUE" *) reg [PTR_WIDTH-1:0] Add_rd_gray_dl1;
    (* ASYNC_REG = "TRUE" *) reg [PTR_WIDTH-1:0] Add_rd_gray_dl2;
    reg  [PTR_WIDTH-1:0] Add_rd_ungray;

    wire [35:0] Din;
    wire [35:0] Dout;
    wire [35:0] unused_qa;
    reg         Wr_en;
    wire        wr_fire;

    reg         Tx_mac_wr_dl1;
    reg [31:0]  Tx_mac_data_dl1;
    reg [1:0]   Tx_mac_BE_dl1;
    reg         Tx_mac_sop_dl1;
    reg         Tx_mac_eop_dl1;
    reg         FF_FullErr;
    reg         Tx_mac_eop_gen;

    wire [1:0]  Dout_BE;
    wire        Dout_eop;
    wire        Dout_err;
    wire [31:0] Dout_data;
    reg  [35:0] Dout_dl1;
    reg  [35:0] Dout_reg;
    reg         Dout_reg_en;

    (* ASYNC_REG = "TRUE" *) reg Packet_number_sub_dl1;
    (* ASYNC_REG = "TRUE" *) reg Packet_number_sub_dl2;
    reg         Packet_number_sub_dl3;
    wire        Packet_number_sub_edge;
    reg         Packet_number_add;
    reg  [8:0]  Packet_number_inFF;
    reg  [8:0]  Packet_number_inFF_reg;
    reg         Pkt_sub_apply;

    wire [PTR_WIDTH-1:0] Fifo_data_count_w;
    reg  [12:0] Tx_Hwmark_pl;
    reg  [12:0] Tx_Lwmark_pl;
    reg         Fifo_ra_tmp;
    reg         Add_rd_add;

    //==========================================================
    // Write Clock Domain (Clk_SYS)
    //==========================================================
    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset)
            Current_state_SYS <= SYS_idle;
        else
            Current_state_SYS <= Next_state_SYS;
    end

    always @(*) begin
        case (Current_state_SYS)
            SYS_idle:
                if (Tx_mac_wr && Tx_mac_sop && !tx_fifo_full)
                    Next_state_SYS = SYS_SOP;
                else
                    Next_state_SYS = SYS_idle;

            SYS_SOP:
                if (Tx_mac_wr_dl1 && Tx_mac_eop_dl1)
                    Next_state_SYS = (Tx_mac_wr && Tx_mac_sop && !tx_fifo_full) ? SYS_SOP : SYS_idle;
                else if (Tx_mac_wr && Tx_mac_eop)
                    Next_state_SYS = SYS_EOP_ok;
                else
                    Next_state_SYS = SYS_MOP;

            SYS_MOP:
                if (tx_fifo_full)
                    Next_state_SYS = SYS_DROP;
                else if (Tx_mac_wr && Tx_mac_sop)
                    Next_state_SYS = SYS_SOP_err;
                else if (Tx_mac_wr && Tx_mac_eop)
                    Next_state_SYS = SYS_EOP_ok;
                else
                    Next_state_SYS = SYS_MOP;

            SYS_EOP_ok:
                if (Tx_mac_wr && Tx_mac_sop && !tx_fifo_full)
                    Next_state_SYS = SYS_SOP;
                else
                    Next_state_SYS = SYS_idle;

            SYS_EOP_err:
                if (Tx_mac_wr && Tx_mac_sop && !tx_fifo_full)
                    Next_state_SYS = SYS_SOP;
                else
                    Next_state_SYS = SYS_idle;

            SYS_SOP_err:
                Next_state_SYS = SYS_DROP;

            SYS_DROP:
                if (Tx_mac_wr && Tx_mac_eop)
                    Next_state_SYS = SYS_EOP_err;
                else
                    Next_state_SYS = SYS_DROP;

            default:
                Next_state_SYS = SYS_idle;
        endcase
    end

    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset) begin
            Tx_mac_wr_dl1   <= 1'b0;
            Tx_mac_data_dl1 <= 32'h0;
            Tx_mac_BE_dl1   <= 2'b00;
            Tx_mac_sop_dl1  <= 1'b0;
            Tx_mac_eop_dl1  <= 1'b0;
        end else begin
            Tx_mac_wr_dl1   <= Tx_mac_wr;
            Tx_mac_data_dl1 <= Tx_mac_data;
            Tx_mac_BE_dl1   <= Tx_mac_BE;
            Tx_mac_sop_dl1  <= Tx_mac_sop;
            Tx_mac_eop_dl1  <= Tx_mac_eop;
        end
    end

    always @(*) begin
        FF_FullErr     = (Current_state_SYS == SYS_EOP_err);
        Tx_mac_eop_gen = (Current_state_SYS == SYS_EOP_err ||
                          Current_state_SYS == SYS_EOP_ok  ||
                          (Current_state_SYS == SYS_SOP && Tx_mac_eop_dl1));
        Wr_en          = (Current_state_SYS == SYS_SOP    ||
                          Current_state_SYS == SYS_MOP    ||
                          Current_state_SYS == SYS_EOP_ok ||
                          Current_state_SYS == SYS_EOP_err) && Tx_mac_wr_dl1;
    end

    assign Din     = {Tx_mac_eop_gen, FF_FullErr, Tx_mac_BE_dl1, Tx_mac_data_dl1};
    assign wr_fire = Wr_en && !tx_fifo_full;

    // Overrun pulse if caller writes while FIFO is full
    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset)
            tx_fifo_overrun_pulse <= 1'b0;
        else
            tx_fifo_overrun_pulse <= (Tx_mac_wr && tx_fifo_full) ||
                                     (Current_state_SYS == SYS_EOP_err);
    end

    // 2-FF synchronize read Gray pointer into write domain
    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset) begin
            Add_rd_gray_dl1 <= {PTR_WIDTH{1'b0}};
            Add_rd_gray_dl2 <= {PTR_WIDTH{1'b0}};
        end else begin
            Add_rd_gray_dl1 <= Add_rd_gray;
            Add_rd_gray_dl2 <= Add_rd_gray_dl1;
        end
    end

    // Combinational Gray-to-binary decode
    always @(*) begin
        Add_rd_ungray = gray2bin(Add_rd_gray_dl2);
    end

    assign Add_wr_next       = Add_wr + {{(PTR_WIDTH-1){1'b0}}, wr_fire};
    assign Fifo_data_count_w = Add_wr - Add_rd_ungray;
    assign tx_fifo_words     = Fifo_data_count_w;

    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset) begin
            Add_wr      <= {PTR_WIDTH{1'b0}};
            Add_wr_gray <= {PTR_WIDTH{1'b0}};
        end else begin
            Add_wr      <= Add_wr_next;
            Add_wr_gray <= bin2gray(Add_wr_next);
        end
    end

    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset) begin
            Tx_Hwmark_pl <= 13'd3840;
            Tx_Lwmark_pl <= 13'd256;
        end else begin
            Tx_Hwmark_pl <= Tx_Hwmark;
            Tx_Lwmark_pl <= Tx_Lwmark;
        end
    end

    // Full & Almost-full (Cummings full check uses all 13 bits)
    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset) begin
            tx_fifo_full        <= 1'b0;
            tx_fifo_almost_full <= 1'b0;
        end else begin
            tx_fifo_full        <= (bin2gray(Add_wr_next) ==
                                    {~Add_rd_gray_dl2[PTR_WIDTH-1:PTR_WIDTH-2],
                                      Add_rd_gray_dl2[PTR_WIDTH-3:0]});
            tx_fifo_almost_full <= ((Add_wr_next - Add_rd_ungray) >= Tx_Hwmark_pl) ||
                                   ((Add_wr_next - Add_rd_ungray) >= ((1 << DEPTH) - 4));
        end
    end

    // Packet count tracking in Clk_SYS
    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset) begin
            Packet_number_sub_dl1 <= 1'b0;
            Packet_number_sub_dl2 <= 1'b0;
            Packet_number_sub_dl3 <= 1'b0;
        end else begin
            Packet_number_sub_dl1 <= Pkt_sub_apply;
            Packet_number_sub_dl2 <= Packet_number_sub_dl1;
            Packet_number_sub_dl3 <= Packet_number_sub_dl2;
        end
    end

    assign Packet_number_sub_edge = Packet_number_sub_dl2 & ~Packet_number_sub_dl3;

    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset)
            Packet_number_add <= 1'b0;
        else
            Packet_number_add <= (Current_state_SYS == SYS_EOP_ok ||
                                  Current_state_SYS == SYS_EOP_err ||
                                  (Current_state_SYS == SYS_SOP && Tx_mac_wr_dl1 && Tx_mac_eop_dl1));
    end

    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset)
            Packet_number_inFF <= 9'd0;
        else if (Packet_number_add && !Packet_number_sub_edge)
            Packet_number_inFF <= Packet_number_inFF + 9'd1;
        else if (!Packet_number_add && Packet_number_sub_edge && Packet_number_inFF != 9'd0)
            Packet_number_inFF <= Packet_number_inFF - 9'd1;
    end

    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset)
            Packet_number_inFF_reg <= 9'd0;
        else
            Packet_number_inFF_reg <= Packet_number_inFF;
    end

    // Write-available & read-available watermarks
    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset)
            Fifo_ra_tmp <= 1'b0;
        else if (Packet_number_inFF_reg >= 9'd1 || Fifo_data_count_w >= Tx_Lwmark_pl)
            Fifo_ra_tmp <= 1'b1;
        else
            Fifo_ra_tmp <= 1'b0;
    end

    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset)
            Tx_mac_wa <= 1'b1;
        else if (Fifo_data_count_w >= Tx_Hwmark_pl)
            Tx_mac_wa <= 1'b0;
        else if (Fifo_data_count_w < Tx_Lwmark_pl)
            Tx_mac_wa <= 1'b1;
    end

    //==========================================================
    // Read Clock Domain (Clk_MAC)
    //==========================================================
    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset)
            Dout_dl1 <= 36'd0;
        else
            Dout_dl1 <= Dout;
    end

    always @(*) begin
        Dout_reg_en = ((Current_state_MAC == MAC_idle || Current_state_MAC == MAC_byte0) &&
                       Next_state_MAC == MAC_byte3);
    end

    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset)
            Dout_reg <= 36'd0;
        else if (Dout_reg_en)
            Dout_reg <= Dout_dl1;
    end

    assign {Dout_eop, Dout_err, Dout_BE, Dout_data} = Dout_reg;

    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset)
            Current_state_MAC <= MAC_idle;
        else
            Current_state_MAC <= Next_state_MAC;
    end

    always @(*) begin
        case (Current_state_MAC)
            MAC_idle:
                if (tx_fifo_empty && Fifo_rd)
                    Next_state_MAC = MAC_FF_Err;
                else if (Fifo_rd)
                    Next_state_MAC = MAC_byte3;
                else
                    Next_state_MAC = MAC_idle;

            MAC_byte3:
                if (Fifo_eop)
                    Next_state_MAC = MAC_wait_finish;
                else if (Fifo_rd)
                    Next_state_MAC = MAC_byte2;
                else
                    Next_state_MAC = MAC_byte3;

            MAC_byte2:
                if (Fifo_eop)
                    Next_state_MAC = MAC_wait_finish;
                else if (Fifo_rd)
                    Next_state_MAC = MAC_byte1;
                else
                    Next_state_MAC = MAC_byte2;

            MAC_byte1:
                if (Fifo_eop)
                    Next_state_MAC = MAC_wait_finish;
                else if (Fifo_rd)
                    Next_state_MAC = MAC_byte0;
                else
                    Next_state_MAC = MAC_byte1;

            MAC_byte0:
                if (tx_fifo_empty && Fifo_rd && !Fifo_eop)
                    Next_state_MAC = MAC_FFEmpty;
                else if (Fifo_eop)
                    Next_state_MAC = MAC_wait_finish;
                else if (Fifo_rd)
                    Next_state_MAC = MAC_byte3;
                else
                    Next_state_MAC = MAC_byte0;

            MAC_wait_finish:
                if (Fifo_rd_finish)
                    Next_state_MAC = MAC_pkt_sub;
                else
                    Next_state_MAC = MAC_wait_finish;

            MAC_pkt_sub:
                Next_state_MAC = MAC_idle;

            MAC_FFEmpty:
                if (!tx_fifo_empty)
                    Next_state_MAC = MAC_byte3;
                else
                    Next_state_MAC = MAC_FFEmpty;

            MAC_FF_Err:
                // Recover cleanly to idle after reporting underrun error
                Next_state_MAC = MAC_idle;

            default:
                Next_state_MAC = MAC_idle;
        endcase
    end

    always @(*) begin
        Add_rd_add = ((Current_state_MAC == MAC_idle || Current_state_MAC == MAC_byte0) &&
                      Next_state_MAC == MAC_byte3);
    end

    assign Add_rd_next = Add_rd + {{(PTR_WIDTH-1){1'b0}}, Add_rd_add};

    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset) begin
            Add_rd      <= {PTR_WIDTH{1'b0}};
            Add_rd_gray <= {PTR_WIDTH{1'b0}};
        end else begin
            Add_rd      <= Add_rd_next;
            Add_rd_gray <= bin2gray(Add_rd_next);
        end
    end

    // 2-FF synchronize write Gray pointer into read domain
    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset) begin
            Add_wr_gray_dl1 <= {PTR_WIDTH{1'b0}};
            Add_wr_gray_dl2 <= {PTR_WIDTH{1'b0}};
        end else begin
            Add_wr_gray_dl1 <= Add_wr_gray;
            Add_wr_gray_dl2 <= Add_wr_gray_dl1;
        end
    end

    always @(*) begin
        Add_wr_ungray = gray2bin(Add_wr_gray_dl2);
    end

    // Empty flag (Cummings empty check uses Gray equality)
    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset)
            tx_fifo_empty <= 1'b1;
        else
            tx_fifo_empty <= (bin2gray(Add_rd_next) == Add_wr_gray_dl2);
    end

    // Read-available synced to Clk_MAC
    (* ASYNC_REG = "TRUE" *) reg Fifo_ra_sync1;
    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset) begin
            Fifo_ra_sync1 <= 1'b0;
            Fifo_ra       <= 1'b0;
        end else begin
            Fifo_ra_sync1 <= Fifo_ra_tmp;
            Fifo_ra       <= Fifo_ra_sync1;
        end
    end

    // Toggle pulse back to Clk_SYS on packet finish
    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset)
            Pkt_sub_apply <= 1'b0;
        else if (Current_state_MAC == MAC_pkt_sub)
            Pkt_sub_apply <= ~Pkt_sub_apply;
    end

    // Byte extraction (big-endian word packing)
    always @(*) begin
        case (Current_state_MAC)
            MAC_byte3: Fifo_data = Dout_data[31:24];
            MAC_byte2: Fifo_data = Dout_data[23:16];
            MAC_byte1: Fifo_data = Dout_data[15:8];
            MAC_byte0: Fifo_data = Dout_data[7:0];
            default:   Fifo_data = 8'h00;
        endcase
    end

    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset)
            Fifo_da <= 1'b0;
        else if ((Current_state_MAC == MAC_byte0 ||
                  Current_state_MAC == MAC_byte1 ||
                  Current_state_MAC == MAC_byte2 ||
                  Current_state_MAC == MAC_byte3) && Fifo_rd && !Fifo_eop)
            Fifo_da <= 1'b1;
        else
            Fifo_da <= 1'b0;
    end

    assign Fifo_data_err_full = Dout_err;

    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset) begin
            Current_state_MAC_reg <= MAC_idle;
            Fifo_data_err_empty   <= 1'b0;
            tx_fifo_underrun_err  <= 1'b0;
        end else begin
            Current_state_MAC_reg <= Current_state_MAC;
            Fifo_data_err_empty   <= (Current_state_MAC_reg == MAC_FFEmpty);
            // Replaces legacy $finish(2) with clean synthesizable error pulse
            tx_fifo_underrun_err  <= (Current_state_MAC_reg == MAC_FF_Err) ||
                                     (Current_state_MAC_reg == MAC_FFEmpty);
        end
    end

    // Align Fifo_eop to the last valid byte of the final word
    always @(*) begin
        if (((Current_state_MAC == MAC_byte0 && Dout_BE == 2'b00) ||
             (Current_state_MAC == MAC_byte1 && Dout_BE == 2'b11) ||
             (Current_state_MAC == MAC_byte2 && Dout_BE == 2'b10) ||
             (Current_state_MAC == MAC_byte3 && Dout_BE == 2'b01)) && Dout_eop)
            Fifo_eop = 1'b1;
        else
            Fifo_eop = 1'b0;
    end

    //==========================================================
    // Vendor-agnostic Dual-Clock BRAM Storage (4,096 x 36-bit)
    //==========================================================
    generic_dpram #(
        .DATA_WIDTH (36),
        .ADDR_WIDTH (DEPTH)
    ) u_tx_dpram (
        .clock_a   (Clk_SYS),
        .wren_a    (wr_fire),
        .address_a (Add_wr[DEPTH-1:0]),
        .data_a    (Din),
        .q_a       (unused_qa),
        .clock_b   (Clk_MAC),
        .wren_b    (1'b0),
        .address_b (Add_rd[DEPTH-1:0]),
        .data_b    (36'd0),
        .q_b       (Dout)
    );

endmodule
