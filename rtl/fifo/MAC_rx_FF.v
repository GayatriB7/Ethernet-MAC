// rtl/fifo/MAC_rx_FF.v
// Upgraded RX Data FIFO with 13-bit Pointers, Commit-on-EOP CDC & FWFT Read (Step 4)
// Modified from OpenCores ethernet_tri_mode/rtl/verilog/MAC_rx/MAC_rx_FF.v:
//   - Upgraded pointers to (DEPTH+1) = 13-bit ([12:0]) for full 4,096-word depth
//   - Widened Rx_Hwmark, Rx_Lwmark, rx_fifo_words, rx_fifo_words_mac to 13-bit
//   - Replaced 1-FF Gray sync with 2-FF (* ASYNC_REG = "TRUE" *) + comb ungray
//   - Added commit-on-EOP write pointer publication (Add_wr_commit_gray):
//       bad/filtered frames rewind Add_wr locally in Clk_MAC without ever
//       exposing a backward Gray jump across the clock boundary!
//   - Added 2-entry FWFT prefetch buffer on Clk_SYS read side for zero-stall
//     1-word/cycle AXI4 burst reads (rx_fifo_rd_en, rx_fifo_dout, rx_fifo_empty,
//     rx_fifo_almost_empty, rx_fifo_words)
//   - Exported rx_fifo_words_mac[12:0] (live write-side occupancy for auto-PAUSE)
//     and rx_fifo_overrun_pulse
//   - Replaced legacy `duram` with vendor-agnostic `generic_dpram`

`ifndef MAC_RX_FF_DEPTH
`define MAC_RX_FF_DEPTH 12
`endif

module MAC_rx_FF (
    input  wire        Reset,
    input  wire        Clk_MAC,
    input  wire        Clk_SYS,
    // MAC_rx_ctrl interface (Clk_MAC)
    input  wire [7:0]  Fifo_data,
    input  wire        Fifo_data_en,
    output wire        Fifo_full,
    input  wire        Fifo_data_err,
    input  wire        Fifo_data_end,
    // Host / APB config
    input  wire [12:0] Rx_Hwmark,
    input  wire [12:0] Rx_Lwmark,
    input  wire        RX_APPEND_CRC,
    // Legacy user interface (Clk_SYS)
    output reg         Rx_mac_ra,
    input  wire        Rx_mac_rd,
    output reg  [31:0] Rx_mac_data,
    output reg  [1:0]  Rx_mac_BE,
    output reg         Rx_mac_sop,
    output reg         Rx_mac_pa,
    output reg         Rx_mac_eop,
    // FWFT AXI-bridge read interface (Clk_SYS, Step 4)
    input  wire        rx_fifo_rd_en,
    output wire [35:0] rx_fifo_dout,
    output wire        rx_fifo_empty,
    output wire        rx_fifo_almost_empty,
    output wire [12:0] rx_fifo_words,
    // Write-side occupancy & overrun (Clk_MAC, for Step 5 auto_pause_ctrl & IRQ)
    output wire [12:0] rx_fifo_words_mac,
    output reg         rx_fifo_overrun_pulse
);
    localparam DEPTH     = `MAC_RX_FF_DEPTH; // 12 -> 4,096 words (16,384 bytes)
    localparam PTR_WIDTH = DEPTH + 1;        // 13-bit pointers [12:0]

    // Write-side byte-packer FSM states
    localparam State_byte3   = 4'd0;
    localparam State_byte2   = 4'd1;
    localparam State_byte1   = 4'd2;
    localparam State_byte0   = 4'd3;
    localparam State_be0     = 4'd4;
    localparam State_be3     = 4'd5;
    localparam State_be2     = 4'd6;
    localparam State_be1     = 4'd7;
    localparam State_err_end = 4'd8;
    localparam State_idle    = 4'd9;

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
    // Write-side signals (Clk_MAC)
    //----------------------------------------------------------
    reg  [PTR_WIDTH-1:0] Add_wr;            // live write pointer (may rewind on error/drop)
    reg  [PTR_WIDTH-1:0] Add_wr_reg;        // saved frame-start pointer for rewind
    reg  [PTR_WIDTH-1:0] Add_wr_commit;     // monotonically advancing committed pointer
    reg  [PTR_WIDTH-1:0] Add_wr_commit_gray;

    (* ASYNC_REG = "TRUE" *) reg [PTR_WIDTH-1:0] Add_rd_gray_dl1;
    (* ASYNC_REG = "TRUE" *) reg [PTR_WIDTH-1:0] Add_rd_gray_dl2;
    reg  [PTR_WIDTH-1:0] Add_rd_ungray;

    reg [35:0] Din;
    reg [35:0] Din_tmp;
    reg [35:0] Din_tmp_reg;
    reg        Wr_en;
    reg        Wr_en_tmp;
    reg        Wr_en_ptr;
    reg        Full;
    reg        Almost_full;
    reg [3:0]  Current_state;
    reg [3:0]  Next_state;
    reg [7:0]  Fifo_data_byte1;
    reg [7:0]  Fifo_data_byte2;
    reg [7:0]  Fifo_data_byte3;
    reg        Fifo_data_en_dl1;
    reg [7:0]  Fifo_data_dl1;
    reg        eop_commit_d1;
    reg        eop_commit_d2;
    reg        pkt_add_toggle;

    wire [PTR_WIDTH-1:0] Add_wr_used_mac;
    wire [35:0]          Dout;
    wire [35:0]          unused_qa;

    //==========================================================
    // Write Clock Domain (Clk_MAC)
    //==========================================================
    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset)
            Current_state <= State_idle;
        else
            Current_state <= Next_state;
    end

    always @(*) begin
        case (Current_state)
            State_idle:
                if (Fifo_data_en)
                    Next_state = State_byte3;
                else
                    Next_state = State_idle;

            State_byte3:
                if (Fifo_data_en)
                    Next_state = State_byte2;
                else if (Fifo_data_err)
                    Next_state = State_err_end;
                else if (Fifo_data_end)
                    Next_state = State_be1;
                else
                    Next_state = State_byte3;

            State_byte2:
                if (Fifo_data_en)
                    Next_state = State_byte1;
                else if (Fifo_data_err)
                    Next_state = State_err_end;
                else if (Fifo_data_end)
                    Next_state = State_be2;
                else
                    Next_state = State_byte2;

            State_byte1:
                if (Fifo_data_en)
                    Next_state = State_byte0;
                else if (Fifo_data_err)
                    Next_state = State_err_end;
                else if (Fifo_data_end)
                    Next_state = State_be3;
                else
                    Next_state = State_byte1;

            State_byte0:
                if (Fifo_data_en)
                    Next_state = State_byte3;
                else if (Fifo_data_err)
                    Next_state = State_err_end;
                else if (Fifo_data_end)
                    Next_state = State_be0;
                else
                    Next_state = State_byte0;

            State_be1,
            State_be2,
            State_be3,
            State_be0,
            State_err_end:
                Next_state = State_idle;

            default:
                Next_state = State_idle;
        endcase
    end

    // Save frame-start write pointer so bad/filtered frames rewind cleanly
    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset)
            Add_wr_reg <= {PTR_WIDTH{1'b0}};
        else if (Current_state == State_idle)
            Add_wr_reg <= Add_wr;
    end

    // 2-FF synchronize read Gray pointer into write domain
    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset) begin
            Add_rd_gray_dl1 <= {PTR_WIDTH{1'b0}};
            Add_rd_gray_dl2 <= {PTR_WIDTH{1'b0}};
        end else begin
            Add_rd_gray_dl1 <= Add_rd_gray;
            Add_rd_gray_dl2 <= Add_rd_gray_dl1;
        end
    end

    always @(*) begin
        Add_rd_ungray = gray2bin(Add_rd_gray_dl2);
    end

    assign Add_wr_used_mac   = Add_wr - Add_rd_ungray;
    assign rx_fifo_words_mac = Add_wr_used_mac;

    // Full / Almost_full (reserve 4 words headroom so in-flight frame can finish EOP)
    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset) begin
            Full        <= 1'b0;
            Almost_full <= 1'b0;
        end else begin
            Full        <= (Add_wr_used_mac >= (1 << DEPTH));
            Almost_full <= (Add_wr_used_mac >= ((1 << DEPTH) - 4));
        end
    end

    assign Fifo_full = Almost_full;

    // Overrun pulse when FIFO hits full/almost-full mid-frame
    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset)
            rx_fifo_overrun_pulse <= 1'b0;
        else
            rx_fifo_overrun_pulse <= (Almost_full && Fifo_data_en);
    end

    // Live write pointer update (rewinds on State_err_end)
    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset)
            Add_wr <= {PTR_WIDTH{1'b0}};
        else if (Current_state == State_err_end)
            Add_wr <= Add_wr_reg;
        else if (Wr_en && !Full)
            Add_wr <= Add_wr + {{(PTR_WIDTH-1){1'b0}}, 1'b1};
    end

    // Byte packing
    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset) begin
            Fifo_data_en_dl1 <= 1'b0;
            Fifo_data_dl1    <= 8'h00;
            Fifo_data_byte3  <= 8'h00;
            Fifo_data_byte2  <= 8'h00;
            Fifo_data_byte1  <= 8'h00;
        end else begin
            Fifo_data_en_dl1 <= Fifo_data_en;
            Fifo_data_dl1    <= Fifo_data;
            if (Current_state == State_byte3 && Fifo_data_en_dl1)
                Fifo_data_byte3 <= Fifo_data_dl1;
            if (Current_state == State_byte2 && Fifo_data_en_dl1)
                Fifo_data_byte2 <= Fifo_data_dl1;
            if (Current_state == State_byte1 && Fifo_data_en_dl1)
                Fifo_data_byte1 <= Fifo_data_dl1;
        end
    end

    always @(*) begin
        case (Current_state)
            State_be0: Din_tmp = {4'b1000, Fifo_data_byte3, Fifo_data_byte2, Fifo_data_byte1, Fifo_data_dl1};
            State_be1: Din_tmp = {4'b1001, Fifo_data_byte3, 24'h0};
            State_be2: Din_tmp = {4'b1010, Fifo_data_byte3, Fifo_data_byte2, 16'h0};
            State_be3: Din_tmp = {4'b1011, Fifo_data_byte3, Fifo_data_byte2, Fifo_data_byte1, 8'h0};
            default:   Din_tmp = {4'b0000, Fifo_data_byte3, Fifo_data_byte2, Fifo_data_byte1, Fifo_data_dl1};
        endcase
    end

    always @(*) begin
        Wr_en_tmp = (Current_state == State_be0 ||
                     Current_state == State_be1 ||
                     Current_state == State_be2 ||
                     Current_state == State_be3 ||
                     (Current_state == State_byte0 && Fifo_data_en));
    end

    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset) begin
            Din_tmp_reg <= 36'd0;
            Wr_en_ptr   <= 1'b0;
        end else begin
            if (Wr_en_tmp)
                Din_tmp_reg <= Din_tmp;
            if (Current_state == State_idle)
                Wr_en_ptr <= 1'b0;
            else if (Wr_en_tmp)
                Wr_en_ptr <= 1'b1;
        end
    end

    // Drop trailing 4-byte FCS when RX_APPEND_CRC == 0
    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset) begin
            Wr_en <= 1'b0;
            Din   <= 36'd0;
        end else if (RX_APPEND_CRC) begin
            Wr_en <= Wr_en_tmp;
            Din   <= Din_tmp;
        end else begin
            Wr_en <= Wr_en_tmp && Wr_en_ptr;
            Din   <= {Din_tmp[35:32], Din_tmp_reg[31:0]};
        end
    end

    // Delay commit by 2 cycles so the final BRAM write has landed before
    // Add_wr_commit_gray becomes visible in Clk_SYS (monotonic, no rewind hazard!)
    always @(posedge Clk_MAC or posedge Reset) begin
        if (Reset) begin
            eop_commit_d1      <= 1'b0;
            eop_commit_d2      <= 1'b0;
            Add_wr_commit      <= {PTR_WIDTH{1'b0}};
            Add_wr_commit_gray <= {PTR_WIDTH{1'b0}};
            pkt_add_toggle     <= 1'b0;
        end else begin
            eop_commit_d1 <= (Current_state == State_be0 ||
                              Current_state == State_be1 ||
                              Current_state == State_be2 ||
                              Current_state == State_be3);
            eop_commit_d2 <= eop_commit_d1;

            if (eop_commit_d2) begin
                Add_wr_commit      <= Add_wr;
                Add_wr_commit_gray <= bin2gray(Add_wr);
                pkt_add_toggle     <= ~pkt_add_toggle;
            end
        end
    end

    //==========================================================
    // Read Clock Domain (Clk_SYS) — 2-entry FWFT Prefetch Stage
    //==========================================================
    (* ASYNC_REG = "TRUE" *) reg [PTR_WIDTH-1:0] Add_wr_gray_dl1;
    (* ASYNC_REG = "TRUE" *) reg [PTR_WIDTH-1:0] Add_wr_gray_dl2;
    reg [PTR_WIDTH-1:0] Add_wr_ungray;

    reg [PTR_WIDTH-1:0] ram_rd_ptr;     // next address to request from BRAM
    reg [PTR_WIDTH-1:0] Add_rd;         // consumed pointer (for write-side backpressure)
    reg [PTR_WIDTH-1:0] Add_rd_gray;

    // 2-entry circular FWFT buffer absorbs 1-cycle BRAM latency cleanly
    reg [35:0] buf_mem [0:1];
    reg        buf_wr_idx;
    reg        buf_rd_idx;
    reg [1:0]  buf_cnt;
    reg        ram_rd_pending;

    wire       ram_not_empty;
    wire       pop_fire;
    wire       issue_ram_rd;
    wire [1:0] inflight_cnt;
    wire [PTR_WIDTH-1:0] ram_words_avail;
    wire [PTR_WIDTH-1:0] total_words;

    reg [12:0] Rx_Hwmark_pl;
    reg [12:0] Rx_Lwmark_pl;

    (* ASYNC_REG = "TRUE" *) reg pkt_add_sync1, pkt_add_sync2;
    reg        pkt_add_sync3;
    wire       pkt_add_edge;
    reg  [8:0] Packet_number_inFF;
    reg        in_legacy_pkt;

    // 2-FF synchronize committed write Gray pointer into Clk_SYS
    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset) begin
            Add_wr_gray_dl1 <= {PTR_WIDTH{1'b0}};
            Add_wr_gray_dl2 <= {PTR_WIDTH{1'b0}};
        end else begin
            Add_wr_gray_dl1 <= Add_wr_commit_gray;
            Add_wr_gray_dl2 <= Add_wr_gray_dl1;
        end
    end

    always @(*) begin
        Add_wr_ungray = gray2bin(Add_wr_gray_dl2);
    end

    assign ram_words_avail = Add_wr_ungray - ram_rd_ptr;
    assign ram_not_empty   = (ram_rd_ptr != Add_wr_ungray);
    assign inflight_cnt    = buf_cnt + {1'b0, ram_rd_pending};
    assign pop_fire        = (rx_fifo_rd_en || Rx_mac_rd) && (buf_cnt != 2'd0);
    assign issue_ram_rd    = ram_not_empty && ((inflight_cnt < 2'd2) || (pop_fire && inflight_cnt == 2'd2));
    assign total_words     = ram_words_avail + {{(PTR_WIDTH-2){1'b0}}, inflight_cnt};

    assign rx_fifo_dout         = buf_mem[buf_rd_idx];
    assign rx_fifo_empty        = (buf_cnt == 2'd0);
    assign rx_fifo_words        = total_words;
    assign rx_fifo_almost_empty = (total_words <= Rx_Lwmark_pl);

    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset) begin
            ram_rd_ptr     <= {PTR_WIDTH{1'b0}};
            Add_rd         <= {PTR_WIDTH{1'b0}};
            Add_rd_gray    <= {PTR_WIDTH{1'b0}};
            buf_wr_idx     <= 1'b0;
            buf_rd_idx     <= 1'b0;
            buf_cnt        <= 2'd0;
            ram_rd_pending <= 1'b0;
            buf_mem[0]     <= 36'd0;
            buf_mem[1]     <= 36'd0;
        end else begin
            // Issue read to BRAM (result arrives on Dout next cycle)
            if (issue_ram_rd)
                ram_rd_ptr <= ram_rd_ptr + {{(PTR_WIDTH-1){1'b0}}, 1'b1};
            ram_rd_pending <= issue_ram_rd;

            // Push arriving BRAM word into FWFT buffer
            if (ram_rd_pending) begin
                buf_mem[buf_wr_idx] <= Dout;
                buf_wr_idx          <= ~buf_wr_idx;
            end

            // Pop from FWFT buffer
            if (pop_fire) begin
                buf_rd_idx  <= ~buf_rd_idx;
                Add_rd      <= Add_rd + {{(PTR_WIDTH-1){1'b0}}, 1'b1};
                Add_rd_gray <= bin2gray(Add_rd + {{(PTR_WIDTH-1){1'b0}}, 1'b1});
            end

            // Update buffer occupancy
            case ({ram_rd_pending, pop_fire})
                2'b10:   buf_cnt <= buf_cnt + 2'd1;
                2'b01:   buf_cnt <= buf_cnt - 2'd1;
                default: buf_cnt <= buf_cnt;
            endcase
        end
    end

    // Sync packet-commit toggle pulse into Clk_SYS
    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset) begin
            pkt_add_sync1 <= 1'b0;
            pkt_add_sync2 <= 1'b0;
            pkt_add_sync3 <= 1'b0;
        end else begin
            pkt_add_sync1 <= pkt_add_toggle;
            pkt_add_sync2 <= pkt_add_sync1;
            pkt_add_sync3 <= pkt_add_sync2;
        end
    end

    assign pkt_add_edge = pkt_add_sync2 ^ pkt_add_sync3;

    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset) begin
            Packet_number_inFF <= 9'd0;
            Rx_Hwmark_pl       <= 13'd3584;
            Rx_Lwmark_pl       <= 13'd1024;
            Rx_mac_ra          <= 1'b0;
        end else begin
            Rx_Hwmark_pl <= Rx_Hwmark;
            Rx_Lwmark_pl <= Rx_Lwmark;

            case ({pkt_add_edge, (pop_fire && rx_fifo_dout[35])})
                2'b10:   Packet_number_inFF <= Packet_number_inFF + 9'd1;
                2'b01:   if (Packet_number_inFF != 9'd0)
                             Packet_number_inFF <= Packet_number_inFF - 9'd1;
                default: Packet_number_inFF <= Packet_number_inFF;
            endcase

            if (Packet_number_inFF == 9'd0 && total_words <= Rx_Lwmark_pl)
                Rx_mac_ra <= 1'b0;
            else if (Packet_number_inFF >= 9'd1 || total_words >= Rx_Hwmark_pl)
                Rx_mac_ra <= 1'b1;
        end
    end

    // Legacy registered read outputs (driven from same FWFT pop path)
    always @(posedge Clk_SYS or posedge Reset) begin
        if (Reset) begin
            Rx_mac_data   <= 32'd0;
            Rx_mac_BE     <= 2'b00;
            Rx_mac_eop    <= 1'b0;
            Rx_mac_sop    <= 1'b0;
            Rx_mac_pa     <= 1'b0;
            in_legacy_pkt <= 1'b0;
        end else if (pop_fire) begin
            Rx_mac_data <= rx_fifo_dout[31:0];
            Rx_mac_BE   <= rx_fifo_dout[33:32];
            Rx_mac_eop  <= rx_fifo_dout[35];
            Rx_mac_pa   <= 1'b1;
            Rx_mac_sop  <= !in_legacy_pkt;
            in_legacy_pkt <= !rx_fifo_dout[35];
        end else begin
            Rx_mac_pa  <= 1'b0;
            Rx_mac_sop <= 1'b0;
            Rx_mac_eop <= 1'b0;
        end
    end

    //==========================================================
    // Vendor-agnostic Dual-Clock BRAM Storage (4,096 x 36-bit)
    //==========================================================
    generic_dpram #(
        .DATA_WIDTH (36),
        .ADDR_WIDTH (DEPTH)
    ) u_rx_dpram (
        .clock_a   (Clk_MAC),
        .wren_a    (Wr_en && !Full),
        .address_a (Add_wr[DEPTH-1:0]),
        .data_a    (Din),
        .q_a       (unused_qa),
        .clock_b   (Clk_SYS),
        .wren_b    (1'b0),
        .address_b (ram_rd_ptr[DEPTH-1:0]),
        .data_b    (36'd0),
        .q_b       (Dout)
    );

endmodule
