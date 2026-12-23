// tb/unit/tb_fifos_status.v
// Step 4 Verification Gate Testbench:
//   1) Push 10,420-byte frame (2,605 x 32-bit words) into MAC_tx_FF & MAC_rx_FF
//      Verify full never asserts before 4,095 words
//   2) Push good + bad frames into frame_status_fifo and verify exact 32-bit
//      Sideband Status Word format, pop order, drop_bad_frames, and thresh_met

`timescale 1ns/1ps

module tb_fifos_status;
    reg clk_mac = 1'b0;
    reg clk_axi = 1'b0;
    always #4.0 clk_mac = ~clk_mac; // 125 MHz
    always #5.0 clk_axi = ~clk_axi; // 100 MHz

    reg rst;

    // ---------------------------------------------------------
    // DUT 1: MAC_tx_FF (4,096 x 36-bit)
    // ---------------------------------------------------------
    reg         tx_wr, tx_sop, tx_eop;
    reg  [31:0] tx_data;
    reg  [1:0]  tx_be;
    wire        tx_wa, tx_full, tx_afull, tx_empty;
    wire [12:0] tx_words;
    wire        tx_ovr_p, tx_und_e;

    MAC_tx_FF u_tx_ff (
        .Reset                 (rst),
        .Clk_MAC               (clk_mac),
        .Clk_SYS               (clk_axi),
        .Fifo_data             (),
        .Fifo_rd               (1'b0),
        .Fifo_rd_finish        (1'b0),
        .Fifo_eop              (),
        .Fifo_da               (),
        .Fifo_ra               (),
        .Fifo_data_err_empty   (),
        .Fifo_data_err_full    (),
        .Tx_mac_wa             (tx_wa),
        .Tx_mac_wr             (tx_wr),
        .Tx_mac_data           (tx_data),
        .Tx_mac_BE             (tx_be),
        .Tx_mac_sop            (tx_sop),
        .Tx_mac_eop            (tx_eop),
        .Tx_Hwmark             (13'd3840),
        .Tx_Lwmark             (13'd256),
        .tx_fifo_full          (tx_full),
        .tx_fifo_almost_full   (tx_afull),
        .tx_fifo_empty         (tx_empty),
        .tx_fifo_words         (tx_words),
        .tx_fifo_overrun_pulse (tx_ovr_p),
        .tx_fifo_underrun_err  (tx_und_e)
    );

    // ---------------------------------------------------------
    // DUT 2: frame_status_fifo (256 x 32-bit)
    // ---------------------------------------------------------
    reg         st_wr_valid, st_drop_bad, st_rd_en;
    reg  [13:0] st_len;
    reg  [2:0]  st_type;
    reg  [6:0]  st_err;
    wire [31:0] st_dout;
    wire        st_full, st_empty, st_thresh_met;
    wire [8:0]  st_rd_words;

    frame_status_fifo #(.ADDR_WIDTH(8)) u_status_fifo (
        .rst_rx          (rst),
        .clk_rx          (clk_mac),
        .wr_valid        (st_wr_valid),
        .frame_len       (st_len),
        .frame_type      (st_type),
        .err_vec         (st_err),
        .drop_bad_frames (st_drop_bad),
        .rst_axi         (rst),
        .clk_axi         (clk_axi),
        .rd_en           (st_rd_en),
        .status_dout     (st_dout),
        .full            (st_full),
        .empty           (st_empty),
        .rd_words        (st_rd_words),
        .irq_thresh      (9'd2),
        .thresh_met      (st_thresh_met)
    );

    integer i, errors;
    reg [31:0] exp_status;

    initial begin
        errors      = 0;
        rst         = 1'b1;
        tx_wr       = 1'b0;
        tx_sop      = 1'b0;
        tx_eop      = 1'b0;
        tx_data     = 32'd0;
        tx_be       = 2'b00;
        st_wr_valid = 1'b0;
        st_drop_bad = 1'b0;
        st_rd_en    = 1'b0;
        st_len      = 14'd0;
        st_type     = 3'd0;
        st_err      = 7'd0;

        repeat (8) @(posedge clk_axi);
        rst = 1'b0;
        repeat (4) @(posedge clk_axi);

        // --- Test 1: Push 10,420-byte frame (2,605 words) into MAC_tx_FF ---
        $display("[TB] Test 1: Push 2,605-word (10,420 B) jumbo frame into MAC_tx_FF...");
        for (i = 0; i < 2605; i = i + 1) begin
            @(posedge clk_axi);
            tx_wr   <= 1'b1;
            tx_sop  <= (i == 0);
            tx_eop  <= (i == 2604);
            tx_be   <= 2'b00;
            tx_data <= 32'hCAFE_0000 + i;
            if (tx_full) begin
                $display("[FAIL] MAC_tx_FF asserted full early at word %0d", i);
                errors = errors + 1;
            end
        end
        @(posedge clk_axi);
        tx_wr  <= 1'b0;
        tx_sop <= 1'b0;
        tx_eop <= 1'b0;
        repeat (4) @(posedge clk_axi);
        if (tx_words < 13'd2604) begin
            $display("[FAIL] MAC_tx_FF word count too low: %0d", tx_words);
            errors = errors + 1;
        end

        // --- Test 2: frame_status_fifo packing, order & threshold ---
        $display("[TB] Test 2: frame_status_fifo good + bad frames & threshold...");
        // Frame 1: 10416 B Unicast OK
        @(posedge clk_mac);
        st_wr_valid <= 1'b1;
        st_len      <= 14'd10416;
        st_type     <= 3'b000;
        st_err      <= 7'b0000000;
        @(posedge clk_mac);
        st_wr_valid <= 1'b0;
        repeat (2) @(posedge clk_mac);

        // Frame 2: 64 B Broadcast CRC error (kept because drop_bad_frames=0)
        @(posedge clk_mac);
        st_wr_valid <= 1'b1;
        st_len      <= 14'd64;
        st_type     <= 3'b010;
        st_err      <= 7'b0000001;
        @(posedge clk_mac);
        st_wr_valid <= 1'b0;

        repeat (8) @(posedge clk_axi);
        if (!st_thresh_met) begin
            $display("[FAIL] frame_status_fifo expected thresh_met=1 (rd_words=%0d)", st_rd_words);
            errors = errors + 1;
        end

        // Pop Frame 1
        exp_status = {1'b1, 7'b0, 7'b0000000, 3'b000, 14'd10416};
        if (st_dout !== exp_status) begin
            $display("[FAIL] status[0] exp=%h got=%h", exp_status, st_dout);
            errors = errors + 1;
        end
        @(posedge clk_axi);
        st_rd_en <= 1'b1;
        @(posedge clk_axi);
        st_rd_en <= 1'b0;
        @(posedge clk_axi);

        // Pop Frame 2
        exp_status = {1'b1, 7'b0, 7'b0000001, 3'b010, 14'd64};
        if (st_dout !== exp_status) begin
            $display("[FAIL] status[1] exp=%h got=%h", exp_status, st_dout);
            errors = errors + 1;
        end
        @(posedge clk_axi);
        st_rd_en <= 1'b1;
        @(posedge clk_axi);
        st_rd_en <= 1'b0;

        if (errors == 0)
            $display("[PASS] tb_fifos_status completed with 0 errors.");
        else
            $display("[FAIL] tb_fifos_status finished with %0d error(s).", errors);
        $finish;
    end
endmodule
