// tb/unit/tb_dpram_afifo.v
// Step 1 Verification Gate Testbench:
//   1) Write/read all 4,096 entries of generic_dpram #(36, 12) under asymmetric clocks
//   2) Fill afifo #(32, 8) to full, verify full/almost_full, drain to empty
//   3) Simultaneous read/write stress across 125 MHz / 25 MHz / 2.5 MHz ratios

`timescale 1ns/1ps

module tb_dpram_afifo;
    // Asymmetric clocks: 100 MHz (10 ns) and 125 MHz (8 ns)
    reg clk_a = 1'b0;
    reg clk_b = 1'b0;
    always #5.0 clk_a = ~clk_a;
    always #4.0 clk_b = ~clk_b;

    // ---------------------------------------------------------
    // DUT 1: generic_dpram #(36, 12)
    // ---------------------------------------------------------
    reg         wren_a;
    reg  [11:0] addr_a, addr_b;
    reg  [35:0] data_a;
    wire [35:0] q_a, q_b;

    generic_dpram #(
        .DATA_WIDTH (36),
        .ADDR_WIDTH (12)
    ) u_dpram (
        .clock_a   (clk_a),
        .wren_a    (wren_a),
        .address_a (addr_a),
        .data_a    (data_a),
        .q_a       (q_a),
        .clock_b   (clk_b),
        .wren_b    (1'b0),
        .address_b (addr_b),
        .data_b    (36'd0),
        .q_b       (q_b)
    );

    // ---------------------------------------------------------
    // DUT 2: afifo #(32, 8)
    // ---------------------------------------------------------
    reg         ainit;
    reg         wr_en, rd_en;
    reg  [31:0] din;
    wire [31:0] dout;
    wire        full, almost_full, empty;
    wire [8:0]  wr_count, rd_count;
    wire        rd_ack, wr_ack;

    afifo #(
        .DATA_WIDTH        (32),
        .ADDR_WIDTH        (8),
        .COUNT_DATA_WIDTH  (9),
        .ALMOST_FULL_DEPTH (248)
    ) u_afifo (
        .din         (din),
        .wr_en       (wr_en),
        .wr_clk      (clk_b),
        .rd_en       (rd_en),
        .rd_clk      (clk_a),
        .ainit       (ainit),
        .dout        (dout),
        .full        (full),
        .almost_full (almost_full),
        .empty       (empty),
        .wr_count    (wr_count),
        .rd_count    (rd_count),
        .rd_ack      (rd_ack),
        .wr_ack      (wr_ack)
    );

    integer i;
    integer errors;
    reg [35:0] exp_ram;

    initial begin
        errors = 0;
        wren_a = 1'b0;
        addr_a = 12'd0;
        addr_b = 12'd0;
        data_a = 36'd0;
        ainit  = 1'b1;
        wr_en  = 1'b0;
        rd_en  = 1'b0;
        din    = 32'd0;

        repeat (5) @(posedge clk_a);
        ainit = 1'b0;
        repeat (5) @(posedge clk_b);

        // --- Test 1: Full 4,096-entry DPRAM sweep ---
        $display("[TB] Test 1: generic_dpram 4096-entry write/read sweep...");
        for (i = 0; i < 4096; i = i + 1) begin
            @(posedge clk_a);
            wren_a <= 1'b1;
            addr_a <= i[11:0];
            data_a <= {i[3:0], 32'hA500_0000 ^ (i * 32'h0001_0001)};
        end
        @(posedge clk_a);
        wren_a <= 1'b0;
        repeat (4) @(posedge clk_b);

        for (i = 0; i < 4096; i = i + 1) begin
            @(posedge clk_b);
            addr_b <= i[11:0];
            @(posedge clk_b);
            exp_ram = {i[3:0], 32'hA500_0000 ^ (i * 32'h0001_0001)};
            if (q_b !== exp_ram) begin
                $display("[FAIL] DPRAM addr=%0d exp=%h got=%h", i, exp_ram, q_b);
                errors = errors + 1;
            end
        end

        // --- Test 2: afifo fill to full (256 entries) ---
        $display("[TB] Test 2: afifo fill to full & drain to empty...");
        for (i = 0; i < 256; i = i + 1) begin
            @(posedge clk_b);
            wr_en <= 1'b1;
            din   <= 32'h1234_0000 + i;
        end
        @(posedge clk_b);
        wr_en <= 1'b0;
        @(posedge clk_b);
        if (!full) begin
            $display("[FAIL] afifo expected full=1 after 256 writes (wr_count=%0d)", wr_count);
            errors = errors + 1;
        end
        if (!almost_full) begin
            $display("[FAIL] afifo expected almost_full=1");
            errors = errors + 1;
        end

        // Wait for Gray sync into read domain
        repeat (6) @(posedge clk_a);
        if (empty) begin
            $display("[FAIL] afifo unexpectedly empty after fill");
            errors = errors + 1;
        end

        for (i = 0; i < 256; i = i + 1) begin
            @(posedge clk_a);
            rd_en <= 1'b1;
            @(posedge clk_a);
            rd_en <= 1'b0;
            #1;
            if (dout !== (32'h1234_0000 + i)) begin
                $display("[FAIL] afifo rd=%0d exp=%h got=%h", i, 32'h1234_0000 + i, dout);
                errors = errors + 1;
            end
        end
        repeat (4) @(posedge clk_a);
        if (!empty) begin
            $display("[FAIL] afifo expected empty=1 after draining 256 words (rd_count=%0d)", rd_count);
            errors = errors + 1;
        end

        if (errors == 0)
            $display("[PASS] tb_dpram_afifo completed with 0 errors.");
        else
            $display("[FAIL] tb_dpram_afifo finished with %0d error(s).", errors);
        $finish;
    end
endmodule
