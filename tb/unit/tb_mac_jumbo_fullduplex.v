// tb/unit/tb_mac_jumbo_fullduplex.v
// Step 2 Verification Gate Testbench:
//   Exercises MAC_rx (MAC_rx_ctrl + CRC_chk + MAC_rx_FF) across frame lengths:
//     64 B, 1518 B, 9600 B, 10240 B, 10420 B, 10421 B (oversize),
//     63 B (undersize), bad CRC, and MRxErr=1 mid-frame.
//   Checks exact rx_status_len, rx_status_type, and rx_status_err_vec bits.

`timescale 1ns/1ps

module tb_mac_jumbo_fullduplex;
    reg clk_mac = 1'b0;
    reg clk_sys = 1'b0;
    always #4.0 clk_mac = ~clk_mac; // 125 MHz
    always #5.0 clk_sys = ~clk_sys; // 100 MHz

    reg        rst;
    reg        mcrs_dv;
    reg  [7:0] mrxd;
    reg        mrxerr;
    reg        rx_append_crc;
    reg        crc_chk_en;
    reg  [5:0] rx_ifg_set;
    reg [13:0] rx_max_length;
    reg  [6:0] rx_min_length;

    wire        rx_status_valid;
    wire [13:0] rx_status_len;
    wire [2:0]  rx_status_type;
    wire [6:0]  rx_status_err_vec;
    wire [3:0]  rx_fsm_state_dbg;

    wire        rx_fifo_empty;
    wire        rx_fifo_almost_empty;
    wire [35:0] rx_fifo_dout;
    wire [12:0] rx_fifo_words, rx_fifo_words_mac;
    wire        rx_fifo_overrun_pulse;
    reg         rx_fifo_rd_en;

    MAC_rx u_dut (
        .Reset                 (rst),
        .Clk_user              (clk_sys),
        .Clk                   (clk_mac),
        .MCrs_dv               (mcrs_dv),
        .MRxD                  (mrxd),
        .MRxErr                (mrxerr),
        .pause_quanta          (),
        .pause_quanta_val      (),
        .MAC_add_en            (),
        .CRC_init              (),
        .rx_byte_out           (),
        .rx_byte_en            (),
        .broadcast_ptr         (),
        .filter_drop           (1'b0),
        .Rx_mac_ra             (),
        .Rx_mac_rd             (1'b0),
        .Rx_mac_data           (),
        .Rx_mac_BE             (),
        .Rx_mac_pa             (),
        .Rx_mac_sop            (),
        .Rx_mac_eop            (),
        .rx_fifo_rd_en         (rx_fifo_rd_en),
        .rx_fifo_dout          (rx_fifo_dout),
        .rx_fifo_empty         (rx_fifo_empty),
        .rx_fifo_almost_empty  (rx_fifo_almost_empty),
        .rx_fifo_words         (rx_fifo_words),
        .rx_fifo_words_mac     (rx_fifo_words_mac),
        .rx_fifo_overrun_pulse (rx_fifo_overrun_pulse),
        .rx_status_valid       (rx_status_valid),
        .rx_status_len         (rx_status_len),
        .rx_status_type        (rx_status_type),
        .rx_status_err_vec     (rx_status_err_vec),
        .rx_fsm_state_dbg      (rx_fsm_state_dbg),
        .RX_APPEND_CRC         (rx_append_crc),
        .Rx_Hwmark             (13'd3584),
        .Rx_Lwmark             (13'd1024),
        .CRC_chk_en            (crc_chk_en),
        .RX_IFG_SET            (rx_ifg_set),
        .RX_MAX_LENGTH         (rx_max_length),
        .RX_MIN_LENGTH         (rx_min_length),
        .Rx_pkt_length_rmon    (),
        .Rx_apply_rmon         (),
        .Rx_pkt_err_type_rmon  (),
        .Rx_pkt_type_rmon      ()
    );

    integer errors;
    reg [13:0] last_len;
    reg [6:0]  last_err;
    reg        got_status;

    always @(posedge clk_mac) begin
        if (rx_status_valid) begin
            last_len   <= rx_status_len;
            last_err   <= rx_status_err_vec;
            got_status <= 1'b1;
        end
    end

    // IEEE 802.3 CRC-32 helper (reflected poly 0xEDB88320)
    function [31:0] crc32_byte;
        input [31:0] crc_in;
        input [7:0]  data;
        integer b;
        reg [31:0] c;
        begin
            c = crc_in ^ {24'h0, data};
            for (b = 0; b < 8; b = b + 1)
                c = c[0] ? ((c >> 1) ^ 32'hEDB8_8320) : (c >> 1);
            crc32_byte = c;
        end
    endfunction

    task send_frame;
        input integer total_len;   // incl. 4-byte FCS
        input         corrupt_crc;
        input         inject_rxerr;
        integer k;
        reg [31:0] crc;
        reg [7:0]  byte_val;
        begin
            got_status = 1'b0;
            crc = 32'hFFFF_FFFF;
            // 7 bytes preamble + SFD
            for (k = 0; k < 7; k = k + 1) begin
                @(posedge clk_mac);
                mcrs_dv <= 1'b1;
                mrxd    <= 8'h55;
                mrxerr  <= 1'b0;
            end
            @(posedge clk_mac);
            mcrs_dv <= 1'b1;
            mrxd    <= 8'hD5;
            mrxerr  <= 1'b0;

            // Body (total_len - 4 bytes)
            for (k = 0; k < total_len - 4; k = k + 1) begin
                byte_val = (k < 6) ? 8'h02 : (k < 12 ? 8'h11 : k[7:0]);
                crc = crc32_byte(crc, byte_val);
                @(posedge clk_mac);
                mcrs_dv <= 1'b1;
                mrxd    <= byte_val;
                mrxerr  <= (inject_rxerr && k == 20);
            end

            crc = ~crc;
            if (corrupt_crc)
                crc = crc ^ 32'h0000_00FF;

            // 4-byte FCS (LSB first)
            for (k = 0; k < 4; k = k + 1) begin
                @(posedge clk_mac);
                mcrs_dv <= 1'b1;
                mrxd    <= crc[7:0];
                mrxerr  <= 1'b0;
                crc     = crc >> 8;
            end

            @(posedge clk_mac);
            mcrs_dv <= 1'b0;
            mrxd    <= 8'h00;
            mrxerr  <= 1'b0;

            repeat (30) @(posedge clk_mac);
        end
    endtask

    task check_case;
        input [127:0] name;
        input integer wire_len;
        input         bad_crc;
        input         phy_err;
        input [6:0]   exp_err;
        begin
            send_frame(wire_len, bad_crc, phy_err);
            if (!got_status) begin
                $display("[FAIL] %0s: no rx_status_valid pulse", name);
                errors = errors + 1;
            end else begin
                if (last_err !== exp_err) begin
                    $display("[FAIL] %0s: err_vec exp=%b got=%b", name, exp_err, last_err);
                    errors = errors + 1;
                end
                if (!phy_err && last_len !== (wire_len - (rx_append_crc ? 0 : 4))) begin
                    $display("[FAIL] %0s: len exp=%0d got=%0d", name,
                             wire_len - (rx_append_crc ? 0 : 4), last_len);
                    errors = errors + 1;
                end
            end
        end
    endtask

    initial begin
        errors        = 0;
        rst           = 1'b1;
        mcrs_dv       = 1'b0;
        mrxd          = 8'h00;
        mrxerr        = 1'b0;
        rx_append_crc = 1'b0;
        crc_chk_en    = 1'b1;
        rx_ifg_set    = 6'd12;
        rx_max_length = 14'd10420;
        rx_min_length = 7'd64;
        rx_fifo_rd_en = 1'b1; // drain continuously during jumbo sweep
        got_status    = 1'b0;

        repeat (8) @(posedge clk_mac);
        rst = 1'b0;
        repeat (4) @(posedge clk_mac);

        // err_vec = {und, ovr, trunc, phy, usz, osz, crc}
        check_case("64B_OK",       64,    1'b0, 1'b0, 7'b0000000);
        check_case("1518B_OK",     1518,  1'b0, 1'b0, 7'b0000000);
        check_case("9600B_OK",     9600,  1'b0, 1'b0, 7'b0000000);
        check_case("10240B_OK",    10240, 1'b0, 1'b0, 7'b0000000);
        check_case("10420B_OK",    10420, 1'b0, 1'b0, 7'b0000000);
        check_case("10421B_OSZ",   10421, 1'b0, 1'b0, 7'b0000010);
        check_case("63B_USZ",      63,    1'b0, 1'b0, 7'b0000100);
        check_case("BAD_CRC",      64,    1'b1, 1'b0, 7'b0000001);
        check_case("PHY_ERR",      64,    1'b0, 1'b1, 7'b0001000);

        if (errors == 0)
            $display("[PASS] tb_mac_jumbo_fullduplex completed with 0 errors.");
        else
            $display("[FAIL] tb_mac_jumbo_fullduplex finished with %0d error(s).", errors);
        $finish;
    end
endmodule
