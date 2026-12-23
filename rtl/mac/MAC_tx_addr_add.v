// rtl/mac/MAC_tx_addr_add.v
// Simplified TX Source MAC Address inserter (Step 2)
// Modified from OpenCores ethernet_tri_mode/rtl/verilog/MAC_tx/MAC_tx_addr_add.v:
//   - Replaced legacy 8-entry duram + CPU PROM write sequence with direct
//     48-bit tx_mac_addr[47:0] bus from APB CSRs (TX_MAC_ADDR_HI/LO).
//   - Preserves the exact 1-cycle registered read latency expected by MAC_tx_ctrl.
//
// Byte order: tx_mac_addr[47:40] = byte 0 (first byte on wire, SA[0])
//             tx_mac_addr[7:0]   = byte 5 (last byte of SA, SA[5])

module MAC_tx_addr_add (
    input  wire        Reset,
    input  wire        Clk,
    input  wire        MAC_tx_addr_init,
    input  wire        MAC_tx_addr_rd,
    input  wire [47:0] tx_mac_addr,
    output reg  [7:0]  MAC_tx_addr_data
);
    reg [2:0] add_rd;
    reg [7:0] addr_byte_mux;

    always @(*) begin
        case (add_rd)
            3'd0:    addr_byte_mux = tx_mac_addr[47:40];
            3'd1:    addr_byte_mux = tx_mac_addr[39:32];
            3'd2:    addr_byte_mux = tx_mac_addr[31:24];
            3'd3:    addr_byte_mux = tx_mac_addr[23:16];
            3'd4:    addr_byte_mux = tx_mac_addr[15:8];
            3'd5:    addr_byte_mux = tx_mac_addr[7:0];
            default: addr_byte_mux = 8'h00;
        endcase
    end

    always @(posedge Clk or posedge Reset) begin
        if (Reset) begin
            add_rd           <= 3'd0;
            MAC_tx_addr_data <= 8'h00;
        end else begin
            if (MAC_tx_addr_init)
                add_rd <= 3'd0;
            else if (MAC_tx_addr_rd)
                add_rd <= add_rd + 3'd1;

            // Registered output matches legacy duram 1-cycle read latency
            MAC_tx_addr_data <= addr_byte_mux;
        end
    end

endmodule
