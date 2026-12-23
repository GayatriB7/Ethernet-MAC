// rtl/fifo/afifo.v
// Asynchronous Dual-Clock FIFO using (ADDR_WIDTH+1)-bit Gray-code pointers
// Modified from OpenCores ethernet_tri_mode/rtl/verilog/afifo.v (Step 1):
//   1) Upgraded 1-FF Gray synchronizers to 2-FF (* ASYNC_REG = "TRUE" *)
//   2) Fixed blocking `=` inside posedge always blocks -> combinational always @(*)
//   3) Upgraded pointers from ADDR_WIDTH to ADDR_WIDTH+1 bits so all 2^ADDR_WIDTH
//      entries are usable and full vs. empty are unambiguously distinguished
//   4) Registered Gray pointers from next binary value (glitch-free CDC)
//   5) Gated RAM write enable with (wr_en && !full) to prevent overflow corruption
//   6) Instantiates vendor-agnostic generic_dpram (replaces legacy duram)

module afifo #(
    parameter DATA_WIDTH        = 32,
    parameter ADDR_WIDTH        = 8,
    parameter COUNT_DATA_WIDTH  = ADDR_WIDTH + 1,
    parameter ALMOST_FULL_DEPTH = (1 << ADDR_WIDTH) - 8
)(
    input  wire [DATA_WIDTH-1:0]       din,
    input  wire                        wr_en,
    input  wire                        wr_clk,
    input  wire                        rd_en,
    input  wire                        rd_clk,
    input  wire                        ainit,       // active-high async reset
    output wire [DATA_WIDTH-1:0]       dout,
    output reg                         full,
    output reg                         almost_full,
    output reg                         empty,
    output wire [COUNT_DATA_WIDTH-1:0] wr_count,
    output wire [COUNT_DATA_WIDTH-1:0] rd_count,
    output reg                         rd_ack,
    output reg                         wr_ack
);
    localparam PTR_WIDTH = ADDR_WIDTH + 1;
    localparam [PTR_WIDTH-1:0] ALMOST_FULL_VAL = ALMOST_FULL_DEPTH;

    //----------------------------------------------------------
    // Binary <-> Gray conversion functions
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
    // Local signals
    //----------------------------------------------------------
    reg  [PTR_WIDTH-1:0] add_wr;
    wire [PTR_WIDTH-1:0] add_wr_next;
    reg  [PTR_WIDTH-1:0] add_wr_gray;
    wire [PTR_WIDTH-1:0] add_wr_gray_next;

    (* ASYNC_REG = "TRUE" *) reg [PTR_WIDTH-1:0] add_rd_gray_dl1;
    (* ASYNC_REG = "TRUE" *) reg [PTR_WIDTH-1:0] add_rd_gray_dl2;
    reg  [PTR_WIDTH-1:0] add_rd_ungray;

    reg  [PTR_WIDTH-1:0] add_rd;
    wire [PTR_WIDTH-1:0] add_rd_next;
    reg  [PTR_WIDTH-1:0] add_rd_gray;
    wire [PTR_WIDTH-1:0] add_rd_gray_next;

    (* ASYNC_REG = "TRUE" *) reg [PTR_WIDTH-1:0] add_wr_gray_dl1;
    (* ASYNC_REG = "TRUE" *) reg [PTR_WIDTH-1:0] add_wr_gray_dl2;
    reg  [PTR_WIDTH-1:0] add_wr_ungray;

    wire                 wr_fire;
    wire                 rd_fire;
    wire [PTR_WIDTH-1:0] ff_used_wr;
    wire [PTR_WIDTH-1:0] ff_used_rd;
    wire                 full_next;
    wire                 empty_next;
    wire [DATA_WIDTH-1:0] unused_qa;

    //----------------------------------------------------------
    // Write clock domain
    //----------------------------------------------------------
    assign wr_fire          = wr_en && !full;
    assign add_wr_next      = add_wr + {{(PTR_WIDTH-1){1'b0}}, wr_fire};
    assign add_wr_gray_next = bin2gray(add_wr_next);

    // 2-FF synchronize read Gray pointer into write domain
    always @(posedge wr_clk or posedge ainit) begin
        if (ainit) begin
            add_rd_gray_dl1 <= {PTR_WIDTH{1'b0}};
            add_rd_gray_dl2 <= {PTR_WIDTH{1'b0}};
        end else begin
            add_rd_gray_dl1 <= add_rd_gray;
            add_rd_gray_dl2 <= add_rd_gray_dl1;
        end
    end

    // Combinational Gray-to-binary decode (no blocking '=' in posedge block)
    always @(*) begin
        add_rd_ungray = gray2bin(add_rd_gray_dl2);
    end

    // Standard Cummings full condition: top 2 bits inverted, remaining bits equal
    assign full_next = (add_wr_gray_next == {~add_rd_gray_dl2[PTR_WIDTH-1:PTR_WIDTH-2],
                                              add_rd_gray_dl2[PTR_WIDTH-3:0]});

    assign ff_used_wr = add_wr - add_rd_ungray;
    assign wr_count   = (COUNT_DATA_WIDTH >= PTR_WIDTH)
                        ? {{(COUNT_DATA_WIDTH-PTR_WIDTH){1'b0}}, ff_used_wr}
                        : ff_used_wr[PTR_WIDTH-1:PTR_WIDTH-COUNT_DATA_WIDTH];

    always @(posedge wr_clk or posedge ainit) begin
        if (ainit) begin
            add_wr      <= {PTR_WIDTH{1'b0}};
            add_wr_gray <= {PTR_WIDTH{1'b0}};
            full        <= 1'b0;
            almost_full <= 1'b0;
            wr_ack      <= 1'b0;
        end else begin
            add_wr      <= add_wr_next;
            add_wr_gray <= add_wr_gray_next;
            full        <= full_next;
            almost_full <= (add_wr_next - add_rd_ungray) >= ALMOST_FULL_VAL;
            wr_ack      <= wr_fire;
        end
    end

    //----------------------------------------------------------
    // Read clock domain
    //----------------------------------------------------------
    assign rd_fire          = rd_en && !empty;
    assign add_rd_next      = add_rd + {{(PTR_WIDTH-1){1'b0}}, rd_fire};
    assign add_rd_gray_next = bin2gray(add_rd_next);

    // 2-FF synchronize write Gray pointer into read domain
    always @(posedge rd_clk or posedge ainit) begin
        if (ainit) begin
            add_wr_gray_dl1 <= {PTR_WIDTH{1'b0}};
            add_wr_gray_dl2 <= {PTR_WIDTH{1'b0}};
        end else begin
            add_wr_gray_dl1 <= add_wr_gray;
            add_wr_gray_dl2 <= add_wr_gray_dl1;
        end
    end

    // Combinational Gray-to-binary decode (no blocking '=' in posedge block)
    always @(*) begin
        add_wr_ungray = gray2bin(add_wr_gray_dl2);
    end

    assign empty_next = (add_rd_gray_next == add_wr_gray_dl2);
    assign ff_used_rd = add_wr_ungray - add_rd;
    assign rd_count   = (COUNT_DATA_WIDTH >= PTR_WIDTH)
                        ? {{(COUNT_DATA_WIDTH-PTR_WIDTH){1'b0}}, ff_used_rd}
                        : ff_used_rd[PTR_WIDTH-1:PTR_WIDTH-COUNT_DATA_WIDTH];

    always @(posedge rd_clk or posedge ainit) begin
        if (ainit) begin
            add_rd      <= {PTR_WIDTH{1'b0}};
            add_rd_gray <= {PTR_WIDTH{1'b0}};
            empty       <= 1'b1;
            rd_ack      <= 1'b0;
        end else begin
            add_rd      <= add_rd_next;
            add_rd_gray <= add_rd_gray_next;
            empty       <= empty_next;
            rd_ack      <= rd_fire;
        end
    end

    //----------------------------------------------------------
    // Dual-clock BRAM storage
    //----------------------------------------------------------
    generic_dpram #(
        .DATA_WIDTH(DATA_WIDTH),
        .ADDR_WIDTH(ADDR_WIDTH)
    ) u_dpram (
        .clock_a   (wr_clk),
        .wren_a    (wr_fire),
        .address_a (add_wr[ADDR_WIDTH-1:0]),
        .data_a    (din),
        .q_a       (unused_qa),
        .clock_b   (rd_clk),
        .wren_b    (1'b0),
        .address_b (add_rd[ADDR_WIDTH-1:0]),
        .data_b    ({DATA_WIDTH{1'b0}}),
        .q_b       (dout)
    );

endmodule
