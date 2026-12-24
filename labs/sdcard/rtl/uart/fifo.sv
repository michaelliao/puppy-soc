// FIFO

module fifo #(
    parameter  int DEPTH      = 16, // must be power of 2
    parameter  int DATA_WIDTH = 8
) (
    input  logic                   clk,
    input  logic                   rst_n,

    input  logic                   wr_en,
    input  logic [DATA_WIDTH-1:0]  din,

    input  logic                   rd_en,
    output logic [DATA_WIDTH-1:0]  dout,

    output logic                   full,
    output logic                   empty
);

    // check if DEPTH is a power of 2 at elaboration time; if not, report an error and stop compilation:
    generate
        if (DEPTH < 2 || (DEPTH & (DEPTH - 1)) != 0) begin : gen_depth_check
            $fatal(1, "ERR_PARAM: DEPTH (%0d) must be a power of 2 and >= 2", DEPTH);
        end
    endgenerate

    localparam int ADDR_WIDTH = $clog2(DEPTH);

    // memery size: 2^N
    logic [DATA_WIDTH-1:0] mem [DEPTH-1:0];

    logic [ADDR_WIDTH-1:0] wr_ptr;
    logic [ADDR_WIDTH-1:0] rd_ptr;

    logic [ADDR_WIDTH:0]    count;

    // --- flags ---
    assign empty = (count == 0);
    assign full  = (count == DEPTH);

    // --- count ---
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            count <= 0;
        end else begin
            case ({wr_en && !full, rd_en && !empty})
                2'b10: count <= count + 1'b1;
                2'b01: count <= count - 1'b1;
                // for both read and write simultaneously, count remains unchanged:
                default: count <= count;
            endcase
        end
    end

    // --- write ---
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr <= 0;
        end else if (wr_en && !full) begin
            mem[wr_ptr] <= din;
            // wr_ptr will be automatically wrapped around to 0 after reaching DEPTH-1, since it's ADDR_WIDTH bits wide
            wr_ptr <= wr_ptr + 1'b1;
        end
    end

    // --- read ---
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_ptr <= 0;
            dout   <= 0;
        end else if (rd_en && !empty) begin
            dout   <= mem[rd_ptr];
            rd_ptr <= rd_ptr + 1'b1;
        end
    end

endmodule
