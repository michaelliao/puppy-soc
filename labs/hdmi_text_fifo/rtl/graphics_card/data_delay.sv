// DELAY-cycle shift-register delay, used to align side-band signals with
// the RAM/ROM read latencies in the display pipeline.

module data_delay #(
    parameter int WIDTH = 1,
    parameter int DELAY = 1   // cycles of delay, >= 1
) (
    input  logic             clk,
    input  logic [WIDTH-1:0] in_data,
    output logic [WIDTH-1:0] out_data
);

    logic [WIDTH-1:0] stage [0:DELAY-1];

    always_ff @(posedge clk) begin
        stage[0] <= in_data;
        for (int i = 1; i < DELAY; i++) begin
            stage[i] <= stage[i-1];
        end
    end

    assign out_data = stage[DELAY-1];

endmodule
