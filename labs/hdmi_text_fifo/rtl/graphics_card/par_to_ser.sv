// 10:1 LVDS serializer. Takes a 10-bit TMDS symbol and emits one bit per
// half-cycle of clk_5x via two DDR outputs (one for the `_p` lane, one for
// the inverted `_n` lane). One par_data load period equals five clk_5x
// cycles, matching the 5x:1x clock ratio used by HDMI/DVI.
//
// Self-timed: the internal mod-5 counter reloads the shift registers every
// five clk_5x cycles, so there is no load input and hdmi_ctrl only wires
// the four lanes. The counter is free-running (phase set by reset): a load
// may coincide with the clk_1x posedge that changes par_data, in which
// case the old word is captured (the word changes only after that edge,
// by clk-to-Q) and the stream runs one pixel late — deterministic, so the
// picture stays correct. hdmi_display_audio_ddr instead phases the load
// off the pixel clock (ser_load in its hdmi_ctrl).

module par_to_ser (
    input  logic       clk_5x,
    input  logic [9:0] par_data,
    output logic       ser_data_p,
    output logic       ser_data_n
);

    logic [4:0] data_rise;
    logic [4:0] data_fall;
    logic [4:0] data_rise_s = 5'd0;
    logic [4:0] data_fall_s = 5'd0;
    logic [2:0] cnt         = 3'd0;

    assign data_rise = {par_data[8], par_data[6], par_data[4], par_data[2], par_data[0]};
    assign data_fall = {par_data[9], par_data[7], par_data[5], par_data[3], par_data[1]};

    always_ff @(posedge clk_5x) begin
        cnt         <= cnt[2] ? 3'd0     : cnt + 3'd1;
        data_rise_s <= cnt[2] ? data_rise : {1'b0, data_rise_s[4:1]};
        data_fall_s <= cnt[2] ? data_fall : {1'b0, data_fall_s[4:1]};
    end

    ddio ddio_0 (
        .datain_first  (data_rise_s[0]),
        .datain_second (data_fall_s[0]),
        .clk           (clk_5x),
        .dataout       (ser_data_p)
    );

    ddio ddio_1 (
        .datain_first  (~data_rise_s[0]),
        .datain_second (~data_fall_s[0]),
        .clk           (clk_5x),
        .dataout       (ser_data_n)
    );

endmodule
