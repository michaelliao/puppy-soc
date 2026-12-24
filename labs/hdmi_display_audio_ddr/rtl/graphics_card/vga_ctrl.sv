/***********************************************************************************************

VGA Timings: http://microvga.com/vga-timing/640x480@60Hz

┌──────────────────┬───────────┬────────────────────────────────┬────────────────────────────────┐
│                  │           │             H Sync             │             V Sync             │
│ Display Mode     │ Clock/MHz ├───────┬───────┬────────┬───────┼───────┬───────┬────────┬───────┤
│                  │           │ Sync  │ Back  │ Active │ Front │ Sync  │ Back  │ Active │ Front │
│                  │           │ Pulse │ Porch │ Video  │ Porch │ Pulse │ Porch │ Video  │ Porch │
├──────────────────┼───────────┼───────┼───────┼────────┼───────┼───────┼───────┼────────┼───────┤
│ 640 x 480 @ 60   │ 25.175    │ 96    │ 48    │ 640    │ 16    │ 2     │ 33    │ 480    │ 10    │
├──────────────────┼───────────┼───────┼───────┼────────┼───────┼───────┼───────┼────────┼───────┤
│ 800 x 600 @ 60   │ 40.000    │ 128   │ 88    │ 800    │ 40    │ 4     │ 23    │ 600    │ 1     │
├──────────────────┼───────────┼───────┼───────┼────────┼───────┼───────┼───────┼────────┼───────┤
│ 1024 x 768 @ 60  │ 65.000    │ 136   │ 160   │ 1024   │ 24    │ 6     │ 29    │ 768    │ 3     │
├──────────────────┼───────────┼───────┼───────┼────────┼───────┼───────┼───────┼────────┼───────┤
│ 1280 x 720 @ 60  │ 74.250    │ 40    │ 220   │ 1280   │ 110   │ 5     │ 20    │ 720    │ 5     │
├──────────────────┼───────────┼───────┼───────┼────────┼───────┼───────┼───────┼────────┼───────┤
│ 1920 x 1080 @ 60 │ 148.50    │ 44    │ 148   │ 1920   │ 88    │ 5     │ 36    │ 1080   │ 4     │
└──────────────────┴───────────┴───────┴───────┴────────┴───────┴───────┴───────┴────────┴───────┘

hsync / vsync are active low (negative polarity), as 640x480 @ 60 requires.

PIX_REQ_OFFSET pulls pix_data_req (and pix_x/pix_y) ahead of pix_valid by N
pixel clocks so a downstream pipeline of N stages produces in_rgb in time for
the first active pixel.

Data prefetch (display_engine moves char data from DDR into a FIFO):

  data_reset   : 1 for the whole last line v_cnt == V_TOTAL - 1; display_engine
                 flushes the FIFO (and any unused tail of the previous
                 frame) and restarts the fetch, which runs in the soc_clk
                 domain.

Line cache:

  line_start   : 1 for one cycle at cnt_h == 0 of every active line, in the
                 horizontal blanking before the line's first pixel request.
  line_y       : the active line number (0 .. 479) while v_active.

***********************************************************************************************/

module vga_ctrl #(
    parameter  int PIX_REQ_OFFSET = 1,
    localparam int RGB_WIDTH      = 24  // RGB-888
) (
    input  logic                 clk,
    input  logic                 rst_n,
    input  logic [RGB_WIDTH-1:0] in_rgb,

    output logic [9:0]           cnt_h,     // 0 .. 799, timebase of hsync/vsync/pix_valid/out_rgb
    output logic [9:0]           cnt_v,     // 0 .. 524
    output logic                 hsync,
    output logic                 vsync,
    output logic                 pix_valid,
    output logic                 pix_data_req,
    output logic [9:0]           pix_x,
    output logic [9:0]           pix_y,
    output logic [RGB_WIDTH-1:0] out_rgb,
    output logic                 line_start,
    output logic [9:0]           line_y,
    output logic                 data_reset
);

    localparam logic [9:0] H_SYNC  = 10'd96;
    localparam logic [9:0] H_BACK  = 10'd48;
    localparam logic [9:0] H_SIZE  = 10'd640;
    localparam logic [9:0] H_FRONT = 10'd16;
    localparam logic [9:0] H_TOTAL = H_SYNC + H_BACK + H_SIZE + H_FRONT; // 800

    localparam logic [9:0] V_SYNC  = 10'd2;
    localparam logic [9:0] V_BACK  = 10'd33;
    localparam logic [9:0] V_SIZE  = 10'd480;
    localparam logic [9:0] V_FRONT = 10'd10;
    localparam logic [9:0] V_TOTAL = V_SYNC + V_BACK + V_SIZE + V_FRONT; // 525

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            cnt_h <= '0;
        else if (cnt_h == H_TOTAL - 1)
            cnt_h <= '0;
        else
            cnt_h <= cnt_h + 10'd1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            cnt_v <= '0;
        else if (cnt_h == H_TOTAL - 1) begin
            if (cnt_v == V_TOTAL - 1)
                cnt_v <= '0;
            else
                cnt_v <= cnt_v + 10'd1;
        end
    end

    logic v_active;

    assign v_active = (cnt_v >= (V_SYNC + V_BACK))
                   && (cnt_v <  (V_SYNC + V_BACK + V_SIZE));

    assign pix_valid = rst_n
                    && (cnt_h >= (H_SYNC + H_BACK))
                    && (cnt_h <  (H_SYNC + H_BACK + H_SIZE))
                    && v_active;

    assign pix_data_req = rst_n
                       && (cnt_h >= (H_SYNC + H_BACK - PIX_REQ_OFFSET))
                       && (cnt_h <  (H_SYNC + H_BACK + H_SIZE - PIX_REQ_OFFSET))
                       && v_active;

    assign pix_x = pix_data_req ? (cnt_h - (H_SYNC + H_BACK - PIX_REQ_OFFSET)) : 10'd0;
    assign pix_y = pix_data_req ? (cnt_v - (V_SYNC + V_BACK))                  : 10'd0;

    // 640x480 @ 60 (VESA DMT / CEA-861 format 1): both syncs are negative,
    // i.e. low during the sync pulse. Sinks may use the polarity to
    // identify the mode.
    assign hsync = !(cnt_h < H_SYNC);
    assign vsync = !(cnt_v < V_SYNC);

    assign out_rgb = pix_valid ? in_rgb : '0;

    assign line_start = rst_n && v_active && (cnt_h == 10'd0);
    assign line_y     = v_active ? (cnt_v - (V_SYNC + V_BACK)) : 10'd0;

    // ------------------------------------------------------------------
    // Data prefetch reset.
    // ------------------------------------------------------------------

    assign data_reset = rst_n && (cnt_v == V_TOTAL - 1);

endmodule
