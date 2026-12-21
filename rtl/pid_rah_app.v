//=============================================================================
// pid_rah_app.v  --  MPU-6050 -> tilt -> NUM_CH x PID -> 8-bit DAC values,
//                    configured and monitored by the CPU over Vicharak RAH.
//
// Connects to the rah-bit (v1.4.0) data_path_interface FIFOs of one app ID.
// All RAH packets are 48 bit = 6 bytes, byte 0 = bits [47:40] (big endian),
// which is the order the CPU passes to rah_write / gets from rah_read.
//
// CPU -> FPGA (one command per packet)
//   byte0 = command, byte1 = channel, bytes2..5 = signed 32-bit value
//     0x01 KP          gain, Q16.16 (65536 = 1.0)
//     0x02 KI          gain per sample, Q16.16
//     0x03 KD          gain per sample, Q16.16
//     0x04 SETPOINT    int16, same units as the feedback source
//     0x05 SOURCE      feedback source (see below)
//     0x06 OUT_MIN     int16, lower limit of u
//     0x07 OUT_MAX     int16, upper limit of u
//     0x08 I_LIMIT     0..65535, |integral| limit in output units
//     0x09 DAC_OFFSET  int16, dac = clamp(u + DAC_OFFSET, 0, 255)
//     0x0A ENABLE      0 = off (u = 0, dac = DAC_OFFSET), 1 = on
//     0x0B CLEAR_I     clear integrator and derivative history
//     0x10 STREAM      send every Nth frame to the CPU (0 = stop), channel ignored
//
// Feedback sources: 0 accel_x  1 accel_y  2 accel_z  3 gyro_x  4 gyro_y  5 gyro_z
//                   6 roll (0.01 deg)  7 pitch (0.01 deg)  8 temperature (raw)
//
// FPGA -> CPU, every STREAM-th sensor frame (125 Hz / N), 4 + NUM_CH packets:
//   P0  0xA5, frame_cnt, status, NUM_CH, temperature[15:0]
//         status: bit0 init_done, bit1 i2c error, bit2 frames were dropped
//                 (CPU not reading fast enough), bits[7:3] enable of ch0..ch4
//   P1  accel_x, accel_y, accel_z      (int16 each)
//   P2  gyro_x,  gyro_y,  gyro_z       (int16 each)
//   P3  roll, pitch, 0                 (int16, 0.01 deg)
//   Cn  0xC0|n, dac[7:0], u[15:0], error[15:0]       for n = 0 .. NUM_CH-1
//
// The 8-bit DAC values are also on output port `dac_out` (ch n in bits [8n+7:8n]).
//=============================================================================
`timescale 1ns / 1ps

module pid_rah_app #(
    parameter RAH_PACKET_WIDTH = 48,
    parameter NUM_CH           = 3,              // 1..8 PID channels
    parameter FRAC             = 16,             // gain fractional bits
    parameter signed [15:0] GYRO_K = 16'sd400    // see tilt_estimator.v
)(
    input                               clk,
    input                               rst,

    // CPU -> FPGA (APP_WR_FIFO)
    input  [RAH_PACKET_WIDTH-1:0]       rx_data,
    input                               rx_empty,
    output reg                          rx_rd_en = 1'b0,

    // FPGA -> CPU (APP_RD_FIFO)
    output reg [RAH_PACKET_WIDTH-1:0]   tx_data  = 0,
    output reg                          tx_wr_en = 1'b0,
    input                               tx_prog_full,

    // sensor (from F_1 / MPU6050_AGGREGATOR)
    input                               sensor_valid,   // 1-clock pulse per frame
    input  signed [15:0]                accel_x, accel_y, accel_z,
    input  signed [15:0]                temperature,
    input  signed [15:0]                gyro_x, gyro_y, gyro_z,
    input                               init_done,
    input                               i2c_error,

    output [8*NUM_CH-1:0]               dac_out
);

// ---------------------------------------------------------------------------
// default configuration (what the FPGA does before the CPU sends anything):
// ch0 holds roll at 0, ch1 holds pitch at 0, ch2 holds gyro_z at 0,
// Kp = 0.01 (1 deg error -> 1 DAC count), Ki = Kd = 0, u in -127..127,
// dac centred at 128, streaming every frame.
// ---------------------------------------------------------------------------
localparam signed [31:0] DEF_KP    = 32'sd655;
localparam signed [15:0] DEF_OMIN  = -16'sd127;
localparam signed [15:0] DEF_OMAX  =  16'sd127;
localparam        [15:0] DEF_ILIM  =  16'd100;
localparam signed [15:0] DEF_DOFS  =  16'sd128;

localparam [7:0] C_KP = 8'h01, C_KI = 8'h02, C_KD = 8'h03, C_SP = 8'h04,
                 C_SRC = 8'h05, C_OMIN = 8'h06, C_OMAX = 8'h07, C_ILIM = 8'h08,
                 C_DOFS = 8'h09, C_EN = 8'h0A, C_CLRI = 8'h0B, C_STREAM = 8'h10;

reg signed [31:0] kp   [0:NUM_CH-1];
reg signed [31:0] ki   [0:NUM_CH-1];
reg signed [31:0] kd   [0:NUM_CH-1];
reg signed [15:0] sp   [0:NUM_CH-1];
reg        [3:0]  src  [0:NUM_CH-1];
reg signed [15:0] omin [0:NUM_CH-1];
reg signed [15:0] omax [0:NUM_CH-1];
reg        [15:0] ilim [0:NUM_CH-1];
reg signed [15:0] dofs [0:NUM_CH-1];
reg [NUM_CH-1:0]  en      = {NUM_CH{1'b1}};
reg [NUM_CH-1:0]  clr_i   = {NUM_CH{1'b0}};
reg [7:0]         stream_div = 8'd1;

integer k;
initial for (k = 0; k < NUM_CH; k = k + 1) begin
    kp[k] = DEF_KP; ki[k] = 0; kd[k] = 0; sp[k] = 0;
    src[k] = (k == 0) ? 4'd6 : (k == 1) ? 4'd7 : (k == 2) ? 4'd5 : 4'd6;
    omin[k] = DEF_OMIN; omax[k] = DEF_OMAX; ilim[k] = DEF_ILIM; dofs[k] = DEF_DOFS;
end

// ---------------------------------------------------------------------------
// command receiver: pulse rd_en for one clock, wait, then sample (rah-bit
// read handshake; one extra wait clock for margin)
// ---------------------------------------------------------------------------
reg [1:0]  rx_st = 2'd0;
reg [RAH_PACKET_WIDTH-1:0] cmd_pkt = 0;
wire [7:0]         c_op  = cmd_pkt[47:40];
wire [7:0]         c_ch  = cmd_pkt[39:32];
wire signed [31:0] c_val = cmd_pkt[31:0];
reg                c_go  = 1'b0;

always @(posedge clk) begin
    rx_rd_en <= 1'b0;
    c_go     <= 1'b0;
    if (rst) rx_st <= 2'd0;
    else case (rx_st)
        2'd0: if (!rx_empty) begin rx_rd_en <= 1'b1; rx_st <= 2'd1; end
        2'd1: rx_st <= 2'd2;
        2'd2: rx_st <= 2'd3;
        default: begin cmd_pkt <= rx_data; c_go <= 1'b1; rx_st <= 2'd0; end
    endcase
end

always @(posedge clk) begin
    clr_i <= {NUM_CH{1'b0}};
    if (c_go) begin
        if (c_op == C_STREAM) stream_div <= c_val[7:0];
        else if (c_ch < NUM_CH) case (c_op)
            C_KP:   kp[c_ch]   <= c_val;
            C_KI:   ki[c_ch]   <= c_val;
            C_KD:   kd[c_ch]   <= c_val;
            C_SP:   sp[c_ch]   <= c_val[15:0];
            C_SRC:  src[c_ch]  <= c_val[3:0];
            C_OMIN: omin[c_ch] <= c_val[15:0];
            C_OMAX: omax[c_ch] <= c_val[15:0];
            C_ILIM: ilim[c_ch] <= c_val[15:0];
            C_DOFS: dofs[c_ch] <= c_val[15:0];
            C_EN:   en[c_ch]   <= (c_val != 0);
            C_CLRI: clr_i[c_ch] <= 1'b1;
            default: ;
        endcase
    end
end

// ---------------------------------------------------------------------------
// sensor snapshot -> tilt estimator -> PIDs
// (sensor registers and Data_received change in the same clock: sample one later)
// ---------------------------------------------------------------------------
reg sv_d = 1'b0;
reg signed [15:0] s_ax, s_ay, s_az, s_t, s_gx, s_gy, s_gz;
always @(posedge clk) begin
    sv_d <= sensor_valid & ~rst;
    if (sv_d) begin
        s_ax <= accel_x; s_ay <= accel_y; s_az <= accel_z; s_t <= temperature;
        s_gx <= gyro_x;  s_gy <= gyro_y;  s_gz <= gyro_z;
    end
end
reg snap_ok = 1'b0;
always @(posedge clk) snap_ok <= sv_d;

wire signed [15:0] roll, pitch;
wire               tilt_valid;

tilt_estimator #(.GYRO_K(GYRO_K)) u_tilt (
    .clk(clk), .rst(rst), .start(snap_ok),
    .ax(s_ax), .ay(s_ay), .az(s_az), .gx(s_gx), .gy(s_gy),
    .roll(roll), .pitch(pitch), .valid(tilt_valid)
);

function signed [15:0] pick(input [3:0] s);
    case (s)
        4'd0: pick = s_ax;  4'd1: pick = s_ay;  4'd2: pick = s_az;
        4'd3: pick = s_gx;  4'd4: pick = s_gy;  4'd5: pick = s_gz;
        4'd6: pick = roll;  4'd7: pick = pitch; 4'd8: pick = s_t;
        default: pick = 16'sd0;
    endcase
endfunction

wire [NUM_CH-1:0]   pid_done;
wire signed [15:0]  u_w   [0:NUM_CH-1];
wire signed [15:0]  err_w [0:NUM_CH-1];
wire [7:0]          dac_w [0:NUM_CH-1];

genvar g;
generate for (g = 0; g < NUM_CH; g = g + 1) begin : ch
    reg signed [15:0] fb = 16'sd0;
    always @(posedge clk) if (tilt_valid) fb <= pick(src[g]);
    reg go = 1'b0;
    always @(posedge clk) go <= tilt_valid;

    pid_core #(.FRAC(FRAC)) u_pid (
        .clk(clk), .rst(rst), .enable(en[g]), .clear_i(clr_i[g]), .sample(go),
        .setpoint(sp[g]), .feedback(fb),
        .kp(kp[g]), .ki(ki[g]), .kd(kd[g]),
        .out_min(omin[g]), .out_max(omax[g]), .i_limit(ilim[g]), .dac_offset(dofs[g]),
        .u(u_w[g]), .dac(dac_w[g]), .err_out(err_w[g]), .done(pid_done[g])
    );
    assign dac_out[8*g +: 8] = dac_w[g];
end endgenerate

// ---------------------------------------------------------------------------
// streamer
// ---------------------------------------------------------------------------
localparam NPKT = 4 + NUM_CH;
reg [7:0] frame_cnt = 8'd0;
reg [7:0] div_cnt   = 8'd0;
reg       dropped   = 1'b0;
reg       sending   = 1'b0;
reg [4:0] pkt_i     = 5'd0;

wire [NUM_CH+4:0] en_pad = {5'b00000, en};          // enables of ch0..ch4 for the status byte
wire [7:0] status = {en_pad[4:0], dropped, i2c_error, init_done};

function [47:0] chan_pkt(input integer n);
    chan_pkt = {4'hC, n[3:0], dac_w[n], u_w[n], err_w[n]};
endfunction

reg [47:0] next_pkt;
integer j;
always @(*) begin
    next_pkt = 48'd0;
    case (pkt_i)
        5'd0: next_pkt = {8'hA5, frame_cnt, status, NUM_CH[7:0], s_t};
        5'd1: next_pkt = {s_ax, s_ay, s_az};
        5'd2: next_pkt = {s_gx, s_gy, s_gz};
        5'd3: next_pkt = {roll, pitch, 16'h0000};
        default:
            for (j = 0; j < NUM_CH; j = j + 1)
                if (pkt_i == j + 4) next_pkt = chan_pkt(j);
    endcase
end

always @(posedge clk) begin
    tx_wr_en <= 1'b0;
    if (rst) begin
        sending <= 1'b0; frame_cnt <= 8'd0; div_cnt <= 8'd0; dropped <= 1'b0;
    end else if (!sending) begin
        if (pid_done[0]) begin                       // all channels finish together
            frame_cnt <= frame_cnt + 8'd1;
            if (stream_div != 0) begin
                if (div_cnt + 8'd1 >= stream_div) begin
                    div_cnt <= 8'd0;
                    if (tx_prog_full) dropped <= 1'b1;
                    else begin sending <= 1'b1; pkt_i <= 5'd0; end
                end else div_cnt <= div_cnt + 8'd1;
            end
        end
    end else begin
        tx_data  <= next_pkt;
        tx_wr_en <= 1'b1;
        if (pkt_i == 5'd0) dropped <= 1'b0;          // reported in this header
        if (pkt_i == NPKT - 1) sending <= 1'b0;
        pkt_i <= pkt_i + 5'd1;
    end
end

endmodule
