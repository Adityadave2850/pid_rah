//=============================================================================
// Module : F_1  (mpu_top.v)   -- rev 2.1 (reset synchroniser, no SCL pulse during reset)
// Board  : Vaaman (Efinix Trion T120, 50 MHz)
// Wires i2c_master <-> MPU6050_AGGREGATOR and the open-drain I2C pads.
//
// Pad hookup (unchanged ports):   pad = scl_oe ? scl_out : Z
//   OPEN_DRAIN = 1 (default): the pad is only ever driven LOW; high = external
//        pull-up.  This is what I2C requires and removes the short-circuit
//        contention the raw master outputs cause (it drives SDA high while the
//        slave is already pulling it low for the ACK / R-bit).
//   OPEN_DRAIN = 0: raw master outputs (old behaviour).
// *** 3.3 V pull-ups (2.2k-4.7k) on SCL and SDA are REQUIRED either way. ***
//=============================================================================

module F_1#(
    parameter DATA_WIDTH         = 8,
    parameter ADDR_WIDTH         = 7,
    parameter I2C_DIVIDER        = 16'd124,     // 50 MHz -> 100 kHz SCL
    parameter OPEN_DRAIN         = 1,
    parameter SCL_RISE_DELAY     = 8,           // clocks (8 = 160 ns) SCL release is delayed -> SDA setup for master ACK
    parameter STARTUP_CYCLES     = 5_000_000,   // 100 ms
    parameter READ_PERIOD_CYCLES = 400_000      // 8 ms (125 Hz)
)(
    input        i_clk,
    input        reset,             // active HIGH

    input        scl_in,
    input        sda_in,
    output       scl_out,
    output       sda_out,
    output       scl_oe,
    output       sda_oe,

    output reg   led,               // active-LOW, blinks on Data_received

    output signed [15:0] accel_x,
    output signed [15:0] accel_y,
    output signed [15:0] accel_z,
    output signed [15:0] temperature,
    output signed [15:0] gyro_x,
    output signed [15:0] gyro_y,
    output signed [15:0] gyro_z,
    output               Data_received,
    output               init_done,
    output               error
);

// ─── power-on reset + external reset ─────────────────────────────────────────
// reset is an asynchronous board/button signal: synchronise it before it
// fans out to every flop (rev 2.1)
reg [1:0] reset_sync = 2'b11;
always @(posedge i_clk) reset_sync <= {reset_sync[0], reset};

reg [3:0] por_cnt = 4'd0;
always @(posedge i_clk)
    if (por_cnt != 4'hF) por_cnt <= por_cnt + 4'd1;
wire rst = reset_sync[1] | (por_cnt != 4'hF);

// ─── input synchronisers for the asynchronous pad inputs ─────────────────────
reg [1:0] scl_sync = 2'b11;
reg [1:0] sda_sync = 2'b11;
always @(posedge i_clk) begin
    scl_sync <= {scl_sync[0], scl_in};
    sda_sync <= {sda_sync[0], sda_in};
end
wire scl_in_s = scl_sync[1];
wire sda_in_s = sda_sync[1];

// ─── aggregator <-> master wires ─────────────────────────────────────────────
wire                  w_enable, w_rw, w_i2c_detect, w_reg_read, w_master_rst;
wire [DATA_WIDTH-1:0] w_mosi_data, w_reg_addr, w_num_byte;
wire [ADDR_WIDTH-1:0] w_device_addr;
wire [15:0]           w_divider;

wire                  o_en_ack_unused;
wire                  o_data_valid_out;
wire [DATA_WIDTH-1:0] o_miso_data;
wire                  o_busy;
wire                  o_report_ack_success;
wire                  o_report_ack_failure;

wire m_scl_out, m_sda_out, m_scl_oe, m_sda_oe;

i2c_master #(
    .DATA_WIDTH (DATA_WIDTH),
    .ADDR_WIDTH (ADDR_WIDTH)
) u_i2c_master (
    .i_clk               (i_clk),
    .reset               (rst | w_master_rst),

    .i_enable            (w_enable),
    .i_rw                (w_rw),
    .i_mosi_data         (w_mosi_data),
    .i_reg_addr          (w_reg_addr),
    .i_device_addr       (w_device_addr),
    .i_num_byte          (w_num_byte),
    .i_i2c_detect        (w_i2c_detect),
    .i_reg_read          (w_reg_read),
    .i_divider           (w_divider),

    .o_en_ack            (o_en_ack_unused),
    .o_data_valid_out    (o_data_valid_out),
    .o_miso_data         (o_miso_data),
    .o_busy              (o_busy),
    .o_report_ack_success(o_report_ack_success),
    .o_report_ack_failure(o_report_ack_failure),

    .scl_in              (scl_in_s),
    .sda_in              (sda_in_s),
    .scl_out             (m_scl_out),
    .sda_out             (m_sda_out),
    .scl_oe              (m_scl_oe),
    .sda_oe              (m_sda_oe)
);

MPU6050_AGGREGATOR #(
    .DATA_WIDTH          (DATA_WIDTH),
    .ADDR_WIDTH          (ADDR_WIDTH),
    .I2C_DIVIDER         (I2C_DIVIDER),
    .STARTUP_CYCLES      (STARTUP_CYCLES),
    .READ_PERIOD_CYCLES  (READ_PERIOD_CYCLES)
) u_aggregator (
    .i_clk               (i_clk),
    .reset               (rst),

    .i_enable            (w_enable),
    .i_rw                (w_rw),
    .i_mosi_data         (w_mosi_data),
    .i_reg_addr          (w_reg_addr),
    .i_device_addr       (w_device_addr),
    .i_num_byte          (w_num_byte),
    .i_i2c_detect        (w_i2c_detect),
    .i_reg_read          (w_reg_read),
    .i_divider           (w_divider),
    .o_master_reset      (w_master_rst),

    .o_data_valid_out    (o_data_valid_out),
    .o_miso_data         (o_miso_data),
    .o_busy              (o_busy),
    .o_report_ack_success(o_report_ack_success),
    .o_report_ack_failure(o_report_ack_failure),

    .accel_x             (accel_x),
    .accel_y             (accel_y),
    .accel_z             (accel_z),
    .temperature         (temperature),
    .gyro_x              (gyro_x),
    .gyro_y              (gyro_y),
    .gyro_z              (gyro_z),
    .Data_received       (Data_received),
    .init_done           (init_done),
    .error               (error)
);

// ─── pad drive ───────────────────────────────────────────────────────────────
// The i2c_master changes SDA and releases SCL in the SAME clock in S_SEND_ACK
// (0 ns data setup -> sensor may read the ACK as a NACK and send 0xFF for the
// rest of the burst).  SCL's rising edge is therefore delayed by SCL_RISE_DELAY
// clocks; the falling edge is not delayed.
wire scl_low_req = m_scl_oe & ~m_scl_out;
reg [3:0] scl_dly = 4'd0;
always @(posedge i_clk) begin
    if (rst)                 scl_dly <= 4'd0;                // keep SCL released during reset (rev 2.1)
    else if (scl_low_req)    scl_dly <= SCL_RISE_DELAY[3:0];
    else if (scl_dly != 0)   scl_dly <= scl_dly - 4'd1;
end
wire scl_low_pad = scl_low_req | (scl_dly != 0);

assign scl_out = (OPEN_DRAIN != 0) ? 1'b0 : m_scl_out;
assign sda_out = (OPEN_DRAIN != 0) ? 1'b0 : m_sda_out;
assign scl_oe  = (OPEN_DRAIN != 0) ? scl_low_pad : m_scl_oe;
assign sda_oe  = (OPEN_DRAIN != 0) ? (m_sda_oe & ~m_sda_out) : m_sda_oe;

// ─── LED stretcher (active-low) ──────────────────────────────────────────────
localparam [24:0] BLINK_RELOAD = 25'd33_554_431;   // ~670 ms
reg [24:0] blink_cnt = 25'd0;
always @(posedge i_clk) begin
    if (rst) begin
        blink_cnt <= 25'd0;
        led       <= 1'b1;
    end else begin
        if (Data_received)       blink_cnt <= BLINK_RELOAD;
        else if (blink_cnt != 0) blink_cnt <= blink_cnt - 25'd1;
        led <= (blink_cnt != 0) ? 1'b0 : 1'b1;
    end
end

endmodule