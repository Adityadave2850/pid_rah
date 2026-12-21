//-----------------------------------------------------------------------------
// Module : MPU6050_AGGREGATOR  (mpu_dave.v)   -- rev 2
//
// Drives the (unmodified) Vicharak i2c_master to
//   1) configure an MPU-6050 with 5 register writes, then
//   2) burst-read 14 bytes (ACCEL/TEMP/GYRO) from 0x3B forever.
//
// How the i2c_master behaves (verified by RTL trace + simulation):
//   * i_enable only has to be seen by one divider tick while the master is in
//     S_IDLE, but it is ignored if the master is not idle.  -> issue a command
//     only when o_busy==0 and hold i_enable until o_busy rises.
//   * WRITE (i_reg_read=0, i_rw=0): sends  S DEV(W) i_mosi_data  [i_mosi_data
//     re-sampled in every S_CHECK_ACK]  ...  P.   The number of bytes after the
//     address is i_num_byte.  Byte0 = i_mosi_data at issue time, byte1 =
//     i_mosi_data at the next ACK slot -> swap i_mosi_data as soon as o_busy
//     rises.  A 'register write' therefore needs i_num_byte = 2 (reg, data).
//   * READ (i_reg_read=1, i_rw=1): S DEV(W) i_reg_addr Sr DEV(R) n bytes P.
//     o_data_valid_out pulses 16 times: twice for the address ACKs (o_miso_data
//     = device address) and then once per data byte.  The two address pulses
//     are discarded here.
//   * o_report_ack_failure is cleared in the same tick as o_busy falls, so it
//     is latched here while busy.
//   * i_reg_read / i_i2c_detect are used live by the master, so they must be
//     stable for the whole transaction (they are).
//   * The master's byte_counter has no reset; a transaction aborted after the
//     first byte of a write can leave it at 1.  After an ERROR (not after a
//     normal power-up) the init sequence restarts with one extra, harmless
//     PWR_MGMT_1 write that absorbs/heals that state.
//-----------------------------------------------------------------------------

module MPU6050_AGGREGATOR #(
    parameter DATA_WIDTH         = 8,
    parameter ADDR_WIDTH         = 7,
    parameter I2C_DIVIDER        = 16'd124,     // 50 MHz -> 100 kHz SCL
    parameter STARTUP_CYCLES     = 5_000_000,   // 100 ms after reset (MPU-6050 start-up)
    parameter READ_PERIOD_CYCLES = 400_000,     // 8 ms  -> 125 Hz (= sensor sample rate)
    parameter STEP_GAP_CYCLES    = 5_000,       // 100 us between init writes
    parameter ERROR_GAP_CYCLES   = 50_000,      // 1 ms before retrying after an error
    parameter WATCHDOG_CYCLES    = 500_000      // 10 ms max for one transaction
)(
    input                       i_clk,
    input                       reset,

    // to i2c_master
    output reg                  i_enable,
    output reg                  i_rw,
    output reg [DATA_WIDTH-1:0] i_mosi_data,
    output reg [DATA_WIDTH-1:0] i_reg_addr,
    output reg [ADDR_WIDTH-1:0] i_device_addr,
    output reg [DATA_WIDTH-1:0] i_num_byte,
    output reg                  i_i2c_detect,
    output reg                  i_reg_read,
    output     [15:0]           i_divider,
    output reg                  o_master_reset,   // pulses i2c_master reset (watchdog / error)

    // from i2c_master
    input                       o_data_valid_out,
    input      [DATA_WIDTH-1:0] o_miso_data,
    input                       o_busy,
    input                       o_report_ack_success,
    input                       o_report_ack_failure,

    output reg signed [15:0]    accel_x,
    output reg signed [15:0]    accel_y,
    output reg signed [15:0]    accel_z,
    output reg signed [15:0]    temperature,
    output reg signed [15:0]    gyro_x,
    output reg signed [15:0]    gyro_y,
    output reg signed [15:0]    gyro_z,

    output reg                  Data_received,   // 1-clock pulse per good frame
    output reg                  init_done,
    output reg                  error            // level: set on failure, cleared by next good transaction
);

assign i_divider = I2C_DIVIDER;

localparam [6:0] MPU_ADDR         = 7'h68;   // AD0 = GND (use 7'h69 if AD0 = VCC)
localparam [7:0] REG_PWR_MGMT_1   = 8'h6B;
localparam [7:0] REG_SMPLRT_DIV   = 8'h19;
localparam [7:0] REG_CONFIG       = 8'h1A;
localparam [7:0] REG_GYRO_CONFIG  = 8'h1B;
localparam [7:0] REG_ACCEL_CONFIG = 8'h1C;
localparam [7:0] REG_ACCEL_XOUT_H = 8'h3B;
localparam [7:0] NUM_READ_BYTES   = 8'd14;

// {register, value}
function [15:0] init_entry(input [2:0] n);
    case (n)
        3'd0:    init_entry = {REG_PWR_MGMT_1,   8'h00}; // wake up, internal 8 MHz osc
        3'd1:    init_entry = {REG_SMPLRT_DIV,   8'h07}; // 1 kHz/(1+7) = 125 Hz
        3'd2:    init_entry = {REG_CONFIG,       8'h03}; // DLPF 44 Hz
        3'd3:    init_entry = {REG_GYRO_CONFIG,  8'h00}; // +-250 dps
        default: init_entry = {REG_ACCEL_CONFIG, 8'h00}; // +-2 g
    endcase
endfunction

localparam [2:0] ST_POWERUP   = 3'd0,
                 ST_GAP       = 3'd1,
                 ST_ISSUE     = 3'd2,
                 ST_WAIT_BUSY = 3'd3,
                 ST_WAIT_DONE = 3'd4,
                 ST_EVAL      = 3'd5,
                 ST_ERR       = 3'd6,
                 ST_RST       = 3'd7;

reg [2:0]  state;
reg        phase;          // 0 = init writes, 1 = burst read
reg [2:0]  init_step;
reg        heal;           // repeat current init step once (after an error)
reg [23:0] timer;
reg [23:0] gap_target;
reg [4:0]  pulse_cnt;      // o_data_valid_out pulses seen in this read
reg        fail_seen, ok_seen;
reg [3:0]  rst_cnt;
reg [7:0]  mem [0:13];

wire [15:0] entry = init_entry(init_step);

always @(posedge i_clk) begin
    if (reset) begin
        state          <= ST_POWERUP;
        phase          <= 1'b0;
        init_step      <= 3'd0;
        heal           <= 1'b0;      // normal start: exactly 5 init writes (heal only after an error)
        timer          <= 24'd0;
        gap_target     <= 24'd0;
        pulse_cnt      <= 5'd0;
        fail_seen      <= 1'b0;
        ok_seen        <= 1'b0;
        rst_cnt        <= 4'd0;
        o_master_reset <= 1'b0;
        i_enable       <= 1'b0;
        i_rw           <= 1'b0;
        i_mosi_data    <= 8'h00;
        i_reg_addr     <= 8'h00;
        i_device_addr  <= MPU_ADDR;
        i_num_byte     <= 8'd2;
        i_i2c_detect   <= 1'b0;
        i_reg_read     <= 1'b0;
        Data_received  <= 1'b0;
        init_done      <= 1'b0;
        error          <= 1'b0;
        accel_x <= 16'sd0; accel_y <= 16'sd0; accel_z <= 16'sd0;
        temperature <= 16'sd0;
        gyro_x  <= 16'sd0; gyro_y  <= 16'sd0; gyro_z  <= 16'sd0;
    end else begin
        Data_received <= 1'b0;
        if (timer != 24'hFFFFFF) timer <= timer + 24'd1;

        case (state)
            //-------------------------------------------------------------
            ST_POWERUP: if (timer >= STARTUP_CYCLES) state <= ST_ISSUE;

            ST_GAP:     if (timer >= gap_target)     state <= ST_ISSUE;

            //-------------------------------------------------------------
            // Master must be idle (o_busy==0) before a command is issued.
            ST_ISSUE: if (!o_busy) begin
                i_device_addr <= MPU_ADDR;
                i_i2c_detect  <= 1'b0;
                if (!phase) begin
                    i_reg_read  <= 1'b0;
                    i_rw        <= 1'b0;
                    i_num_byte  <= 8'd2;              // register address + 1 data byte
                    i_reg_addr  <= entry[15:8];
                    i_mosi_data <= entry[15:8];       // byte 0 : register address
                end else begin
                    i_reg_read  <= 1'b1;
                    i_rw        <= 1'b1;
                    i_num_byte  <= NUM_READ_BYTES;
                    i_reg_addr  <= REG_ACCEL_XOUT_H;
                    i_mosi_data <= 8'h00;
                end
                i_enable  <= 1'b1;                    // held until o_busy rises
                pulse_cnt <= 5'd0;
                fail_seen <= 1'b0;
                ok_seen   <= 1'b0;
                timer     <= 24'd0;
                state     <= ST_WAIT_BUSY;
            end

            //-------------------------------------------------------------
            // Master left IDLE (o_busy=1): inputs are latched.  For a write,
            // switch i_mosi_data to the data byte (sampled at the 1st ACK slot,
            // >= 1 ms later).
            ST_WAIT_BUSY: begin
                if (o_busy) begin
                    i_enable <= 1'b0;
                    if (!phase) i_mosi_data <= entry[7:0];   // byte 1 : data
                    state <= ST_WAIT_DONE;
                end else if (timer >= WATCHDOG_CYCLES) state <= ST_ERR;
            end

            //-------------------------------------------------------------
            ST_WAIT_DONE: begin
                if (o_report_ack_failure) fail_seen <= 1'b1;
                if (o_report_ack_success) ok_seen   <= 1'b1;

                if (phase && o_data_valid_out) begin
                    // pulses 0,1 = address ACK reports, 2..15 = the 14 data bytes
                    if (pulse_cnt >= 5'd2 && pulse_cnt < 5'd16)
                        mem[pulse_cnt[3:0] - 4'd2] <= o_miso_data;
                    if (pulse_cnt != 5'd31) pulse_cnt <= pulse_cnt + 5'd1;
                end

                if (!o_busy)                       state <= ST_EVAL;   // STOP finished
                else if (timer >= WATCHDOG_CYCLES) state <= ST_ERR;
            end

            //-------------------------------------------------------------
            ST_EVAL: begin
                if (fail_seen || !ok_seen || (phase && pulse_cnt != 5'd16)) begin
                    state <= ST_ERR;
                end else begin
                    error <= 1'b0;
                    if (!phase) begin
                        if (heal)                  heal      <= 1'b0;       // repeat this step once
                        else if (init_step == 3'd4) begin
                            phase     <= 1'b1;
                            init_done <= 1'b1;
                        end else                   init_step <= init_step + 3'd1;
                        timer      <= 24'd0;
                        gap_target <= STEP_GAP_CYCLES;
                    end else begin
                        accel_x     <= {mem[0],  mem[1]};
                        accel_y     <= {mem[2],  mem[3]};
                        accel_z     <= {mem[4],  mem[5]};
                        temperature <= {mem[6],  mem[7]};
                        gyro_x      <= {mem[8],  mem[9]};
                        gyro_y      <= {mem[10], mem[11]};
                        gyro_z      <= {mem[12], mem[13]};
                        Data_received <= 1'b1;
                        gap_target  <= READ_PERIOD_CYCLES;   // timer runs from issue -> fixed frame rate
                    end
                    state <= ST_GAP;
                end
            end

            //-------------------------------------------------------------
            // Error / watchdog: reset the master, restart the init sequence.
            ST_ERR: begin
                error          <= 1'b1;
                init_done      <= 1'b0;
                phase          <= 1'b0;
                init_step      <= 3'd0;
                heal           <= 1'b1;
                i_enable       <= 1'b0;
                o_master_reset <= 1'b1;
                rst_cnt        <= 4'd8;
                state          <= ST_RST;
            end

            ST_RST: begin
                if (rst_cnt == 4'd0) begin
                    o_master_reset <= 1'b0;
                    timer          <= 24'd0;
                    gap_target     <= ERROR_GAP_CYCLES;
                    state          <= ST_GAP;
                end else rst_cnt <= rst_cnt - 4'd1;
            end

            default: state <= ST_ERR;
        endcase
    end
end

endmodule