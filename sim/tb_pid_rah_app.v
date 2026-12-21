`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// System test: MPU-6050 model -> F_1 (I2C reader) -> pid_rah_app -> RAH FIFOs
// The two rah-bit app FIFOs are modelled (rah-bit's data_path_interface is
// encrypted): read data is valid one clock after rd_en, like the rah-bit docs say.
//-----------------------------------------------------------------------------
module tb;
reg clk = 0; always #10 clk = ~clk;          // axi_clk 50 MHz
reg rst = 1;
integer fails = 0;

// ---- I2C bus + sensor -------------------------------------------------------
wire scl_out, sda_out, scl_oe, sda_oe, led, slave_sda_low;
assign #(300.0, 0.0) scl = ~(scl_oe & ~scl_out);
assign #(300.0, 0.0) sda = ~((sda_oe & ~sda_out) | slave_sda_low);
wire scl, sda;
wire signed [15:0] ax, ay, az, tmp, gx, gy, gz;
wire drx, init_done, i2c_err;

F_1 #(.STARTUP_CYCLES(2_000), .READ_PERIOD_CYCLES(100_000)) mpu_rd (   // 2 ms frames in sim
    .i_clk(clk), .reset(rst), .scl_in(scl), .sda_in(sda),
    .scl_out(scl_out), .sda_out(sda_out), .scl_oe(scl_oe), .sda_oe(sda_oe), .led(led),
    .accel_x(ax), .accel_y(ay), .accel_z(az), .temperature(tmp),
    .gyro_x(gx), .gyro_y(gy), .gyro_z(gz), .Data_received(drx), .init_done(init_done), .error(i2c_err));
mpu6050_model mpu (.scl(scl), .sda(sda), .sda_pull_low(slave_sda_low), .present(1'b1), .meas_en(1'b0));

task set_sensor(input signed [15:0] vax, vay, vaz, vt, vgx, vgy, vgz);
begin
    mpu.regs[8'h3B] = vax[15:8]; mpu.regs[8'h3C] = vax[7:0];
    mpu.regs[8'h3D] = vay[15:8]; mpu.regs[8'h3E] = vay[7:0];
    mpu.regs[8'h3F] = vaz[15:8]; mpu.regs[8'h40] = vaz[7:0];
    mpu.regs[8'h41] = vt[15:8];  mpu.regs[8'h42] = vt[7:0];
    mpu.regs[8'h43] = vgx[15:8]; mpu.regs[8'h44] = vgx[7:0];
    mpu.regs[8'h45] = vgy[15:8]; mpu.regs[8'h46] = vgy[7:0];
    mpu.regs[8'h47] = vgz[15:8]; mpu.regs[8'h48] = vgz[7:0];
end
endtask

// ---- RAH FIFO models --------------------------------------------------------
reg  [47:0] cmdq [0:63]; integer cq_w = 0, cq_r = 0;
wire        rx_empty = (cq_w == cq_r);
wire        rx_rd_en;
reg  [47:0] rx_data = 0;
always @(posedge clk) if (rx_rd_en && !rx_empty) begin rx_data <= cmdq[cq_r % 64]; cq_r = cq_r + 1; end

wire [47:0] tx_data; wire tx_wr_en;
reg         tx_prog_full = 0;
reg  [47:0] outq [0:4095]; integer oq_w = 0, oq_r = 0;
always @(posedge clk) if (tx_wr_en) begin outq[oq_w % 4096] = tx_data; oq_w = oq_w + 1; end

wire [23:0] dac_out;
pid_rah_app #(.NUM_CH(3)) dut (
    .clk(clk), .rst(rst),
    .rx_data(rx_data), .rx_empty(rx_empty), .rx_rd_en(rx_rd_en),
    .tx_data(tx_data), .tx_wr_en(tx_wr_en), .tx_prog_full(tx_prog_full),
    .sensor_valid(drx), .accel_x(ax), .accel_y(ay), .accel_z(az), .temperature(tmp),
    .gyro_x(gx), .gyro_y(gy), .gyro_z(gz), .init_done(init_done), .i2c_error(i2c_err),
    .dac_out(dac_out));

task send(input [7:0] op, input [7:0] ch, input signed [31:0] val);
begin cmdq[cq_w % 64] = {op, ch, val}; cq_w = cq_w + 1; end
endtask

// ---- frame decoder (what the C program does) -------------------------------
reg [7:0]  f_cnt, f_stat, f_nch; reg signed [15:0] f_t, f_ax, f_ay, f_az, f_gx, f_gy, f_gz, f_roll, f_pitch;
reg [7:0]  f_dac [0:7]; reg signed [15:0] f_u [0:7], f_err [0:7];
integer    frames_rx = 0;
task get_frame;   // waits for one complete frame in outq
    reg [47:0] p; integer c;
begin
    forever begin
        wait (oq_w > oq_r); p = outq[oq_r % 4096]; oq_r = oq_r + 1;
        if (p[47:40] == 8'hA5) begin
            f_cnt = p[39:32]; f_stat = p[31:24]; f_nch = p[23:16]; f_t = p[15:0];
            wait (oq_w >= oq_r + 3 + f_nch);
            p = outq[oq_r % 4096]; {f_ax, f_ay, f_az} = p;
            p = outq[(oq_r+1) % 4096]; {f_gx, f_gy, f_gz} = p;
            p = outq[(oq_r+2) % 4096]; f_roll = p[47:32]; f_pitch = p[31:16];
            for (c = 0; c < f_nch; c = c + 1) begin
                p = outq[(oq_r+3+c) % 4096];
                if (p[47:40] !== (8'hC0 | c)) begin fails = fails + 1; $display("bad channel tag %h", p[47:40]); end
                f_dac[c] = p[39:32]; f_u[c] = p[31:16]; f_err[c] = p[15:0];
            end
            oq_r = oq_r + 3 + f_nch;
            frames_rx = frames_rx + 1;
            disable get_frame;
        end else begin fails = fails + 1; $display("out of sync packet %h", p); end
    end
end
endtask

task show; begin
    $display("  frame %0d stat=%b acc=(%0d,%0d,%0d) gyro=(%0d,%0d,%0d) roll=%0d pitch=%0d | ch0 u=%0d dac=%0d err=%0d | ch1 u=%0d dac=%0d | ch2 u=%0d dac=%0d",
        f_cnt, f_stat, f_ax, f_ay, f_az, f_gx, f_gy, f_gz, f_roll, f_pitch,
        f_u[0], f_dac[0], f_err[0], f_u[1], f_dac[1], f_u[2], f_dac[2]);
end endtask

task check(input ok, input [8*60:1] what); begin
    if (!ok) begin fails = fails + 1; $display("FAIL: %0s", what); show; end
    else $display("ok:   %0s", what);
end endtask

integer i, n0;
initial begin
    // sensor tilted: roll = atan2(5000, 15000) = 18.43 deg, pitch = atan2(2000, 15811) = 7.21 deg
    set_sensor(-16'sd2000, 16'sd5000, 16'sd15000, 16'sd1234, 16'sd0, 16'sd0, -16'sd300);
    repeat (5) @(posedge clk); rst = 0;

    // --- defaults: stream every frame, Kp = 0.01, ch0 = roll, ch1 = pitch, ch2 = gyro_z
    get_frame; get_frame; show;
    check(f_stat[0] == 1 && f_stat[1] == 0, "status: init_done=1, error=0");
    check(f_ax == -2000 && f_ay == 5000 && f_az == 15000 && f_t == 1234 && f_gz == -300, "raw sensor values reach the CPU");
    check(f_roll >= 1840 && f_roll <= 1846 && f_pitch >= 718 && f_pitch <= 724, "roll 18.43 deg / pitch 7.21 deg");
    check(f_nch == 3, "3 channels");
    // ch0: e = 0 - 1843 = -1843, u = round(-1843 * 655 / 65536) = -18, dac = 110
    check(f_err[0] == -f_roll && f_u[0] == -18 && f_dac[0] == 110, "ch0 default P on roll: u=-18 dac=110");
    check(f_u[2] == 3 && f_dac[2] == 131, "ch2 default P on gyro_z: u=3 dac=131");

    // --- reconfigure ch1 from the CPU: pitch, setpoint 0, Kp = 0.1, Ki = 0.01, out +-50, dac offset 0
    send(8'h01, 1, 32'sd6554);  send(8'h02, 1, 32'sd655); send(8'h06, 1, -32'sd50);
    send(8'h07, 1, 32'sd50);    send(8'h08, 1, 32'sd40);   send(8'h09, 1, 32'sd0);
    send(8'h0B, 1, 0);
    get_frame; get_frame;
    n0 = f_u[1];
    get_frame;
    $display("  ch1 u over 3 frames: ... %0d -> %0d", n0, f_u[1]);
    // P = -720*0.1 = -72 -> clamp -50; dac = clamp(-50 + 0) = 0
    check(f_u[1] == -50 && f_dac[1] == 0, "ch1 output clamps at out_min=-50, dac clamps at 0");
    send(8'h01, 1, 32'sd0); send(8'h0B, 1, 0);       // pure I now
    get_frame; get_frame; n0 = f_u[1]; get_frame;
    check(f_u[1] < n0 || f_u[1] == -40, "ch1 integral ramps / clamps at -i_limit");
    get_frame; get_frame; get_frame; get_frame; get_frame; get_frame;
    check(f_u[1] == -40, "ch1 integral clamped at i_limit = 40");

    // --- ch0 setpoint = 1843 (the current roll) -> error ~0, u ~0, dac ~128
    send(8'h04, 0, 32'sd1843); get_frame; get_frame;
    check(f_err[0] >= -3 && f_err[0] <= 3 && f_dac[0] >= 127 && f_dac[0] <= 129, "ch0 at setpoint -> dac ~128");

    // --- disable ch2 -> u = 0, dac = offset
    send(8'h0A, 2, 0); get_frame; get_frame;
    check(f_u[2] == 0 && f_dac[2] == 128 && f_stat[5] == 0 && f_stat[3] == 1, "ch2 disabled -> dac = offset, status bits");

    // --- change the sensor: gyro_z = -3000 and ch2 re-enabled
    send(8'h0A, 2, 1); set_sensor(-16'sd2000, 16'sd5000, 16'sd15000, 16'sd1234, 16'sd0, 16'sd0, -16'sd3000);
    get_frame; get_frame; get_frame;
    check(f_gz == -3000 && f_u[2] == 30, "ch2 follows new gyro_z (u = 30)");
    check(dac_out[23:16] == f_dac[2], "dac_out port matches streamed dac");

    // --- stream every 3rd frame: frame counter steps by 3
    send(8'h10, 0, 3); get_frame; get_frame; n0 = f_cnt; get_frame;
    check(f_cnt == ((n0 + 3) & 8'hFF), "STREAM=3 sends every 3rd frame");

    // --- FIFO full -> frames dropped and reported
    send(8'h10, 0, 1); get_frame;
    tx_prog_full = 1; #(2_000_000 * 3); tx_prog_full = 0;
    get_frame;
    check(f_stat[2] == 1, "dropped-frame flag set after FIFO was full");
    get_frame;
    check(f_stat[2] == 0, "dropped-frame flag clears after it is reported");

    // --- STREAM=0 stops output
    send(8'h10, 0, 0); #(2_000_000 * 2); oq_r = oq_w;   // drop anything already queued
    #(2_000_000 * 4);
    n0 = oq_w - oq_r;
    check(n0 == 0, "STREAM=0 stops the stream");

    $display("frames decoded: %0d", frames_rx);
    if (fails == 0) $display("PASS pid_rah_app system test"); else $display("FAIL: %0d checks failed", fails);
    $finish;
end
initial begin #400_000_000; $display("TIMEOUT"); $finish; end
endmodule
