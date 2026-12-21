`timescale 1ns/1ps
// Unit test: tilt_estimator accel angles vs $atan2, and gyro integration
module tb_tilt;
reg clk = 0; always #10 clk = ~clk;
reg rst = 1, start = 0;
reg signed [15:0] ax, ay, az, gx = 0, gy = 0;
wire signed [15:0] roll, pitch; wire valid;
tilt_estimator dut(.clk(clk), .rst(rst), .start(start), .ax(ax), .ay(ay), .az(az),
                   .gx(gx), .gy(gy), .roll(roll), .pitch(pitch), .valid(valid));
real r_exp, p_exp, er, ep, max_er = 0, max_ep = 0, th, ph;
integer n, fails = 0;
task one; begin
    @(posedge clk) start <= 1; @(posedge clk) start <= 0; @(posedge valid); @(negedge clk);
end endtask
initial begin
    repeat (3) @(posedge clk); rst <= 0;
    for (n = 0; n < 2000; n = n + 1) begin
        rst <= 1; @(posedge clk); rst <= 0;           // re-prime: output = accel angle
        // random attitude, 1 g = 16384 LSB (+-2 g), plus noise; also random magnitude
        th = ($random % 18000) / 100.0 * 3.14159265 / 180.0;   // roll
        ph = ($random % 8900) / 100.0 * 3.14159265 / 180.0;    // pitch
        ax = -16384.0 * $sin(ph);
        ay =  16384.0 * $cos(ph) * $sin(th);
        az =  16384.0 * $cos(ph) * $cos(th);
        one;
        r_exp = $atan2($itor(ay), $itor(az)) * 18000.0 / 3.14159265;
        p_exp = $atan2(-$itor(ax), $sqrt($itor(ay)*$itor(ay) + $itor(az)*$itor(az))) * 18000.0 / 3.14159265;
        er = roll - r_exp; if (er < 0) er = -er; if (er > 18000) er = 36000 - er;
        ep = pitch - p_exp; if (ep < 0) ep = -ep;
        if (er > max_er) max_er = er; if (ep > max_ep) max_ep = ep;
        if (er > 10 || ep > 10) begin fails = fails + 1;
            if (fails < 5) $display("ang err: ax=%0d ay=%0d az=%0d roll=%0d exp %.1f pitch=%0d exp %.1f", ax, ay, az, roll, r_exp, pitch, p_exp); end
    end
    $display("accel angles: max error roll %.2f, pitch %.2f centideg", max_er, max_ep);
    // gyro: level sensor, gx = +1310 (10 dps) for 125 samples (1 s at 8 ms) -> roll ~ +10 deg
    // minus the accel pull-back; with accel saying 0 the filter settles at
    // gyro*dt*2^6 per step = 0.08 deg*64 = 5.12 deg.  Check the first-step increment instead.
    rst <= 1; @(posedge clk); rst <= 0;
    ax = 0; ay = 0; az = 16384; gx = 0; one;                // prime at 0
    gx = 1310; one;
    $display("one gyro step at 10 dps: roll = %0d centideg (expected ~8 * 63/64 = 7.9)", roll);
    if (roll < 7 || roll > 9) fails = fails + 1;
    // wrap: upside down at roll = 179.9 deg, gyro +100 dps for one step -> about -179.3 deg
    rst <= 1; @(posedge clk); rst <= 0;
    ax = 0; ay = 29; az = -16384; gx = 0; one;                // atan2(29,-16384) = 179.90 deg
    $display("primed upside down: roll = %0d", roll);
    gx = 13100; one;
    $display("after +0.8 deg step: roll = %0d (expected about -17931)", roll);
    if (roll > -17900 || roll < -17960) fails = fails + 1;
    if (fails == 0) $display("PASS tilt_estimator"); else $display("FAIL tilt_estimator: %0d", fails);
    $finish;
end
endmodule
