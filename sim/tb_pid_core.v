`timescale 1ns/1ps
// Unit test: pid_core against a bit-exact software model (random gains/inputs)
module tb_pid_core;
reg clk = 0; always #10 clk = ~clk;
reg rst = 1, enable = 1, clear_i = 0, sample = 0;
reg signed [15:0] sp = 0, fb = 0, omin = -16'sd1000, omax = 16'sd1000, dofs = 16'sd128;
reg [15:0] ilim = 16'd500;
reg signed [31:0] kp = 0, ki = 0, kd = 0;
wire signed [15:0] u, err; wire [7:0] dac; wire done;

pid_core dut(.clk(clk), .rst(rst), .enable(enable), .clear_i(clear_i), .sample(sample),
  .setpoint(sp), .feedback(fb), .kp(kp), .ki(ki), .kd(kd), .out_min(omin), .out_max(omax),
  .i_limit(ilim), .dac_offset(dofs), .u(u), .dac(dac), .err_out(err), .done(done));

// reference model
reg signed [63:0] m_i = 0, m_eprev = 0;
reg signed [63:0] e, s, uf, lim, ud;
reg signed [15:0] mu; reg [7:0] mdac;
integer n, fails = 0;

task step;
begin
    e = sp - fb;
    if (!enable) begin m_i = 0; m_eprev = 0; end
    m_i = m_i + ki * e;
    lim = {32'd0, ilim} <<< 16;
    if (m_i > lim) m_i = lim; if (m_i < -lim) m_i = -lim;
    if (!enable) m_i = 0;
    s = kp * e + m_i + kd * (e - m_eprev);
    m_eprev = enable ? e : 0;
    uf = (s + 32768) >>> 16;
    if (!enable) mu = 0; else if (uf > omax) mu = omax; else if (uf < omin) mu = omin; else mu = uf;
    ud = mu + dofs;
    mdac = (ud < 0) ? 0 : (ud > 255) ? 255 : ud[7:0];
    @(posedge clk); sample <= 1; @(posedge clk); sample <= 0;
    @(posedge done); @(negedge clk);
    if (u !== mu || dac !== mdac) begin
        fails = fails + 1;
        if (fails < 10) $display("MISMATCH n=%0d sp=%0d fb=%0d kp=%0d ki=%0d kd=%0d: u=%0d exp %0d dac=%0d exp %0d",
                                 n, sp, fb, kp, ki, kd, u, mu, dac, mdac);
    end
end
endtask

initial begin
    repeat (3) @(posedge clk); rst <= 0;
    // 1) pure P: Kp = 2.0, error 10 -> u = 20, dac = 148
    kp = 32'sd131072; sp = 100; fb = 90; n = 0; step;
    if (u !== 20 || dac !== 148) begin fails = fails + 1; $display("P test failed u=%0d dac=%0d", u, dac); end
    // 2) integrator ramps then clamps at i_limit (500): Ki = 1.0, e = 100
    kp = 0; ki = 32'sd65536; sp = 100; fb = 0;
    for (n = 1; n <= 8; n = n + 1) step;
    if (u !== 500) begin fails = fails + 1; $display("I clamp failed u=%0d", u); end
    // 3) clear_i
    @(posedge clk) clear_i <= 1; @(posedge clk) clear_i <= 0; m_i = 0; m_eprev = 0;
    ki = 0; kd = 32'sd65536; sp = 0; fb = -50; n = 9; step;   // D on first step: e - 0 = 50
    if (u !== 50) begin fails = fails + 1; $display("D test failed u=%0d", u); end
    // 4) random
    for (n = 10; n < 3000; n = n + 1) begin
        kp = $random % 400000; ki = $random % 5000; kd = $random % 200000;
        sp = $random; fb = $random;
        omin = -($random & 16'h3FFF); omax = $random & 16'h3FFF;
        ilim = $random; dofs = ($random % 300);
        enable = ($random % 20) != 0;
        step;
    end
    if (fails == 0) $display("PASS pid_core: %0d steps match the reference model", n);
    else            $display("FAIL pid_core: %0d mismatches", fails);
    $finish;
end
endmodule
