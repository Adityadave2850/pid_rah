//=============================================================================
// tilt_estimator.v  --  roll / pitch from MPU-6050 raw data
//
//   accel angles : roll_acc  = atan2( ay, az )
//                  pitch_acc = atan2(-ax, sqrt(ay^2 + az^2))       (CORDIC, 2 passes)
//   fusion       : angle = angle + gyro*dt + (acc_angle - angle - gyro*dt) / 2^ALPHA_SHIFT
//                  (complementary filter, ALPHA_SHIFT = 6 -> 98.4 % gyro, 1.6 % accel)
//
// Outputs are signed 16-bit in centidegrees (0.01 deg): +-18000 = +-180 deg.
// roll is about the sensor X axis (gyro_x), pitch about the sensor Y axis (gyro_y).
// The first sample after reset loads the accel angle directly (no slow settling).
//
// GYRO_K = 100 * dt / gyro_LSB_per_dps * 65536
//        = 100 * 0.008 s / 131 * 65536 = 400  for 125 Hz and +-250 dps (mpu_dave.v defaults)
// Change it if you change the sample rate or gyro range.
// Latency: about 45 clocks from `start` to `valid`.
//=============================================================================
`timescale 1ns / 1ps

module tilt_estimator #(
    parameter signed [15:0] GYRO_K      = 16'sd400,
    parameter               ALPHA_SHIFT = 6
)(
    input                    clk,
    input                    rst,
    input                    start,          // 1-clock pulse with new sensor data
    input  signed [15:0]     ax, ay, az,
    input  signed [15:0]     gx, gy,
    output reg signed [15:0] roll  = 16'sd0, // centidegrees
    output reg signed [15:0] pitch = 16'sd0,
    output reg               valid = 1'b0    // 1-clock pulse when roll/pitch updated
);

localparam ITER = 16;
localparam W    = 24;                        // CORDIC x/y width
localparam signed [31:0] D180_Q8  = 32'sd4608000;      // 180 deg, centideg Q8
localparam signed [32:0] P180     = 33'sd1179648000;   // 180 deg, centideg Q16
localparam signed [32:0] D360_Q16 = 33'sd2359296000;   // 360 deg, centideg Q16

function signed [31:0] atan_tab(input [4:0] i);   // atan(2^-i), centideg Q8
    case (i)
        5'd0:  atan_tab = 32'sd1152000;  5'd1:  atan_tab = 32'sd680065;
        5'd2:  atan_tab = 32'sd359328;   5'd3:  atan_tab = 32'sd182400;
        5'd4:  atan_tab = 32'sd91554;    5'd5:  atan_tab = 32'sd45822;
        5'd6:  atan_tab = 32'sd22916;    5'd7:  atan_tab = 32'sd11459;
        5'd8:  atan_tab = 32'sd5730;     5'd9:  atan_tab = 32'sd2865;
        5'd10: atan_tab = 32'sd1432;     5'd11: atan_tab = 32'sd716;
        5'd12: atan_tab = 32'sd358;      5'd13: atan_tab = 32'sd179;
        5'd14: atan_tab = 32'sd90;       default: atan_tab = 32'sd45;
    endcase
endfunction

function signed [32:0] wrap(input signed [32:0] v);     // keep within +-180 deg
    wrap = (v > P180) ? v - D360_Q16 : (v < -P180) ? v + D360_Q16 : v;
endfunction

reg  [3:0]           st = 4'd0;
reg                  pass = 1'b0;            // 0 = roll, 1 = pitch
reg  [4:0]           it = 5'd0;
reg  signed [W-1:0]  cx = 0, cy = 0;
reg  signed [31:0]   cz = 0;
reg  signed [31:0]   roll_acc = 0;           // centideg Q8
reg  signed [W-1:0]  mag = 0;
reg  signed [15:0]   r_ax = 0, r_gx = 0, r_gy = 0;
reg  signed [31:0]   roll_q  = 0;            // centideg Q16
reg  signed [31:0]   pitch_q = 0;
reg                  primed = 1'b0;
reg                  out_go = 1'b0;
reg  signed [32:0]   r_pred = 0, p_pred = 0, r_diff = 0, p_diff = 0, r_nxt = 0, p_nxt = 0;

// magnitude * 1/K (CORDIC gain 1.64676)  -> 39797/65536
wire signed [W+16:0] mag_scaled = mag * 17'sd39797;

always @(posedge clk) begin
    out_go <= 1'b0;
    if (rst) begin
        st <= 4'd0; primed <= 1'b0; roll_q <= 0; pitch_q <= 0;
    end else case (st)
    4'd0: if (start) begin
        r_ax <= ax; r_gx <= gx; r_gy <= gy;
        // pass 0: vector (az, ay); pre-rotate by 180 deg when x < 0
        if (az < 0) begin
            cx <= -($signed({{(W-16){az[15]}}, az}) <<< 2);
            cy <= -($signed({{(W-16){ay[15]}}, ay}) <<< 2);
            cz <= (ay >= 0) ? D180_Q8 : -D180_Q8;
        end else begin
            cx <=  ($signed({{(W-16){az[15]}}, az}) <<< 2);
            cy <=  ($signed({{(W-16){ay[15]}}, ay}) <<< 2);
            cz <= 0;
        end
        it <= 0; pass <= 1'b0; st <= 4'd1;
    end
    4'd1: begin                                       // CORDIC vectoring iteration
        if (cy > 0) begin
            cx <= cx + (cy >>> it);  cy <= cy - (cx >>> it);  cz <= cz + atan_tab(it);
        end else begin
            cx <= cx - (cy >>> it);  cy <= cy + (cx >>> it);  cz <= cz - atan_tab(it);
        end
        if (it == ITER-1) st <= pass ? 4'd4 : 4'd2;
        it <= it + 5'd1;
    end
    4'd2: begin                                       // end of pass 0
        roll_acc <= cz;
        mag      <= cx;
        st       <= 4'd3;
    end
    4'd3: begin                                       // pass 1: (|ay,az|, -ax)
        cx <= mag_scaled >>> 16;
        cy <= -($signed({{(W-16){r_ax[15]}}, r_ax}) <<< 2);
        cz <= 0; it <= 0; pass <= 1'b1; st <= 4'd1;
    end
    4'd4: begin                                       // fuse 1: gyro prediction
        r_pred <= roll_q  + r_gx * GYRO_K;
        p_pred <= pitch_q + r_gy * GYRO_K;
        st <= 4'd5;
    end
    4'd5: begin                                       // fuse 2: accel - prediction, wrapped
        r_diff <= wrap($signed({roll_acc[24:0], 8'd0}) - r_pred);
        p_diff <= wrap($signed({cz[24:0],       8'd0}) - p_pred);
        st <= 4'd6;
    end
    4'd6: begin                                       // fuse 3: blend
        r_nxt <= r_pred + (r_diff >>> ALPHA_SHIFT);
        p_nxt <= p_pred + (p_diff >>> ALPHA_SHIFT);
        st <= 4'd7;
    end
    4'd7: begin                                       // fuse 4: wrap, or prime on 1st sample
        if (!primed) begin
            roll_q  <= roll_acc <<< 8;
            pitch_q <= cz <<< 8;
            primed  <= 1'b1;
        end else begin
            roll_q  <= wrap(r_nxt);
            pitch_q <= wrap(p_nxt);
        end
        out_go <= 1'b1;
        st <= 4'd0;
    end
    default: st <= 4'd0;
    endcase
end

always @(posedge clk) begin                           // rounded outputs
    valid <= 1'b0;
    if (rst) begin
        roll <= 16'sd0; pitch <= 16'sd0;
    end else if (out_go) begin
        roll  <= (roll_q  + 32'sd32768) >>> 16;
        pitch <= (pitch_q + 32'sd32768) >>> 16;
        valid <= 1'b1;
    end
end

endmodule
