//=============================================================================
// pid_core.v  --  general-purpose fixed-point PID controller
//
//   e[n]  = setpoint - feedback
//   P     = Kp * e[n]
//   I    += Ki * e[n]                       (clamped to +-i_limit, anti-windup)
//   D     = Kd * (e[n] - e[n-1])
//   u     = sat( (P + I + D) >> FRAC , out_min, out_max )
//   dac   = sat( u + dac_offset , 0, 255 )  (8-bit value for a DAC / ESC / servo driver)
//
// Gains are signed 32-bit fixed point with FRAC fractional bits
// (default Q16.16: 1.0 = 65536, 0.5 = 32768, 0.001 = 66).
// Ki and Kd are "per sample": the sample period is whatever rate you pulse
// `sample` at, so Ki_per_sample = Ki_continuous * dt, Kd_per_sample = Kd / dt.
// All gains/limits can change at any time (e.g. from the CPU over RAH).
//
// One calculation takes 5 clocks after `sample`; `done` pulses when u/dac
// are updated.  With enable = 0 the integrator and previous error are held
// at 0, u = 0 and dac = dac_offset (actuator at its neutral value).
//=============================================================================
`timescale 1ns / 1ps

module pid_core #(
    parameter FRAC = 16                       // fractional bits of the gains
)(
    input                    clk,
    input                    rst,             // synchronous, active high
    input                    enable,
    input                    clear_i,         // 1-clock pulse: clear integrator + history
    input                    sample,          // 1-clock pulse: run one PID step

    input  signed [15:0]     setpoint,
    input  signed [15:0]     feedback,
    input  signed [31:0]     kp,
    input  signed [31:0]     ki,
    input  signed [31:0]     kd,
    input  signed [15:0]     out_min,
    input  signed [15:0]     out_max,
    input         [15:0]     i_limit,         // |I term| limit, in output units
    input  signed [15:0]     dac_offset,      // added to u before the 0..255 clamp

    output reg signed [15:0] u          = 16'sd0,
    output reg        [7:0]  dac        = 8'd0,
    output reg signed [15:0] err_out    = 16'sd0,   // last error, saturated to 16 bit
    output reg               done       = 1'b0
);

localparam AW = 52;                           // accumulator width

reg  [2:0]           st = 3'd0;
reg  signed [16:0]   e      = 17'sd0;
reg  signed [16:0]   e_prev = 17'sd0;
reg  signed [17:0]   de     = 18'sd0;
reg  signed [AW-1:0] p_term = 0, i_inc = 0, d_term = 0;
reg  signed [AW-1:0] i_acc  = 0;
reg  signed [AW-1:0] sum    = 0;

wire signed [AW-1:0] i_lim  = $signed({{(AW-16-FRAC){1'b0}}, i_limit, {FRAC{1'b0}}});
wire signed [AW-1:0] i_new  = i_acc + i_inc;
wire signed [AW-1:0] round_c = (FRAC > 0) ? ({{(AW-1){1'b0}}, 1'b1} <<< (FRAC-1)) : 0;
wire signed [AW-1:0] u_full = (sum + round_c) >>> FRAC;
wire signed [16:0]   u_dac  = u + dac_offset;

always @(posedge clk) begin
    done <= 1'b0;
    if (rst) begin
        st <= 3'd0; e <= 0; e_prev <= 0; de <= 0; i_acc <= 0;
        p_term <= 0; i_inc <= 0; d_term <= 0; sum <= 0;
        u <= 16'sd0; dac <= 8'd0; err_out <= 16'sd0;
    end else begin
        if (clear_i || !enable) begin
            i_acc  <= 0;
            e_prev <= 0;
        end
        case (st)
        3'd0: if (sample) begin                       // error and its change
            e  <= setpoint - feedback;
            de <= (setpoint - feedback) - e_prev;
            st <= 3'd1;
        end
        3'd1: begin                                   // products
            p_term <= kp * e;
            i_inc  <= ki * e;
            d_term <= kd * de;
            st <= 3'd2;
        end
        3'd2: begin                                   // integrate with clamp
            if (!enable)            i_acc <= 0;
            else if (i_new >  i_lim) i_acc <=  i_lim;
            else if (i_new < -i_lim) i_acc <= -i_lim;
            else                     i_acc <=  i_new;
            e_prev  <= enable ? e : 17'sd0;
            err_out <= (e > 17'sd32767) ? 16'sh7FFF : (e < -17'sd32768) ? 16'sh8000 : e[15:0];
            st <= 3'd3;
        end
        3'd3: begin
            sum <= p_term + i_acc + d_term;
            st <= 3'd4;
        end
        3'd4: begin                                   // scale + saturate
            if (!enable)                       u <= 16'sd0;
            else if (u_full > out_max)         u <= out_max;
            else if (u_full < out_min)         u <= out_min;
            else                               u <= u_full[15:0];
            st <= 3'd5;
        end
        default: begin                                // 8-bit DAC value
            if (u_dac < 0)          dac <= 8'd0;
            else if (u_dac > 255)   dac <= 8'd255;
            else                    dac <= u_dac[7:0];
            done <= 1'b1;
            st   <= 3'd0;
        end
        endcase
    end
end

endmodule
