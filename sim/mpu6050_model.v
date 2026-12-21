`timescale 1ns/1ps
//-----------------------------------------------------------------------------
// Behavioural MPU-6050 I2C slave model (open-drain, for simulation only)
//  * 7-bit address ADDR, register pointer with auto-increment
//  * WHO_AM_I (0x75) = 0x68, sensor regs 0x3B..0x48 preloaded with a pattern
//  * Drives SDA only low, changes SDA T_HD ns after SCL falls
//  * 'present' = 0 makes the device ignore the bus (sensor unplugged)
//  * Checks master-side timing: SDA setup before SCL rise, SCL high/low,
//    SDA glitches while SCL high (illegal START/STOP), master ACK/NACK
//-----------------------------------------------------------------------------
module mpu6050_model #(
    parameter [6:0] ADDR = 7'h68,
    parameter real  T_HD = 300.0          // ns, slave data hold after SCL fall
)(
    input  scl,
    input  sda,
    output sda_pull_low,
    input  present,
    input  meas_en          // timing checks only when 1 (masked around forced resets)
);
reg        drive_low = 0;
assign sda_pull_low = drive_low;

reg [7:0] regs [0:127];
integer i;
initial begin
    for (i = 0; i < 128; i = i + 1) regs[i] = 8'h00;
    regs[7'h75] = 8'h68;              // WHO_AM_I
    regs[7'h6B] = 8'h40;              // PWR_MGMT_1 reset value (SLEEP=1)
    for (i = 0; i < 14; i = i + 1) regs[8'h3B + i] = 8'hA0 + i;   // known pattern
end

// statistics / checks visible to the testbench
integer n_start = 0, n_rstart = 0, n_stop = 0, n_write = 0, n_read_bytes = 0;
integer n_master_ack = 0, n_master_nack = 0, n_errors = 0;
real    min_su_dat = 1e9, min_scl_hi = 1e9, min_scl_lo = 1e9, max_scl_freq = 0;
real    t_sda_change = 0, t_scl_rise = 0, t_scl_fall = 0;
reg [7:0] last_write_reg, last_write_val;

// ---- state ----
localparam S_IDLE=0, S_ADDR=1, S_ADDR_ACK=2, S_WR=3, S_WR_ACK=4, S_RD=5, S_RD_ACK=6, S_IGNORE=7;
integer  st = S_IDLE;
reg [7:0] shreg;
integer  bitn;
reg      rnw;
reg      ptr_set;     // first data byte after address(W) is the register pointer
reg [7:0] ptr;
reg      in_xfer = 0;
reg      mack = 0;

always @(sda) begin
    t_sda_change = $realtime;
    if (scl === 1'b1) begin
        if (sda === 1'b0) begin                         // START / repeated START
            if (in_xfer) n_rstart = n_rstart + 1; else n_start = n_start + 1;
            in_xfer = 1;
            drive_low <= 0;
            if (present) begin st = S_ADDR; bitn = 0; shreg = 0; end
            else st = S_IGNORE;
        end else if (sda === 1'b1) begin                // STOP
            n_stop = n_stop + 1;
            in_xfer = 0;
            st = S_IDLE;
            drive_low <= 0;
        end
    end
end

always @(posedge scl) begin
  if (meas_en) begin
    if ($realtime - t_sda_change < min_su_dat && t_sda_change > t_scl_fall)
        min_su_dat = $realtime - t_sda_change;
    if (t_scl_fall > 0 && $realtime - t_scl_fall < min_scl_lo) min_scl_lo = $realtime - t_scl_fall;
    if (t_scl_rise > 0 && 1e6/($realtime - t_scl_rise) > max_scl_freq) max_scl_freq = 1e6/($realtime - t_scl_rise);
  end
    t_scl_rise = $realtime;
    case (st)
        S_ADDR, S_WR: begin
            shreg = {shreg[6:0], sda};
            bitn  = bitn + 1;
        end
        S_RD_ACK: begin
            mack = (sda === 1'b0);
            if (mack) n_master_ack = n_master_ack + 1;
            else      n_master_nack = n_master_nack + 1;
        end
        default: ;
    endcase
end

always @(negedge scl) begin
    if (meas_en && t_scl_rise > 0 && $realtime - t_scl_rise < min_scl_hi) min_scl_hi = $realtime - t_scl_rise;
    t_scl_fall = $realtime;
    case (st)
        S_ADDR: if (bitn == 8) begin
            if (shreg[7:1] == ADDR) begin
                rnw = shreg[0];
                st = S_ADDR_ACK;
                #(T_HD) drive_low <= 1;
            end else st = S_IGNORE;
        end
        S_ADDR_ACK: begin
            if (rnw) begin                      // start sending first byte
                st = S_RD; bitn = 0; shreg = regs[ptr];
                #(T_HD) drive_low <= ~shreg[7];
            end else begin
                st = S_WR; bitn = 0; ptr_set = 0;
                #(T_HD) drive_low <= 0;
            end
        end
        S_WR: if (bitn == 8) begin
            if (!ptr_set) begin ptr = shreg; ptr_set = 1; end
            else begin
                regs[ptr] = shreg; n_write = n_write + 1;
                last_write_reg = ptr; last_write_val = shreg;
                $display("[%0t] MPU: write reg 0x%02h = 0x%02h", $time, ptr, shreg);
                ptr = ptr + 1;
            end
            st = S_WR_ACK;
            #(T_HD) drive_low <= 1;
        end
        S_WR_ACK: begin
            st = S_WR; bitn = 0;
            #(T_HD) drive_low <= 0;
        end
        S_RD: begin
            bitn = bitn + 1;
            if (bitn == 8) begin
                n_read_bytes = n_read_bytes + 1;
                ptr = ptr + 1;
                st = S_RD_ACK;
                #(T_HD) drive_low <= 0;        // release for master ACK
            end else begin
                shreg = {shreg[6:0], 1'b0};
                #(T_HD) drive_low <= ~shreg[7];
            end
        end
        S_RD_ACK: begin
            // sda was sampled on the rising edge; ACK -> continue, NACK -> wait STOP
            if (mack) begin
                st = S_RD; bitn = 0; shreg = regs[ptr];
                #(T_HD) drive_low <= ~shreg[7];
            end else st = S_IGNORE;
        end
        default: ;
    endcase
end
endmodule
