//=============================================================================
// i2c_master.v  --  register-oriented I2C master (single master, 7-bit address)
//
// One command = one complete bus transaction:
//
//   i_read = 0  register write :  S  ADDR+W  REG  DATA  P
//   i_read = 1  register read  :  S  ADDR+W  REG  Sr  ADDR+R  D0 .. Dn-1  P
//                                 (master ACKs every byte except the last,
//                                  which it NACKs, as the I2C spec requires)
//
// Handshake
//   * Pulse (or hold) i_go for one clock while o_busy = 0.  All command inputs
//     are captured on that clock, so they may change afterwards.
//   * Each received byte appears on o_rx_byte with a one-clock o_rx_stb.
//   * o_done pulses for one clock after the STOP; o_nack is valid from then
//     until the next command and is 1 if any address/data byte was not ACKed
//     (the transaction is then cut short with a STOP) or the bus could not be
//     freed.
//
// Bus timing
//   Every SCL bit is split into four equal quarters (QTR clocks each):
//       q0  put the next bit on SDA        (SCL low)
//       q1  release SCL                     (wait here while a slave stretches)
//       q2  sample SDA                      (SCL high)
//       q3  pull SCL low
//   so SDA always changes a full quarter away from either SCL edge.  START and
//   STOP take six quarters to give the long set-up/hold times standard mode
//   asks for (>= 4.7 us / 4.0 us at 100 kHz).
//
// Pins
//   Open-drain only: o_scl_low / o_sda_low = 1 pulls the line to 0, otherwise
//   the line is released and the external pull-up makes it 1.  i_scl / i_sda
//   must be the synchronised pad levels (two flip-flops are enough).
//
// Bus clear
//   If SDA is found low right before a START (a slave left mid-byte by a reset)
//   the master clocks SCL up to 9 times until the slave lets go.
//
// Not supported: multi-master arbitration, 10-bit addressing.
//=============================================================================

module i2c_master #(
    parameter integer CLK_HZ = 50_000_000,
    parameter integer SCL_HZ = 100_000
)(
    input  wire       i_clk,
    input  wire       i_rst,          // synchronous, active high

    // command
    input  wire       i_go,
    input  wire       i_read,         // 0 = write one register, 1 = burst read
    input  wire [6:0] i_dev,          // 7-bit device address
    input  wire [7:0] i_reg,          // register address
    input  wire [7:0] i_wdata,        // data byte for a write
    input  wire [7:0] i_rlen,         // bytes to read (0 is treated as 1)

    // status / read data
    output reg        o_busy,
    output reg        o_done,
    output reg        o_nack,
    output reg  [7:0] o_rx_byte,
    output reg        o_rx_stb,

    // bus
    input  wire       i_scl,
    input  wire       i_sda,
    output wire       o_scl_low,
    output wire       o_sda_low
);

//-----------------------------------------------------------------------------
// quarter-period timer
//-----------------------------------------------------------------------------
localparam integer QTR = (CLK_HZ / (4 * SCL_HZ)) < 2 ? 2 : (CLK_HZ / (4 * SCL_HZ));

reg  [15:0] qtimer;
reg         scl_low_r, sda_low_r;
assign o_scl_low = scl_low_r;
assign o_sda_low = sda_low_r;

// a slave is holding SCL low although we released it -> freeze the timer
wire stretched = ~scl_low_r & ~i_scl;
wire tick      = o_busy & (qtimer == 16'd0) & ~stretched;

//-----------------------------------------------------------------------------
// what is happening on the wire right now ("symbol") ...
//-----------------------------------------------------------------------------
localparam [1:0] SYM_START = 2'd0,    // also used for the repeated START
                 SYM_STOP  = 2'd1,
                 SYM_BIT   = 2'd2,    // one of the 9 bit slots of a byte
                 SYM_CLEAR = 2'd3;    // one dummy SCL pulse with SDA released

reg  [1:0] sym;
reg  [2:0] qtr;                       // quarter inside the symbol (0..5)
reg  [3:0] slot;                      // bit slot inside a byte (0..8, 8 = ACK)
reg  [3:0] clears;                    // dummy pulses issued for this START

// ... and where we are in the transaction
localparam [2:0] T_START  = 3'd0,
                 T_ADDR_W = 3'd1,
                 T_REG    = 3'd2,
                 T_WDATA  = 3'd3,
                 T_RSTART = 3'd4,
                 T_ADDR_R = 3'd5,
                 T_RDATA  = 3'd6,
                 T_STOP   = 3'd7;

reg  [2:0] step;
reg        is_read;
reg  [6:0] dev;
reg  [7:0] regad, wdata, left;        // left = bytes still to read
reg  [7:0] shreg;                     // byte being sent / received
reg        got_ack;

wire       sending  = (step != T_RDATA);          // bit slots we drive ourselves

// byte to transmit when a given step begins
function [7:0] tx_byte(input [2:0] s);
    case (s)
        T_ADDR_W: tx_byte = {dev, 1'b0};
        T_REG:    tx_byte = regad;
        T_WDATA:  tx_byte = wdata;
        default:  tx_byte = {dev, 1'b1};          // T_ADDR_R
    endcase
endfunction

// move to transaction step s at the start of its first symbol
task begin_step(input [2:0] s);
    begin
        step <= s;
        qtr  <= 3'd0;
        slot <= 4'd0;
        case (s)
            T_START, T_RSTART: sym <= SYM_START;
            T_STOP:            sym <= SYM_STOP;
            default: begin
                sym   <= SYM_BIT;
                shreg <= (s == T_RDATA) ? 8'h00 : tx_byte(s);
            end
        endcase
    end
endtask

//-----------------------------------------------------------------------------
always @(posedge i_clk) begin
    o_done   <= 1'b0;
    o_rx_stb <= 1'b0;

    if (i_rst) begin
        o_busy    <= 1'b0;
        o_nack    <= 1'b0;
        o_rx_byte <= 8'h00;
        scl_low_r <= 1'b0;
        sda_low_r <= 1'b0;
        qtimer    <= 16'd0;
        sym       <= SYM_START;
        qtr       <= 3'd0;
        slot      <= 4'd0;
        clears    <= 4'd0;
        step      <= T_START;
        is_read   <= 1'b0;
        dev       <= 7'd0;
        regad     <= 8'h00;
        wdata     <= 8'h00;
        left      <= 8'd0;
        shreg     <= 8'h00;
        got_ack   <= 1'b0;
    end else if (!o_busy) begin
        //---------------------------------------------------------------- idle
        scl_low_r <= 1'b0;
        sda_low_r <= 1'b0;
        if (i_go) begin
            o_busy  <= 1'b1;
            o_nack  <= 1'b0;
            is_read <= i_read;
            dev     <= i_dev;
            regad   <= i_reg;
            wdata   <= i_wdata;
            left    <= (i_rlen == 8'd0) ? 8'd1 : i_rlen;
            clears  <= 4'd0;
            qtimer  <= QTR - 1;
            begin_step(T_START);
        end
    end else begin
        //---------------------------------------------------------------- busy
        if (!stretched && qtimer != 16'd0) qtimer <= qtimer - 16'd1;

        if (tick) begin
            qtimer <= QTR - 1;
            qtr    <= qtr + 3'd1;

            case (sym)
            //.................................................. START / Sr
            // q0 free SDA, q1 free SCL, q3 SDA low (= START), q5 SCL low
            SYM_START: case (qtr)
                3'd0: sda_low_r <= 1'b0;
                3'd1: scl_low_r <= 1'b0;
                3'd2: if (!i_sda) begin                     // a slave still owns SDA
                          if (clears == 4'd9) begin        // give up
                              o_nack <= 1'b1;
                              begin_step(T_STOP);
                          end else begin
                              clears <= clears + 4'd1;
                              sym    <= SYM_CLEAR;
                              qtr    <= 3'd0;
                          end
                      end
                3'd3: sda_low_r <= 1'b1;
                3'd5: begin
                          scl_low_r <= 1'b1;
                          begin_step(step == T_START ? T_ADDR_W : T_ADDR_R);
                      end
                default: ;
            endcase

            //.................................................. bus clear pulse
            SYM_CLEAR: case (qtr)
                3'd0: scl_low_r <= 1'b1;
                3'd2: scl_low_r <= 1'b0;
                3'd3: begin sym <= SYM_START; qtr <= 3'd0; end
                default: ;
            endcase

            //.................................................. STOP
            // q0 SDA low, q1 free SCL, q3 free SDA (= STOP), q5 bus free time over
            SYM_STOP: case (qtr)
                3'd0: sda_low_r <= 1'b1;
                3'd1: scl_low_r <= 1'b0;
                3'd3: sda_low_r <= 1'b0;
                3'd5: begin
                          o_busy <= 1'b0;
                          o_done <= 1'b1;
                      end
                default: ;
            endcase

            //.................................................. data / ACK bit
            SYM_BIT: case (qtr)
                3'd0: begin
                    if (slot != 4'd8)
                        sda_low_r <= sending ? ~shreg[7] : 1'b0;          // data bit
                    else
                        sda_low_r <= sending ? 1'b0 : (left != 8'd1);     // ACK slot
                end
                3'd1: scl_low_r <= 1'b0;
                3'd2: begin
                    if (slot != 4'd8) shreg   <= {shreg[6:0], i_sda};
                    else              got_ack <= ~i_sda;
                end
                3'd3: begin
                    scl_low_r <= 1'b1;
                    qtr       <= 3'd0;
                    if (slot != 4'd8) begin
                        slot <= slot + 4'd1;
                    end else begin
                        //---------------- byte finished: decide what comes next
                        if (sending) begin
                            if (!got_ack) begin
                                o_nack <= 1'b1;
                                begin_step(T_STOP);
                            end else case (step)
                                T_ADDR_W: begin_step(T_REG);
                                T_REG:    begin_step(is_read ? T_RSTART : T_WDATA);
                                T_ADDR_R: begin_step(T_RDATA);
                                default:  begin_step(T_STOP);     // T_WDATA
                            endcase
                        end else begin
                            o_rx_byte <= shreg;
                            o_rx_stb  <= 1'b1;
                            left      <= left - 8'd1;
                            begin_step(left == 8'd1 ? T_STOP : T_RDATA);
                        end
                    end
                end
                default: ;
            endcase
            endcase
        end
    end
end

endmodule
