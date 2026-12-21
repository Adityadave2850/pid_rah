# MPU-6050 PID controller with RAH link (Vicharak Vaaman)

The FPGA reads the MPU-6050 over I2C at 125 Hz and works out roll and pitch.
It then runs 3 PID controllers and turns each output into an 8-bit DAC value.
Everything goes to the processor over RAH (app ID 1). The C program
`pid_rah` prints the values and lets you change every PID setting live.

```
MPU-6050 --I2C--> F_1 (your verified mpu_top rev 2.1) --> tilt_estimator (roll, pitch)
                                                              |
              CPU  <--RAH app 1-- pid_rah_app <-- 3 x pid_core --> 8-bit DAC values
              CPU  --RAH app 1--> gains / setpoints / limits / sources
```

Built on rah-bit 1.4.0 (github.com/vicharak-in/rah-bit, commit 0de333d, Oct 2026).

## Files

| File | What it is |
|---|---|
| `rtl/pid_core.v` | General-purpose PID. Q16.16 gains, output limits, integral clamp, 8-bit DAC output |
| `rtl/tilt_estimator.v` | Roll/pitch from accel (CORDIC atan2) fused with gyro (complementary filter) |
| `rtl/pid_rah_app.v` | RAH app: command decoder, feedback source select, 3 PIDs, packet streamer |
| `rtl/top.v` | rah-bit `top.v` with the example app replaced by F_1 + pid_rah_app, and I2C ports added |
| `rtl/rah_var_defs.vh` | `TOTAL_APPS 1`, `PID_APP 1` |
| `rtl/constraints.sdc` | rah-bit clocks + false paths for the I2C pads |
| `rtl/mpu_top_rev2_1.v`, `rtl/mpu_dave.v`, `rtl/i2c_master.v` | your MPU design, unchanged |
| `sw/src/pid_rah.c`, `sw/Makefile` | processor-side program (C, librah) |
| `sim/` | Icarus testbenches (see "Verification") |

## FPGA build (Efinity)

1. `git clone https://github.com/vicharak-in/rah-bit` and open `rah.xml` in Efinity.
2. Copy everything in `rtl/` over the repo's `rtl/` folder. This replaces `top.v`,
   `rah_var_defs.vh` and `constraints.sdc`.
3. In Efinity, add these design files: `rtl/pid_core.v`, `rtl/tilt_estimator.v`,
   `rtl/pid_rah_app.v`, `rtl/mpu_top_rev2_1.v`, `rtl/mpu_dave.v` and `rtl/i2c_master.v`.
   Leave `example.v` and `uart.v` in. They are no longer used, and keeping them does no harm.
4. **Interface Designer** (`rah.peri.xml`): add two GPIO blocks named `scl` and `sda`.
   Set the mode to **inout** and name the pins `scl_in` / `scl_out` / `scl_oe` and
   `sda_in` / `sda_out` / `sda_oe`. Use the same package pins as your working
   MPU project. Keep the 2.2k–4.7k pull-ups to 3.3 V on SCL and SDA.
   Keep `uart_rx_pin` / `uart_tx_pin` as they are (TX is held high).
5. Compile and check the timing report (`axi_clk`, 20 ns). Then program the board.

Everything in the app runs on `axi_clk` (50 MHz, from PLL `pll_inst1`). That is the
same frequency your I2C design was verified at, so `I2C_DIVIDER` stays 124 (100 kHz).
The app is held in reset until `PllLocked[1]` is high.

Optional DAC pins: add `` `define PID_DAC_PINS `` to `rah_var_defs.vh`. Then add an
8-bit output GPIO bus `dac_data[7:0]` in Interface Designer. Channel 0's DAC value
appears there. All 3 channels are on `pid_dac` inside `top.v` if you need more pins.

## Processor side

```
sudo vicharak-config            # enable FPGA communication (overlay), reboot
sudo apt update && sudo apt install rah-service
cd sw && make
sudo ./bin/pid_rah              # 10 lines/s;  -a = every frame;  -r 2 = 2 lines/s;  -k = keep FPGA settings
```

Example line:

```
#118  acc  -2000   5000  15000  gyro  0  0  -300  T 40.2C  roll 18.43 pitch 7.21 | ch0 roll u -18 DAC 110 err -18.43deg | ch1 pitch ... | ch2 gyro_z ...
```

Type commands while it runs (`help` lists them):

```
kp 0 0.05          # Kp of channel 0
ki 0 0.0004        # Ki per sample  (= Ki * dt, dt = 0.008 s)
kd 0 0.5           # Kd per sample  (= Kd / dt)
sp 0 5             # setpoint: 5 degrees (roll/pitch in degrees, other sources in raw counts)
src 2 gyro_x       # feedback: accel_x accel_y accel_z gyro_x gyro_y gyro_z roll pitch temp
lim 0 -127 127     # limits of u
ilim 0 50          # |integral| limit
ofs 0 128          # DAC = clamp(u + ofs, 0, 255)
off 1 / on 1       # disable / enable a channel (off -> DAC = ofs)
stream 5           # FPGA sends every 5th frame
show               # print all settings
```

Choosing the DAC mapping:

- **Servo or bidirectional drive**: `ofs 128`, `lim -127 127`. Zero error gives 128 (centre).
- **BLDC ESC / speed (one direction)**: `ofs 0`, `lim 0 255`. A base throttle can go in `ofs`.

At start-up the program sends its own settings to the FPGA, so the two always match.
The FPGA power-up defaults are the same values: Kp 0.01, Ki 0, Kd 0, setpoint 0,
limits ±127, offset 128. Channel 0 follows roll, channel 1 pitch, channel 2 gyro_z.
Streaming is on.

## RAH packet format (48 bit, big endian = byte order of rah_write/rah_read)

CPU → FPGA: `[cmd, channel, value(int32)]`

| cmd | meaning | value |
|---|---|---|
| 0x01 / 0x02 / 0x03 | Kp / Ki / Kd | Q16.16 (65536 = 1.0) |
| 0x04 | setpoint | int16, units of the source (0.01 deg for roll/pitch) |
| 0x05 | feedback source | 0 ax, 1 ay, 2 az, 3 gx, 4 gy, 5 gz, 6 roll, 7 pitch, 8 temp |
| 0x06 / 0x07 | out_min / out_max | int16 |
| 0x08 | integral limit | 0..65535 (output units) |
| 0x09 | DAC offset | int16 |
| 0x0A | enable | 0 / 1 |
| 0x0B | clear integrator | – |
| 0x10 | stream every Nth frame | 0 = off |

FPGA → CPU, once per streamed frame:

| packet | bytes |
|---|---|
| header | `A5`, frame count, status, number of channels, temperature (int16) |
| accel | ax, ay, az (int16) |
| gyro | gx, gy, gz (int16) |
| angles | roll, pitch (int16, 0.01 deg), 0 |
| channel n | `C0+n`, DAC value, u (int16), error (int16) |

Status bits: 0 = sensor initialised, 1 = I2C error, 2 = frames were dropped because the
CPU wasn't reading, 3..7 = channel 0..4 enabled.

## Changing things

- **More or fewer channels**: change `PID_CHANNELS` in `top.v` (1..8). The C program learns the count from the stream.
- **Sample rate / gyro range**: if you change `READ_PERIOD_CYCLES` or `GYRO_CONFIG`,
  update `GYRO_K` in `pid_rah_app` (formula in `tilt_estimator.v`).
- **Filter weight**: `ALPHA_SHIFT` in `tilt_estimator.v` (6 = 98.4 % gyro).
- **Gain precision**: `FRAC` (default 16 fractional bits).

## Verification (Icarus Verilog)

```
cd sim
iverilog -g2012 -o pid.vvp  tb_pid_core.v ../rtl/pid_core.v && vvp -n pid.vvp
iverilog -g2012 -o tilt.vvp tb_tilt.v ../rtl/tilt_estimator.v && vvp -n tilt.vvp
iverilog -g2012 -o sys.vvp  tb_pid_rah_app.v ../rtl/pid_rah_app.v ../rtl/pid_core.v ../rtl/tilt_estimator.v \
    ../rtl/mpu_top_rev2_1.v ../rtl/mpu_dave.v ../rtl/i2c_master.v mpu6050_model.v && vvp -n sys.vvp   # ~2 min
```

- `tb_pid_core`: 3000 random steps match a bit-exact software model. Also checks P, the
  integral clamp and D separately.
- `tb_tilt`: 2000 random attitudes are within 0.08° of `atan2`. Also checks the gyro step and
  wrap-around at ±180°.
- `tb_pid_rah_app`: the full chain, from the MPU-6050 model over I2C to F_1, angles, PIDs and
  RAH packets, with commands from the "CPU". 17 checks: values, clamps, enable, stream rate,
  dropped-frame flag, stopping the stream.

rah-bit's own FIFO/MIPI blocks are encrypted, so the testbench models the two app FIFOs.
The new `top.v` was elaborated against the real rah-bit sources, with stubs for the
encrypted modules.
