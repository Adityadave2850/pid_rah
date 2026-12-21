# MPU-6050 tilt sensor → PID controller on an FPGA
This project is made to implement a drone processor/ co-processor system on Vicharak's vaaman single board computer but cna be use on any FPGA/ SoC platform for drone and self balancing system design

It reads a cheap MPU-6050 motion sensor, figures out how much the sensor is tilted, and then works out
"how hard should I push to get back to where I want to be?". That push comes out as a simple number
from **0 to 255**, ready to feed into a DAC, a servo driver or a motor speed controller.

It was built for the **Vicharak Vaaman** board, where the FPGA and the main processor (the ARM chip
running Linux) talk to each other over a link called **RAH**. A small C program on the processor shows
you live numbers and lets you change the controller settings while it's running.

Don't have a Vaaman? No problem. There's a section further down on **running it on any other FPGA**,
with a ready-made top file that needs no processor at all.

---

## Contents


1. [What you need](#2-what-you-need)
2. [What's in the folder](#3-whats-in-the-folder)
3. [How one sensor reading travels through the design](#4-how-one-sensor-reading-travels-through-the-design)
4. [Running it on Vaaman, step by step](#5-running-it-on-vaaman-step-by-step)
5. [Tuning: changing the gains](#6-tuning-changing-the-gains)
6. [Running it on any other FPGA (no RAH)](#7-running-it-on-any-other-fpga-no-rah)
7. [Running the simulations (Icarus Verilog)](#8-running-the-simulations-icarus-verilog)
8. [Changing the design](#9-changing-the-design)
9. [Message format reference](#10-message-format-reference)
10. [Something's not working?](#11-somethings-not-working)

---



## 1. What you need

**Hardware**
- An MPU-6050 board (the common "GY-521" one is fine).
- 4 wires: **3.3 V, GND, SCL, SDA**. Tie the sensor's **AD0 pin to GND** (that sets its address to 0x68).
- Pull-up resistors on SCL and SDA (2.2k to 4.7k to 3.3 V) if your sensor board doesn't have them already.
- Either a **Vicharak Vaaman** board, or any other FPGA board with a 3.3 V pin header.
- Optional: an 8-bit DAC, servo driver or ESC to actually move something.

> ⚠️ Use **3.3 V**, not 5 V, for the sensor's I2C lines. FPGA pins don't like 5 V.

**Software**
- On Vaaman: Efinity (for the FPGA) and the Vaaman's own Linux (for the C program).
- On another FPGA: your vendor's tool (Vivado, Quartus, Gowin, Yosys/nextpnr, Efinity...).
- For simulation: [Icarus Verilog](https://steveicarus.github.io/iverilog/) (`sudo apt install iverilog` on Ubuntu/Debian).

---

## 2. What's in the folder

```
pid_rah/
├── README.md                ← you are here
├── rtl/                     ← the hardware design (Verilog)
│   ├── i2c_master.v         talks I2C on the SCL/SDA wires
│   ├── mpu_dave.v           sets up the MPU-6050 and reads it every 8 ms
│   ├── mpu_top_rev2_1.v     wraps the two above (module name: F_1)
│   ├── tilt_estimator.v     turns raw sensor numbers into roll and pitch angles
│   ├── pid_core.v           one PID controller (reusable on its own)
│   ├── pid_rah_app.v        3 PIDs + settings storage + "send data to the CPU" logic
│   ├── top.v                Vaaman top file (rah-bit's top.v with our app plugged in)
│   ├── rah_var_defs.vh      tells rah-bit we have 1 app, with ID 1
│   └── constraints.sdc      timing rules for Efinity
├── sw/                      ← the program that runs on the Vaaman's processor
│   ├── Makefile
│   └── src/pid_rah.c
├── sim/                     ← tests you can run on your PC
│   ├── mpu6050_model.v      a fake MPU-6050 for simulation
│   ├── tb_pid_core.v        tests the PID maths
│   ├── tb_tilt.v            tests the angle maths
│   └── tb_pid_rah_app.v     tests the whole chain, sensor to output
└── generic/                 ← for any FPGA that isn't a Vaaman
    ├── pid_standalone_top.v top file with fixed settings + optional UART
    ├── tb_pid_standalone.v  test for that top file
    └── pid_uart.py          PC script to change settings over the UART
```

The sensor files (`i2c_master.v`, `mpu_dave.v`, `mpu_top_rev2_1.v`) are the already-tested MPU-6050
reader. The new pieces are `tilt_estimator.v`, `pid_core.v` and `pid_rah_app.v`.

---

## 3. How one sensor reading travels through the design

Here's the whole trip, every 8 ms (125 times a second):

```
 ┌───────────┐  I2C   ┌──────────────┐ raw numbers ┌────────────────┐ roll, pitch ┌───────────────┐
 │ MPU-6050  │──────► │ F_1          │───────────► │ tilt_estimator │───────────► │ 3 x pid_core  │──► 3 DAC values
 │ (sensor)  │ SCL/SDA│ (I2C reader) │ accel, gyro │ (angle maths)  │             │ (the PIDs)    │    (0..255)
 └───────────┘        └──────────────┘ temperature └────────────────┘             └───────┬───────┘
                                                                                          │
                                         settings in (gains, setpoints...)                │ live numbers out
                                                     ▲                                    ▼
                                            ┌────────┴────────────────────────────────────────┐
                                            │ pid_rah_app   ◄──── RAH link ────►   CPU running │
                                            │                                       pid_rah.c  │
                                            └─────────────────────────────────────────────────┘
```

Step by step:

1. **Read the sensor.** `F_1` asks the MPU-6050 for 14 bytes over I2C: acceleration on 3 axes,
   temperature, and turning speed on 3 axes. It does this every 8 ms, at 100 kHz I2C speed.
2. **Work out the tilt.** `tilt_estimator` does two things and blends them:
   - From the **accelerometer** it finds which way gravity points, which gives the angle. This is
     accurate over time but jumpy when things shake.
   - From the **gyroscope** it adds up how much the sensor turned. This is smooth but slowly drifts.
   - It mixes them, about 98.4% gyro and 1.6% accelerometer (this is called a "complementary filter").
     You get smooth angles that don't drift. Angles come out in hundredths of a degree, so 1843 = 18.43°.
3. **Pick what each PID watches.** Each of the 3 PID channels picks one input (its "source"):
   by default channel 0 watches **roll**, channel 1 watches **pitch**, channel 2 watches **gyro_z**
   (spin speed around the vertical axis). You can switch any channel to any of 9 sources.
4. **Run the PID.** Each channel works out `error = setpoint - measurement` and then
   `u = Kp·error + Ki·(sum of errors) + Kd·(change in error)`, keeps `u` inside its limits,
   and makes `DAC value = u + offset`, clamped to 0..255.
5. **Send it out.** The DAC values are on FPGA wires (so you can drive real pins), and a copy of
   everything (raw sensor, angles, u, DAC values, errors) goes to the processor over RAH so you can watch it.
6. **Listen for new settings.** Any time, the processor can send a new gain, setpoint, limit, etc.
   It takes effect from the next reading.

---

## 4. Running it on Vaaman, step by step

This was built against **rah-bit 1.4.0** (github.com/vicharak-in/rah-bit, commit 0de333d, Oct 2026).

### Step 1: Wire up the sensor

| MPU-6050 | Vaaman |
|---|---|
| VCC | 3.3 V |
| GND | GND |
| SCL | the FPGA GPIO you'll call `scl` |
| SDA | the FPGA GPIO you'll call `sda` |
| AD0 | GND |

Pick two free FPGA pins on the Vaaman header (check Vicharak's Vaaman pinout for which header pin is
which FPGA ball). If you already had the MPU-6050 reader working on its own, **use the same two pins**.

### Step 2: Get rah-bit and drop our files in

```bash
git clone https://github.com/vicharak-in/rah-bit
```

Then copy **everything in our `rtl/` folder** into the rah-bit repo's `rtl/` folder. Say yes to
overwriting. This replaces three of rah-bit's files with ours: `top.v`, `rah_var_defs.vh` and
`constraints.sdc`.

### Step 3: Open the project in Efinity and add the files

1. Open `rah.xml` (in the rah-bit repo) in Efinity.
2. In the project's design file list, add these six files:
   `pid_core.v`, `tilt_estimator.v`, `pid_rah_app.v`, `mpu_top_rev2_1.v`, `mpu_dave.v`, `i2c_master.v`.
3. You'll see rah-bit's `example.v` and `uart.v` are still in the list. Just leave them. They're not
   used anymore and don't hurt anything.

### Step 4: Add the SCL and SDA pins in Interface Designer

Efinity needs to know about the two I2C pins. Open **Interface Designer** (the file is `rah.peri.xml`).

1. Add a new **GPIO** block. Name it `scl`.
   - Mode: **inout** (it needs to both send and listen).
   - Pin names: input = `scl_in`, output = `scl_out`, output enable = `scl_oe`.
   - Package pin: the pin you wired SCL to.
2. Do the same for a block called `sda` with `sda_in`, `sda_out`, `sda_oe`.
3. Leave `uart_rx_pin` / `uart_tx_pin` alone. (Our design just holds TX high.)
4. Save, and let Interface Designer regenerate its files.

> The names must match exactly, because `top.v` has ports with these names.

**Optional: put channel 0's DAC value on real pins.** Add this line to `rah_var_defs.vh`:

```verilog
`define PID_DAC_PINS
```

Then add an 8-bit **output** GPIO bus called `dac_data` (bits 7 down to 0) in Interface Designer, and
uncomment the `dac_data` line at the bottom of `constraints.sdc`. Hook those 8 pins to your DAC.
(All 3 channels exist inside `top.v` as `pid_dac` if you want more pins.)

### Step 5: Build and load

1. Click **Compile** in Efinity (synthesis → place & route → bitstream).
2. Check the timing report. The clock to look at is `axi_clk` (50 MHz, 20 ns). It should pass.
3. Program the Vaaman with the new bitstream, the same way you load any rah-bit design.

A couple of things that are already handled for you:
- Everything in our part runs on `axi_clk` at 50 MHz, the same speed the I2C reader was tested at,
  so the I2C clock lands at exactly 100 kHz.
- Our part is held in reset until the clock is stable (`PllLocked[1]`), so it starts cleanly.

### Step 6: Set up the processor side (one time)

On the Vaaman's Linux:

```bash
sudo vicharak-config          # turn on FPGA communication (the overlay), then reboot
sudo apt update
sudo apt install rah-service  # installs the RAH service and the librah library
```

### Step 7: Build and run the C program

Copy the `sw/` folder onto the Vaaman, then:

```bash
cd sw
make                  # builds bin/pid_rah
sudo ./bin/pid_rah    # needs sudo to talk to RAH
```

You should see about 10 lines per second like this:

```
#118  acc  -2000   5000  15000  gyro  0  0  -300  T 40.2C  roll 18.43 pitch 7.21 | ch0 roll u -18 DAC 110 err -18.43deg | ch1 pitch ... | ch2 gyro_z ...
```

Reading that line:
- `#118`: frame counter (counts 0 to 255 and wraps around).
- `acc` / `gyro`: raw sensor numbers. `T`: chip temperature.
- `roll` / `pitch`: the tilt angles in degrees.
- For each channel: what it follows, `u` (the PID's answer), the `DAC` value (0..255), and the `err`or.
- If something's wrong you'll see a tag like `[sensor not ready]`, `[I2C ERROR]` or `[frames dropped]`.

Handy options:

| Run it like this | What it does |
|---|---|
| `sudo ./bin/pid_rah` | prints 10 lines per second |
| `sudo ./bin/pid_rah -a` | prints every frame (125 lines per second) |
| `sudo ./bin/pid_rah -r 2` | prints 2 lines per second |
| `sudo ./bin/pid_rah -k` | keeps whatever settings the FPGA already has |

Without `-k`, the program sends its own settings to the FPGA when it starts, so both sides always agree.
Press **Enter** on an empty line to pause/resume the scrolling, so you can type comfortably.

### Step 8: Change settings while it runs

Just type a command and press Enter. Type `help` to see them all.

```
kp 0 0.05          # channel 0: Kp = 0.05
ki 0 0.0004        # channel 0: Ki (per sample, see section 6)
kd 0 0.5           # channel 0: Kd (per sample, see section 6)
sp 0 5             # channel 0: setpoint = 5 degrees
src 2 gyro_x       # channel 2 now follows gyro_x
lim 0 -127 127     # channel 0: keep u between -127 and 127
ilim 0 50          # channel 0: limit how big the "I" part can grow
ofs 0 128          # channel 0: DAC value = u + 128 (clamped to 0..255)
off 1              # turn channel 1 off (its DAC value sits at the offset)
on 1               # turn it back on
clr 0              # reset channel 0's built-up "I" part
stream 5           # FPGA only sends every 5th frame (less CPU load)
rate 2             # only print 2 lines per second
show               # print all current settings
quit
```

Sources you can use with `src`: `accel_x accel_y accel_z gyro_x gyro_y gyro_z roll pitch temp`.
For `roll` and `pitch` the setpoint is in degrees. For everything else it's the raw sensor number.

**Settings when nothing has been changed** (what the FPGA does right after power-up):
Kp 0.01, Ki 0, Kd 0, setpoint 0, u limits -127..127, I limit 100, offset 128, all channels on,
channel 0 = roll, channel 1 = pitch, channel 2 = gyro_z, sending every frame.
With Kp 0.01, each degree of roll error moves the DAC value by about 1.

---

## 5. Tuning: changing the gains

### What the three gains do

Think of balancing a broom on your hand:

- **Kp (proportional)**: "how far off am I *right now*?" Bigger Kp = stronger push. Too big and it
  overshoots and wobbles.
- **Ki (integral)**: "have I been off for a *while*?" Fixes small errors that never quite go away
  (like a steady lean). Too big and it slowly swings back and forth.
- **Kd (derivative)**: "how *fast* is the error changing?" Acts like a brake that calms wobbles.
  Too big and it gets twitchy from sensor noise.

### A simple way to tune

1. Set `ki` and `kd` to 0. Start with a small `kp`.
2. Raise `kp` until it reacts nicely but starts to wobble a little. Then back off a bit.
3. Add some `kd` to calm the wobble.
4. If it settles slightly off the setpoint, add a tiny bit of `ki`. Use `ilim` to stop the I part from
   building up too much (that's called "windup").

### Why Ki and Kd are "per sample"

The FPGA runs the PID once every 8 ms (`dt = 0.008 s`). To keep the hardware simple, Ki and Kd are
entered **already adjusted for that 8 ms**:

- `ki` you type = your Ki × 0.008. Example: Ki of 0.05 per second → type `ki 0 0.0004`.
- `kd` you type = your Kd ÷ 0.008. Example: Kd of 0.004 seconds → type `kd 0 0.5`.

If you just tune by feel, ignore this and turn the knobs until it behaves.

The smallest gain step is 1/65536 (about 0.000015). The program warns you if you go below that.

### Picking the DAC setup for your actuator

| You're driving... | Use | What happens |
|---|---|---|
| A servo, or anything that goes both ways | `ofs 0 128` and `lim 0 -127 127` | Zero error gives 128 (the middle). Pushing one way goes toward 0, the other way toward 255. |
| A BLDC motor ESC / one-direction speed | `ofs 0 0` and `lim 0 0 255` | Zero error gives 0. You can put a base throttle in `ofs`. |

---

## 6. Running it on any other FPGA (no RAH)

RAH only exists on the Vaaman, but the actual work (I2C reader, tilt maths, PIDs) is plain Verilog
that runs on any FPGA. The only RAH-specific bits are `top.v` and `rah_var_defs.vh`. Skip those two.

The PID app normally gets its settings from the processor through a small "mailbox" and sends its
live numbers back the same way. On another board, `generic/pid_standalone_top.v` fills that mailbox for you:

- **Fixed settings:** at every power-up or reset it loads your settings from a small table in the file.
  No processor, no PC, nothing else needed.
- **UART (optional):** plug a USB-serial cable in and you can change settings live from a PC,
  and see the same live numbers. It uses the exact same 6-byte messages as the RAH version.

It's been tested in simulation: boot-table settings, UART commands in, live data out, and the
no-UART mode (`generic/tb_pid_standalone.v`, 10 checks, all pass). It hasn't been on real hardware yet.

### Step 1: Add these files to your project

```
generic/pid_standalone_top.v   ← make this your top module
rtl/pid_rah_app.v
rtl/pid_core.v
rtl/tilt_estimator.v
rtl/mpu_top_rev2_1.v
rtl/mpu_dave.v
rtl/i2c_master.v
```

### Step 2: Set the parameters at the top of `pid_standalone_top.v`

| Parameter | Default | What to set |
|---|---|---|
| `CLK_HZ` | 50_000_000 | Your board's clock in Hz. I2C speed (100 kHz) and the 125 Hz reading rate follow this automatically. |
| `USE_UART` | 1 | 1 = settings can be changed over UART. 0 = fixed settings only. |
| `BAUD` | 115_200 | UART speed. |
| `NUM_CH` | 3 | Number of PID channels (1 to 8). |

Clocks between about 10 and 100 MHz are fine. At 115200 baud the clock needs to be at least about 10 MHz.

### Step 3: Put your settings in the boot table

Near the top of the file there's a little table called `boot_cmd`. Each line is one setting:

```verilog
5'd0: boot_cmd = {8'h01, 8'd0,  32'sd3277};  // ch0 Kp = 0.05
5'd3: boot_cmd = {8'h04, 8'd0,  32'sd0};     // ch0 setpoint = 0.00 deg
```

The format is `{command, channel, value}`. The commands are listed in [section 10](#10-message-format-reference).
How to work out the value:
- **Gains**: gain × 65536, rounded. 0.01 → 655, 0.05 → 3277, 0.1 → 6554, 1.0 → 65536.
- **Roll/pitch setpoint**: degrees × 100. 5° → 500, -2.5° → -250.
- **Everything else**: the plain number.

Keep the lines numbered 0, 1, 2... with no gaps. `N_BOOT` must be the total number of settings,
**counting** the `default` line at the end (that one switches the data stream on or off). The file
ships with lines 0 to 6 plus the default line, so `N_BOOT = 8`. Add a line 7 and it becomes 9. (Max 31.)
Anything you don't list keeps the power-up default from [Step 8 above](#step-8-change-settings-while-it-runs).

### Step 4: Pins

| Port | Direction | Connect to |
|---|---|---|
| `clk` | in | board clock |
| `rst` | in | a button (active high). No button? Tie it to 0. |
| `scl`, `sda` | inout | the MPU-6050, **with pull-ups to 3.3 V** |
| `dac0[7:0]` | out | channel 0's DAC value, e.g. an R-2R ladder or a parallel DAC |
| `dac_all` | out | all channels, channel n on bits `[8n+7 : 8n]` |
| `led` | out | an LED. It is **active low** and blinks while sensor readings arrive. |
| `uart_rx`, `uart_tx` | in / out | USB-serial cable TX/RX (3.3 V). Tie `uart_rx` high if unused. |

The I2C pins work like this: the FPGA only ever pulls the line **low** or lets go of it, and the
pull-up resistor makes it high. That's how I2C is supposed to work. The top file does this with
`assign scl = scl_oe ? scl_out : 1'bz;`, which every FPGA tool understands. Set the pins to 3.3 V
(LVCMOS33) in your pin constraints file. You can also switch on the FPGA's internal pull-ups, but
they're weak, so still use real resistors.

### Step 5: Build, load, and watch the LED

Build with your vendor tool and load it. After a fraction of a second the LED should start blinking.
That means the sensor is being read. Your DAC pins now follow the tilt.

### Step 6 (UART only): Talk to it from a PC

```bash
pip install pyserial
python3 generic/pid_uart.py /dev/ttyUSB0              # just watch the live numbers
python3 generic/pid_uart.py /dev/ttyUSB0 kp 0 0.05    # change a gain, then watch
python3 generic/pid_uart.py COM5 sp 0 10              # Windows: COM port names work too
```

The commands are the same as the Vaaman program (`kp`, `ki`, `kd`, `sp`, `src`, `lim`, `ilim`, `ofs`,
`on`, `off`, `clr`, `stream`). Settings sent over UART are lost on reset; the boot table is what loads
at power-up. Note that `pid_uart.py`'s `sp` assumes the channel follows roll or pitch (degrees).

Want to write your own PC program, in any language? Each command is 6 bytes, sent in this order:
`command, channel, value (4 bytes, biggest byte first)`. In Python:
`port.write(struct.pack(">BBi", 0x01, 0, 3277))`. Send the 6 bytes together; if the line goes quiet for
20 ms halfway through, the FPGA throws away the half command and starts fresh.
The data coming back is described in [section 10](#10-message-format-reference).

At 115200 baud, sending every frame uses about half the UART's capacity with 3 channels, so it keeps up.
With more channels or a slower baud rate, use `stream 2` or higher.

### Even simpler: use the cores on their own

If you don't need the settings mailbox at all, you can wire the cores up directly:
`F_1` → `tilt_estimator` → `pid_core`, with the gains as plain constants or switches.
`pid_core.v` is a general-purpose PID with no ties to the sensor, so you can reuse it for anything
(temperature, motor speed...). Just pulse its `sample` input once per reading. Look at how
`pid_rah_app.v` connects them for a working example.

### Things to know on other FPGAs

- The power-up settings rely on Verilog `initial` values. Xilinx, Intel/Altera, Lattice, Gowin and
  Efinix all support that. (Some ASIC-style flows don't, but the boot table sets everything important anyway.)
- If you change how often the sensor is read or the gyro range, update `GYRO_K` (see [section 9](#9-changing-the-design)).

---

## 7. Running the simulations (Icarus Verilog)

You can test everything on your PC without any hardware. Install Icarus (`sudo apt install iverilog`),
then:

```bash
cd sim

# 1. The PID maths (a few seconds)
iverilog -g2012 -o pid.vvp tb_pid_core.v ../rtl/pid_core.v && vvp -n pid.vvp

# 2. The angle maths (a few seconds)
iverilog -g2012 -o tilt.vvp tb_tilt.v ../rtl/tilt_estimator.v && vvp -n tilt.vvp

# 3. The whole chain: fake sensor -> I2C -> angles -> PIDs -> RAH messages (about 2 minutes)
iverilog -g2012 -o sys.vvp tb_pid_rah_app.v ../rtl/pid_rah_app.v ../rtl/pid_core.v \
    ../rtl/tilt_estimator.v ../rtl/mpu_top_rev2_1.v ../rtl/mpu_dave.v ../rtl/i2c_master.v \
    mpu6050_model.v && vvp -n sys.vvp
```

And the any-FPGA top file (about 10 seconds):

```bash
cd generic
iverilog -g2012 -o sa.vvp tb_pid_standalone.v pid_standalone_top.v ../rtl/pid_rah_app.v \
    ../rtl/pid_core.v ../rtl/tilt_estimator.v ../rtl/mpu_top_rev2_1.v ../rtl/mpu_dave.v \
    ../rtl/i2c_master.v ../sim/mpu6050_model.v && vvp -n sa.vvp
```

Each one ends with a line starting with **PASS** if everything is fine. (Icarus may print a few
"sorry" or warning lines while compiling, and the fake sensor prints the settings it receives; that's normal.)

What each test checks:
- **tb_pid_core**: 3000 random steps match a software copy of the PID maths exactly. It also checks
  P, the I limit and D one at a time.
- **tb_tilt**: 2000 random tilts come out within 0.08° of the exact answer. It also checks the gyro
  and the wrap-around at ±180°.
- **tb_pid_rah_app**: the full chain with a fake MPU-6050 and a fake "CPU". 17 checks: values,
  limits, on/off, stream rate, the dropped-frame warning and stopping the stream.
- **tb_pid_standalone**: the any-FPGA top: boot-table settings, UART commands, data sent back over
  UART, and the no-UART version.

> Why fake RAH parts? Some of rah-bit's own blocks are encrypted, so the test copies how the two
> RAH mailboxes behave instead. The Vaaman `top.v` was also checked to compile against the real
> rah-bit files (with stand-ins for the encrypted ones).

---

## 8. Changing the design

| You want to... | Change this |
|---|---|
| More or fewer PID channels | `PID_CHANNELS` in `top.v` (1 to 8). The C program figures out the count by itself. On other FPGAs: `NUM_CH`. |
| Read the sensor faster/slower, or change the gyro range | `READ_PERIOD_CYCLES` (in `F_1`) or the gyro setting in `mpu_dave.v`. Then update `GYRO_K` passed to `pid_rah_app`. The formula is at the top of `tilt_estimator.v`: `GYRO_K = 100 × dt ÷ (gyro counts per °/s) × 65536`. For 125 Hz and ±250°/s that's 400. Also change `dt` in your Ki/Kd maths. |
| Trust the gyro more or less | `ALPHA_SHIFT` in `tilt_estimator.v`. 6 = 98.4% gyro. 5 = 96.9% gyro (follows the accelerometer faster, but more jitter). |
| More precise gains | `FRAC` (number of fraction bits, default 16). The C program and Python script assume 16. |
| Use sensor address 0x69 | Tie AD0 high and change `MPU_ADDR` in `mpu_dave.v` to `7'h69`. |

The sensor is set up for: ±2 g accelerometer, ±250 °/s gyro, 44 Hz built-in filter (see `mpu_dave.v`).

---

## 9. Message format reference

This is the "language" the processor (or PC over UART) and the FPGA use. You only need this if you
want to write your own program. Every message is **6 bytes** (48 bits), sent **biggest byte first**.
That's the same byte order `rah_write` / `rah_read` use.

### Settings: processor → FPGA

Each setting is one message: `[command] [channel] [value: 4 bytes, signed]`

| Command | Sets | Value |
|---|---|---|
| `0x01` | Kp | gain × 65536 |
| `0x02` | Ki (per sample) | gain × 65536 |
| `0x03` | Kd (per sample) | gain × 65536 |
| `0x04` | setpoint | in the source's units (roll/pitch: hundredths of a degree) |
| `0x05` | source (what this channel watches) | 0 accel_x, 1 accel_y, 2 accel_z, 3 gyro_x, 4 gyro_y, 5 gyro_z, 6 roll, 7 pitch, 8 temp |
| `0x06` | lowest allowed u | -32768 .. 32767 |
| `0x07` | highest allowed u | -32768 .. 32767 |
| `0x08` | I limit | 0 .. 65535 (in u units) |
| `0x09` | DAC offset | DAC value = clamp(u + offset, 0, 255) |
| `0x0A` | on/off | 1 = on, 0 = off (off: u = 0 and DAC value = offset) |
| `0x0B` | clear the I part | value ignored |
| `0x10` | how often to send data | send every Nth frame, 0 = stop sending. Channel ignored. |

Example: "set channel 0's Kp to 0.05" → `01 00 00 00 0C CD` (0.05 × 65536 = 3277 = 0x0CCD).

### Live data: FPGA → processor

For every frame it sends, the FPGA sends **4 + (number of channels)** messages in a row:

| Message | Bytes (each number below is 2 bytes, signed, unless it says otherwise) |
|---|---|
| Header | `A5` (1 byte, marks the start), frame counter (1 byte), status (1 byte), number of channels (1 byte), temperature |
| Accelerometer | accel_x, accel_y, accel_z |
| Gyroscope | gyro_x, gyro_y, gyro_z |
| Angles | roll, pitch (hundredths of a degree), then 2 zero bytes |
| Channel n (one each) | `C0 + n` (1 byte, so channel 0 = `C0`), DAC value (1 byte), u, error |

Temperature in °C = raw ÷ 340 + 36.53.

**Status byte**, bit by bit:

| Bit | Means when it's 1 |
|---|---|
| 0 | sensor is set up and running |
| 1 | I2C error (sensor not answering) |
| 2 | some frames were skipped because the reader wasn't keeping up |
| 3..7 | channel 0..4 is on |

If you lose your place in the stream, skip bytes until you see `A5`, and check that the channel
messages start with `C0`, `C1`, ... That's exactly what both `pid_rah.c` and `pid_uart.py` do.

---

## 10. Something's not working?

| What you see | Try this |
|---|---|
| `[sensor not ready]` or `[I2C ERROR]` | Check the 4 wires, that the sensor has 3.3 V, that AD0 is on GND, and that SCL/SDA have pull-ups. Check the pin names in Interface Designer. Swapped SCL/SDA is a classic. |
| `run as root (sudo)` | Run the program with `sudo`. |
| "versions do not match" warning | Your FPGA's rah-bit version and the installed `rah-service` differ. Update one to match the other. |
| No lines at all | Is the new bitstream loaded? Is FPGA communication on in `vicharak-config`? Did someone send `stream 0`? Type `stream 1`. |
| `[frames dropped]` | The processor isn't reading fast enough. Use `stream 2` (or higher), or `rate 2`. |
| Roll reads around ±180° when flat | The sensor is mounted upside down. Flip it, or set the setpoint to the angle it reads when it's where you want it. |
| Angle slowly creeps | Some gyro drift is normal; the accelerometer pulls it back. Keep the sensor still for a second after power-up. |
| Output shakes / oscillates | Lower `kp`, add a little `kd`, or lower `ki`. |
| Output stuck at 0 or 255 | It's at its limit. Check `lim`, `ofs`, the sign of your gains, and the setpoint. If the I part is stuck, use `clr` or a smaller `ilim`. |
| Other FPGA: LED never blinks | Check `CLK_HZ` matches your clock, the I2C pins are 3.3 V with pull-ups, and `rst` isn't held high. |
| Other FPGA: garbage on the UART | Check `BAUD` and `CLK_HZ`, and that the cable is 3.3 V. The Python script uses 115200. |

Happy balancing! 🎯
