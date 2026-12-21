create_clock -period 40.0000 tx_pixel_clk
create_clock -period 20.0000 tx_vga_clk
create_clock -period 40.0000 rx_pixel_clk
create_clock -period 20.0000 axi_clk

set_clock_groups -exclusive -group {rx_pixel_clk axi_clk} -group {tx_pixel_clk tx_vga_clk}

# MPU-6050 / PID app (added)
# I2C pad inputs go through 2-flop synchronisers in F_1 (mpu_top rev 2.1); outputs are slow open-drain pads
set_false_path -from [get_ports {scl_in sda_in}]
set_false_path -to [get_ports {scl_out sda_out scl_oe sda_oe}]
# uncomment if you enable PID_DAC_PINS
# set_false_path -to [get_ports {dac_data[*]}]
