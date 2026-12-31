# Rang buoc timing cho demo_top tren DE10-Standard
create_clock -name clk50 -period 20.000 [get_ports {CLOCK_50}]
derive_clock_uncertainty

# Nut nhan va LED khong dong bo voi clock, khong can phan tich timing
set_false_path -from [get_ports {KEY[*] SW[*]}]
set_false_path -to   [get_ports {LEDR[*] HEX*}]

# VGA: du lieu doi o canh xuong cua VGA_CLK, DAC chot o canh len, cach nhau 1 clock (20 ns)
set_false_path -to   [get_ports {VGA_*}]

# JTAG (In-System Sources and Probes cua jtag_view), theo SDC mau cua Terasic. Khong dong bo voi clk50.
create_clock -name altera_reserved_tck -period 40.000 [get_ports {altera_reserved_tck}]
set_clock_groups -asynchronous -group [get_clocks {clk50}] -group [get_clocks {altera_reserved_tck}]
