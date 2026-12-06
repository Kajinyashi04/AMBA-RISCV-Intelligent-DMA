# Rang buoc timing cho fpga_top tren DE2-115
create_clock -name clk50 -period 20.000 [get_ports {CLOCK_50}]
derive_clock_uncertainty

# Nut nhan va LED khong dong bo voi clock, khong can phan tich timing
set_false_path -from [get_ports {KEY[*]}]
set_false_path -to   [get_ports {LEDR[*] LEDG[*]}]
