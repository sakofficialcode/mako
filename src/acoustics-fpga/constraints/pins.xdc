# Pins for the XC7S50-1FTGB196. ARBITRARY: the board is not laid out yet, so these are valid pins chosen for the
# build only. Replace them with the schematic's pins before making a board.
# Bank 34 at 1.8 V: oscillator, converter (TLV320ADC6140 I/O at 1.8 V), reset.
# Bank 14 at 3.3 V: FT2232H channel B, H-bridge gate driver, LEDs.

set_property -dict {PACKAGE_PIN G4 IOSTANDARD LVCMOS18} [get_ports clk_in]        ;# 24.576 MHz, clock-capable (MRCC)
set_property -dict {PACKAGE_PIN B3 IOSTANDARD LVCMOS18} [get_ports rst_n_in]
set_property -dict {PACKAGE_PIN A2 IOSTANDARD LVCMOS18} [get_ports adc_bclk]
set_property -dict {PACKAGE_PIN A3 IOSTANDARD LVCMOS18} [get_ports adc_fsync]
set_property -dict {PACKAGE_PIN A4 IOSTANDARD LVCMOS18} [get_ports adc_sdout]
set_property -dict {PACKAGE_PIN A5 IOSTANDARD LVCMOS18} [get_ports adc_shdnz]
set_property -dict {PACKAGE_PIN B1 IOSTANDARD LVCMOS18} [get_ports i2c_scl]
set_property -dict {PACKAGE_PIN B2 IOSTANDARD LVCMOS18} [get_ports i2c_sda]

set_property -dict {PACKAGE_PIN A10 IOSTANDARD LVCMOS33} [get_ports {ft_d[0]}]
set_property -dict {PACKAGE_PIN A12 IOSTANDARD LVCMOS33} [get_ports {ft_d[1]}]
set_property -dict {PACKAGE_PIN A13 IOSTANDARD LVCMOS33} [get_ports {ft_d[2]}]
set_property -dict {PACKAGE_PIN B10 IOSTANDARD LVCMOS33} [get_ports {ft_d[3]}]
set_property -dict {PACKAGE_PIN B11 IOSTANDARD LVCMOS33} [get_ports {ft_d[4]}]
set_property -dict {PACKAGE_PIN B12 IOSTANDARD LVCMOS33} [get_ports {ft_d[5]}]
set_property -dict {PACKAGE_PIN B13 IOSTANDARD LVCMOS33} [get_ports {ft_d[6]}]
set_property -dict {PACKAGE_PIN B14 IOSTANDARD LVCMOS33} [get_ports {ft_d[7]}]
set_property -dict {PACKAGE_PIN C10 IOSTANDARD LVCMOS33} [get_ports ft_rxf_n]
set_property -dict {PACKAGE_PIN C11 IOSTANDARD LVCMOS33} [get_ports ft_txe_n]
set_property -dict {PACKAGE_PIN C12 IOSTANDARD LVCMOS33} [get_ports ft_rd_n]
set_property -dict {PACKAGE_PIN D10 IOSTANDARD LVCMOS33} [get_ports ft_wr_n]
set_property -dict {PACKAGE_PIN D12 IOSTANDARD LVCMOS33} [get_ports ft_siwu_n]
set_property -dict {PACKAGE_PIN M10 IOSTANDARD LVCMOS33} [get_ports hb_ah]
set_property -dict {PACKAGE_PIN M11 IOSTANDARD LVCMOS33} [get_ports hb_al]
set_property -dict {PACKAGE_PIN M12 IOSTANDARD LVCMOS33} [get_ports hb_bh]
set_property -dict {PACKAGE_PIN M13 IOSTANDARD LVCMOS33} [get_ports hb_bl]
set_property -dict {PACKAGE_PIN P10 IOSTANDARD LVCMOS33} [get_ports {led[0]}]
set_property -dict {PACKAGE_PIN P11 IOSTANDARD LVCMOS33} [get_ports {led[1]}]
set_property -dict {PACKAGE_PIN P12 IOSTANDARD LVCMOS33} [get_ports {led[2]}]
set_property -dict {PACKAGE_PIN P13 IOSTANDARD LVCMOS33} [get_ports {led[3]}]

set_property PULLUP true [get_ports {i2c_scl i2c_sda}]          ;# the board needs real pull-ups; these are weak
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property CFGBVS VCCO [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
