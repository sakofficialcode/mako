# One clock: 24.576 MHz in, 98.304 MHz from the MMCM (derived automatically).
create_clock -name osc -period 40.690 [get_ports clk_in]

# The slow interfaces are asynchronous to the logic on purpose: the converter's data and the FT2232H flags pass two
# flip-flops, I2C is bit-banged by the firmware, the FT2232H strobes are 8 clocks long, BCLK and FSYNC change on
# registered outputs and the converter samples them at 24.576 MHz. So no I/O delays are constrained.
set_false_path -from [get_ports {rst_n_in adc_sdout i2c_scl i2c_sda ft_rxf_n ft_txe_n ft_d[*]}]
set_false_path -to   [get_ports {adc_bclk adc_fsync adc_shdnz i2c_scl i2c_sda ft_d[*] ft_rd_n ft_wr_n ft_siwu_n hb_* led[*]}]
