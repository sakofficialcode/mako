// Top level (XC7S50 or XC7S25, FTGB196): 24.576 MHz oscillator -> MMCM -> 98.304 MHz (one clock for everything; 512
// clocks per converter sample), reset, the MicroBlaze MCS (IP 'mcs', fw/main.c in its memory) and the pins
// (constraints/pins.xdc). PINGER, MODEM: which receivers the image holds (scripts/build.tcl sets them).
module acoustics_top #(parameter bit PINGER = 1, MODEM = 1) (
  input  logic       clk_in,                 // 24.576 MHz oscillator
  input  logic       rst_n_in,               // button or supervisor, active low
  output logic       adc_bclk, adc_fsync, adc_shdnz,
  input  logic       adc_sdout,
  inout  wire        i2c_scl, i2c_sda,
  inout  wire  [7:0] ft_d,
  input  logic       ft_rxf_n, ft_txe_n,
  output logic       ft_rd_n, ft_wr_n, ft_siwu_n,
  output logic       hb_ah, hb_al, hb_bh, hb_bl,
  output logic [3:0] led
);
  // ---- clock: VCO 24.576 x 40 = 983.04 MHz, / 10 = 98.304 MHz
  logic clk, clkfb, locked;
  logic clk_mmcm;
  MMCME2_BASE #(.CLKIN1_PERIOD(40.690), .CLKFBOUT_MULT_F(40.0), .DIVCLK_DIVIDE(1), .CLKOUT0_DIVIDE_F(10.0)) u_mmcm (
    .CLKIN1(clk_in), .CLKFBIN(clkfb), .CLKFBOUT(clkfb), .CLKOUT0(clk_mmcm), .LOCKED(locked), .RST(!rst_n_in), .PWRDWN(1'b0),
    .CLKOUT0B(), .CLKOUT1(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(), .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6(), .CLKFBOUTB());
  BUFG u_bufg (.I(clk_mmcm), .O(clk));
  // ---- reset: held until the clock is stable, released synchronously
  logic [3:0] rs = '1;  logic rst;
  always_ff @(posedge clk or negedge locked) if (!locked) rs <= '1; else rs <= {rs[2:0], 1'b0};
  assign rst = rs[3];

  // ---- processor
  logic io_as, io_rs, io_ws, io_rdy;  logic [31:0] io_a, io_wd, io_rd;  logic [3:0] io_be;
  mcs u_mcs (.Clk(clk), .Reset(rst), .IO_addr_strobe(io_as), .IO_address(io_a), .IO_byte_enable(io_be), .IO_read_data(io_rd),
             .IO_read_strobe(io_rs), .IO_ready(io_rdy), .IO_write_data(io_wd), .IO_write_strobe(io_ws));

  // ---- pins
  logic scl_low, sda_low, scl_in, sda_in, d_oe;  logic [7:0] d_out, d_in;
  IOBUF u_scl (.IO(i2c_scl), .I(1'b0), .T(!scl_low), .O(scl_in));       // open drain
  IOBUF u_sda (.IO(i2c_sda), .I(1'b0), .T(!sda_low), .O(sda_in));
  for (genvar i = 0; i < 8; i++) begin : g_d
    IOBUF u_d (.IO(ft_d[i]), .I(d_out[i]), .T(!d_oe), .O(d_in[i]));
  end
  assign ft_siwu_n = 1'b1;
  logic [2:0] led_r;
  assign led = {led_r, locked};

  acoustics_core #(.PINGER(PINGER), .MODEM(MODEM)) u_core (.clk, .rst, .io_addr_strobe(io_as), .io_read_strobe(io_rs), .io_write_strobe(io_ws), .io_address(io_a),
                         .io_write_data(io_wd), .io_read_data(io_rd), .io_ready(io_rdy),
                         .adc_bclk, .adc_fsync, .adc_shdnz, .adc_sdout, .scl_low, .sda_low, .scl_in, .sda_in,
                         .ft_rxf_n, .ft_txe_n, .ft_rd_n, .ft_wr_n, .ft_d_in(d_in), .ft_d_out(d_out), .ft_d_oe(d_oe),
                         .hb_ah, .hb_al, .hb_bh, .hb_bl, .led(led_r));
endmodule
