// The core as the firmware sees it: a model of the TLV320ADC6140 sends the strong-ping set (tb/vectors/p_*) bit by bit
// on its serial lines at the real rate, the testbench writes the registers over the MicroBlaze I/O bus like
// fw/main.c, waits for the first ping and compares its headings with the model. Also one byte each way over USB.
module tb_core;
  logic clk = 0, rst = 1;  always #5.086 clk = ~clk;     // 98.304 MHz
  logic [95:0] xm [65536];  logic [95:0] rs [16];  logic [31:0] regs [17];
  initial begin $readmemh("p_x.mem", xm); $readmemh("p_res.mem", rs); $readmemh("p_regs.mem", regs); end

  logic as = 0, rd = 0, wr = 0, rdy;  logic [31:0] addr, wd, rdat;
  logic bclk, fsync, shdnz, sdout = 0, scl_low, sda_low, rd_n, wr_n, d_oe, ah, al, bh, bl;  logic [7:0] d_out;  logic [2:0] led;
  logic rxf_n = 1, txe_n = 0;  logic [7:0] host_byte = 8'h5A;
  acoustics_core dut (.clk, .rst, .io_addr_strobe(as), .io_read_strobe(rd), .io_write_strobe(wr), .io_address(addr), .io_write_data(wd),
                      .io_read_data(rdat), .io_ready(rdy), .adc_bclk(bclk), .adc_fsync(fsync), .adc_shdnz(shdnz), .adc_sdout(sdout),
                      .scl_low, .sda_low, .scl_in(!scl_low), .sda_in(!sda_low), .ft_rxf_n(rxf_n), .ft_txe_n(txe_n), .ft_rd_n(rd_n),
                      .ft_wr_n(wr_n), .ft_d_in(host_byte), .ft_d_out(d_out), .ft_d_oe(d_oe), .hb_ah(ah), .hb_al(al), .hb_bh(bh), .hb_bl(bl), .led);

  // ---- converter: bit j (1..127) of a frame follows the j-th rising BCLK edge after FSYNC, bit 128 comes with the next
  // FSYNC; MSB first, each bit 8 ns after its edge
  int k = 0, bitn = 0;  logic [127:0] fr = '0;
  always @(posedge bclk) begin
    if (fsync) begin
      #8 sdout <= fr[0];                                 // bit 128 of the frame before
      fr = {xm[k][23:0], 8'h00, xm[k][47:24], 8'h00, xm[k][71:48], 8'h00, xm[k][95:72], 8'h00};      // slots 1..4
      k++;  bitn = 1;
    end else if (bitn >= 1 && bitn <= 127) begin #8 sdout <= fr[128 - bitn]; bitn++; end
  end

  // ---- MicroBlaze I/O bus
  task automatic io_w(input logic [7:0] a, input logic [31:0] d);
    @(posedge clk) begin as <= 1; wr <= 1; addr <= {24'hC00000, a}; wd <= d; end
    @(posedge clk) begin as <= 0; wr <= 0; end
    while (!rdy) @(posedge clk);
  endtask
  task automatic io_r(input logic [7:0] a, output logic [31:0] d);
    @(posedge clk) begin as <= 1; rd <= 1; addr <= {24'hC00000, a}; end
    @(posedge clk) begin as <= 0; rd <= 0; end
    while (!rdy) @(posedge clk);
    d = rdat;
  endtask
  // ---- FT2232H: one byte waiting from the host; catch the byte the module writes
  logic [7:0] got = 0;  int nwr = 0;
  always @(negedge rd_n) #30 rxf_n <= 1;
  always @(negedge wr_n) begin got = d_out; nwr++; end

  initial begin
    logic [31:0] v, us_x, us_y, uf_x, uf_y;  static int err = 0;
    repeat (20) @(posedge clk);  rst <= 0;  repeat (20) @(posedge clk);
    io_r(8'h00, v);  if (v !== 32'h41430001) begin $display("MISMATCH id %h", v); err++; end
    io_w(8'h0C, regs[0]);
    for (int h = 0; h < 4; h++) begin io_w(8'h10 + 4*h, regs[1+h]); io_w(8'h20 + 4*h, regs[5+h]); io_w(8'h30 + 4*h, regs[9+h]); io_w(8'h40 + 4*h, regs[13+h]); end
    io_w(8'h04, 32'h9);                                  // converter on
    rxf_n <= 0;                                          // the host sends a byte
    io_w(8'hC4, 32'hA5);                                 // and the module sends one
    do io_r(8'h08, v); while (!v[0]);                     // wait for the first ping
    io_r(8'h54, v);  us_x = 32'($signed(v[21:0]));  io_r(8'h58, us_y);  io_r(8'h5C, uf_x);  io_r(8'h60, uf_y);
    $display("ping: start %0d, heading %.2f deg", 0, $atan2(real'($signed(us_y)), real'($signed(us_x)))*180/3.14159265);
    if ({24'(us_x), 24'(us_y), 24'(uf_x), 24'(uf_y)} !== rs[0]) begin $display("MISMATCH ping 0: %0d %0d", $signed(us_x), $signed(us_y)); err++; end
    io_r(8'hC4, v);  if (v !== {23'b0, 1'b1, host_byte}) begin $display("MISMATCH USB byte in: %h", v); err++; end
    if (nwr != 1 || got !== 8'hA5) begin $display("MISMATCH USB byte out: %0d writes, %h", nwr, got); err++; end
    $display("frames sent: %0d", k);
    if (err == 0) $display("PASS tb_core"); else $display("FAIL tb_core");
    $finish;
  end
endmodule
