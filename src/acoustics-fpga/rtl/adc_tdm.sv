// TLV320ADC6140 serial interface, the FPGA supplies the clocks (registers: README of acoustics-system, section 1).
// BCLK = 98.304 MHz / 4 = 24.576 MHz, 128 BCLK per frame = 192 kHz, FSYNC high around the first rising BCLK edge of a
// frame, 4 slots of 32 bits, data from the next BCLK on (register 08 = 01), MSB first. The converter changes SDOUT
// after a rising BCLK edge; the FPGA reads it PHASE clocks into the bit (3 = just before the next rising edge).
// Output: the top 24 bits of each slot, once per frame.
module adc_tdm #(parameter int PHASE = 3) (
  input  logic              clk, rst,
  input  logic              run,
  output logic              bclk, fsync,
  input  logic              sdout,
  output logic              x_valid,
  output logic [3:0][23:0]  x
);
  logic [8:0] cnt;  logic [127:0] sh;  logic s1, s2;  logic first;
  wire  [8:0] cs = cnt - 9'd2;                            // the bit in s2 was on the pin two clocks ago
  always_ff @(posedge clk) begin
    x_valid <= 1'b0;
    s1 <= sdout;  s2 <= s1;                               // two flip-flops: the pin is asynchronous to this clock
    cnt <= cnt + 1'b1;
    bclk  <= run && (cnt[1:0] == 2'd3 || cnt[1:0] == 2'd0);          // out: high in clocks 0-1 of each BCLK
    fsync <= run && (cnt == 9'd510 || cnt == 9'd511 || cnt == 9'd0 || cnt == 9'd1);
    if (run && cs[1:0] == 2'(PHASE)) begin
      sh <= {sh[126:0], s2};
      if (cs[8:2] == 7'd0) begin                          // bit 128 (last of slot 4) is read in BCLK 0 of the next frame
        if (!first) begin
          x_valid <= 1'b1;
          x <= {sh[30:7], sh[62:39], sh[94:71], sh[126:103]};         // slots 4..1 into hydrophones 4..1
        end
        first <= 1'b0;
      end
    end
    if (rst || !run) begin cnt <= '0; first <= 1'b1; end
  end
endmodule
