// Cosine and sine of a * 2*pi/4096, 18 bits (full scale 131071), from a quarter-period table (model/fx_sincos.m).
// Latency 3 clocks. The table's last entry (1024, the peak) is a constant, so the rest fits one 18 Kb block RAM.
module sincos (
  input  logic               clk,
  input  logic [11:0]        a,
  output logic signed [17:0] c, s
);
  logic [17:0] rom [0:1023];
  initial $readmemh("qsin.mem", rom);
  localparam logic [17:0] PEAK = 18'h1FFFF;                             // entry 1024 (model/fx_const.m), not in qsin.mem

  function automatic logic [10:0] qaddr(input logic [11:0] x);          // odd quadrants run backwards
    return x[10] ? 11'(11'd1024 - {1'b0, x[9:0]}) : {1'b0, x[9:0]};
  endfunction

  wire  [11:0] ac = a + 12'd1024;                                        // cos(x) = sin(x + quarter)
  logic [10:0] as1, ac1;
  logic        ns1, nc1, ns2, nc2, ts2, tc2;
  logic [17:0] rs2, rc2;
  always_ff @(posedge clk) begin
    as1 <= qaddr(a);  ac1 <= qaddr(ac);  ns1 <= a[11];  nc1 <= ac[11];
    rs2 <= rom[as1[9:0]];  rc2 <= rom[ac1[9:0]];  ns2 <= ns1;  nc2 <= nc1;  ts2 <= as1[10];  tc2 <= ac1[10];
    s <= ns2 ? -$signed(ts2 ? PEAK : rs2) : $signed(ts2 ? PEAK : rs2);
    c <= nc2 ? -$signed(tc2 ? PEAK : rc2) : $signed(tc2 ? PEAK : rc2);
  end
endmodule
