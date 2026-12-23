// Down-converter (model/fx_ddc.m): x * exp(-j*phase), FIR filter, keep every DEC-th sample.
// Pinger step 1 (dsp/pinger_rx.m: 48 taps, 192 -> 96 kSPS) and modem receiving step 1 (modem_rx.m: 96 taps, 192 -> 48 kSPS).
// Input: 4 hydrophones, 24-bit converter codes. Output: 20-bit I and Q per hydrophone, one unit = 16 codes.
// One multiplier mixes (8 products per sample), one runs the filter (8 x TAPS products per output).
// Needs 8*TAPS + 12 clocks per output: 396 (pinger) of 1024, 780 (modem) of 2048 at 512 clocks per input sample.
module ddc #(
  parameter int    TAPS  = 48,
  parameter int    DEC   = 2,
  parameter int    DEPTH = 64,                    // delay line per stream, >= TAPS + 2*DEC
  parameter string COEF  = "h_p.mem"
) (
  input  logic                    clk, rst,
  input  logic [31:0]             inc,            // f/fs * 2^32
  input  logic                    x_valid,
  input  logic [3:0][23:0]        x,
  output logic                    y_valid,
  output logic [3:0][19:0]        yi, yq
);
  localparam int AW = $clog2(DEPTH);
  logic signed [17:0] h  [TAPS];       initial $readmemh(COEF, h);
  logic signed [23:0] dl [8*DEPTH];                // delay lines, address {stream, time}; stream = {hydrophone, I/Q}
  initial for (int i = 0; i < 8*DEPTH; i++) dl[i] = '0;   // samples before the first one are zero (as in the model)

  // ---- mixer: phase of sample n is n*inc
  logic [31:0] ph;  logic signed [17:0] cs, sn;
  sincos u_nco (.clk, .a(ph[31:20]), .c(cs), .s(sn));
  logic [3:0][23:0] xr;  logic [AW-1:0] wp;  logic [$clog2(DEC)-1:0] dc;
  logic [3:0] mst;  logic [2:0] ms;  logic mv;  logic [2:0] mw;  logic signed [41:0] mp;  logic fir_go;
  logic signed [23:0] ma;  logic signed [17:0] mb;
  always_ff @(posedge clk) begin
    fir_go <= 1'b0;
    if (x_valid) begin xr <= x; mst <= 4'd1; end
    else if (mst != 0 && mst < 4'd4) mst <= mst + 1'b1;          // sincos latency
    else if (mst == 4'd4) begin                                    // 8 products, one per clock
      ma <= $signed(xr[ms[2:1]]);  mb <= ms[0] ? -sn : cs;  mv <= 1'b1;  mw <= ms;
      ms <= ms + 1'b1;  if (ms == 3'd7) mst <= 4'd5;
    end
    else mv <= 1'b0;
    if (mst != 4'd4) mv <= 1'b0;
    mp <= ma * mb;
    if (mst == 4'd5 && !mv) begin                                  // last product written: next sample
      mst <= 4'd0;  ph <= ph + inc;  wp <= wp + 1'b1;
      dc <= (dc == DEC-1) ? '0 : dc + 1'b1;  fir_go <= (dc == 0);
    end
    if (rst) begin ph <= '0; wp <= '0; dc <= '0; mst <= '0; ms <= '0; mv <= 1'b0; end
  end
  // two-stage write: product -> rounded value into the delay line
  logic mv2;  logic [2:0] mw2;
  always_ff @(posedge clk) begin
    mv2 <= mv;  mw2 <= mw;
    if (mv2) dl[{mw2, wp}] <= 24'((mp + 42'sd65536) >>> 17);       // x*exp(-j phase), rounded, 24 bits
    if (rst) mv2 <= 1'b0;
  end

  // ---- filter, at every DEC-th sample: 8 streams x TAPS
  logic f_run;  logic [2:0] fs;  logic [$clog2(TAPS)-1:0] fk;  logic [AW-1:0] fbase;
  logic v1, v2, v3, l1, l2, l3, f1, f2, f3;  logic [2:0] s1, s2, s3;
  logic signed [23:0] d1;  logic signed [17:0] h1;  logic signed [41:0] p2;  logic signed [47:0] acc;
  wire  signed [27:0] yr = 28'((acc + 48'sd2097152) >>> 22);
  wire  signed [19:0] ys = (yr > 28'sd524287) ? 20'sd524287 : (yr < -28'sd524288) ? -20'sd524288 : yr[19:0];
  logic [7:0] got;  logic [3:0][19:0] ti, tq;
  always_ff @(posedge clk) begin
    y_valid <= 1'b0;
    if (fir_go) begin f_run <= 1'b1; fs <= '0; fk <= '0; fbase <= wp - 1'b1; end
    else if (f_run) begin
      if (fk == TAPS-1) begin fk <= '0; fs <= fs + 1'b1; if (fs == 3'd7) f_run <= 1'b0; end
      else fk <= fk + 1'b1;
    end
    d1 <= dl[{fs, AW'(fbase - fk)}];  h1 <= h[fk];  v1 <= f_run;  f1 <= (fk == 0);  l1 <= (fk == TAPS-1);  s1 <= fs;
    p2 <= d1 * h1;  v2 <= v1;  f2 <= f1;  l2 <= l1;  s2 <= s1;
    if (v2) acc <= (f2 ? 48'sd0 : acc) + 48'(p2);
    v3 <= v2 && l2;  s3 <= s2;
    if (v3) begin
      if (s3[0]) tq[s3[2:1]] <= ys; else ti[s3[2:1]] <= ys;
      if (s3 == 3'd7) begin y_valid <= 1'b1; yi <= ti; yq <= tq; yq[3] <= ys; end
    end
    if (rst) begin f_run <= 1'b0; v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0; end
  end
endmodule
