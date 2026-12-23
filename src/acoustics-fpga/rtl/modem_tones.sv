// Tone energies over 6 ms windows (288 samples at 48 kSPS), receiving steps 2 and 6 of modem_rx.m (band_noise.m,
// function tones; model/fx_tones.m). One engine, two kinds of job:
//   block:  every 288 samples, all 40 tones (10 sub-bands x 4), per hydrophone: the noise measurement. The sum over
//           the 4 tones of each sub-band is kept for the last 64 blocks, for the receiver, and the sum over the
//           hydrophones goes to the firmware (hop mask);
//   symbol: on request, the 4 tones of one sub-band at a given start: E(t) = sum over hydrophones of P x weight / 2^16.
// X = sum of round(window(n) y(n) / 2^17) exp(-2 pi j (2m-39) n / 192), rounded to 2^23; P = |X|^2.
// One complex product per clock: 46 080 clocks per block, 4 608 per symbol; a block comes every 589 824 clocks.
module modem_tones (
  input  logic              clk, rst,
  input  logic              y_valid,
  input  logic [3:0][19:0]  yi, yq,
  input  logic              sym_req,          // start a symbol job
  input  logic [31:0]       sym_start,
  input  logic [3:0]        sym_band,         // 1..10
  input  logic [3:0][16:0]  sym_w,            // hydrophone weights, 65536 = 1
  output logic              sym_done,
  output logic [3:0][47:0]  sym_e,            // tones 0..3
  output logic              blk_valid,        // a block finished (for the firmware and the testbench)
  output logic [31:0]       blk_index,
  output logic [9:0][31:0]  blk_nq,           // per sub-band, summed over hydrophones, / 2^15
  input  logic [11:0]       blk_raddr,        // {block mod 64, sub-band 0..9 (4 bits), hydrophone}: one clock later
  output logic [47:0]       blk_rdata
);
  logic [17:0] win [288];  initial $readmemh("twin.mem", win);
  logic [35:0] tw  [192];  initial $readmemh("w192.mem", tw);
  (* ram_style = "block" *) logic [159:0] ring [1024];
  // block energies, address {block mod 64, sub-band, hydrophone}: sub-bands 0-7 and 8-9 apart, so no space is unused
  (* ram_style = "block" *) logic [47:0] bl [2048], bh [512];
  logic [47:0] rl, rh;  logic rsel;
  logic [31:0] t;
  always_ff @(posedge clk) begin
    if (y_valid) begin ring[t[9:0]] <= {yi[3], yq[3], yi[2], yq[2], yi[1], yq[1], yi[0], yq[0]}; t <= t + 1'b1; end
    rl <= bl[{blk_raddr[11:6], blk_raddr[4:0]}];  rh <= bh[{blk_raddr[11:6], blk_raddr[2:0]}];  rsel <= blk_raddr[5];
    if (rst) t <= '0;
  end
  assign blk_rdata = rsel ? rh : rl;

  // ---- jobs waiting
  logic blk_pend, sym_pend;  logic [31:0] bnext, bidx, pb_s, pb_i, ps_s;  logic [3:0] ps_b;  logic [3:0][16:0] ps_w;
  logic take_sym, take_blk;
  always_ff @(posedge clk) begin
    if (y_valid && t == bnext + 32'd287) begin blk_pend <= 1'b1; pb_s <= bnext; pb_i <= bidx; bnext <= bnext + 32'd288; bidx <= bidx + 1'b1; end
    else if (take_blk) blk_pend <= 1'b0;
    if (sym_req) begin sym_pend <= 1'b1; ps_s <= sym_start; ps_b <= sym_band; ps_w <= sym_w; end
    else if (take_sym) sym_pend <= 1'b0;
    if (rst) begin blk_pend <= 1'b0; sym_pend <= 1'b0; bnext <= '0; bidx <= '0; end
  end

  // ---- multiply-accumulate: for n 0..287, hydrophone 0..3, tone m0..m1
  typedef enum logic [1:0] {IDLE, RUN, DRAIN, RES} st_t;  st_t st;
  logic sj;  logic [31:0] js, ji;  logic [5:0] m0, m1, m;  logic [3:0][16:0] jw;
  logic [8:0] n;  logic [1:0] ch;  logic [7:0] base, step, idx, inc0;
  logic a1, a2, a3, a4, a5;  logic [7:0] i1, i2, i3, i4, i5;  logic f1, f2, f3, f4;  logic [1:0] c1;
  logic [159:0] rw1;  logic [17:0] wn1;  logic [35:0] tw1, tw2, tw3;
  logic signed [38:0] yr2, yi2;  logic signed [19:0] yr3, yi3;  logic signed [37:0] p0, p1, p2, p3;
  (* ram_style = "block" *) logic signed [46:0] xr [256], xi [256];
  logic signed [46:0] xrd, xid, xr5, xi5;  logic signed [38:0] dr5, di5;
  logic [7:0] o1;  logic frun, b1, b2, b3, b4, b5, b6, b7;
  logic res_done;
  function automatic logic [7:0] mod192(input logic [8:0] v); return (v >= 9'd192) ? 8'(v - 9'd192) : 8'(v); endfunction
  assign take_sym = (st == IDLE) && sym_pend && (t >= ps_s + 32'd288);
  assign take_blk = (st == IDLE) && !take_sym && blk_pend;
  wire busy_res = frun || b1 || b2 || b3 || b4 || b5 || b6 || b7;
  always_ff @(posedge clk) begin
    a1 <= 1'b0;
    case (st)
      IDLE: begin
        n <= '0; ch <= '0; base <= '0; step <= '0; idx <= '0;
        if (take_sym) begin sj <= 1'b1; js <= ps_s; m0 <= 6'(4*(ps_b-1)); m1 <= 6'(4*(ps_b-1) + 3); m <= 6'(4*(ps_b-1)); jw <= ps_w;
                            inc0 <= (8*(ps_b-1) >= 39) ? 8'(8*(ps_b-1) - 39) : 8'(8*(ps_b-1) + 153); st <= RUN; end   // (2 m0 - 39) mod 192
        else if (take_blk) begin sj <= 1'b0; js <= pb_s; ji <= pb_i; m0 <= 6'd0; m1 <= 6'd39; m <= 6'd0; inc0 <= 8'd153; st <= RUN; end
      end
      RUN: begin
        a1 <= 1'b1;  i1 <= {m, ch};  f1 <= (n == 0);  c1 <= ch;
        if (m == m1) begin                               // next hydrophone, or next sample
          m <= m0;  idx <= base;
          if (ch == 2'd3) begin
            ch <= '0;  n <= n + 1'b1;
            base <= mod192(9'(base) + 9'(inc0));  step <= mod192(9'(step) + 9'd2);  idx <= mod192(9'(base) + 9'(inc0));
            if (n == 9'd287) st <= DRAIN;
          end else ch <= ch + 1'b1;
        end else begin m <= m + 1'b1; idx <= mod192(9'(idx) + 9'(step)); end
      end
      DRAIN: if (!a1 && !a2 && !a3 && !a4 && !a5) st <= RES;
      RES: if (res_done) st <= IDLE;
      default: st <= IDLE;
    endcase
    // stage 1: the sample (all hydrophones), the window, the twiddle
    rw1 <= ring[10'(js + 32'(n))];  wn1 <= win[n];  tw1 <= tw[idx];
    // stage 2: windowed sample of hydrophone c1
    a2 <= a1;  i2 <= i1;  f2 <= f1;  tw2 <= tw1;
    yr2 <= $signed(rw1[40*c1+20 +: 20]) * $signed({1'b0, wn1});  yi2 <= $signed(rw1[40*c1 +: 20]) * $signed({1'b0, wn1});
    // stage 3: rounded
    a3 <= a2;  i3 <= i2;  f3 <= f2;  tw3 <= tw2;
    yr3 <= 20'((yr2 + 39'sd65536) >>> 17);  yi3 <= 20'((yi2 + 39'sd65536) >>> 17);
    // stage 4: products, and the old sum (the one read port, shared with the results below)
    a4 <= a3;  i4 <= i3;  f4 <= f3;
    p0 <= yr3 * $signed(tw3[35:18]);  p1 <= yi3 * $signed(tw3[17:0]);  p2 <= yr3 * $signed(tw3[17:0]);  p3 <= yi3 * $signed(tw3[35:18]);
    xrd <= xr[(st == RES) ? o1 : i3];  xid <= xi[(st == RES) ? o1 : i3];
    // stage 5: the product sum and the old sum; stage 6: the new sum (the same item comes back 16 or more clocks later)
    a5 <= a4;  i5 <= i4;
    dr5 <= 39'(p0) - 39'(p1);  di5 <= 39'(p2) + 39'(p3);  xr5 <= f4 ? 47'sd0 : xrd;  xi5 <= f4 ? 47'sd0 : xid;
    if (a5) begin xr[i5] <= xr5 + 47'(dr5);  xi[i5] <= xi5 + 47'(di5); end
    if (rst) begin st <= IDLE; a2 <= 1'b0; a3 <= 1'b0; a4 <= 1'b0; a5 <= 1'b0; end
  end

  // ---- results: P = |round(X / 2^23)|^2, then per job
  logic [5:0] fm, om2, om3, om4, om5, om6, om7;  logic [1:0] fc, oc2, oc3, oc4, oc5, oc6, oc7;
  logic signed [23:0] sr3, si3;  logic [47:0] q4r, q4i, P5;  logic [64:0] w6, w7;
  logic [47:0] eacc [4];  logic [65:0] ewt [4];  logic [47:0] nqa [10];
  always_ff @(posedge clk) begin
    sym_done <= 1'b0;  blk_valid <= 1'b0;  res_done <= 1'b0;
    if (st == RES && !busy_res && !res_done) begin
      if (fm != m1 + 6'd1 || fc != 0) begin                 // start
        frun <= 1'b1;  fm <= m0;  fc <= '0;
        for (int c = 0; c < 4; c++) begin eacc[c] <= '0; ewt[c] <= '0; end
        for (int k = 0; k < 10; k++) nqa[k] <= '0;
      end else begin                                       // finished: report
        res_done <= 1'b1;  fm <= '0;
        if (sj) begin sym_done <= 1'b1; for (int q = 0; q < 4; q++) sym_e[q] <= 48'(ewt[q] >> 16); end
        else begin
          blk_valid <= 1'b1;  blk_index <= ji;
          for (int k = 0; k < 10; k++) blk_nq[k] <= ((nqa[k] >> 15) > 48'hFFFF_FFFF) ? 32'hFFFF_FFFF : 32'(nqa[k] >> 15);
        end
      end
    end else if (frun) begin
      if (fc == 2'd3) begin fc <= '0; fm <= fm + 1'b1; if (fm == m1) frun <= 1'b0; end else fc <= fc + 1'b1;
    end
    // address (b1), read (b2: xrd above), rounded (b3), squares (b4), P (b5), weighted (b6, b7), sums
    b1 <= frun;  o1 <= {fm, fc};
    b2 <= b1;  om2 <= o1[7:2];  oc2 <= o1[1:0];
    b3 <= b2;  om3 <= om2;  oc3 <= oc2;  sr3 <= 24'((xrd + 47'sd4194304) >>> 23);  si3 <= 24'((xid + 47'sd4194304) >>> 23);
    b4 <= b3;  om4 <= om3;  oc4 <= oc3;  q4r <= sr3 * sr3;  q4i <= si3 * si3;
    b5 <= b4;  om5 <= om4;  oc5 <= oc4;  P5 <= q4r + q4i;
    b6 <= b5;  om6 <= om5;  oc6 <= oc5;  w6 <= 65'(P5) * 65'(jw[oc5]);
    b7 <= b6;  om7 <= om6;  oc7 <= oc6;  w7 <= w6;
    if (b5 && !sj) begin
      automatic logic [47:0] e = ((om5[1:0] == 2'd0) ? 48'd0 : eacc[oc5]) + P5;     // sum over the 4 tones
      eacc[oc5] <= e;
      if (om5[1:0] == 2'd3) begin
        if (om5[5]) bh[{ji[5:0], om5[2], oc5}] <= e; else bl[{ji[5:0], om5[4:2], oc5}] <= e;
        nqa[om5[5:2]] <= nqa[om5[5:2]] + e;
      end
    end
    if (b7 && sj) ewt[2'(om7 - m0)] <= ewt[2'(om7 - m0)] + 66'(w7);
    if (rst) begin frun <= 1'b0; b1 <= 1'b0; b2 <= 1'b0; b3 <= 1'b0; b4 <= 1'b0; b5 <= 1'b0; b6 <= 1'b0; b7 <= 1'b0; fm <= '0; fc <= '0; end
  end
endmodule
