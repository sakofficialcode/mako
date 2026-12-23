// Bit confidences, receiving step 7 (function soft in modem_rx.m; model/fx_soft.m).
// For each symbol: noise = the larger of (sum of its 3 weakest tones) and the median of that value over the 5 nearest
// symbols in the same sub-band (symbols k, k +- nb, ...). Tone amplitude A = sqrt(E * 2^16 / noise).
// L1 = max(A0, A1) - max(A2, A3), L2 = max(A0, A2) - max(A1, A3); stored as floor(L/16), -127..127, in sending order.
// Sequential: one comparator for the median, one divider, one square root; about 420 clocks per symbol.
module modem_soft (
  input  logic              clk, rst,
  input  logic              e_we,                  // tone energies of symbol e_addr, as they arrive
  input  logic [8:0]        e_addr,
  input  logic [3:0][47:0]  e_data,
  input  logic              go,
  input  logic [8:0]        nsym,
  input  logic [3:0]        nb,                    // sub-bands in the hop sequence (its period)
  output logic              done,
  input  logic [9:0]        l_addr,                // read port for the decoder: one clock later
  output logic signed [7:0] l_data
);
  (* ram_style = "block" *) logic [191:0] em [512];
  (* ram_style = "block" *) logic [49:0] nz [512];
  logic signed [7:0] lm [1024];

  // ---- input, over three clocks: the energies, and the noise of the symbol (its 4 energies minus the largest:
  //      3 x the mean of the 3 weakest)
  logic we1, we2, we3;  logic [8:0] a1, a2, a3;  logic [3:0][47:0] d1;  logic [47:0] m01, m23, mx3;  logic [48:0] s01, s23;  logic [49:0] s3;
  logic [8:0] nz_ra, k;  logic [49:0] nz_r;  logic [191:0] em_r;
  always_ff @(posedge clk) begin
    we1 <= e_we;  a1 <= e_addr;  d1 <= e_data;
    we2 <= we1;  a2 <= a1;
    m01 <= (d1[1] > d1[0]) ? d1[1] : d1[0];  m23 <= (d1[3] > d1[2]) ? d1[3] : d1[2];
    s01 <= 49'(d1[0]) + 49'(d1[1]);  s23 <= 49'(d1[2]) + 49'(d1[3]);
    we3 <= we2;  a3 <= a2;  mx3 <= (m23 > m01) ? m23 : m01;  s3 <= 50'(s01) + 50'(s23);
    if (we1) em[a1] <= d1;
    if (we3) nz[a3] <= s3 - 50'(mx3);
    nz_r <= nz[nz_ra];  em_r <= em[k];
    l_data <= lm[l_addr];
    if (rst) begin we1 <= 1'b0; we2 <= 1'b0; we3 <= 1'b0; end
  end

  typedef enum logic [3:0] {IDLE, SETUP, SYM, SYM2, RD, MED, MSEL, DEN, PAIR, DIV, SQRT, OUT, OUT2} st_t;  st_t st;
  logic [3:0] gq;                                  // go, delayed until the last noise value is written
  logic [8:0] j, nr, qf, s0;  logic [3:0] r, rem;  logic [2:0] w, c, mx_, my_, rk;
  logic [49:0] v [5];  logic [49:0] md, lo, hi, den, nzk;  logic [191:0] ek;
  logic [1:0] pi_;  logic [47:0] pm;  logic [63:0] num, qt;  logic [49:0] drem;  logic [6:0] it;
  logic [31:0] a [4];  logic [61:0] sx, sr;  logic [31:0] sq;  logic signed [7:0] l2q;
  always_ff @(posedge clk) begin
    done <= 1'b0;  gq <= {gq[2:0], go};
    case (st)
      IDLE: if (gq[3]) begin st <= SETUP; qf <= '0; rem <= '0; k <= '0; end
      SETUP: begin                                     // symbols per sub-band: qf (+1 for the first rem sub-bands)
        if (9'(qf + 1'b1) * 9'(nb) <= nsym) qf <= qf + 1'b1;
        else begin rem <= 4'(nsym - 9'(qf) * 9'(nb)); st <= SYM; r <= '0; j <= '0; end
      end
      SYM: begin nr <= qf + ((r < rem) ? 9'd1 : 9'd0); st <= SYM2; end      // symbol k = r + nb j
      SYM2: begin                                      // the window: up to 5 symbols of this sub-band, from s0
        s0 <= (nr <= 5) ? 9'd0 : ((j < 2) ? 9'd0 : ((j - 2 > nr - 5) ? nr - 9'd5 : j - 9'd2));
        w  <= (nr < 5) ? 3'(nr) : 3'd5;
        c  <= '0;  st <= RD;
      end
      RD: begin                                        // addresses: c = 0..4 the window, 5 this symbol; data 2 clocks later
        nz_ra <= (c == 3'd5) ? k : 9'(9'(r) + 9'(nb) * (s0 + 9'(c)));
        if (c >= 3'd2) begin if (c == 3'd7) nzk <= nz_r; else v[c - 3'd2] <= nz_r; end
        c <= c + 1'b1;
        if (c == 3'd7) begin st <= MED; mx_ <= '0; my_ <= '0; rk <= '0; ek <= em_r; end
      end
      MED: begin                                       // rank of v[mx_] (ties broken by position, like a stable sort)
        automatic logic lt = (my_ < w) && ((v[my_] < v[mx_]) || (v[my_] == v[mx_] && my_ < mx_));
        automatic logic [2:0] rn = rk + (lt ? 3'd1 : 3'd0);
        if (my_ == 3'd4) begin
          if (mx_ < w) begin
            if (w[0]) begin if (rn == (w - 3'd1) / 2) md <= v[mx_]; end
            else begin if (rn == w / 2 - 3'd1) lo <= v[mx_]; if (rn == w / 2) hi <= v[mx_]; end
          end
          rk <= '0;  my_ <= '0;  mx_ <= mx_ + 1'b1;
          if (mx_ == 3'd4) st <= MSEL;
        end else begin rk <= rn; my_ <= my_ + 1'b1; end
      end
      MSEL: begin if (!w[0]) md <= 50'((51'(lo) + 51'(hi)) >> 1); st <= DEN; end
      DEN: begin                                       // the larger of this symbol's noise and the median
        den <= (nzk > md) ? ((nzk == 0) ? 50'd1 : nzk) : ((md == 0) ? 50'd1 : md);  pi_ <= '0;  st <= PAIR;
      end
      PAIR: begin                                      // the larger energy of each pair: (0,1) (2,3) (0,2) (1,3)
        automatic logic [47:0] e0 = ek[47:0], e1 = ek[95:48], e2 = ek[143:96], e3 = ek[191:144];
        case (pi_)
          2'd0: pm = (e0 > e1) ? e0 : e1;  2'd1: pm = (e2 > e3) ? e2 : e3;
          2'd2: pm = (e0 > e2) ? e0 : e2;  default: pm = (e1 > e3) ? e1 : e3;
        endcase
        num <= {pm, 16'b0};  qt <= '0;  drem <= '0;  it <= 7'd63;  st <= DIV;
      end
      DIV: begin                                       // floor(E 2^16 / den): shift in one dividend bit per clock
        automatic logic [50:0] r2 = {drem, num[63]};
        automatic logic ge = (r2 >= {1'b0, den});
        drem <= ge ? 50'(r2 - {1'b0, den}) : 50'(r2);
        num <= {num[62:0], 1'b0};  qt <= {qt[62:0], ge};
        if (it == 0) begin st <= SQRT; sx <= 62'({qt[62:0], ge}); sr <= '0; sq <= '0; it <= 7'd30; end
        else it <= it - 1'b1;
      end
      SQRT: begin                                      // floor(sqrt), two radicand bits per clock, no multiplier
        automatic logic [33:0] trial = {sq, 2'b00} | 34'd1;        // 4 x root so far + 1
        automatic logic [33:0] r2 = {sr[31:0], sx[61:60]};
        automatic logic ge = (r2 >= trial);
        sr <= 62'(ge ? r2 - trial : r2);  sx <= {sx[59:0], 2'b00};  sq <= {sq[30:0], ge};
        if (it == 0) begin
          a[pi_] <= {sq[30:0], ge};
          pi_ <= pi_ + 1'b1;  st <= (pi_ == 2'd3) ? OUT : PAIR;
        end else it <= it - 1'b1;
      end
      OUT: begin
        automatic logic signed [32:0] l1 = $signed({1'b0, a[0]}) - $signed({1'b0, a[1]});
        automatic logic signed [32:0] l2 = $signed({1'b0, a[2]}) - $signed({1'b0, a[3]});
        automatic logic signed [32:0] q1 = l1 >>> 4, q2 = l2 >>> 4;
        lm[{k, 1'b0}] <= (q1 > 127) ? 8'sd127 : (q1 < -127) ? -8'sd127 : 8'(q1);       // one write per clock: a RAM
        l2q <= (q2 > 127) ? 8'sd127 : (q2 < -127) ? -8'sd127 : 8'(q2);
        st <= OUT2;
      end
      OUT2: begin
        lm[{k, 1'b1}] <= l2q;
        k <= k + 1'b1;
        if (r == nb - 1) begin r <= '0; j <= j + 1'b1; end else r <= r + 1'b1;
        if (k + 1'b1 == nsym) begin st <= IDLE; done <= 1'b1; end else st <= SYM;
      end
      default: st <= IDLE;
    endcase
    if (rst) begin st <= IDLE; gq <= '0; end
  end
endmodule
