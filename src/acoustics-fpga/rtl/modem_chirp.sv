// Start-chirp search while samples arrive: receiving step 3 of modem_rx.m, find_chirp.m (model/fx_chirp.m).
// Per 48 kSPS sample t, for each hydrophone (all four in step):
//   bank A: ten 2 kHz sub-bands q_k(t), 97-tap filters; their power, summed over hydrophones, goes into a running
//           sum over 480 samples (10 ms), so S_k(t') covers t'-240 .. t'+239 with t' = t - 239 (centred, as movmean);
//   bank B: the same filters on the signal 239 samples back, q_k(t');
//   a(t') = sum over k of q_k(t') / sqrt(S_k(t')): every sub-band levelled to the same power;
//   z(tau) = sum over n of a(tau+n) conj(chirp(n)), 960 taps, tau = t' - 959; s(tau) = sum over hydrophones of |z|^2.
// Threshold: 9 x a running median of s, kept in log2 (step 1/256 per sample; 16/256 during the first 200 ms).
// After a crossing: the largest s within 240 samples (5 ms) gives the chirp start i0 = tau - 48 (filter delay).
// Then the receiver decides, through 'free', from which tau on the search goes on.
// Hardware: sums run in the multipliers' own accumulators. A filter product (a+jb)(c+jd) takes three multipliers:
// k1 = c(a+b), k2 = a(d-c), k3 = b(c+d); real part k1 - k3, imaginary k1 + k2 (the coefficient sums fit 18 bits).
// Clocks per sample, of 2048: banks A then B for each sub-band, 1940; the matched filter, hydrophones 1-2 then 3-4,
// 1920, at the same time on other multipliers.
module modem_chirp (
  input  logic              clk, rst,
  input  logic              y_valid,
  input  logic [3:0][19:0]  yi, yq,
  input  logic              free_we,          // the receiver sets where the search may continue
  input  logic [31:0]       free_tau,
  output logic              det_valid,        // pulse: chirp start found
  output logic [31:0]       det_i0,
  output logic              s_valid,          // for the testbench: every tau
  output logic [31:0]       s_tau,
  output logic [51:0]       s_val,
  output logic [15:0]       s_lg, s_L
);
  localparam int WARM = 9600, WIN = 240, LG9 = 811, HALF = 240, FBD = 48;
  logic [35:0] fb [970];  initial $readmemh("fb.mem", fb);
  logic [35:0] cr [960];  initial $readmemh("chirp.mem", cr);
  logic [17:0] rsq [768]; initial $readmemh("rsq.mem", rsq);

  // ---- the last 512 samples, all four hydrophones in one word; banks A and B read it in turn
  (* ram_style = "block" *) logic [159:0] ya [512];
  logic [31:0] t;                                 // samples written
  logic [159:0] ra;  logic [8:0] tr9;
  always_ff @(posedge clk) begin
    if (y_valid) ya[t[8:0]] <= {yi[3], yq[3], yi[2], yq[2], yi[1], yq[1], yi[0], yq[0]};
    ra <= ya[tr9];
    if (y_valid) t <= t + 1'b1; else if (rst) t <= '0;
  end

  // ---- banks: for sub-band k, pass A (taps of x(t - n)) then pass B (x(t - 239 - n)); 12 multiply-accumulators
  logic brun, pp;  logic [3:0] k;  logic [6:0] nn;  logic [31:0] tc;          // tc: the sample being filtered
  wire  [31:0] tr = (pp ? tc - 32'd239 : tc) - 32'(nn);
  assign tr9 = 9'((pp ? tc[8:0] - 9'd239 : tc[8:0]) - 9'(nn));
  logic v1, f1, l1, z1, p1;  logic [3:0] k1;  logic [35:0] rf;
  logic v2, f2, l2, p2;  logic [3:0] k2;  logic signed [19:0] xa [4], xb [4];  logic signed [17:0] cc, dmc, cpd;
  logic v3, f3, l3, p3;  logic [3:0] k3;  logic signed [38:0] m1 [4], m2 [4], m3 [4];
  logic l4, p4;  logic [3:0] k4;  logic signed [47:0] K1 [4], K2 [4], K3 [4];
  always_ff @(posedge clk) begin
    if (y_valid) begin brun <= 1'b1; k <= '0; pp <= 1'b0; nn <= '0; tc <= t; end
    else if (brun) begin
      if (nn == 7'd96) begin nn <= '0; pp <= !pp; if (pp) begin k <= k + 1'b1; if (k == 4'd9) brun <= 1'b0; end end
      else nn <= nn + 1'b1;
    end
    // stage 1: reads (samples before the start of the recording are zero)
    rf <= fb[k*97 + nn];  z1 <= $signed(tr) < 0;
    v1 <= brun && !y_valid;  f1 <= (nn == 0);  l1 <= (nn == 7'd96);  p1 <= pp;  k1 <= k;
    // stage 2: operands (ra holds the sample one clock after its address)
    v2 <= v1;  f2 <= f1;  l2 <= l1;  p2 <= p1;  k2 <= k1;
    for (int h = 0; h < 4; h++) begin
      xa[h] <= z1 ? 20'sd0 : $signed(ra[40*h+20 +: 20]);  xb[h] <= z1 ? 20'sd0 : $signed(ra[40*h +: 20]);
    end
    cc <= $signed(rf[35:18]);  dmc <= 18'($signed(rf[17:0]) - $signed(rf[35:18]));  cpd <= 18'($signed(rf[35:18]) + $signed(rf[17:0]));
    // stage 3: products; stage 4: sums over the 97 taps
    v3 <= v2;  f3 <= f2;  l3 <= v2 && l2;  p3 <= p2;  k3 <= k2;
    for (int h = 0; h < 4; h++) begin m1[h] <= (xa[h] + xb[h]) * cc;  m2[h] <= xa[h] * dmc;  m3[h] <= xb[h] * cpd; end
    l4 <= l3;  p4 <= p3;  k4 <= k3;
    for (int h = 0; h < 4; h++) if (v3) begin
      K1[h] <= f3 ? 48'(m1[h]) : K1[h] + 48'(m1[h]);  K2[h] <= f3 ? 48'(m2[h]) : K2[h] + 48'(m2[h]);  K3[h] <= f3 ? 48'(m3[h]) : K3[h] + 48'(m3[h]);
    end
    if (rst) begin brun <= 1'b0; v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0; l3 <= 1'b0; l4 <= 1'b0; end
  end

  // ---- after each pass: real and imaginary parts, rounded to 20 bits, one per clock: qa (pass A), qb (pass B)
  function automatic logic signed [19:0] q20(input logic signed [48:0] v);
    logic signed [29:0] r;  r = 30'((v + 49'sd524288) >>> 20);
    return (r > 30'sd524287) ? 20'sd524287 : (r < -30'sd524288) ? -20'sd524288 : r[19:0];
  endfunction
  logic signed [47:0] C1 [4], C2 [4], C3 [4];  logic crn, cpass;  logic [2:0] cu;  logic [3:0] ck;
  logic signed [19:0] qa_r [4], qa_i [4], qb_r [4], qb_i [4];
  logic pgo;  logic [3:0] pgk;
  always_ff @(posedge clk) begin
    pgo <= 1'b0;
    if (l4) begin                                        // the sums of the pass just ended (they reload next clock)
      for (int h = 0; h < 4; h++) begin C1[h] <= K1[h]; C2[h] <= K2[h]; C3[h] <= K3[h]; end
      crn <= 1'b1;  cu <= '0;  cpass <= p4;  ck <= k4;
    end else if (crn) begin
      automatic logic signed [19:0] q;                   // (assigned, not initialised: xsim gives X for a call in an initialiser)
      q = q20(cu[0] ? 49'(C1[cu[2:1]]) + 49'(C2[cu[2:1]]) : 49'(C1[cu[2:1]]) - 49'(C3[cu[2:1]]));
      if (cpass) begin if (cu[0]) qb_i[cu[2:1]] <= q; else qb_r[cu[2:1]] <= q; end
      else       begin if (cu[0]) qa_i[cu[2:1]] <= q; else qa_r[cu[2:1]] <= q; end
      cu <= cu + 1'b1;
      if (cu == 3'd7) begin crn <= 1'b0; if (cpass) begin pgo <= 1'b1; pgk <= ck; end end
    end
    if (rst) crn <= 1'b0;
  end

  // ---- per sub-band: power, running sum, 1/sqrt, levelled sum a(t'). qa is read within 20 clocks of pgo (it is
  //      rewritten 100 clocks later), qb within 60 (rewritten 194 later).
  (* ram_style = "block" *) logic [41:0] pkl [4096];  // sub-band power history, address {k, t mod 512}: sub-bands 0-7 ...
  (* ram_style = "block" *) logic [41:0] pkh [1024];  // ... and 8-9
  logic [8:0] pk_ra;  logic [41:0] prl, prh;  logic prs, pk_we;  logic [8:0] pk_wa;
  logic [51:0] S [16];  logic [9:0] Sv;               // running sums; Sv: written since the reset (else 0)
  logic [3:0] kp, ps;  logic [31:0] tp;  logic [3:0] u;
  logic [41:0] pk;  logic pold_ok;  logic [51:0] Sn, xs;  logic signed [6:0] e;  logic [31:0] Sp;  logic [17:0] G;  logic [5:0] sh;
  logic signed [39:0] rnd;  logic zS;
  logic signed [18:0] acc_r [4], acc_i [4];  logic a_done;  logic [31:0] ta_out;
  // one multiplier for the 8 squares and the 8 gains of a sub-band (one product per clock)
  logic signed [19:0] m_a, m_b;  logic signed [39:0] m_p;  logic m_v, m_v1, m_v2;  logic [2:0] m_t, m_t1, m_t2;  logic signed [18:0] tq;
  wire  [41:0] pold = prs ? prh : prl;
  always_ff @(posedge clk) begin
    prl <= pkl[{kp[2:0], pk_ra}];  prh <= pkh[{kp[0], pk_ra}];  prs <= kp[3];
    if (pk_we && !kp[3]) pkl[{kp[2:0], pk_wa}] <= pk;
    if (pk_we &&  kp[3]) pkh[{kp[0], pk_wa}] <= pk;
  end
  always_ff @(posedge clk) begin
    a_done <= 1'b0;  pk_we <= 1'b0;
    m_v <= 1'b0;  m_p <= m_a * m_b;  m_v1 <= m_v;  m_t1 <= m_t;
    m_v2 <= m_v1;  m_t2 <= m_t1;  tq <= 19'((m_p + rnd) >>> sh);
    if (pgo) begin
      kp <= pgk;  tp <= tc;  ps <= 4'd1;
      if (pgk == 0) for (int h = 0; h < 4; h++) begin acc_r[h] <= '0; acc_i[h] <= '0; end
    end
    else case (ps)
      4'd1: begin pk_ra <= 9'(tp - 32'd480); pold_ok <= ($signed(tp) >= 480); pk <= '0; u <= '0; ps <= 4'd2; end
      4'd2: begin                                        // pk = sum over hydrophones of |q|^2 (bank A)
        if (u < 4'd8) begin m_a <= u[0] ? qa_i[u[2:1]] : qa_r[u[2:1]]; m_b <= u[0] ? qa_i[u[2:1]] : qa_r[u[2:1]]; m_v <= 1'b1; m_t <= u[2:0]; u <= u + 1'b1; end
        if (m_v1) pk <= pk + 42'(m_p);
        if (u == 4'd8 && !m_v && !m_v1) ps <= 4'd3;
      end
      4'd3: begin
        automatic logic [51:0] so = Sv[kp] ? S[kp] : 52'd0;
        automatic logic [51:0] sv = so + 52'(pk) - (pold_ok ? 52'(pold) : 52'd0);
        pk_we <= 1'b1;  pk_wa <= tp[8:0];
        Sn <= sv;  S[kp] <= sv;  Sv[kp] <= 1'b1;  ps <= 4'd4;
      end
      4'd4: begin                                        // S normalised into [2^30, 2^32): e = floor((bits(S) - 31) / 2)
        zS <= (Sn == 0);  xs <= Sn;  e <= (Sn == 0) ? -7'sd16 : 7'sd0;  ps <= (Sn == 0) ? 4'd5 : 4'd7;
      end
      4'd7: begin                                        // two bits per clock, at most 15 clocks
        if (xs[51:32] != 0)     begin xs <= xs >> 2; e <= e + 7'sd1; end
        else if (xs[31:30] == 0) begin xs <= xs << 2; e <= e - 7'sd1; end
        else ps <= 4'd5;
      end
      4'd5: begin
        G <= zS ? 18'd0 : rsq[10'(xs[31:22] - 10'd256)];  sh <= 6'(18 + e);  rnd <= 40'sd1 <<< (17 + e);
        u <= '0;  ps <= 4'd6;
      end
      4'd6: begin                                        // a += round(q(t') G / 2^sh) (bank B)
        if (u < 4'd8) begin m_a <= u[0] ? qb_i[u[2:1]] : qb_r[u[2:1]]; m_b <= $signed({2'b0, G}); m_v <= 1'b1; m_t <= u[2:0]; u <= u + 1'b1; end
        if (m_v2) begin if (m_t2[0]) acc_i[m_t2[2:1]] <= acc_i[m_t2[2:1]] + tq; else acc_r[m_t2[2:1]] <= acc_r[m_t2[2:1]] + tq; end
        if (u == 4'd8 && !m_v && !m_v1 && !m_v2) begin
          ps <= 4'd0;  if (kp == 4'd9 && $signed(tp) >= 239) begin a_done <= 1'b1; ta_out <= tp - 32'd239; end
        end
      end
      default: ;
    endcase
    if (rst) begin ps <= '0; Sv <= '0; end
  end

  // ---- matched filter: z(tau) = sum over n of a(tau+n) conj(c(n)); hydrophones 1-2, then 3-4
  (* ram_style = "block" *) logic [151:0] ab [1024];  // a, 19-bit I and Q per hydrophone
  logic crun, cp;  logic [9:0] cn;  logic [31:0] tau, an;  logic c_go;  logic [151:0] rab;
  always_ff @(posedge clk) begin
    if (a_done) ab[ta_out[9:0]] <= {acc_r[3], acc_i[3], acc_r[2], acc_i[2], acc_r[1], acc_i[1], acc_r[0], acc_i[0]};
    rab <= ab[10'(tau[9:0] + cn)];
  end
  logic w1, g1, h1, cp1;  logic [35:0] rc;
  logic w2, g2, h2, cp2;  logic signed [18:0] ur [2], ui [2];  logic signed [17:0] cre, cim;
  logic w3, g3, h3, cp3;  logic signed [36:0] n0 [2], n1 [2], n2 [2], n3 [2];
  logic h4, cp4;  logic signed [47:0] Z0 [2], Z1 [2], Z2 [2], Z3 [2];
  always_ff @(posedge clk) begin
    c_go <= 1'b0;
    if (a_done) begin an <= ta_out; c_go <= (ta_out >= 32'd959); end
    if (c_go) begin crun <= 1'b1; cn <= '0; cp <= 1'b0; tau <= an - 32'd959; end
    else if (crun) begin
      if (cn == 10'd959) begin cn <= '0; cp <= 1'b1; if (cp) crun <= 1'b0; end else cn <= cn + 1'b1;
    end
    rc <= cr[cn];  w1 <= crun && !c_go;  g1 <= (cn == 0);  h1 <= (cn == 10'd959);  cp1 <= cp;
    w2 <= w1;  g2 <= g1;  h2 <= w1 && h1;  cp2 <= cp1;
    for (int j = 0; j < 2; j++) begin                    // hydrophone 2 cp1 + j
      ur[j] <= $signed(rab[76*cp1 + 38*j + 19 +: 19]);  ui[j] <= $signed(rab[76*cp1 + 38*j +: 19]);
    end
    cre <= $signed(rc[35:18]);  cim <= $signed(rc[17:0]);
    w3 <= w2;  g3 <= g2;  h3 <= h2;  cp3 <= cp2;
    for (int j = 0; j < 2; j++) begin n0[j] <= ur[j] * cre;  n1[j] <= ui[j] * cim;  n2[j] <= ui[j] * cre;  n3[j] <= ur[j] * cim; end
    h4 <= h3;  cp4 <= cp3;
    for (int j = 0; j < 2; j++) if (w3) begin            // (xr + j xi)(cr - j ci)
      Z0[j] <= g3 ? 48'(n0[j]) : Z0[j] + 48'(n0[j]);  Z1[j] <= g3 ? 48'(n1[j]) : Z1[j] + 48'(n1[j]);
      Z2[j] <= g3 ? 48'(n2[j]) : Z2[j] + 48'(n2[j]);  Z3[j] <= g3 ? 48'(n3[j]) : Z3[j] + 48'(n3[j]);
    end
    if (rst) begin crun <= 1'b0; w1 <= 1'b0; w2 <= 1'b0; w3 <= 1'b0; h2 <= 1'b0; h3 <= 1'b0; h4 <= 1'b0; end
  end

  // ---- s(tau), log2, running median, crossing and peak
  logic signed [47:0] D0 [2], D1 [2], D2 [2], D3 [2];  logic drn, dpass, s_go;  logic [1:0] du;
  logic signed [25:0] zs [8];  logic [3:0] sc;  logic zv1, zv2;  logic signed [25:0] zm;  logic [51:0] zq, sacc;  logic [31:0] stau;
  logic [6:0] nbit;  logic [15:0] lgr;
  logic [15:0] L;  logic [1:0] mode;  logic [51:0] best;  logic [31:0] btau, wend, free;
  function automatic logic [6:0] bitlen(input logic [51:0] x);
    bitlen = '0; for (int i = 0; i < 52; i++) if (x[i]) bitlen = 7'(i + 1);
  endfunction
  always_ff @(posedge clk) begin
    s_valid <= 1'b0;  det_valid <= 1'b0;  s_go <= 1'b0;
    if (h4) begin                                        // a pass of the matched filter ended: round its two hydrophones
      for (int j = 0; j < 2; j++) begin D0[j] <= Z0[j]; D1[j] <= Z1[j]; D2[j] <= Z2[j]; D3[j] <= Z3[j]; end
      drn <= 1'b1;  du <= '0;  dpass <= cp4;
    end else if (drn) begin
      automatic logic signed [47:0] zv = du[0] ? D2[du[1]] - D3[du[1]] : D0[du[1]] + D1[du[1]];
      zs[{dpass, du[1], du[0]}] <= 26'((zv + 48'sd2097152) >>> 22);
      du <= du + 1'b1;
      if (du == 2'd3) begin drn <= 1'b0; if (dpass) s_go <= 1'b1; end
    end
    // s = sum of the 8 squares: operand, square, sum
    zv1 <= (sc >= 4'd1 && sc <= 4'd8);  zm <= zs[3'(sc - 4'd1)];
    zv2 <= zv1;  zq <= zm * zm;
    if (zv2) sacc <= sacc + zq;
    if (s_go) begin sc <= 4'd1; sacc <= '0; stau <= tau; end
    else if (sc != 0 && sc <= 4'd10) sc <= sc + 1'b1;
    else if (sc == 4'd11) begin nbit <= bitlen(sacc); sc <= 4'd12; end
    else if (sc == 4'd12) begin                          // log2: exponent, 8 bits below the leading one
      lgr <= (nbit == 0) ? 16'd0 : (nbit >= 9) ? 16'({nbit - 7'd1, 8'(sacc >> (nbit - 7'd9))}) : 16'({nbit - 7'd1, 8'(sacc << (7'd9 - nbit))});
      sc <= 4'd13;
    end
    else if (sc == 4'd13) begin                          // s(stau) complete
      automatic logic [15:0] d = ($signed(stau) < WARM) ? 16'd16 : 16'd1;
      automatic logic over9 = (lgr > L + 16'(LG9));
      s_valid <= 1'b1;  s_tau <= stau;  s_val <= sacc;  s_lg <= lgr;  s_L <= L;
      if (lgr > L) L <= L + d; else if (lgr < L) L <= L - d;
      if (mode == 2'd1) begin                            // inside the 5 ms window: keep the largest
        if (sacc > best) begin best <= sacc; btau <= stau; end
        if (stau == wend) begin
          mode <= 2'd2;  det_valid <= 1'b1;  det_i0 <= ((sacc > best) ? stau : btau) - 32'(FBD);
          free <= 32'hFFFF_FFFF;                         // until the receiver says where to go on
        end
      end else if (mode == 2'd0 || (stau >= free && stau > wend)) begin
        mode <= 2'd0;
        if (over9 && $signed(stau) >= WARM && stau >= free) begin mode <= 2'd1; best <= sacc; btau <= stau; wend <= stau + WIN - 1; end
      end
      sc <= 4'd0;
    end
    if (free_we) free <= free_tau;
    if (rst) begin sc <= '0; L <= '0; mode <= '0; free <= '0; drn <= 1'b0; end
  end
endmodule
