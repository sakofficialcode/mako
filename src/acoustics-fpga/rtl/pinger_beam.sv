// Steered beam, step 6 of dsp/pinger_rx.m (function beam; model/fx_beam.m).
// For each of 41 x 41 directions (steps of 0.05 in ux and uy) and each hydrophone:
//   pass 1: delay K samples by the direction's travel time (whole samples plus linear interpolation), energy E;
//   scale:  1/sqrt(E) from a table, times the carrier phase of that delay;
//   pass 2: add the scaled samples into acc[k]. After 4 hydrophones: M = sum |acc|^2 (at most 16).
// Output per direction: (M/16)^8 in Q0.24, the sharpened map that is fused over pings. Directions outside the
// unit circle score 0. About 190 clocks per direction, 3.2 ms per ping. Delays and phases step by addition
// from one direction to the next (the same integers as (a-20) DX + (b-20) DY).
// DX, DY: delay per 0.05 step in samples x 2^16; FX, FY: phase per step in turns x 2^32 (model/fx_beam_regs.m).
module pinger_beam (
  input  logic                     clk, rst,
  input  logic                     start, prof_a,
  input  logic [3:0][19:0]         DX, DY,
  input  logic [3:0][31:0]         FX, FY,
  output logic [4:0]               z_addr,
  input  logic [167:0]             z_data,
  output logic                     m_valid, m_last,
  output logic [10:0]              m_addr,
  output logic [23:0]              m_val,
  output logic                     busy
);
  logic [17:0] rsq [768];  initial $readmemh("rsq.mem", rsq);

  typedef enum logic [3:0] {IDLE, ZLOAD, DIR, SKIP, SETUP, P1, NORM, NRM2, ROM, GAIN, P2, NEXTH, MSUM, MWAIT, POW, OUT} st_t;  st_t st;
  logic [167:0] zz [32];                              // the 20 samples, all hydrophones: {4, 3, 2, 1} x {I, Q}
  logic [4:0] zi;  logic zv1, zv2;  logic [4:0] za1, za2;
  logic signed [26:0] ax [4], by [4];  logic [31:0] fa [4], fb [4];   // (a-20) DX, (b-20) DY, (a-20) FX, (b-20) FY
  logic [5:0] a, b;  logic [10:0] j;  logic [1:0] h;  logic [2:0] k, K;  logic signed [4:0] qa;
  wire  signed [6:0] da = $signed({1'b0, a}) - 7'sd20, db = $signed({1'b0, b}) - 7'sd20;
  logic signed [26:0] d;  logic [31:0] phi;
  wire  signed [2:0] dj = 3'(d >>> 16);  wire [15:0] dr = d[15:0];           // whole and fractional samples
  logic signed [17:0] cs, sn;
  sincos u_ph (.clk, .a(phi[31:20]), .c(cs), .s(sn));

  // pass 1 pipeline
  logic p0, p1, p2, p3, p4, p5;  logic [2:0] k0, k1, k2;
  logic signed [20:0] ar, ai, br, bi, a1r, a1i;  logic signed [39:0] mr, mi;  logic signed [20:0] vr2, vi2;
  logic signed [41:0] s3a, s3b;  logic [42:0] s4;  logic [45:0] E;
  logic signed [20:0] vbr [7], vbi [7];
  // scale
  logic signed [5:0] e;  logic [45:0] xs;  logic [31:0] Ep;  logic [17:0] G;  logic signed [17:0] gr, gi;  logic zeroE;  logic signed [39:0] rnd;
  // pass 2 pipeline
  logic q0, q1, q2, q3;  logic [2:0] kq0, kq1, kq2, kq3;  logic signed [38:0] t0, t1, t2, t3;  logic signed [39:0] dr2, di2;  logic signed [20:0] ur, ui;
  logic signed [20:0] vr0, vi0;  logic [4:0] sh;
  logic signed [20:0] accr [7], acci [7];
  // power and output
  logic [44:0] M;  logic mv1, mv2, mv3;  logic [2:0] ks;  logic signed [20:0] mar, mai;  logic signed [41:0] mqa, mqb;  logic [42:0] mq;
  logic [23:0] mn;  logic [2:0] pc;  logic [47:0] pp;

  assign busy = (st != IDLE);
  assign z_addr = za1;

  always_ff @(posedge clk) begin
    m_valid <= 1'b0;  m_last <= 1'b0;
    // ---- copy the 20 x 4 samples from the snapshot (1-clock read latency)
    zv1 <= (st == ZLOAD) && zi < 5'd20;  za1 <= zi;
    zv2 <= zv1;  za2 <= za1;
    case (st)
      IDLE: if (start) begin
        st <= ZLOAD; zi <= '0; K <= prof_a ? 3'd7 : 3'd4; qa <= prof_a ? -5'sd5 : -5'sd1; a <= '0; b <= '0; j <= '0;
        for (int i = 0; i < 4; i++) begin                // direction (0, 0): -20 steps in ux and uy
          ax[i] <= -((27'($signed(DX[i])) <<< 4) + (27'($signed(DX[i])) <<< 2));  by[i] <= -((27'($signed(DY[i])) <<< 4) + (27'($signed(DY[i])) <<< 2));
          fa[i] <= -((FX[i] << 4) + (FX[i] << 2));  fb[i] <= -((FY[i] << 4) + (FY[i] << 2));
        end
      end
      ZLOAD: begin zi <= zi + 1'b1; if (zi == 5'd21) st <= DIR; end
      DIR: begin
        h <= '0;  for (int i = 0; i < 7; i++) begin accr[i] <= '0; acci[i] <= '0; end
        st <= (int'(da)*int'(da) + int'(db)*int'(db) > 420) ? SKIP : SETUP;     // outside |u|^2 <= 1.05
      end
      SKIP: begin m_valid <= 1'b1; m_addr <= j; m_val <= '0; m_last <= (j == 11'd1680); st <= OUT; end
      SETUP: begin                                    // delay and phase of this direction for hydrophone h
        d   <= ax[h] + by[h];
        phi <= fa[h] + fb[h];                                                           // modulo 2^32
        k <= '0;  E <= '0;  st <= P1;
      end
      P1: begin k <= k + 1'b1; if (k == K - 1) begin st <= NORM; k <= '0; end end
      NORM: if (!p0 && !p1 && !p2 && !p3 && !p4 && !p5) begin      // E normalised into [2^30, 2^32): e = floor((bits(E) - 31) / 2)
        zeroE <= (E == 0);  xs <= E;  e <= (E == 0) ? -6'sd16 : 6'sd0;  st <= (E == 0) ? ROM : NRM2;
      end
      NRM2: begin                                     // two bits per clock
        if (xs[45:32] != 0)      begin xs <= xs >> 2; e <= e + 6'sd1; end
        else if (xs[31:30] == 0) begin xs <= xs << 2; e <= e - 6'sd1; end
        else st <= ROM;
      end
      ROM: begin Ep <= xs[31:0]; sh <= 5'(16 + e); rnd <= 40'sd1 <<< (15 + e); st <= GAIN; k <= '0; end
      GAIN: begin
        if (k == 0) G <= rsq[10'(Ep[31:22] - 10'd256)];
        k <= k + 1'b1;
        if (k == 3'd1) begin gr <= 18'(($signed({1'b0, G}) * cs + 36'sd65536) >>> 17); gi <= 18'(($signed({1'b0, G}) * sn + 36'sd65536) >>> 17); end
        if (k == 3'd2) begin st <= P2; k <= '0; end
      end
      P2: begin k <= k + 1'b1; if (k == K - 1) begin st <= NEXTH; k <= '0; end end
      NEXTH: if (!q0 && !q1 && !q2 && !q3) begin
        h <= h + 1'b1;  st <= (h == 2'd3) ? MSUM : SETUP;  M <= '0;  ks <= '0;
      end
      MSUM: begin ks <= ks + 1'b1; if (ks == K) st <= MWAIT; end        // M = sum over k of |acc|^2 (below)
      MWAIT: if (!mv1 && !mv2 && !mv3) begin mn <= ((M >> 12) > 45'h0FFFFFF) ? 24'hFFFFFF : 24'(M >> 12); pc <= '0; st <= POW; end
      POW: begin                                      // (M/16)^8: three squarings, 24 bits each
        pc <= pc + 1'b1;
        if (!pc[0]) pp <= mn * mn; else mn <= pp[47:24];
        if (pc == 3'd5) begin m_valid <= 1'b1; m_addr <= j; m_val <= pp[47:24]; m_last <= (j == 11'd1680); st <= OUT; end
      end
      OUT: begin                                      // next direction; ux runs fastest, like MATLAB's column order
        j <= j + 1'b1;
        if (a == 6'd40) begin
          a <= '0;  b <= b + 1'b1;
          for (int i = 0; i < 4; i++) begin
            ax[i] <= -((27'($signed(DX[i])) <<< 4) + (27'($signed(DX[i])) <<< 2));  by[i] <= by[i] + 27'($signed(DY[i]));
            fa[i] <= -((FX[i] << 4) + (FX[i] << 2));  fb[i] <= fb[i] + FY[i];
          end
        end else begin
          a <= a + 1'b1;
          for (int i = 0; i < 4; i++) begin ax[i] <= ax[i] + 27'($signed(DX[i])); fa[i] <= fa[i] + FX[i]; end
        end
        st <= (j == 11'd1680) ? IDLE : DIR;
      end
      default: st <= IDLE;
    endcase
    if (zv2) zz[za2] <= z_data;

    // ---- pass 1: interpolate, store, energy
    p0 <= (st == P1);  k0 <= k;
    begin
      automatic logic [4:0] i0 = 5'(9 + int'(qa) + int'(k) + int'(dj));        // first sample used (0-based)
      automatic logic [167:0] w0 = zz[i0], w1 = zz[i0 + 1'b1];
      ar <= $signed(w0[42*h+21 +: 21]);  ai <= $signed(w0[42*h +: 21]);  br <= $signed(w1[42*h+21 +: 21]);  bi <= $signed(w1[42*h +: 21]);
    end
    p1 <= p0;  k1 <= k0;  a1r <= ar;  a1i <= ai;
    mr <= $signed({1'b0, dr}) * (22'(br) - 22'(ar));  mi <= $signed({1'b0, dr}) * (22'(bi) - 22'(ai));
    p2 <= p1;  k2 <= k1;
    vr2 <= a1r + 21'((mr + 40'sd32768) >>> 16);  vi2 <= a1i + 21'((mi + 40'sd32768) >>> 16);
    p3 <= p2;  s3a <= vr2 * vr2;  s3b <= vi2 * vi2;
    p4 <= p3;  s4 <= 43'(s3a) + 43'(s3b);
    p5 <= p4;
    if (p2) begin vbr[k2] <= a1r + 21'((mr + 40'sd32768) >>> 16); vbi[k2] <= a1i + 21'((mi + 40'sd32768) >>> 16); end
    if (p5) E <= E + 46'(s4);

    // ---- pass 2: rotate, scale, add
    q0 <= (st == P2);  kq0 <= k;  vr0 <= vbr[k];  vi0 <= vbi[k];
    q1 <= q0;  kq1 <= kq0;  t0 <= vr0 * gr;  t1 <= vi0 * gi;  t2 <= vr0 * gi;  t3 <= vi0 * gr;
    q2 <= q1;  kq2 <= kq1;  dr2 <= 40'(t0) - 40'(t1) + rnd;  di2 <= 40'(t2) + 40'(t3) + rnd;
    q3 <= q2;  kq3 <= kq2;  ur <= 21'(dr2 >>> sh);  ui <= 21'(di2 >>> sh);
    if (q3 && !zeroE) begin accr[kq3] <= accr[kq3] + ur; acci[kq3] <= acci[kq3] + ui; end

    // ---- power of the direction: operands, squares, sum
    mv1 <= (st == MSUM) && (ks < K);  mar <= accr[ks];  mai <= acci[ks];
    mv2 <= mv1;  mqa <= mar * mar;  mqb <= mai * mai;
    mv3 <= mv2;  mq <= 43'(mqa) + 43'(mqb);
    if (mv3) M <= M + 45'(mq);

    if (rst) begin
      st <= IDLE; p0 <= 1'b0; p1 <= 1'b0; p2 <= 1'b0; p3 <= 1'b0; p4 <= 1'b0; p5 <= 1'b0; q0 <= 1'b0; q1 <= 1'b0; q2 <= 1'b0; q3 <= 1'b0;
      zv1 <= 1'b0; zv2 <= 1'b0; mv1 <= 1'b0; mv2 <= 1'b0; mv3 <= 1'b0;
    end
  end
endmodule
