// Ping detector, step 2 of dsp/pinger_rx.m (model/fx_detect.m).
// Every hop of 24 samples (0.25 ms at 96 kSPS): spectra over the last 96 samples (1 ms) at 7 frequencies per hydrophone,
// -1, 0, +1 kHz on the pinger and -6, -4, +4, +6 kHz beside it. P: power on the pinger, O: beside it.
// A hydrophone votes when P > 256 x its noise floor Nf and P/Nf > 32 x O/Mf. Two votes, two hops in a row: trigger.
// Noise floors follow slowly (1/512 per hop) and never rise faster than 4x, so a ping cannot capture them.
// Na: total power, kept 16 hops back; the snapshot compares the ping with the value 12 hops before the trigger.
// About 130 clocks per sample and at most 1 400 per hop (normalising and shifting one bit per clock); 24 576 per hop.
module pinger_detect #(parameter int WARM = 160, HOLD = 200) (
  input  logic              clk, rst,
  input  logic              y_valid,
  input  logic [3:0][19:0]  yi, yq,
  output logic              trig,            // pulse; trig_hop: hop index (0-based), trig_n: Na 12 hops before (4 fractional bits)
  output logic [31:0]       trig_hop,
  output logic [53:0]       trig_n,
  output logic              hop_valid,       // for the testbench: per hop
  output logic [3:0][49:0]  hop_p, hop_o,
  output logic [53:0]       hop_na,
  output logic              hop_hit
);
  import consts_pkg::*;
  localparam logic signed [4:0] BIN [7] = '{-5'sd1, 5'sd0, 5'sd1, -5'sd6, -5'sd4, 5'sd4, 5'sd6};
  logic [35:0] w96 [96];  initial $readmemh("w96.mem", w96);

  // ---- per sample: 28 complex products (4 hydrophones x 7 bins) and the power, one item per clock
  logic [6:0] tw [7];                                   // (bin * sample index) mod 96
  logic [4:0] n24;  logic [31:0] hop;
  logic [3:0][19:0] ri, rq;
  logic run_s;  logic [1:0] ch;  logic [2:0] b;
  logic c1, c2, c3, f1, f2, f3, last1, last2, last3, sq1, sq2, sq3;  logic [4:0] it1, it2, it3;
  logic signed [19:0] y1r, y1i;  logic signed [17:0] w1r, w1i;
  logic signed [37:0] pa, pb, pc, pd;  logic signed [39:0] qa, qb;  logic signed [38:0] dre, dim;  logic [40:0] qs;
  logic signed [42:0] accr [28], acci [28];
  logic [46:0] pw;  logic hop_go;
  always_ff @(posedge clk) begin
    hop_go <= 1'b0;
    if (y_valid) begin ri <= yi; rq <= yq; run_s <= 1'b1; ch <= '0; b <= '0; end
    else if (run_s) begin
      if (b == 3'd6) begin b <= '0; ch <= ch + 1'b1; if (ch == 2'd3) run_s <= 1'b0; end else b <= b + 1'b1;
    end
    // stage 1: twiddle and sample
    c1 <= run_s;  it1 <= 5'(ch*7 + b);  f1 <= (n24 == 0);  last1 <= run_s && ch == 2'd3 && b == 3'd6;  sq1 <= run_s && b == 0;
    {w1r, w1i} <= w96[tw[b]];  y1r <= $signed(ri[ch]);  y1i <= $signed(rq[ch]);
    // stage 2: products
    c2 <= c1;  it2 <= it1;  f2 <= f1;  last2 <= last1;  sq2 <= sq1;
    pa <= y1r * w1r;  pb <= y1i * w1i;  pc <= y1r * w1i;  pd <= y1i * w1r;
    qa <= y1r * y1r;  qb <= y1i * y1i;
    // stage 3: real and imaginary parts, power
    c3 <= c2;  it3 <= it2;  f3 <= f2;  last3 <= last2;  sq3 <= sq2;
    dre <= 39'(pa) - 39'(pb);  dim <= 39'(pc) + 39'(pd);  qs <= 41'(qa) + 41'(qb);
    // stage 4: sums over the hop
    if (c3) begin
      accr[it3] <= (f3 ? 43'sd0 : accr[it3]) + 43'(dre);
      acci[it3] <= (f3 ? 43'sd0 : acci[it3]) + 43'(dim);
      if (sq3) pw <= ((f3 && it3 == 0) ? 47'd0 : pw) + 47'(qs);
    end
    if (c3 && last3) begin                              // sample done
      for (int k = 0; k < 7; k++) tw[k] <= 7'((8'(tw[k]) + 8'(BIN[k] < 0 ? 96 + BIN[k] : BIN[k])) % 8'd96);
      if (n24 == 5'd23) begin n24 <= '0; hop_go <= 1'b1; end else n24 <= n24 + 1'b1;
    end
    if (rst) begin run_s <= 1'b0; c1 <= 1'b0; c2 <= 1'b0; c3 <= 1'b0; n24 <= '0; for (int k = 0; k < 7; k++) tw[k] <= '0; end
  end

  // ---- per hop
  typedef enum logic [3:0] {IDLE, RND, SUM, CHAN, MANT, NRM, CMP, SH0, SHF, UPD1, UPD2, NA0, NA1, NA2, NA3, VOTE} st_t;  st_t st;
  logic [51:0] ah [128];                                // the last four hops of rounded sums, {I, Q}, address {hop mod 4, item}
  logic [1:0] jj;
  logic [1:0] slot;  logic [4:0] i;  logic [2:0] k;
  logic signed [27:0] sr, si;  logic signed [23:0] ssr, ssi;  logic signed [47:0] er, ei;  logic sv1, sv2, sv3;  logic [4:0] si1, si2, si3;
  logic [49:0] P [4], O [4];
  logic signed [61:0] Nf [4], Mf [4];  logic signed [61:0] nf, mf, dN, dM;  logic [49:0] p, o;
  logic [61:0] xv;  logic [6:0] xe;  logic [1:0] nx;   // normaliser: 18-bit mantissa, exponent = max(bits - 18, 0)
  logic [17:0] mp, mm, mo, mn;  logic [6:0] ep, em, eo, en;  logic [35:0] L, R, sx;  logic signed [8:0] s;  logic [7:0] sn;  logic over;
  logic [2:0] votes;  logic [1:0] runh;  logic [31:0] since;
  logic [53:0] Na;  logic [53:0] hist [16];  logic signed [55:0] dna, nao, na4;  logic h42;  logic [14:0] nac;  logic signed [71:0] pn1, pna;
  logic signed [61:0] p9, o9;
  logic [46:0] pwh;                                     // the hop's power, kept: the next hop's samples start a new sum
  wire  [53:0] na_old = (hop == 0) ? 54'(pwh) << 4 : Na;                          // MATLAB starts Na at the first hop's power
  wire  signed [55:0] pw16 = $signed({5'b0, pwh, 4'b0});
  wire  hit = (hop >= WARM) && (votes >= 3'd2);
  wire  warm = (hop < WARM);

  always_ff @(posedge clk) begin
    trig <= 1'b0;  hop_valid <= 1'b0;
    sv1 <= 1'b0;
    case (st)
      IDLE: if (hop_go) begin st <= RND; i <= '0; jj <= '0; pwh <= pw; end
      RND: begin                                        // round the hop's sums to 26 bits (within 30 clocks: the next
                                                        // sample rewrites them from about 400 clocks on)
        ah[{slot, i}] <= {26'((accr[i] + 43'sd65536) >>> 17), 26'((acci[i] + 43'sd65536) >>> 17)};
        i <= i + 1'b1;  if (i == 5'd27) begin st <= SUM; i <= '0; for (int c = 0; c < 4; c++) begin P[c] <= '0; O[c] <= '0; end end
      end
      SUM: begin                                        // S = this hop and the three before (those that exist), /16, squared
        automatic logic [51:0] av = ah[{2'(slot - jj), i}];
        automatic logic signed [27:0] xr = (32'(jj) <= hop) ? 28'($signed(av[51:26])) : 28'sd0;
        automatic logic signed [27:0] xi = (32'(jj) <= hop) ? 28'($signed(av[25:0])) : 28'sd0;
        sr <= (jj == 0) ? xr : sr + xr;  si <= (jj == 0) ? xi : si + xi;
        jj <= jj + 1'b1;
        if (jj == 2'd3) begin sv1 <= 1'b1; si1 <= i; i <= i + 1'b1; if (i == 5'd27) st <= CHAN; end
      end
      CHAN: if (!sv1 && !sv2 && !sv3) begin st <= MANT; k <= '0; votes <= '0; end
      MANT: begin                                       // hydrophone k
        p9 <= $signed({12'b0, P[k]}) <<< 9;  o9 <= $signed({12'b0, O[k]}) <<< 9;
        p  <= P[k];  o <= O[k];
        nf <= (hop <= 3) ? $signed({12'b0, P[k]}) <<< 9 : Nf[k];
        mf <= (hop <= 3) ? $signed({12'b0, O[k]}) <<< 9 : Mf[k];
        xv <= 62'(P[k]);  xe <= '0;  nx <= '0;  st <= NRM;
      end
      NRM: begin                                        // mantissas and exponents of P, Mf, O, Nf, one bit per clock
        if (xv[61:18] != 0) begin xv <= xv >> 1; xe <= xe + 1'b1; end
        else begin
          case (nx)
            2'd0: begin mp <= xv[17:0]; ep <= xe; xv <= 62'(mf); end
            2'd1: begin mm <= xv[17:0]; em <= xe; xv <= 62'(o);  end
            2'd2: begin mo <= xv[17:0]; eo <= xe; xv <= 62'(nf); end
            default: begin mn <= xv[17:0]; en <= xe; end
          endcase
          xe <= '0;  nx <= nx + 1'b1;  if (nx == 2'd3) st <= CMP;
        end
      end
      CMP: begin                                        // P*Mf > 32*O*Nf, as (mp mm) 2^-s > (mo mn) with s = eo + en + 5 - ep - em
        L <= mp * mm;  R <= mo * mn;  s <= $signed({2'b0, eo}) + $signed({2'b0, en}) + 9'sd5 - $signed({2'b0, ep}) - $signed({2'b0, em});
        over <= (p9 >>> 8) > nf;                        // P > 256 Nf (Nf has 9 fractional bits): 2P > nf
        st <= SH0;
      end
      SH0: begin sx <= (s >= 0) ? L : R; sn <= 8'((s >= 0) ? s : -s); st <= SHF; end
      SHF: begin                                        // the shifted side, one bit per clock (more than 40: 0)
        if (sn > 8'd40) begin sx <= '0; sn <= '0; end
        else if (sn != 0) begin sx <= sx >> 1; sn <= sn - 1'b1; end
        else st <= UPD1;
      end
      UPD1: begin
        if (over && ((s >= 0) ? (sx > R) : (L > sx))) votes <= votes + 1'b1;
        dN <= warm ? p9 - nf : ((p9 < (nf <<< 2)) ? p9 : (nf <<< 2)) - nf;            // settling: 1/32 per hop
        dM <= warm ? o9 - mf : ((o9 < (mf <<< 2)) ? o9 : (mf <<< 2)) - mf;            // then 1/512, never faster than 4x
        st <= UPD2;
      end
      UPD2: begin
        Nf[k] <= nf + (warm ? dN >>> 5 : dN >>> 9);  Mf[k] <= mf + (warm ? dM >>> 5 : dM >>> 9);
        k <= k + 1'b1;  st <= (k == 3'd3) ? NA0 : MANT;
      end
      NA0: begin                                        // Na: fast (0.19 per hop) for 43 hops, then 1/170, never faster than 4x
        nao <= $signed({1'b0, na_old});  na4 <= $signed({1'b0, na_old}) <<< 2;  h42 <= (hop <= 42);
        for (int j = 0; j < 15; j++) hist[j] <= hist[j+1];
        hist[15] <= na_old;
        st <= NA1;
      end
      NA1: begin
        dna <= (h42 ? pw16 : ((pw16 < na4) ? pw16 : na4)) - nao;
        nac <= 15'(h42 ? NA_FAST : NA_SLOW);
        st <= NA2;
      end
      NA2: begin pn1 <= dna * $signed({1'b0, nac}); st <= NA3; end
      NA3: begin pna <= pn1; st <= VOTE; end
      VOTE: begin
        Na <= na_old + 54'(pna >>> 16);
        runh <= !hit ? 2'd0 : (runh == 2'd3 ? 2'd3 : runh + 1'b1);
        if (hit && runh == 2'd1 && since + 1 > HOLD) begin trig <= 1'b1; trig_hop <= hop; trig_n <= hist[3]; since <= '0; end
        else if (hit && runh >= 2'd2) since <= '0;
        else since <= (since == 32'h3FFF_FFFF) ? since : since + 1'b1;
        hop_valid <= 1'b1;  hop_hit <= hit;  hop_na <= na_old + 54'(pna >>> 16);
        for (int c = 0; c < 4; c++) begin hop_p[c] <= P[c]; hop_o[c] <= O[c]; end
        hop <= hop + 1'b1;  slot <= slot + 1'b1;  st <= IDLE;
      end
      default: st <= IDLE;
    endcase
    // squaring pipeline of SUM
    sv2 <= sv1;  si2 <= si1;  ssr <= 24'(sr >>> 4);  ssi <= 24'(si >>> 4);
    sv3 <= sv2;  si3 <= si2;  er <= ssr * ssr;  ei <= ssi * ssi;
    if (sv3) begin
      if (si3 % 7 < 3) P[si3 / 7] <= P[si3 / 7] + 50'(er) + 50'(ei);
      else             O[si3 / 7] <= O[si3 / 7] + 50'(er) + 50'(ei);
    end
    if (rst) begin
      st <= IDLE; hop <= '0; slot <= '0; runh <= '0; since <= 32'h3FFF_FFFF; Na <= '0;
      sv2 <= 1'b0; sv3 <= 1'b0;
      for (int j = 0; j < 16; j++) hist[j] <= '0;
    end
  end
endmodule
