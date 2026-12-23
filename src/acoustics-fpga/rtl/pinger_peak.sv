// Fusion and peak: dsp/map_peak.m and the fusion of validate/score_pings.m (model/fx_peak.m).
// Keeps this ping's sharpened map (M8) and the sum over pings (W, cleared by the firmware when the robot moves on).
// For both maps: first maximum in MATLAB's column order, then a parabola through its neighbours along ux and along uy.
// Output U = (index - 20) * 32768 + offset, in units of 0.05/32768 in direction cosine; heading = atan2(Uy, Ux).
module pinger_peak (
  input  logic               clk, rst,
  input  logic               clear,          // the next ping starts a new sum
  input  logic               m_valid, m_last,
  input  logic [10:0]        m_addr,
  input  logic [23:0]        m_val,
  output logic               done,
  output logic signed [21:0] us_x, us_y, uf_x, uf_y,     // this ping, fused
  output logic [31:0]        vs, vf                      // peak values
);
  (* ram_style = "block" *) logic [23:0] m8 [1681];
  (* ram_style = "block" *) logic [31:0] w [1681];
  logic fresh;

  // ---- write this ping's map; W = W + M8 (read-modify-write; the beam leaves at least 3 clocks between writes)
  logic wv1, wl1;  logic [10:0] wa1;  logic [23:0] wd1;  logic [31:0] wold;  logic go;
  always_ff @(posedge clk) begin
    wv1 <= m_valid;  wa1 <= m_addr;  wd1 <= m_val;  wl1 <= m_last;  wold <= w[m_addr];
    go <= 1'b0;
    if (wv1) begin
      m8[wa1] <= wd1;
      w[wa1]  <= (fresh ? 32'd0 : wold) + 32'(wd1);
      if (wl1) begin go <= 1'b1; fresh <= 1'b0; end
    end
    if (clear) fresh <= 1'b1;
    if (rst) begin wv1 <= 1'b0; fresh <= 1'b1; end
  end

  // ---- search, then neighbours and parabola for each map and axis
  typedef enum logic [3:0] {IDLE, SCAN, SDRAIN, PREP, NB, NBR, DIV0, DIV1, DIVL, NEXT, FIN} st_t;  st_t st;
  logic [10:0] ra, si;  logic sv;  logic [23:0] rm;  logic [31:0] rw;
  logic [31:0] bm, bw;  logic [10:0] im, iw;
  logic mapsel, axis, n;  logic [1:0] wt;
  logic [10:0] ix;  logic signed [6:0] pa, pb, na, nb;  logic ins;  logic signed [33:0] lv, rv, ls, rs;
  logic [37:0] den;  logic [33:0] num, rem;  logic neg;  logic [14:0] q;  logic [3:0] it;
  wire  [31:0] A0 = mapsel ? bw : 32'(bm);
  function automatic logic inside_ok(input logic signed [6:0] a, b);        // 0..40 and |u|^2 <= 1.05
    return a >= 0 && a <= 40 && b >= 0 && b <= 40 && (int'(a - 7'sd20)*int'(a - 7'sd20) + int'(b - 7'sd20)*int'(b - 7'sd20) <= 420);
  endfunction
  always_ff @(posedge clk) begin
    done <= 1'b0;
    rm <= m8[ra];  rw <= w[ra];  sv <= (st == SCAN);  si <= ra;
    if (sv && 32'(rm) > bm) begin bm <= 32'(rm); im <= si; end       // first maximum: strictly greater
    if (sv && rw > bw)      begin bw <= rw;      iw <= si; end
    case (st)
      IDLE: if (go) begin st <= SCAN; ra <= '0; bm <= '0; bw <= '0; im <= '0; iw <= '0; end
      SCAN: begin ra <= ra + 1'b1; if (ra == 11'd1680) st <= SDRAIN; end
      SDRAIN: if (!sv) begin st <= PREP; mapsel <= 1'b0; axis <= 1'b0; n <= 1'b0; ix <= im; end
      PREP: begin pa <= 7'(ix % 41); pb <= 7'(ix / 41); st <= NB; end               // ux index, uy index
      NB: begin                                     // neighbour n (0: lower, 1: upper) along axis
        na <= axis ? pa : (n ? pa + 7'sd1 : pa - 7'sd1);
        nb <= axis ? (n ? pb + 7'sd1 : pb - 7'sd1) : pb;
        st <= NBR;  wt <= '0;
      end
      NBR: begin                                    // address, read, value (-1 outside the circle)
        if (wt == 0) begin ra <= 11'((int'(nb) * 41 + int'(na)) & 11'h7FF); ins <= inside_ok(na, nb); end
        wt <= wt + 1'b1;
        if (wt == 2'd3) begin
          if (n) rv <= ins ? $signed({2'b0, mapsel ? rw : 32'(rm)}) : -34'sd1;
          else   lv <= ins ? $signed({2'b0, mapsel ? rw : 32'(rm)}) : -34'sd1;
          n <= !n;  st <= n ? DIV0 : NB;
        end
      end
      DIV0: begin ls <= (lv < 0) ? rv : lv; rs <= (rv < 0) ? lv : rv; st <= DIV1; end   // a missing side takes the other
      DIV1: begin                                   // g = (r - l) / (2 (2 A0 - l - r)), at most 1/2, 15 fractional bits
        automatic logic signed [37:0] d2 = 38'sd2 * (38'sd2 * $signed({6'b0, A0}) - 38'(ls) - 38'(rs));
        neg <= rs < ls;  num <= 34'((rs < ls) ? ls - rs : rs - ls);  rem <= 34'((rs < ls) ? ls - rs : rs - ls);
        den <= (d2 > 0) ? 38'(d2) : 38'd0;  q <= '0;  it <= '0;  st <= DIVL;
      end
      DIVL: begin
        if (den == 0) begin q <= '0; st <= NEXT; end                       // no curvature
        else if (it == 0 && 38'(num) >= den) begin q <= 15'd16384; st <= NEXT; end      // |g| >= 1: limited
        else begin
          automatic logic [38:0] r2 = {rem, 1'b0};
          if (r2 >= 39'(den)) begin rem <= 34'(r2 - 39'(den)); q <= {q[13:0], 1'b1}; end else begin rem <= 34'(r2); q <= {q[13:0], 1'b0}; end
          it <= it + 1'b1;  if (it == 4'd14) st <= NEXT;
        end
      end
      NEXT: begin
        automatic logic [14:0] g = (q > 15'd16384) ? 15'd16384 : q;
        automatic logic signed [21:0] u = 22'(int'(axis ? pb : pa) - 20) * 22'sd32768 + (neg ? -$signed({7'b0, g}) : $signed({7'b0, g}));
        if (mapsel) begin if (axis) uf_y <= u; else uf_x <= u; end else begin if (axis) us_y <= u; else us_x <= u; end
        if (!axis) begin axis <= 1'b1; st <= NB; end
        else if (!mapsel) begin mapsel <= 1'b1; axis <= 1'b0; ix <= iw; st <= PREP; end
        else st <= FIN;
      end
      FIN: begin done <= 1'b1; vs <= bm; vf <= bw; st <= IDLE; end
      default: st <= IDLE;
    endcase
    if (rst) begin st <= IDLE; sv <= 1'b0; end
  end
endmodule
