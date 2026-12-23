// Soft-decision Viterbi decoder for the rate 1/2, K = 7 code (generators 171, 133), receiving step 8
// (modem/viterbi_decode.m, conv_encode.m). Reads the confidences through the de-interleaver: coded bit i sits at
// position (i * q) mod n in sending order (modem/interleaver.m). Same trellis and tie-break as the MATLAB decoder:
// state = last six bits, newest in the top bit; on equal metrics the predecessor with old bit 0 wins.
// One state per clock (read and add, then compare and write): 66 clocks per step, then the traceback from state 0
// (the six tail bits are zero). Path metrics sit in two small RAMs, even and odd states, so that one read gives
// both predecessors {s[4:0], 0} and {s[4:0], 1}.
module viterbi (
  input  logic              clk, rst,
  input  logic              go,
  input  logic [8:0]        steps,                 // coded bits / 2, tail included
  input  logic [9:0]        q,                     // interleaver step
  output logic [9:0]        l_addr,
  input  logic signed [7:0] l_data,                // one clock after l_addr
  output logic              done,
  input  logic [8:0]        b_addr,                // decoded bit b_addr (0 = first), valid after done
  output logic              b_data
);
  logic signed [23:0] pme [64], pmo [64];          // address {bank, state / 2}
  (* ram_style = "block" *) logic [63:0] dec [512];  logic [63:0] dw;  logic bits [512];
  typedef enum logic [2:0] {IDLE, INIT, RDL, ACS, ACSW, STEP, TB, FIN} st_t;  st_t st;
  logic bank;  logic [8:0] k;  logic [5:0] s;  logic [9:0] ptr, n2;  logic [1:0] rl;  logic signed [7:0] L1, L2;
  logic [5:0] ts;  logic [8:0] tk;  logic [63:0] dr;  logic [1:0] tw;
  logic av;  logic [5:0] as;  logic signed [23:0] am0, am1;
  assign b_data = bits[b_addr];
  function automatic logic signed [23:0] bm(input logic [6:0] r, input logic signed [7:0] a, b);
    return ((^(r & 7'b1111001)) ? -24'(a) : 24'(a)) + ((^(r & 7'b1011011)) ? -24'(b) : 24'(b));
  endfunction

  // metric RAM writes: the initial metrics, or the survivor from ACS stage 2
  wire sel = am1 > am0;
  wire we_e = (st == INIT) || (av && !as[0]), we_o = (st == INIT) || (av && as[0]);
  wire [5:0] wa = (st == INIT) ? {1'b0, s[4:0]} : {!bank, as[5:1]};
  wire signed [23:0] wd_e = (st == INIT) ? ((s[4:0] == 0) ? 24'sd0 : -24'sd65536) : (sel ? am1 : am0);
  wire signed [23:0] wd_o = (st == INIT) ? -24'sd65536 : (sel ? am1 : am0);
  always_ff @(posedge clk) begin
    if (we_e) pme[wa] <= wd_e;
    if (we_o) pmo[wa] <= wd_o;
  end

  always_ff @(posedge clk) begin
    done <= 1'b0;
    // ACS stage 1: both predecessors plus their branch metrics
    av <= (st == ACS);  as <= s;
    am0 <= pme[{bank, s[4:0]}] + bm({s[5], s[4:0], 1'b0}, L1, L2);
    am1 <= pmo[{bank, s[4:0]}] + bm({s[5], s[4:0], 1'b1}, L1, L2);
    // ACS stage 2: the larger wins (written above); the decision bit of state as enters at the top
    if (av) dw <= {sel, dw[63:1]};
    case (st)
      IDLE: if (go) begin st <= INIT; s <= '0; k <= '0; bank <= 1'b0; ptr <= '0; n2 <= 10'({steps, 1'b0}); rl <= '0; end
      INIT: begin s <= s + 1'b1; if (s == 6'd31) begin st <= RDL; s <= '0; end end
      RDL: begin                                         // the two confidences of this step
        rl <= rl + 1'b1;
        if (rl == 2'd0 || rl == 2'd1) begin l_addr <= ptr; ptr <= (ptr + q >= n2) ? ptr + q - n2 : ptr + q; end
        if (rl == 2'd2) L1 <= l_data;
        if (rl == 2'd3) begin L2 <= l_data; st <= ACS; s <= '0; end
      end
      ACS:  begin s <= s + 1'b1; if (s == 6'd63) st <= ACSW; end
      ACSW: st <= STEP;                                  // stage 2 of state 63
      STEP: begin
        dec[k] <= dw;  bank <= !bank;  k <= k + 1'b1;  rl <= '0;
        if (k + 1'b1 == steps) begin st <= TB; ts <= '0; tk <= steps - 1'b1; tw <= '0; end else st <= RDL;
      end
      TB: begin                                          // traceback, one step per 2 clocks (decision memory read)
        tw <= tw + 1'b1;
        if (tw == 2'd0) dr <= dec[tk];
        if (tw == 2'd1) begin
          bits[tk] <= ts[5];  ts <= {ts[4:0], dr[ts]};  tw <= '0;
          if (tk == 0) st <= FIN; else tk <= tk - 1'b1;
        end
      end
      FIN: begin done <= 1'b1; st <= IDLE; end
      default: st <= IDLE;
    endcase
    if (rst) begin st <= IDLE; av <= 1'b0; end
  end
endmodule
