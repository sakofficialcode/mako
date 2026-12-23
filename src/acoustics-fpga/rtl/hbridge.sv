// H-bridge drive for the transmit hydrophone (model/fx_pwm.m). Three levels, decided every clock (98.304 MHz):
// +1 while cos(phase) > thr, -1 while cos(phase) < -thr, else 0. thr = sqrt(1 - envelope^2) makes the fundamental
// 4/pi x envelope, so the Tukey edges of tones and chirps survive. Leg A high for +1, leg B high for -1, both legs
// low for 0 (also in the pauses between symbols); DT clocks with both switches of a leg off whenever that leg
// changes. Everything off while not sending. Driver and transformer are not chosen yet: DT = 10 (102 ns) is a guess.
module hbridge #(parameter int DT = 10) (
  input  logic               clk, rst,
  input  logic               active,          // a packet is being sent
  input  logic               on,              // tone or chirp present (aligned with cosv and thr)
  input  logic signed [17:0] cosv,
  input  logic [17:0]        thr,
  output logic               ah, al, bh, bl
);
  wire signed [18:0] t = $signed({1'b0, thr});
  wire want_a = on && (19'(cosv) > t), want_b = on && (19'(cosv) < -t);
  logic sa, sb;  logic [7:0] ca, cb;
  always_ff @(posedge clk) begin
    automatic logic offa, offb;
    if (want_a != sa && ca == 0) begin sa <= want_a; ca <= 8'(DT - 1); offa = 1'b1; end
    else if (ca != 0) begin ca <= ca - 1'b1; offa = 1'b1; end
    else offa = 1'b0;
    if (want_b != sb && cb == 0) begin sb <= want_b; cb <= 8'(DT - 1); offb = 1'b1; end
    else if (cb != 0) begin cb <= cb - 1'b1; offb = 1'b1; end
    else offb = 1'b0;
    ah <= active && !offa && sa;  al <= active && !offa && !sa;
    bh <= active && !offb && sb;  bl <= active && !offb && !sb;
    if (rst || !active) begin sa <= 1'b0; sb <= 1'b0; ca <= '0; cb <= '0; ah <= 1'b0; al <= 1'b0; bh <= 1'b0; bl <= 1'b0; end
  end
endmodule
