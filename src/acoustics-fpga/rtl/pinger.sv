// Pinger receiver: dsp/pinger_rx.m and the fusion of validate/score_pings.m, in the same steps.
//   1 ddc            mix to 0 Hz, +-5 kHz filter, 192 -> 96 kSPS
//   2 pinger_detect  1 ms spectra every 0.25 ms, noise floors, two hydrophones two hops in a row
//   3-5 pinger_snap  4 ms snapshot, start of the ping, equaliser
//   6 pinger_beam    41 x 41 steered beam
//   7 pinger_peak    fusion over pings and the heading
// Registers (from the firmware, model/fx_beam_regs.m): inc (pinger frequency), DX, DY, FX, FY (array geometry).
module pinger (
  input  logic               clk, rst,
  input  logic [31:0]        inc,
  input  logic [3:0][19:0]   DX, DY,
  input  logic [3:0][31:0]   FX, FY,
  input  logic               clear,
  input  logic               x_valid,
  input  logic [3:0][23:0]   x,
  output logic               res_valid,      // one per ping
  output logic [31:0]        res_start,      // 96 kSPS sample of the ping's start
  output logic               res_strong,
  output logic signed [21:0] res_us_x, res_us_y, res_uf_x, res_uf_y,
  output logic [31:0]        res_vs, res_vf,
  // for the testbench
  output logic               y_valid,
  output logic [3:0][19:0]   yi, yq,
  output logic               hop_valid, hop_hit,
  output logic [3:0][49:0]   hop_p, hop_o,
  output logic [53:0]        hop_na,
  output logic               trig, snap_done,
  output logic [31:0]        trig_hop,
  output logic [53:0]        trig_n,
  output logic               m_valid,
  output logic [10:0]        m_addr,
  output logic [23:0]        m_val
);
  ddc #(.TAPS(48), .DEC(2), .DEPTH(64), .COEF("h_p.mem")) u_ddc (.clk, .rst, .inc, .x_valid, .x, .y_valid, .yi, .yq);
  pinger_detect u_det (.clk, .rst, .y_valid, .yi, .yq, .trig, .trig_hop, .trig_n, .hop_valid, .hop_p, .hop_o, .hop_na, .hop_hit);
  logic prof_a;  logic [31:0] start;  logic [4:0] z_addr;  logic [167:0] z_data;  logic m_last, beam_busy, pk_done;
  pinger_snap u_snap (.clk, .rst, .y_valid, .yi, .yq, .trig(trig && !beam_busy), .trig_hop, .trig_n,
                      .done(snap_done), .prof_a, .start, .z_addr, .z_data);
  pinger_beam u_beam (.clk, .rst, .start(snap_done), .prof_a, .DX, .DY, .FX, .FY, .z_addr, .z_data,
                      .m_valid, .m_last, .m_addr, .m_val, .busy(beam_busy));
  pinger_peak u_peak (.clk, .rst, .clear, .m_valid, .m_last, .m_addr, .m_val, .done(pk_done),
                      .us_x(res_us_x), .us_y(res_us_y), .uf_x(res_uf_x), .uf_y(res_uf_y), .vs(res_vs), .vf(res_vf));
  always_ff @(posedge clk) begin
    res_valid <= pk_done;
    if (snap_done) begin res_start <= start; res_strong <= prof_a; end
    if (rst) res_valid <= 1'b0;
  end
endmodule
