// Modem transmitter against its model (model/make_vectors.m 'modem'): the same packet as tb_modem_rx.
// Compares the 192 kHz waveform sample by sample, the three-level H-bridge decision clock by clock over the first
// 40 samples of the first symbol, and the gates with their dead time.
module tb_modem_tx;
  logic clk = 0, rst = 1;  always #5 clk = ~clk;
  int n [2];  logic [19:0] sm [120000];  logic [55:0] cfg [1];  logic [7:0] bm [32];  logic [3:0] lm [32768], gm [32768];
  initial begin
    int f; f = $fopen("t_n.txt", "r"); void'($fscanf(f, "%d %d", n[0], n[1])); $fclose(f);
    $readmemh("t_s.mem", sm); $readmemh("t_cfg.mem", cfg); $readmemh("t_bytes.mem", bm); $readmemh("t_lvl.mem", lm); $readmemh("t_g.mem", gm);
  end
  logic start = 0, busy, s_valid, on, ah, al, bh, bl;  logic [4:0] byte_addr;  logic signed [17:0] s, cosv;  logic [17:0] thr;
  modem_tx dut (.clk, .rst, .start, .h_type(cfg[0][49:48]), .h_from(cfg[0][42:40]), .h_to(cfg[0][34:32]), .h_seq(cfg[0][24]),
                .mask(cfg[0][9:0]), .len(cfg[0][21:16]), .byte_addr, .byte_data(bm[byte_addr]), .busy, .s_valid, .s, .on, .cosv, .thr);
  hbridge #(.DT(10)) hb (.clk, .rst, .active(busy), .on, .cosv, .thr, .ah, .al, .bh, .bl);

  int ns = 0, nl = -1, rises = 0;  int err [3] = '{default: 0};  logic on_d = 0;  logic [3:0] g_d;
  string nm_ [3] = '{"waveform", "H-bridge level", "gates"};
  task automatic bad(int k, string t); if (err[k] < 5) $display("MISMATCH %s: %s", nm_[k], t); err[k]++; endtask
  always @(posedge clk) begin
    if (s_valid) begin if (ns >= n[0] || $signed(20'(s)) !== $signed(sm[ns])) bad(0, $sformatf("sample %0d: %0d vs %0d", ns, s, $signed(sm[ns]))); ns++; end
    on_d <= on;
    if (on && !on_d) begin rises++; if (rises == 2) nl = 0; end             // the first symbol (after the start chirp)
    if (nl >= 0 && nl < n[1]) begin
      automatic logic [3:0] lv = (cosv > $signed({1'b0, thr})) ? 4'd2 : (cosv < -$signed({1'b0, thr})) ? 4'd0 : 4'd1;
      if (lv !== lm[nl]) bad(1, $sformatf("clock %0d", nl));
      if (nl > 0 && {ah, al, bh, bl} !== gm[nl-1]) bad(2, $sformatf("clock %0d: %b vs %b", nl-1, {ah, al, bh, bl}, gm[nl-1]));
      nl++;
    end
    if ((ah && al) || (bh && bl)) bad(2, "both switches of a leg on");
  end
  initial begin
    repeat (20) @(posedge clk);  rst <= 0;  repeat (20) @(posedge clk);
    start <= 1;  @(posedge clk);  start <= 0;
    @(posedge clk);  wait (!busy);  repeat (100) @(posedge clk);
    $display("checked: %0d of %0d samples, %0d of %0d clocks of the first symbol", ns, n[0], nl, n[1]);
    for (int k = 0; k < 3; k++) $display("  %-16s %0d mismatches", nm_[k], err[k]);
    if (err.sum() == 0 && ns == n[0] && nl == n[1]) $display("PASS tb_modem_tx"); else $display("FAIL tb_modem_tx");
    $finish;
  end
endmodule
