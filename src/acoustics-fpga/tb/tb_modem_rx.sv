// Modem receiver against its model (model/make_vectors.m 'modem'): one packet ("GO") from the fixed-point
// transmitter, through a simulated pool with noise. Compares the down-converter, the chirp search at every tau,
// the chirp start, the tone energies of every symbol and the decoded packet.
module tb_modem_rx;
  localparam int SPACING = 512;                 // clocks per converter sample, as in the real system (the chirp search needs them)
  logic clk = 0, rst = 1;  always #5 clk = ~clk;
  int n [5];                                    // samples, outputs, tau values, symbols, packets
  logic [95:0] xm [200000];  logic [159:0] ym [50000];  logic [83:0] sm [50000];  logic [191:0] em [600];  logic [39:0] pm [8];
  initial begin
    int f; f = $fopen("m_n.txt", "r"); void'($fscanf(f, "%d %d %d %d %d", n[0], n[1], n[2], n[3], n[4])); $fclose(f);
    $readmemh("m_x.mem", xm); $readmemh("m_y.mem", ym); $readmemh("m_s.mem", sm); $readmemh("m_e.mem", em); $readmemh("m_pkt.mem", pm);
  end
  logic x_valid = 0;  logic [3:0][23:0] x;
  logic pkt_valid, hdr_ok, ok, pkt_seq, blk_valid, y_valid, s_valid, det_valid, e_we;  logic [31:0] i0, s_tau, det_i0;
  logic [1:0] pkt_type;  logic [2:0] pkt_from, pkt_to;  logic [5:0] pkt_len;  logic [9:0] pkt_mask;  logic [4:0] byte_addr = 0;  logic [7:0] byte_data;
  logic [9:0][31:0] blk_nq;  logic [3:0][19:0] yi, yq;  logic [51:0] s_val;  logic [15:0] s_lg, s_L;  logic [8:0] e_addr;  logic [3:0][47:0] e_data;
  modem_rx dut (.clk, .rst, .x_valid, .x, .pkt_valid, .pkt_hdr_ok(hdr_ok), .pkt_ok(ok), .pkt_i0(i0), .pkt_type, .pkt_from, .pkt_to, .pkt_seq,
                .pkt_len, .pkt_mask, .byte_addr, .byte_data, .blk_valid, .blk_nq, .y_valid, .yi, .yq, .s_valid, .s_tau, .s_val, .s_lg, .s_L,
                .det_valid, .det_i0, .e_we, .e_addr, .e_data);

  int ny = 0, ns = 0, nd = 0, ne = 0, np = 0;  int err [5] = '{default: 0};
  string nm_ [5] = '{"down-converter", "chirp search", "chirp start", "tone energies", "packet"};
  task automatic bad(int k, string s); if (err[k] < 5) $display("MISMATCH %s: %s", nm_[k], s); err[k]++; endtask
  always @(posedge clk) begin
    if (y_valid) begin if (ny < n[1] && {yi, yq} !== ym[ny]) bad(0, $sformatf("output %0d", ny)); ny++; end
    if (s_valid && s_tau < n[2]) begin
      if ({s_val, s_lg, s_L} !== sm[s_tau]) bad(1, $sformatf("tau %0d: s %0d lg %0d L %0d vs %0d %0d %0d", s_tau, s_val, s_lg, s_L, sm[s_tau][83:32], sm[s_tau][31:16], sm[s_tau][15:0]));
      ns++;
    end
    if (det_valid) begin if (nd >= n[4] || det_i0 !== pm[nd][39:8]) bad(2, $sformatf("chirp %0d at %0d", nd, det_i0)); nd++; end
    if (e_we) begin if (ne >= n[3] || {e_data[0], e_data[1], e_data[2], e_data[3]} !== em[ne]) bad(3, $sformatf("symbol row %0d", ne)); ne++; end
    if (pkt_valid) begin
      automatic string txt = "";
      if (np >= n[4] || i0 !== pm[np][39:8] || hdr_ok !== pm[np][4] || ok !== pm[np][0]) bad(4, $sformatf("packet %0d", np));
      np++;
      fork begin
        for (int b = 0; b < pkt_len; b++) begin byte_addr <= 5'(b); @(posedge clk); #1 txt = {txt, string'(byte_data)}; end
        $display("packet at sample %0d: header %b, payload %b, type %0d from %0d to %0d seq %0d, %0d bytes \"%s\", mask %b",
                 i0, hdr_ok, ok, pkt_type, pkt_from, pkt_to, pkt_seq, pkt_len, txt, pkt_mask);
      end join_none
    end
  end
  initial begin
    repeat (20) @(posedge clk);  rst <= 0;  repeat (20) @(posedge clk);
    for (int i = 0; i < n[0]; i++) begin
      x_valid <= 1'b1;  x <= xm[i];  @(posedge clk);  x_valid <= 1'b0;
      repeat (SPACING-1) @(posedge clk);
    end
    repeat (300000) @(posedge clk);
    $display("checked: %0d of %0d outputs, %0d of %0d tau, %0d of %0d chirps, %0d of %0d symbol rows, %0d of %0d packets",
             ny, n[1], ns, n[2], nd, n[4], ne, n[3], np, n[4]);
    for (int k = 0; k < 5; k++) $display("  %-16s %0d mismatches", nm_[k], err[k]);
    if (err.sum() == 0 && ny == n[1] && ns == n[2] && nd == n[4] && ne == n[3] && np == n[4]) $display("PASS tb_modem_rx"); else $display("FAIL tb_modem_rx");
    $finish;
  end
endmodule
