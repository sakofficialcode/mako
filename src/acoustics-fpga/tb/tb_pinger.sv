// Pinger receiver against its model (model/make_vectors.m 'pinger'): one simulated group of three pings at 30 kHz.
// Compares every step: down-converter output, per-hop powers and noise level, triggers, snapshots, maps, headings.
module tb_pinger;
  localparam int SPACING = 256;                 // clocks per converter sample (512 in the real system)
  logic clk = 0, rst = 1;  always #5 clk = ~clk;

  int n [5];                                    // samples, outputs, hops, triggers, pings
  logic [95:0]  xm [65536];   logic [159:0] ym [32768];
  logic [207:0] hp [2048], ho [2048];  logic [59:0] hn [2048];  logic [87:0] tg [16];
  logic [47:0]  zm [1024];  logic [35:0] info [16];  logic [23:0] m8 [32768];  logic [95:0] rs [16];  logic [31:0] regs [17];
  string set = "p";                            // test set: p (strong pings) or q (faint pings), +set=q
  initial begin
    int f; void'($value$plusargs("set=%s", set));
    f = $fopen({set, "_n.txt"}, "r"); void'($fscanf(f, "%d %d %d %d %d", n[0], n[1], n[2], n[3], n[4])); $fclose(f);
    $readmemh({set, "_x.mem"}, xm);  $readmemh({set, "_y.mem"}, ym);  $readmemh({set, "_hp.mem"}, hp);  $readmemh({set, "_ho.mem"}, ho);  $readmemh({set, "_hn.mem"}, hn);
    $readmemh({set, "_trig.mem"}, tg);  $readmemh({set, "_z.mem"}, zm);  $readmemh({set, "_info.mem"}, info);  $readmemh({set, "_m8.mem"}, m8);  $readmemh({set, "_res.mem"}, rs);
    $readmemh({set, "_regs.mem"}, regs);
  end

  logic [31:0] inc;  logic [3:0][19:0] DX, DY;  logic [3:0][31:0] FX, FY;  logic clear = 0;
  logic x_valid = 0;  logic [3:0][23:0] x;
  logic res_valid, res_strong;  logic [31:0] res_start, res_vs, res_vf;  logic signed [21:0] us_x, us_y, uf_x, uf_y;
  logic y_valid, hop_valid, hop_hit, trig, snap_done, m_valid;  logic [3:0][19:0] yi, yq;  logic [3:0][49:0] hop_p, hop_o;
  logic [53:0] hop_na, trig_n;  logic [31:0] trig_hop;  logic [10:0] m_addr;  logic [23:0] m_val;
  pinger dut (.clk, .rst, .inc, .DX, .DY, .FX, .FY, .clear, .x_valid, .x, .res_valid, .res_start, .res_strong,
              .res_us_x(us_x), .res_us_y(us_y), .res_uf_x(uf_x), .res_uf_y(uf_y), .res_vs, .res_vf,
              .y_valid, .yi, .yq, .hop_valid, .hop_hit, .hop_p, .hop_o, .hop_na, .trig, .snap_done, .trig_hop, .trig_n,
              .m_valid, .m_addr, .m_val);

  int ny = 0, nh = 0, nt = 0, ns = 0, nm = 0, nr = 0;  int err [7] = '{default: 0};
  string nm_ [7] = '{"down-converter", "hop powers", "noise and votes", "triggers", "snapshots", "maps", "headings"};
  task automatic bad(int k, string s); if (err[k] < 5) $display("MISMATCH %s: %s", nm_[k], s); err[k]++; endtask
  always @(posedge clk) begin
    if (y_valid) begin if (ny < n[1] && {yi, yq} !== ym[ny]) bad(0, $sformatf("output %0d", ny)); ny++; end
    if (hop_valid) begin
      if (nh < n[2]) begin
        for (int c = 0; c < 4; c++) begin
          if (hop_p[c] !== hp[nh][52*c +: 50]) bad(1, $sformatf("hop %0d P%0d %0d vs %0d", nh, c, hop_p[c], hp[nh][52*c +: 50]));
          if (hop_o[c] !== ho[nh][52*c +: 50]) bad(1, $sformatf("hop %0d O%0d", nh, c));
        end
        if (hop_na !== hn[nh][57:4] || hop_hit !== hn[nh][0]) bad(2, $sformatf("hop %0d Na %0d vs %0d hit %b vs %b", nh, hop_na, hn[nh][57:4], hop_hit, hn[nh][0]));
      end
      nh++;
    end
    if (trig) begin if (nt >= n[3] || trig_hop !== tg[nt][87:56] || trig_n !== tg[nt][53:0]) bad(3, $sformatf("trigger %0d at hop %0d", nt, trig_hop)); nt++; end
    if (snap_done) begin
      if (ns < n[4]) begin
        if ({dut.u_snap.start, dut.u_snap.prof_a} !== {info[ns][35:4], info[ns][0]}) bad(4, $sformatf("ping %0d start %0d vs %0d", ns, dut.u_snap.start, info[ns][35:4]));
        for (int i = 0; i < 80; i++)
          if (dut.u_snap.zmem[i%20][42*(i/20) +: 42] !== {zm[80*ns+i][44:24], zm[80*ns+i][20:0]}) bad(4, $sformatf("ping %0d sample %0d", ns, i));
      end
      ns++;
    end
    if (m_valid) begin if (m_val !== m8[1681*(ns-1) + m_addr]) bad(5, $sformatf("ping %0d direction %0d: %0d vs %0d", ns-1, m_addr, m_val, m8[1681*(ns-1) + m_addr])); nm++; end
    clear <= 1'b0;
    if (res_valid) begin
      if ({24'(us_x), 24'(us_y), 24'(uf_x), 24'(uf_y)} !== rs[nr]) bad(6, $sformatf("ping %0d: %0d %0d %0d %0d", nr, us_x, us_y, uf_x, uf_y));
      $display("ping %0d: start %0d, prof_a %b, heading %.2f deg (this ping), %.2f deg (fused)", nr, res_start, res_strong,
               $atan2(real'(us_y), real'(us_x))*180/3.14159265, $atan2(real'(uf_y), real'(uf_x))*180/3.14159265);
      nr++;  if (nr % 3 == 0) clear <= 1'b1;
    end
  end

  initial begin
    inc = regs[0];
    for (int h = 0; h < 4; h++) begin DX[h] = 20'(regs[1+h]); DY[h] = 20'(regs[5+h]); FX[h] = regs[9+h]; FY[h] = regs[13+h]; end
    repeat (20) @(posedge clk);  rst <= 0;  repeat (20) @(posedge clk);
    for (int i = 0; i < n[0]; i++) begin
      x_valid <= 1'b1;  x <= xm[i];  @(posedge clk);  x_valid <= 1'b0;
      repeat (SPACING-1) @(posedge clk);
    end
    fork : wait_end
      wait (nr == n[4] && nh == n[2]);
      repeat (2_000_000) @(posedge clk);
    join_any
    disable wait_end;
    repeat (100) @(posedge clk);
    $display("checked: %0d of %0d outputs, %0d of %0d hops, %0d of %0d triggers, %0d of %0d snapshots, %0d map values, %0d of %0d pings",
             ny, n[1], nh, n[2], nt, n[3], ns, n[4], nm, nr, n[4]);
    for (int k = 0; k < 7; k++) $display("  %-16s %0d mismatches", nm_[k], err[k]);
    if (err.sum() == 0 && ny == n[1] && nh == n[2] && nt == n[3] && nr == n[4] && nm == 1681*n[4]) $display("PASS tb_pinger set %s", set); else $display("FAIL tb_pinger set %s", set);
    $finish;
  end
endmodule
