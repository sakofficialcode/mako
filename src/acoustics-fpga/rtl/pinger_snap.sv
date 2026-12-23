// Snapshot, start picker and equaliser: steps 3-5 of dsp/pinger_rx.m (model/fx_snap.m).
// Keeps the last 512 samples. After a trigger at hop h it takes the 384 samples ending 4 hops later (4 ms) and:
//  - p = power summed over the hydrophones, m = its largest value around the trigger (MATLAB rows 96..351);
//  - strong ping (profile A) if m > 3981 x the noise level N (36 dB), else profile B;
//  - start = first of two samples in a row above both k x N and m x drop (16 and -33 dB for A, 8 and -36 dB for B);
//  - 20 samples around the start, equalised for strong pings: z[n] = w[n] - 27/32 w[n-1] (undoes the pinger's ring-up).
// N comes from the detector as 16 x (sum over 24 samples), so p is compared as 384 p (= 16 x 24 p).
// One multiplier, 12 clocks per sample of the snapshot: about 5 000 clocks per ping.
module pinger_snap (
  input  logic              clk, rst,
  input  logic              y_valid,
  input  logic [3:0][19:0]  yi, yq,
  input  logic              trig,
  input  logic [31:0]       trig_hop,
  input  logic [53:0]       trig_n,
  output logic              done,           // pulse: z, prof_a and start are ready
  output logic              prof_a,
  output logic [31:0]       start,          // 96 kSPS sample of the start
  input  logic [4:0]        z_addr,         // read port for the beam: sample 0..19, all four hydrophones
  output logic [167:0]      z_data          // {hydrophone 4 .. 1}, each {I, Q} of 21 bits, one clock later
);
  import consts_pkg::*;
  (* ram_style = "block" *) logic [159:0] ring [512];  // {I4, Q4, ..., I1, Q1}
  logic [31:0] n;                                       // samples written
  always_ff @(posedge clk) begin
    if (y_valid) begin ring[n[8:0]] <= {yi[3], yq[3], yi[2], yq[2], yi[1], yq[1], yi[0], yq[0]}; n <= n + 1'b1; end
    if (rst) n <= '0;
  end
  (* ram_style = "distributed" *) logic [167:0] zmem [32];
  always_ff @(posedge clk) z_data <= zmem[z_addr];

  typedef enum logic [3:0] {IDLE, WAIT, PWR, PROF, PM1, PROF2, PM2, SCAN, SDRAIN, LOAD, LDRAIN, FIN} st_t;  st_t st;
  logic [65:0] ma, macc;  logic [16:0] mb;  logic pa_r;      // shift-and-add multiplier, one bit per clock
  logic [31:0] ws;  logic [53:0] N;  logic [8:0] i;  logic [3:0] pc;
  logic [159:0] rd;  logic signed [19:0] mo;  logic signed [39:0] sq;  logic [41:0] pacc, m;
  (* ram_style = "block" *) logic [41:0] pmem [384];
  logic [56:0] T2;  logic [59:0] thrN;
  logic prev, found;  logic [8:0] j0;
  wire [8:0] raddr = 9'(ws[8:0] + ((st == LOAD) ? 9'(j0 - 9'd9 + 9'(i)) : i));
  always_ff @(posedge clk) rd <= ring[raddr];

  // pass 2: start; pass 3: the 20 samples
  logic [41:0] ps;  logic pv, pv2;  logic [8:0] pi1, pi2;  logic ab;
  logic lv1;  logic [4:0] li1;  logic signed [19:0] pr [4], pq [4];
  function automatic logic signed [20:0] eqz(input logic signed [19:0] v, input logic signed [19:0] u, input logic on);
    logic signed [24:0] t;  t = (25'(u) <<< 4) + (25'(u) <<< 3) + (25'(u) <<< 1) + 25'(u);       // 27 u
    return on ? 21'(v) - 21'(t >>> 5) : 21'(v);
  endfunction
  always_ff @(posedge clk) begin
    done <= 1'b0;
    pv <= (st == SCAN);  pi1 <= i;  ps <= pmem[i];
    pv2 <= pv;  pi2 <= pi1;
    ab <= ({ps, 8'b0} + {1'b0, ps, 7'b0} > 51'(thrN)) && (57'(ps) > T2);     // 384 p > k N and p > m x drop
    lv1 <= (st == LOAD);  li1 <= 5'(i);
    sq <= mo * mo;
    case (st)
      IDLE: if (trig) begin ws <= (trig_hop + 32'd5) * 24 - 32'd384; N <= trig_n; st <= WAIT; end
      WAIT: if (n >= ws + 32'd384) begin st <= PWR; i <= '0; pc <= '0; m <= '0; end
      PWR: begin                                         // p(i): the 8 squares of sample i, one per clock
        pc <= pc + 1'b1;
        if (pc >= 4'd1 && pc <= 4'd8) mo <= $signed(rd[20*(8 - pc) +: 20]);   // I4, Q4, ..., I1, Q1 (rd is ready from pc = 1)
        if (pc == 4'd2) pacc <= '0; else if (pc >= 4'd3 && pc <= 4'd10) pacc <= pacc + 42'(sq);
        if (pc == 4'd11) begin
          pmem[i] <= pacc;  if (i >= 9'd95 && i <= 9'd350 && pacc > m) m <= pacc;
          pc <= '0;  i <= i + 1'b1;  if (i == 9'd383) st <= PROF;
        end
      end
      PROF: begin ma <= 66'(N); mb <= 17'(LEVEL); macc <= '0; st <= PM1; end            // N x LEVEL
      PM1: if (mb != 0) begin if (mb[0]) macc <= macc + ma; ma <= ma << 1; mb <= mb >> 1; end
           else begin pa_r <= 66'({m, 8'b0}) + 66'({m, 7'b0}) > macc; st <= PROF2; end   // 384 m > N x LEVEL: strong
      PROF2: begin
        prof_a <= pa_r;  thrN <= pa_r ? 60'(N) << 4 : 60'(N) << 3;
        ma <= 66'(m);  mb <= pa_r ? 17'(DROP_A) : 17'(DROP_B);  macc <= '0;  st <= PM2;   // m x drop
      end
      PM2: if (mb != 0) begin if (mb[0]) macc <= macc + ma; ma <= ma << 1; mb <= mb >> 1; end
           else begin T2 <= 57'(macc >> 24); st <= SCAN; i <= 9'd95; prev <= 1'b0; found <= 1'b0; j0 <= 9'd287; end
      SCAN: begin i <= i + 1'b1; if (i == 9'd350) st <= SDRAIN; end    // positions 95 .. 350 (0-based)
      SDRAIN: if (!pv && !pv2) begin st <= LOAD; i <= '0; end
      LOAD: begin i <= i + 1'b1; if (i == 9'd19) st <= LDRAIN; end
      LDRAIN: if (!lv1) st <= FIN;
      FIN: begin done <= 1'b1; start <= ws + 32'(j0); st <= IDLE; end
      default: st <= IDLE;
    endcase
    if (pv2) begin                                       // two in a row above the threshold
      if (prev && ab && !found) begin found <= 1'b1; j0 <= pi2 - 1'b1; end
      prev <= ab;
    end
    if (lv1) begin                                       // sample li1 of the 20; the equaliser uses the one before it
      automatic logic [167:0] wz;
      for (int k = 0; k < 4; k++) begin
        automatic logic signed [19:0] vi = $signed(rd[40*k+20 +: 20]), vq = $signed(rd[40*k +: 20]);
        wz[42*k +: 42] = {eqz(vi, pr[k], prof_a && li1 != 0), eqz(vq, pq[k], prof_a && li1 != 0)};
        pr[k] <= vi;  pq[k] <= vq;
      end
      zmem[li1] <= wz;
    end
    if (rst) begin st <= IDLE; pv <= 1'b0; pv2 <= 1'b0; lv1 <= 1'b0; end
  end
endmodule
