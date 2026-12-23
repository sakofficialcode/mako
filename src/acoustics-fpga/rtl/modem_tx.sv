// Modem transmitter: modem/modem_tx.m in the same steps (model/fx_modem_tx.m).
//   1 CRC-8 on the header, CRC-16 on the payload       2 convolutional code, rate 1/2, K = 7
//   3 interleaver (position (i * q) mod n)              4 two bits per symbol pick one of four tones
//   5 hopping: header on sub-bands 1-5, payload on the mask, every other allowed sub-band first
//   6 start chirp 44 -> 64 kHz, symbols of 6 ms + 1 ms, end chirp 64 -> 44 kHz, Tukey edges
// Every tone starts at phase 0 (MATLAB: random). The phase runs at 98.304 MHz (48 bits), the envelope per 192 kHz
// sample. Outputs: the waveform at 192 kHz (for a converter, and to check against the model) and, every clock,
// cos(phase) with the threshold that gives the H-bridge (hbridge.sv) a fundamental proportional to the envelope.
module modem_tx (
  input  logic               clk, rst,
  input  logic               start,
  input  logic [1:0]         h_type,
  input  logic [2:0]         h_from, h_to,
  input  logic               h_seq,
  input  logic [9:0]         mask,            // bit 0: sub-band 1
  input  logic [5:0]         len,             // payload bytes, 1..32
  output logic [4:0]         byte_addr,       // payload byte byte_addr, combinational
  input  logic [7:0]         byte_data,
  output logic               busy,
  output logic               s_valid,         // one per 192 kHz sample
  output logic signed [17:0] s,
  output logic               on,              // tone or chirp present, aligned with cosv
  output logic signed [17:0] cosv,
  output logic [17:0]        thr
);
  import consts_pkg::*;
  logic [47:0] tinc [40];  initial $readmemh("tinc.mem", tinc);
  logic [17:0] trise [288], tthr [288], crise [384], cthr [384];
  initial begin $readmemh("trise.mem", trise); $readmemh("tthr.mem", tthr); $readmemh("crise.mem", crise); $readmemh("cthr.mem", cthr); end

  // ---- steps 1-3: bits, code, interleaver into the sending order
  logic air [1024];                               // header 76 coded bits at 0..75, payload at 76..
  logic aw_en, aw_d;  logic [9:0] aw_a;           // its one write port
  always_ff @(posedge clk) if (aw_en) air[aw_a] <= aw_d;
  logic ph2, c2r, bsv;  logic [9:0] p1r, p2r;     // each input bit takes two clocks, one per coded bit
  typedef enum logic [3:0] {IDLE, HB, HC, HT, DB, DC, DT_, ORDER, SEND} st_t;  st_t st;
  logic [23:0] hf;  logic [8:0] i, ncod, nd;  logic [9:0] pos, qq, base;  logic [7:0] crc8;  logic [15:0] crc16;  logic [5:0] sr;
  logic [3:0] ord [10], ok_n;  logic [3:0] ob, oo, ocnt;  logic oph;
  wire [6:0] g1 = 7'b1111001, g2 = 7'b1011011;
  task automatic put(input logic b);              // encode one bit: two coded bits to their interleaved positions
    if (!ph2) begin                               // first clock: both coded bits, the first one written
      automatic logic [6:0] r = {b, sr};
      automatic logic [10:0] n2 = {ncod, 1'b0};
      automatic logic [10:0] p1 = 11'(pos) + 11'(qq);  automatic logic [10:0] p2;
      if (p1 >= n2) p1 = p1 - n2;
      p2 = p1 + 11'(qq);  if (p2 >= n2) p2 = p2 - n2;
      aw_en <= 1'b1;  aw_a <= base + pos;  aw_d <= ^(r & g1);
      c2r <= ^(r & g2);  p1r <= 10'(p1);  p2r <= 10'(p2);  bsv <= b;  ph2 <= 1'b1;
    end else begin                                // second clock: the second one, then the next bit
      aw_en <= 1'b1;  aw_a <= base + p1r;  aw_d <= c2r;  pos <= p2r;  sr <= {bsv, sr[5:1]};  ph2 <= 1'b0;
    end
  endtask
  assign byte_addr = i[7:3];
  // ---- step 6: the waveform
  typedef enum logic [2:0] {UP, GAP1, TONE, SGAP, DOWN, GAP2} seg_t;  seg_t seg;
  logic [11:0] m;  logic [8:0] sym, nsym;  logic [47:0] ph, inc, dinc;  logic [8:0] clk512;
  logic [3:0] hb;  logic seg_on, chirp, tb0, tb1;
  logic [8:0] nx_ks;  logic [3:0] nx_hk;  logic [47:0] nx_inc;     // the next symbol, worked out during the gap
  logic signed [17:0] cs, sn;
  sincos u_nco (.clk, .a(ph[47:36]), .c(cs), .s(sn));
  assign busy = (st != IDLE);
  function automatic logic [3:0] hdr_band(input logic [3:0] r);
    case (r) 0: return 4'd1; 1: return 4'd3; 2: return 4'd5; 3: return 4'd2; default: return 4'd4; endcase
  endfunction
  wire [3:0] band = (sym < 9'd38) ? hdr_band(hb) : ord[hb];   // sub-band of symbol sym
  // envelope and H-bridge threshold of sample m of a segment
  function automatic logic [17:0] envl(input logic ch, input logic [11:0] mm, input logic t);
    if (ch) return (mm < 384) ? (t ? cthr[mm] : crise[mm]) : (mm > 3456) ? (t ? cthr[12'd3840 - mm] : crise[12'd3840 - mm]) : (t ? 18'd0 : 18'd131071);
    return (mm < 288) ? (t ? tthr[mm] : trise[mm]) : (mm > 864) ? (t ? tthr[12'd1152 - mm] : trise[12'd1152 - mm]) : (t ? 18'd0 : 18'd131071);
  endfunction
  logic sv1, sv2, sv3, sv4;  logic [17:0] e1, e2, e3, t1, t2, t3;  logic o1, o2, o3;  logic signed [35:0] prod;
  always_ff @(posedge clk) begin
    s_valid <= 1'b0;  aw_en <= 1'b0;
    case (st)
      IDLE: if (start) begin
        st <= HB;  i <= '0;  pos <= '0;  base <= '0;  sr <= '0;  crc8 <= '0;  qq <= 10'(ILQ_H);  ncod <= 9'd38;  ph2 <= 1'b0;
        hf <= {h_type, h_from, h_to, h_seq, 5'(len - 6'd1), mask[0], mask[1], mask[2], mask[3], mask[4], mask[5], mask[6], mask[7], mask[8], mask[9]};
      end
      HB: begin                                         // 24 header bits, then CRC-8, then 6 zeros
        automatic logic b = hf[23];
        put(b);
        if (ph2) begin hf <= {hf[22:0], 1'b0}; crc8 <= {crc8[6:0], 1'b0} ^ ((crc8[7] ^ b) ? 8'h07 : 8'h00); i <= i + 1'b1; if (i == 9'd23) begin st <= HC; i <= '0; end end
      end
      HC: begin put(crc8[7]); if (ph2) begin crc8 <= {crc8[6:0], 1'b0}; i <= i + 1'b1; if (i == 9'd7) begin st <= HT; i <= '0; end end end
      HT: begin
        put(1'b0);
        if (ph2) begin
          i <= i + 1'b1;
          if (i == 9'd5) begin st <= DB; i <= '0; pos <= '0; base <= 10'd76; sr <= '0; crc16 <= 16'hFFFF; nd <= 9'(8*len + 22); ncod <= 9'(8*len + 22); qq <= 10'(ILQ[len]); end
        end
      end
      DB: begin                                         // payload bits, MSB first, then CRC-16, then 6 zeros
        automatic logic b = byte_data[3'd7 - i[2:0]];
        put(b);
        if (ph2) begin crc16 <= {crc16[14:0], 1'b0} ^ ((crc16[15] ^ b) ? 16'h1021 : 16'h0000); i <= i + 1'b1; if (i + 1'b1 == 9'(8*len)) begin st <= DC; i <= '0; end end
      end
      DC: begin put(crc16[15]); if (ph2) begin crc16 <= {crc16[14:0], 1'b0}; i <= i + 1'b1; if (i == 9'd15) begin st <= DT_; i <= '0; end end end
      DT_: begin put(1'b0); if (ph2) begin i <= i + 1'b1; if (i == 9'd5) begin st <= ORDER; ob <= '0; oo <= '0; ocnt <= '0; oph <= 1'b0; end end end
      ORDER: begin                                      // hop order of the payload, as the receiver computes it:
        if (mask[ob]) begin                             // allowed sub-bands at even places in the list, then odd ones
          if (ocnt[0] == oph) begin ord[oo] <= ob + 1'b1; oo <= oo + 1'b1; end
          ocnt <= ocnt + 1'b1;
        end
        ob <= ob + 1'b1;
        if (ob == 4'd9) begin
          ob <= '0;  ocnt <= '0;  oph <= 1'b1;
          if (oph) begin
            ok_n <= 4'($countones(mask));  nsym <= 9'd38 + nd;
            clk512 <= '0;  sym <= '0;  hb <= '0;  st <= SEND;  seg <= UP;  m <= '0;
            ph <= '0;  inc <= CINC_UP;  dinc <= DINC;  chirp <= 1'b1;  seg_on <= 1'b1;
          end
        end
      end
      SEND: begin                                       // every clock: phase; every 512 clocks: next sample
        ph <= ph + inc;  inc <= inc + dinc;  clk512 <= clk512 + 1'b1;
        if ((seg == GAP1 || seg == SGAP) && clk512 == 9'd5 && m < 12'd2) begin    // the next symbol's two coded bits
          automatic logic [8:0] kn = (seg == GAP1) ? 9'd0 : sym + 1'b1;
          automatic logic bt = air[{kn, m[0]}];
          if (m[0]) tb1 <= bt; else tb0 <= bt;
        end
        if ((seg == GAP1 || seg == SGAP) && m == 12'd2 && clk512 == 9'd9) begin       // the next symbol and sub-band ...
          automatic logic [8:0] ks = (seg == GAP1) ? 9'd0 : sym + 1'b1;
          nx_ks <= ks;
          nx_hk <= (seg == GAP1) ? 4'd0 : ((ks == 9'd38) ? 4'd0 : ((hb + 1'b1 == ((ks < 9'd38) ? 4'd5 : ok_n)) ? 4'd0 : hb + 1'b1));
        end
        if ((seg == GAP1 || seg == SGAP) && m == 12'd2 && clk512 == 9'd10) begin      // ... and its tone
          automatic logic [3:0] bd = (nx_ks < 9'd38) ? hdr_band(nx_hk) : ord[nx_hk];
          nx_inc <= tinc[6'({bd - 4'd1, 2'b00}) + 6'({tb0, tb1})];
        end
        if (clk512 == 9'd511) begin
          m <= m + 1'b1;
          case (seg)                                    // start chirp 3840, pause 960, symbols 1152 + 192, end chirp 3840, pause 960
            UP:   if (m == 12'd3839) begin seg <= GAP1; m <= '0; seg_on <= 1'b0; end
            GAP1, SGAP: if (m == ((seg == GAP1) ? 12'd959 : 12'd191)) begin
                    m <= '0;
                    if (seg == SGAP && sym + 1'b1 == nsym) begin seg <= DOWN; seg_on <= 1'b1; chirp <= 1'b1; ph <= '0; inc <= CINC_DN; dinc <= -DINC; end
                    else begin sym <= nx_ks; hb <= nx_hk; seg <= TONE; seg_on <= 1'b1; chirp <= 1'b0; ph <= '0; dinc <= '0; inc <= nx_inc; end
                  end
            TONE: if (m == 12'd1151) begin seg <= SGAP; m <= '0; seg_on <= 1'b0; end
            DOWN: if (m == 12'd3839) begin seg <= GAP2; m <= '0; seg_on <= 1'b0; end
            default: if (m == 12'd959) st <= IDLE;
          endcase
        end
      end
      default: st <= IDLE;
    endcase
    // envelope and threshold of the current sample, delayed to meet the sincos output (3 clocks)
    e1 <= seg_on ? envl(chirp, m, 1'b0) : 18'd0;  t1 <= seg_on ? envl(chirp, m, 1'b1) : 18'd131071;  o1 <= (st == SEND) && seg_on;
    sv1 <= (st == SEND) && clk512 == 9'd0;
    e2 <= e1;  t2 <= t1;  o2 <= o1;  sv2 <= sv1;
    e3 <= e2;  t3 <= t2;  o3 <= o2;  sv3 <= sv2;
    on <= o3;  cosv <= cs;  thr <= t3;
    prod <= $signed({1'b0, e3}) * cs;  sv4 <= sv3;
    if (sv4) begin s_valid <= 1'b1; s <= 18'((prod + 36'sd65536) >>> 17); end
    if (rst) begin st <= IDLE; sv1 <= 1'b0; sv2 <= 1'b0; sv3 <= 1'b0; sv4 <= 1'b0; o1 <= 1'b0; o2 <= 1'b0; o3 <= 1'b0; end
  end
endmodule
