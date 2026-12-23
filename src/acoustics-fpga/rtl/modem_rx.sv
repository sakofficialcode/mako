// Modem receiver: modem/modem_rx.m in the same steps, on samples as they arrive (model/fx_modem_rx.m).
//   1 ddc          54 kHz to 0 Hz, +-11 kHz, 192 -> 48 kSPS
//   2 modem_tones  noise of every sub-band and hydrophone in 6 ms blocks; at a chirp, the 33 blocks before it
//   3 modem_chirp  start chirp, while samples arrive
//   4 header       38 symbols on sub-bands 1-5: tone energies (modem_tones), confidences (modem_soft),
//                  Viterbi (viterbi), CRC-8; gives length and hop mask
//   6-8 payload    the same on the sub-bands of the mask, CRC-16
// Not done: step 5, the speed correction from the end chirp (it needs the whole packet in memory; packets still
// arrive at 1.5 m/s without it). Hydrophone weights: 65536 x (quietest hydrophone's noise) / (this one's noise).
module modem_rx (
  input  logic              clk, rst,
  input  logic              x_valid,
  input  logic [3:0][23:0]  x,
  output logic              pkt_valid,          // pulse, after every start chirp
  output logic              pkt_hdr_ok, pkt_ok,
  output logic [31:0]       pkt_i0,
  output logic [1:0]        pkt_type,
  output logic [2:0]        pkt_from, pkt_to,
  output logic              pkt_seq,
  output logic [5:0]        pkt_len,
  output logic [9:0]        pkt_mask,           // bit 0: sub-band 1 (44-46 kHz)
  input  logic [4:0]        byte_addr,
  output logic [7:0]        byte_data,
  output logic              blk_valid,          // noise per sub-band, for the firmware's hop mask
  output logic [9:0][31:0]  blk_nq,
  // for the testbench
  output logic              y_valid,
  output logic [3:0][19:0]  yi, yq,
  output logic              s_valid,
  output logic [31:0]       s_tau,
  output logic [51:0]       s_val,
  output logic [15:0]       s_lg, s_L,
  output logic              det_valid,
  output logic [31:0]       det_i0,
  output logic              e_we,
  output logic [8:0]        e_addr,
  output logic [3:0][47:0]  e_data
);
  import consts_pkg::*;
  localparam int NH = 38;                                // header symbols: (24 + 8 + 6) bits, 2 per symbol
  ddc #(.TAPS(96), .DEC(4), .DEPTH(128), .COEF("h_m.mem")) u_ddc (.clk, .rst, .inc(32'd1207959552), .x_valid, .x, .y_valid, .yi, .yq);
  logic free_we;  logic [31:0] free_tau;
  modem_chirp u_chirp (.clk, .rst, .y_valid, .yi, .yq, .free_we, .free_tau, .det_valid, .det_i0, .s_valid, .s_tau, .s_val, .s_lg, .s_L);
  logic sym_req, sym_done;  logic [31:0] sym_start, blk_index;  logic [3:0] sym_band;  logic [3:0][16:0] sym_w;  logic [3:0][47:0] sym_e;
  logic [11:0] blk_raddr;  logic [47:0] blk_rdata;
  modem_tones u_tones (.clk, .rst, .y_valid, .yi, .yq, .sym_req, .sym_start, .sym_band, .sym_w, .sym_done, .sym_e,
                       .blk_valid, .blk_index, .blk_nq, .blk_raddr, .blk_rdata);
  logic soft_go, soft_done;  logic [8:0] nsym;  logic [3:0] nb;  logic [9:0] l_addr;  logic signed [7:0] l_data;
  modem_soft u_soft (.clk, .rst, .e_we, .e_addr, .e_data, .go(soft_go), .nsym, .nb, .done(soft_done), .l_addr, .l_data);
  logic vit_go, vit_done;  logic [9:0] vq;  logic [8:0] b_addr;  logic b_data;
  viterbi u_vit (.clk, .rst, .go(vit_go), .steps(nsym), .q(vq), .l_addr, .l_data, .done(vit_done), .b_addr, .b_data);

  typedef enum logic [3:0] {IDLE, DIVI, NBS, NBSUM, MINR, DIVS, DIVL, SYM, SYMW, SOFT, SOFTW, VITW, BITS, CHK, ORDER, REPORT} st_t;  st_t st;
  logic [31:0] i0, qd, rm;  logic [4:0] dj;
  logic signed [32:0] blast;  logic [31:0] bb, b0;  logic [5:0] kc;  logic iss, nob;  logic v1, v2, f1, f2;  logic [5:0] t1, t2;
  logic [55:0] nbs [64];                                 // block sums, address {sub-band, hydrophone}
  (* ram_style = "distributed" *) logic [67:0] w [16];    // weights of sub-band k at w[k-1], {hydrophone 4 .. 1}
  logic [67:0] wrow;
  logic [3:0] wk;  logic [1:0] wc;  logic [2:0] rc;  logic [47:0] nv [4];  logic [47:0] m, dv;
  logic [64:0] dn;  logic [16:0] wq;  logic [47:0] rmd;  logic [6:0] dk;
  logic pay;  logic [8:0] k, nd;  logic [3:0] hb, ord [10], ok_n;  logic [3:0] ob, oo, ocnt;  logic oph;
  logic [31:0] bits;  logic [7:0] crc8;  logic [15:0] crc16;  logic [7:0] by [32];  logic [7:0] cur;
  assign byte_data = by[byte_addr];
  function automatic logic [3:0] hdr_band(input logic [3:0] r);       // hop_order(1:5, 38): 1 3 5 2 4 1 3 ...
    case (r) 0: return 4'd1; 1: return 4'd3; 2: return 4'd5; 3: return 4'd2; default: return 4'd4; endcase
  endfunction
  wire [3:0] band = pay ? ord[hb] : hdr_band(hb);
  always_ff @(posedge clk) begin
    pkt_valid <= 1'b0;  free_we <= 1'b0;  sym_req <= 1'b0;  soft_go <= 1'b0;  vit_go <= 1'b0;  e_we <= 1'b0;
    v1 <= iss;  t1 <= kc;  f1 <= (bb == b0);  v2 <= v1;  t2 <= t1;  f2 <= f1;
    if (v2) nbs[t2] <= (f2 ? 56'd0 : nbs[t2]) + 56'(blk_rdata);   // the first block loads, the others add
    case (st)
      IDLE: if (det_valid) begin i0 <= det_i0; qd <= '0; rm <= '0; dj <= 5'd31; st <= DIVI; pay <= 1'b0; end
      DIVI: begin                                        // floor(i0 / 288), one bit per clock
        automatic logic [32:0] r2 = {rm, i0[dj]};
        if (r2 >= 33'd288) begin rm <= 32'(r2 - 33'd288); qd[dj] <= 1'b1; end else rm <= 32'(r2);
        if (dj == 0) st <= NBS; else dj <= dj - 1'b1;
      end
      NBS: begin                                         // the 33 blocks that ended before the chirp
        blast <= $signed({1'b0, qd}) - 33'sd1;
        bb <= ($signed({1'b0, qd}) - 33'sd33 < 0) ? 32'd0 : qd - 32'd33;
        b0 <= ($signed({1'b0, qd}) - 33'sd33 < 0) ? 32'd0 : qd - 32'd33;  kc <= '0;
        iss <= (qd != 0);  nob <= (qd == 0);  st <= NBSUM;          // no block before the chirp: Nb = 0
      end
      NBSUM: begin                                       // sum per sub-band and hydrophone (block memory: 2 clocks)
        if (iss) begin
          blk_raddr <= {bb[5:0], kc[5:2], kc[1:0]};
          if (kc == 6'd39) begin kc <= '0; if ($signed({1'b0, bb}) == blast) iss <= 1'b0; else bb <= bb + 1'b1; end
          else kc <= kc + 1'b1;
        end else if (!v1 && !v2) begin st <= MINR; wk <= '0; rc <= '0; end
      end
      MINR: begin                                        // Nb = sum / 256 for the 4 hydrophones of sub-band wk, and the least
        automatic logic [47:0] x = nob ? 48'd0 : 48'(nbs[{wk, rc[1:0]}] >> 8);
        nv[rc[1:0]] <= x;  m <= (rc == 0 || x < m) ? x : m;
        rc <= rc + 1'b1;  if (rc == 3'd3) begin st <= DIVS; wc <= '0; end
      end
      DIVS: begin dv <= nv[wc]; dn <= {1'b0, m, 16'b0}; rmd <= '0; wq <= '0; dk <= 7'd64; st <= DIVL; end
      DIVL: begin                                        // w = floor(65536 min / Nb): shift in one dividend bit per clock
        automatic logic [48:0] r2 = {rmd, dn[64]};
        automatic logic ge = (dv != 0) && (r2 >= {1'b0, dv});
        rmd <= ge ? 48'(r2 - {1'b0, dv}) : 48'(r2);
        dn <= {dn[63:0], 1'b0};  wq <= {wq[15:0], ge};  dk <= dk - 1'b1;
        if (dk == 0) begin
          automatic logic [16:0] wv = (dv == 0) ? 17'd65536 : {wq[15:0], ge};
          if (wc == 2'd3) begin
            w[wk] <= {wv, wrow[50:0]};  wk <= wk + 1'b1;  rc <= '0;
            if (wk == 4'd9) begin st <= SYM; k <= '0; hb <= '0; end else st <= MINR;
          end else begin wrow[17*wc +: 17] <= wv; wc <= wc + 1'b1; st <= DIVS; end
        end
      end
      SYM: begin                                         // tone energies of symbol k
        sym_req <= 1'b1;  sym_band <= band;  sym_w <= w[band-1];
        sym_start <= i0 + 32'd1200 + 32'd336 * (32'(k) + (pay ? 32'(NH) : 32'd0));
        st <= SYMW;
      end
      SYMW: if (sym_done) begin
        e_we <= 1'b1;  e_addr <= k;  e_data <= sym_e;
        k <= k + 1'b1;  hb <= (hb + 1'b1 == (pay ? ok_n : 4'd5)) ? 4'd0 : hb + 1'b1;
        st <= (k + 1'b1 == (pay ? nd : 9'(NH))) ? SOFT : SYM;
      end
      SOFT: begin soft_go <= 1'b1; nsym <= pay ? nd : 9'(NH); nb <= pay ? ok_n : 4'd5; st <= SOFTW; end
      SOFTW: if (soft_done) begin vit_go <= 1'b1; vq <= pay ? 10'(ILQ[pkt_len]) : 10'(ILQ_H); st <= VITW; end
      VITW: if (vit_done) begin st <= BITS; b_addr <= '0; crc8 <= '0; crc16 <= 16'hFFFF; end
      BITS: begin                                        // decoded bits, CRC over message and CRC: remainder 0 if right
        automatic logic b = b_data;
        automatic logic [8:0] nall = pay ? 9'(8*pkt_len + 16) : 9'd32;
        if (!pay) begin bits <= {bits[30:0], b}; crc8 <= {crc8[6:0], 1'b0} ^ ((crc8[7] ^ b) ? 8'h07 : 8'h00); end
        else begin
          crc16 <= {crc16[14:0], 1'b0} ^ ((crc16[15] ^ b) ? 16'h1021 : 16'h0000);
          cur <= {cur[6:0], b};  if (b_addr < 9'(8*pkt_len) && b_addr[2:0] == 3'd7) by[b_addr[7:3]] <= {cur[6:0], b};
        end
        b_addr <= b_addr + 1'b1;  if (b_addr + 1'b1 == nall) st <= CHK;
      end
      CHK: begin
        if (!pay) begin
          automatic logic good = (crc8 == 8'd0) && ($countones(bits[17:8]) >= 4);
          pkt_type <= bits[31:30];  pkt_from <= bits[29:27];  pkt_to <= bits[26:24];  pkt_seq <= bits[23];
          pkt_len  <= 6'(bits[22:18]) + 6'd1;
          for (int b = 0; b < 10; b++) pkt_mask[b] <= bits[17 - b];
          pkt_hdr_ok <= good;  pkt_ok <= 1'b0;  pkt_i0 <= i0;
          if (good) begin st <= ORDER; ob <= '0; oo <= '0; ocnt <= '0; oph <= 1'b0; end
          else begin free_we <= 1'b1; free_tau <= i0 + 32'd1200 + 32'd336 * NH; st <= REPORT; end
        end else begin
          pkt_ok <= (crc16 == 16'd0);
          free_we <= 1'b1;  free_tau <= i0 + 32'd1200 + 32'd336 * (32'(NH) + 32'(nd)) + 32'd960;  st <= REPORT;
        end
      end
      ORDER: begin                                       // hop order: the allowed sub-bands, every other one first;
        if (pkt_mask[ob]) begin                          // two passes over the mask, even then odd places in the list
          if (ocnt[0] == oph) begin ord[oo] <= ob + 1'b1; oo <= oo + 1'b1; end
          ocnt <= ocnt + 1'b1;
        end
        ob <= ob + 1'b1;
        if (ob == 4'd9) begin
          ob <= '0;  ocnt <= '0;  oph <= 1'b1;
          if (oph) begin ok_n <= 4'($countones(pkt_mask)); nd <= 9'(8*pkt_len + 22); pay <= 1'b1; k <= '0; hb <= '0; st <= SYM; end
        end
      end
      REPORT: begin pkt_valid <= 1'b1; st <= IDLE; end
      default: st <= IDLE;
    endcase
    if (rst) begin st <= IDLE; iss <= 1'b0; v1 <= 1'b0; v2 <= 1'b0; end
  end
endmodule
