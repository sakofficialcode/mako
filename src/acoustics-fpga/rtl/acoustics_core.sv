// Everything except the clock and the processor: converter interface, pinger receiver, modem receiver and transmitter,
// H-bridge, USB FIFO, and the registers the MicroBlaze reads and writes over its I/O bus (one-clock answers).
// Register map (byte address; the firmware is fw/main.c):
//   00 R  id 0x41430001                       04 RW control: 0 converter on, 3 converter SHDNZ, 7:5 LEDs;
//                                                           write 1: 1 clear fused map, 2 start sending
//   08 R  status: 0 ping, 1 packet, 2 sending, 3 noise block, 4 USB byte waiting, 5 USB full,
//                 6 pinger receiver built in, 7 modem built in (parameters PINGER, MODEM: one image may hold one)
//   0C RW pinger increment       10-1C DX[4]   20-2C DY[4]   30-3C FX[4]   40-4C FY[4]   (model/fx_beam_regs.m)
//   50 R  ping start (write: done)   54 {profile A, Us x}   58 Us y   5C Uf x   60 Uf y   64 peak this ping   68 peak fused
//   70 R  packet {header ok, ok, type 2, from 3, to 3, seq, len 6, mask 10} (write: done)   74 i0   78 W byte address   7C R byte
//   80 W  send header {type 2, from 3, to 3, seq, len 6, mask 10}   84 W send byte {address 5, data 8}
//   90-B4 R noise per sub-band of the last block, summed over hydrophones (write 90: done)
//   C0 RW I2C {SDA in, SCL in} at 9:8; write 0: pull SCL low, 1: pull SDA low      C4 R USB {byte waiting, data} (pops); W push
module acoustics_core #(parameter bit PINGER = 1, MODEM = 1) (
  input  logic        clk, rst,
  // MicroBlaze MCS I/O bus
  input  logic        io_addr_strobe, io_read_strobe, io_write_strobe,
  input  logic [31:0] io_address, io_write_data,
  output logic [31:0] io_read_data,
  output logic        io_ready,
  // converter
  output logic        adc_bclk, adc_fsync, adc_shdnz,
  input  logic        adc_sdout,
  output logic        scl_low, sda_low,
  input  logic        scl_in, sda_in,
  // USB (FT2232H channel B)
  input  logic        ft_rxf_n, ft_txe_n,
  output logic        ft_rd_n, ft_wr_n,
  input  logic [7:0]  ft_d_in,
  output logic [7:0]  ft_d_out,
  output logic        ft_d_oe,
  // H-bridge of the transmit hydrophone
  output logic        hb_ah, hb_al, hb_bh, hb_bl,
  output logic [2:0]  led
);
  // ---- registers written by the firmware
  logic run, clear, tx_start;  logic [31:0] inc;  logic [3:0][19:0] DX, DY;  logic [3:0][31:0] FX, FY;
  logic [1:0] t_type;  logic [2:0] t_from, t_to;  logic t_seq;  logic [5:0] t_len;  logic [9:0] t_mask;  logic [7:0] t_bytes [32];
  logic [4:0] rx_baddr;
  // ---- converter
  logic x_valid;  logic [3:0][23:0] x;
  adc_tdm u_adc (.clk, .rst, .run, .bclk(adc_bclk), .fsync(adc_fsync), .sdout(adc_sdout), .x_valid, .x);
  // ---- pinger
  logic p_valid, p_prof;  logic [31:0] p_start, p_vs, p_vf;  logic signed [21:0] p_usx, p_usy, p_ufx, p_ufy;
  if (PINGER) begin : g_pinger
    pinger u_pinger (.clk, .rst, .inc, .DX, .DY, .FX, .FY, .clear, .x_valid, .x, .res_valid(p_valid), .res_start(p_start),
                     .res_strong(p_prof), .res_us_x(p_usx), .res_us_y(p_usy), .res_uf_x(p_ufx), .res_uf_y(p_ufy), .res_vs(p_vs), .res_vf(p_vf),
                     .y_valid(), .yi(), .yq(), .hop_valid(), .hop_hit(), .hop_p(), .hop_o(), .hop_na(), .trig(), .snap_done(),
                     .trig_hop(), .trig_n(), .m_valid(), .m_addr(), .m_val());
  end else begin : g_no_pinger
    assign p_valid = 1'b0;  assign p_prof = 1'b0;  assign {p_start, p_vs, p_vf} = '0;  assign {p_usx, p_usy, p_ufx, p_ufy} = '0;
  end
  // ---- modem receiver
  logic r_valid, r_hok, r_ok, r_seq, n_valid;  logic [31:0] r_i0;  logic [1:0] r_type;  logic [2:0] r_from, r_to;  logic [5:0] r_len;
  logic [9:0] r_mask;  logic [7:0] r_byte;  logic [9:0][31:0] nq;
  // ---- modem transmitter and H-bridge
  logic t_busy, t_on;  logic [4:0] t_baddr;  logic signed [17:0] t_cos;  logic [17:0] t_thr;
  if (MODEM) begin : g_modem
    modem_rx u_rx (.clk, .rst, .x_valid, .x, .pkt_valid(r_valid), .pkt_hdr_ok(r_hok), .pkt_ok(r_ok), .pkt_i0(r_i0), .pkt_type(r_type),
                   .pkt_from(r_from), .pkt_to(r_to), .pkt_seq(r_seq), .pkt_len(r_len), .pkt_mask(r_mask), .byte_addr(rx_baddr), .byte_data(r_byte),
                   .blk_valid(n_valid), .blk_nq(nq), .y_valid(), .yi(), .yq(), .s_valid(), .s_tau(), .s_val(), .s_lg(), .s_L(),
                   .det_valid(), .det_i0(), .e_we(), .e_addr(), .e_data());
    modem_tx u_tx (.clk, .rst, .start(tx_start), .h_type(t_type), .h_from(t_from), .h_to(t_to), .h_seq(t_seq), .mask(t_mask), .len(t_len),
                   .byte_addr(t_baddr), .byte_data(t_bytes[t_baddr]), .busy(t_busy), .s_valid(), .s(), .on(t_on), .cosv(t_cos), .thr(t_thr));
    hbridge u_hb (.clk, .rst, .active(t_busy), .on(t_on), .cosv(t_cos), .thr(t_thr), .ah(hb_ah), .al(hb_al), .bh(hb_bh), .bl(hb_bl));
  end else begin : g_no_modem
    assign {r_valid, r_hok, r_ok, r_seq, n_valid} = '0;  assign {r_i0, r_type, r_from, r_to, r_len, r_mask, r_byte} = '0;  assign nq = '0;
    assign {t_busy, t_on, t_baddr, t_cos, t_thr} = '0;  assign {hb_ah, hb_al, hb_bh, hb_bl} = '0;
  end
  // ---- USB
  logic u_avail, u_full, u_pop, u_push;  logic [7:0] u_rd, u_wd;
  ft245 u_usb (.clk, .rst, .rxf_n(ft_rxf_n), .txe_n(ft_txe_n), .rd_n(ft_rd_n), .wr_n(ft_wr_n), .d_in(ft_d_in), .d_out(ft_d_out), .d_oe(ft_d_oe),
               .rx_avail(u_avail), .rx_data(u_rd), .rx_pop(u_pop), .tx_full(u_full), .tx_data(u_wd), .tx_push(u_push));

  // ---- results waiting for the firmware
  logic ping_rdy, pkt_rdy, nq_rdy;  logic [31:0] ps_start, ps_vs, ps_vf;  logic ps_prof;  logic signed [21:0] ps_usx, ps_usy, ps_ufx, ps_ufy;
  logic [31:0] pk_info, pk_i0;  logic [9:0][31:0] nql;
  // ---- I/O bus
  wire [7:0] a = io_address[7:0];
  always_ff @(posedge clk) begin
    io_ready <= 1'b0;  clear <= 1'b0;  tx_start <= 1'b0;  u_pop <= 1'b0;  u_push <= 1'b0;
    if (p_valid) begin ping_rdy <= 1'b1; ps_start <= p_start; ps_prof <= p_prof; ps_usx <= p_usx; ps_usy <= p_usy; ps_ufx <= p_ufx; ps_ufy <= p_ufy; ps_vs <= p_vs; ps_vf <= p_vf; end
    if (r_valid) begin pkt_rdy <= 1'b1; pk_info <= {r_hok, r_ok, r_type, r_from, r_to, r_seq, r_len, r_mask}; pk_i0 <= r_i0; end
    if (n_valid) begin nq_rdy <= 1'b1; nql <= nq; end
    if (io_addr_strobe && io_write_strobe) begin
      io_ready <= 1'b1;
      case (a)
        8'h04: begin run <= io_write_data[0]; clear <= io_write_data[1]; tx_start <= io_write_data[2]; adc_shdnz <= io_write_data[3]; led <= io_write_data[7:5]; end
        8'h0C: inc <= io_write_data;
        8'h50: ping_rdy <= 1'b0;
        8'h70: pkt_rdy <= 1'b0;
        8'h78: rx_baddr <= io_write_data[4:0];
        8'h80: {t_type, t_from, t_to, t_seq, t_len, t_mask} <= io_write_data[24:0];
        8'h84: t_bytes[io_write_data[12:8]] <= io_write_data[7:0];
        8'h90: nq_rdy <= 1'b0;
        8'hC0: begin scl_low <= io_write_data[0]; sda_low <= io_write_data[1]; end
        8'hC4: begin u_wd <= io_write_data[7:0]; u_push <= 1'b1; end
        default: begin
          if (a >= 8'h10 && a <= 8'h1C) DX[a[3:2]] <= io_write_data[19:0];
          if (a >= 8'h20 && a <= 8'h2C) DY[a[3:2]] <= io_write_data[19:0];
          if (a >= 8'h30 && a <= 8'h3C) FX[a[3:2]] <= io_write_data;
          if (a >= 8'h40 && a <= 8'h4C) FY[a[3:2]] <= io_write_data;
        end
      endcase
    end
    if (io_addr_strobe && io_read_strobe) begin
      io_ready <= 1'b1;
      case (a)
        8'h00: io_read_data <= 32'h4143_0001;
        8'h04: io_read_data <= {24'b0, led, 1'b0, adc_shdnz, 2'b0, run};
        8'h08: io_read_data <= {24'b0, MODEM, PINGER, u_full, u_avail, nq_rdy, t_busy, pkt_rdy, ping_rdy};
        8'h0C: io_read_data <= inc;
        8'h50: io_read_data <= ps_start;
        8'h54: io_read_data <= {ps_prof, 9'b0, ps_usx};
        8'h58: io_read_data <= 32'(ps_usy);
        8'h5C: io_read_data <= 32'(ps_ufx);
        8'h60: io_read_data <= 32'(ps_ufy);
        8'h64: io_read_data <= ps_vs;
        8'h68: io_read_data <= ps_vf;
        8'h70: io_read_data <= pk_info;
        8'h74: io_read_data <= pk_i0;
        8'h7C: io_read_data <= {24'b0, r_byte};
        8'hC0: io_read_data <= {22'b0, sda_in, scl_in, 6'b0, sda_low, scl_low};
        8'hC4: begin io_read_data <= {23'b0, u_avail, u_rd}; u_pop <= u_avail; end
        default: io_read_data <= (a >= 8'h90 && a <= 8'hB4) ? nql[(a - 8'h90) >> 2] : 32'h0;
      endcase
    end
    if (rst) begin
      run <= 1'b0; adc_shdnz <= 1'b0; led <= '0; ping_rdy <= 1'b0; pkt_rdy <= 1'b0; nq_rdy <= 1'b0; scl_low <= 1'b0; sda_low <= 1'b0;
      inc <= 32'd671088640;                              // 30 kHz until the firmware says otherwise
    end
  end
endmodule
