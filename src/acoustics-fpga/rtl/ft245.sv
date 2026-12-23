// FT2232H channel B in asynchronous 245 FIFO mode: bytes to and from the robot computer over USB.
// A read pulls RD# low for 8 clocks (81 ns) and takes the byte at the end; a write drives the data and pulls WR# low
// for 8 clocks; 8 clocks high between strobes. The FT2232H data sheet asks for at least 50 ns of each.
// 64-byte FIFOs on both sides for the firmware.
module ft245 (
  input  logic        clk, rst,
  input  logic        rxf_n, txe_n,                   // FT2232H has a byte for us / room for one
  output logic        rd_n, wr_n,
  input  logic [7:0]  d_in,
  output logic [7:0]  d_out,
  output logic        d_oe,
  output logic        rx_avail,  output logic [7:0] rx_data,  input logic rx_pop,
  output logic        tx_full,   input  logic [7:0] tx_data,  input logic tx_push
);
  logic [7:0] rxq [64], txq [64];  logic [6:0] rh, rt, th, tt;
  logic [1:0] rxf_s, txe_s;  logic [3:0] c;
  typedef enum logic [2:0] {IDLE, RD, WR, GAP} st_t;  st_t st;
  assign rx_avail = (rh != rt);  assign rx_data = rxq[rt[5:0]];
  assign tx_full  = (th - tt) == 7'd64;
  always_ff @(posedge clk) begin
    rxf_s <= {rxf_s[0], rxf_n};  txe_s <= {txe_s[0], txe_n};
    if (rx_pop && rx_avail) rt <= rt + 1'b1;
    if (tx_push && !tx_full) begin txq[th[5:0]] <= tx_data; th <= th + 1'b1; end
    case (st)
      IDLE: begin
        c <= '0;
        if (!rxf_s[1] && (rh - rt) != 7'd64) begin rd_n <= 1'b0; st <= RD; end
        else if (!txe_s[1] && th != tt) begin d_out <= txq[tt[5:0]]; d_oe <= 1'b1; st <= WR; end
      end
      RD: begin c <= c + 1'b1; if (c == 4'd7) begin rxq[rh[5:0]] <= d_in; rh <= rh + 1'b1; rd_n <= 1'b1; st <= GAP; c <= '0; end end
      WR: begin c <= c + 1'b1; if (c == 4'd0) wr_n <= 1'b0; if (c == 4'd8) begin wr_n <= 1'b1; tt <= tt + 1'b1; st <= GAP; c <= '0; end end
      GAP: begin c <= c + 1'b1; if (c == 4'd2) d_oe <= 1'b0; if (c == 4'd7) st <= IDLE; end
      default: st <= IDLE;
    endcase
    if (rst) begin st <= IDLE; rd_n <= 1'b1; wr_n <= 1'b1; d_oe <= 1'b0; rh <= '0; rt <= '0; th <= '0; tt <= '0; rxf_s <= 2'b11; txe_s <= 2'b11; end
  end
endmodule
