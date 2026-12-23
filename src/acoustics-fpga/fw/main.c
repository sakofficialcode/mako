/* Firmware of the acoustics module, MicroBlaze MCS at 98.304 MHz. Register map: rtl/acoustics_core.sv.
 * - sets up the TLV320ADC6140 over I2C (bit-banged), then starts the converter;
 * - writes the pinger registers for the frequency the robot computer asks for (as model/fx_beam_regs.m);
 * - forwards every ping, every received packet and the hop mask to the robot computer over USB, and sends packets.
 * The rules between robots (ACK, retries, listen before talk) are left to the robot computer.
 * USB frames, both ways: 0xA5, command, length, data, XOR of command, length and data.
 *   to the module:   01 pinger frequency (u32, Hz)   02 new position (clear the fused map)
 *                    03 send {type, from, to, seq, len, mask (u16), bytes}   04 converter on/off (u8)
 *   from the module: 81 ping {start u32, profile u8, Us x, Us y, Uf x, Uf y (i32), peaks u32 x 2}
 *                    82 packet {info u32, i0 u32, bytes}   83 hop mask (u16)
 *   info (register 70): 26 header right, 25 payload right, 24:23 type, 22:20 from, 19:17 to, 16 seq, 15:10 length,
 *   9:0 hop mask; the bytes follow only when the payload is right.
 */
#include <stdint.h>

#define REG(a) (*(volatile uint32_t *)(0xC0000000u + (a)))
enum { ID = 0x00, CTRL = 0x04, STATUS = 0x08, INC = 0x0C, DXR = 0x10, DYR = 0x20, FXR = 0x30, FYR = 0x40,
       PING = 0x50, PKT = 0x70, PKT_I0 = 0x74, RX_BA = 0x78, RX_BYTE = 0x7C, TX_HDR = 0x80, TX_BYTE = 0x84,
       NQ = 0x90, I2C = 0xC0, USB = 0xC4 };
static uint32_t ctrl;

static void wait(uint32_t n) { for (volatile uint32_t i = 0; i < n; i++) ; }

/* ---- I2C, open drain: writing 1 pulls the line low */
static void lines(int scl, int sda) { REG(I2C) = (scl ? 0u : 1u) | (sda ? 0u : 2u); wait(30); }
static int  sda_in(void) { return (REG(I2C) >> 9) & 1; }
static int i2c_byte(uint8_t b) {
    for (int i = 7; i >= 0; i--) { int bit = (b >> i) & 1; lines(0, bit); lines(1, bit); lines(0, bit); }
    lines(0, 1); lines(1, 1); int nack = sda_in(); lines(0, 1);
    return nack;
}
static int adc_write(uint8_t reg, uint8_t val) {                 /* TLV320ADC6140 at 0x4C */
    lines(1, 1); lines(1, 0); lines(0, 0);                       /* start */
    int e = i2c_byte(0x4C << 1) | i2c_byte(reg) | i2c_byte(val);
    lines(0, 0); lines(1, 0); lines(1, 1);                       /* stop */
    return e;
}
static int adc_setup(void) {
    static const uint8_t regs[][2] = {
        {0x00, 0x00}, {0x02, 0x81},                               /* page 0; wake up, internal regulator */
        {0x07, 0x30}, {0x08, 0x01},                               /* TDM, 32-bit slots; data one BCLK after FSYNC */
        {0x0B, 0x00}, {0x0C, 0x01}, {0x0D, 0x02}, {0x0E, 0x03},   /* channels 1-4 in slots 0-3 */
        {0x6B, 0x01}, {0x6C, 0x00},                               /* linear-phase filter; no biquads (192 kHz) */
        {0x73, 0xF0}, {0x74, 0xF0}, {0x75, 0x60} };               /* inputs and outputs 1-4 on; power up */
    int e = adc_write(0x01, 0x01);                                /* software reset */
    wait(1000000);
    for (unsigned i = 0; i < sizeof regs / sizeof regs[0]; i++) e |= adc_write(regs[i][0], regs[i][1]);
    return e;
}

/* ---- pinger registers (model/fx_beam_regs.m): hydrophone positions relative to the array centre, metres.
 * The per-hertz phase steps are computed by the compiler (x 2^16); at run time only integer arithmetic. */
#define C_W 1482.0
#define P0X 0.0
#define P0Y 0.0
#define P1X 0.0
#define P1Y 0.016
#define P2X (-0.0138564065)
#define P2Y (-0.008)
#define P3X 0.0138564065
#define P3Y (-0.008)
#define RND(x) ((int32_t)((x) >= 0 ? (x) + 0.5 : (x) - 0.5))
#define DSTEP(p) RND(-0.05 * (p) * 96000.0 / C_W * 65536.0)              /* samples x 2^16 per 0.05 step */
#define FSTEP(p) ((int64_t)(-0.05 * (p) / C_W * 4294967296.0 * 65536.0))   /* turns x 2^48 per 0.05 step and hertz */
static const int32_t DX[4] = {DSTEP(P0X), DSTEP(P1X), DSTEP(P2X), DSTEP(P3X)}, DY[4] = {DSTEP(P0Y), DSTEP(P1Y), DSTEP(P2Y), DSTEP(P3Y)};
static const int64_t KX[4] = {FSTEP(P0X), FSTEP(P1X), FSTEP(P2X), FSTEP(P3X)}, KY[4] = {FSTEP(P0Y), FSTEP(P1Y), FSTEP(P2Y), FSTEP(P3Y)};
static uint32_t r16(int64_t v) { return (uint32_t)(v >= 0 ? (v + 32768) >> 16 : -((-v + 32768) >> 16)); }
static void pinger_setup(uint32_t f) {
    REG(INC) = (uint32_t)((((uint64_t)f << 32) + 96000) / 192000);
    for (int h = 0; h < 4; h++) {
        REG(DXR + 4*h) = (uint32_t)DX[h];  REG(DYR + 4*h) = (uint32_t)DY[h];
        REG(FXR + 4*h) = r16(KX[h] * (int64_t)f);  REG(FYR + 4*h) = r16(KY[h] * (int64_t)f);
    }
}

/* ---- USB frames */
static void put(uint8_t b) { while (REG(STATUS) & 0x20) ; REG(USB) = b; }
static void frame(uint8_t cmd, const uint8_t *d, uint8_t n) {
    uint8_t x = cmd ^ n; put(0xA5); put(cmd); put(n);
    for (int i = 0; i < n; i++) { put(d[i]); x ^= d[i]; }
    put(x);
}
static uint8_t *w32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) *p++ = (uint8_t)(v >> (8*i)); return p; }

/* ---- hop mask: 90th percentile of each sub-band over 256 blocks (1.5 s); keep the sub-bands at most 6 dB above
 * the mean of the quietest three, at least four (modem/band_noise.m, which uses 2 s) */
#define NBLK 256
static uint32_t hist[NBLK][10];  static unsigned nblk;
static uint16_t hop_mask(void) {
    static uint32_t v[NBLK];  uint32_t q[10], s[10];
    for (int k = 0; k < 10; k++) {
        for (int i = 0; i < NBLK; i++) {                          /* insertion sort */
            uint32_t x = hist[i][k]; int j = i;
            while (j > 0 && v[j-1] > x) { v[j] = v[j-1]; j--; }
            v[j] = x;
        }
        q[k] = v[(NBLK * 9) / 10]; s[k] = q[k];
    }
    for (int i = 1; i < 10; i++) { uint32_t x = s[i]; int j = i; while (j > 0 && s[j-1] > x) { s[j] = s[j-1]; j--; } s[j] = x; }
    uint64_t lim = ((uint64_t)s[0] + s[1] + s[2]) * 4 / 3;
    uint16_t m = 0; int n = 0;
    for (int k = 0; k < 10; k++) if (q[k] < lim) { m |= 1u << k; n++; }
    for (int r = 0; n < 4 && r < 10; r++)                          /* too few: the quietest four */
        for (int k = 0; k < 10; k++) if (!(m & (1u << k)) && q[k] == s[r]) { m |= 1u << k; n++; break; }
    return m;
}

int main(void) {
    uint8_t in[64], out[64];  unsigned got = 0, want = 0;
    ctrl = 0x9;  REG(CTRL) = ctrl;                                /* converter on (SHDNZ high, clocks running) */
    wait(100000);
    if (adc_setup()) REG(CTRL) = (ctrl |= 0x20);                  /* LED: no answer from the converter */
    pinger_setup(30000);
    for (;;) {
        uint32_t st = REG(STATUS);
        if (st & 0x01) {                                          /* ping */
            uint8_t *p = w32(out, REG(PING));  uint32_t a = REG(PING + 4);
            *p++ = (uint8_t)(a >> 31);
            p = w32(p, (uint32_t)((int32_t)(a << 10) >> 10));
            p = w32(p, REG(PING + 8)); p = w32(p, REG(PING + 12)); p = w32(p, REG(PING + 16));
            p = w32(p, REG(PING + 20)); p = w32(p, REG(PING + 24));
            REG(PING) = 0;  frame(0x81, out, (uint8_t)(p - out));
        }
        if (st & 0x02) {                                          /* packet */
            uint32_t info = REG(PKT);  uint8_t *p = w32(out, info);  p = w32(p, REG(PKT_I0));
            if (info & (1u << 25)) for (unsigned i = 0; i < ((info >> 10) & 63); i++) { REG(RX_BA) = i; *p++ = (uint8_t)REG(RX_BYTE); }
            REG(PKT) = 0;  frame(0x82, out, (uint8_t)(p - out));
        }
        if (st & 0x08) {                                          /* noise block */
            for (int k = 0; k < 10; k++) hist[nblk % NBLK][k] = REG(NQ + 4*k);
            REG(NQ) = 0;
            if (++nblk % NBLK == 0) { uint16_t m = hop_mask(); uint8_t b[2] = {(uint8_t)m, (uint8_t)(m >> 8)}; frame(0x83, b, 2); }
        }
        if (st & 0x10) {                                          /* a byte from the robot computer */
            uint32_t u = REG(USB);  uint8_t b = (uint8_t)u;
            if (got == 0 && b != 0xA5) continue;
            in[got++] = b;
            if (got == 3) want = 4u + in[2];
            if (got >= 4 && got == want) {
                uint8_t x = 0; for (unsigned i = 1; i < got; i++) x ^= in[i];
                uint8_t *d = in + 3;
                if (x == 0) switch (in[1]) {
                    case 0x01: pinger_setup(d[0] | d[1] << 8 | (uint32_t)d[2] << 16 | (uint32_t)d[3] << 24); break;
                    case 0x02: REG(CTRL) = ctrl | 0x2; break;
                    case 0x03: if (!(REG(STATUS) & 0x04) && d[4] >= 1 && d[4] <= 32) {
                                   for (unsigned i = 0; i < d[4]; i++) REG(TX_BYTE) = i << 8 | d[7 + i];
                                   REG(TX_HDR) = (uint32_t)(d[0] & 3) << 23 | (uint32_t)(d[1] & 7) << 20 | (uint32_t)(d[2] & 7) << 17
                                               | (uint32_t)(d[3] & 1) << 16 | (uint32_t)d[4] << 10 | ((d[5] | d[6] << 8) & 0x3FF);
                                   REG(CTRL) = ctrl | 0x4;
                               } break;
                    case 0x04: ctrl = d[0] ? (ctrl | 0x9) : (ctrl & ~0x9u); REG(CTRL) = ctrl; break;
                    default: break;
                }
                got = 0;
            }
            if (got >= sizeof in) got = 0;
        }
    }
}
