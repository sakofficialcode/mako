# Acoustics module on one Spartan-7

The MATLAB design in [`acoustics-system`](../acoustics-system/README.md) (pinger receiver, modem receiver and transmitter) in SystemVerilog for a Spartan-7 **XC7S50-1FTGB196**, with a MicroBlaze MCS that talks to the robot computer over USB. One FPGA does both jobs: finding the pinger and messages between robots, receiving and sending. The smaller **XC7S25** (same package and pins) can do one job at a time (section 5).

**Status:** placed, routed and on time at 98.304 MHz; `scripts/build.sh` writes the bitstream to `out/s50_both/acoustics.bit` (build outputs are not in the repository). Every receiver and transmitter block matches a fixed-point MATLAB model bit for bit in simulation. **The pins are arbitrary** (no board yet) and nothing has run on hardware.

| | XC7S50, everything | XC7S25, pinger image | XC7S25, modem image |
|---|---|---|---|
| Build time (synthesis, implementation with bitstream) | 10.0 min (3.2, 4.5) | 7.5 min (1.9, 3.2) | 8.2 min (2.5, 3.3) |
| LUTs | 15 788 of 32 600 (48 %) | 8 797 of 14 600 (60 %) | 7 814 of 14 600 (54 %) |
| Flip-flops | 14 575 (22 %) | 6 833 (23 %) | 8 534 (29 %) |
| Block RAM (36 Kb) | 54.5 of 75 (73 %) | 19 of 45 (42 %) | 43.5 of 45 (97 %) |
| DSP slices | 74 of 120 (62 %) | 32 of 80 (40 %) | 42 of 80 (53 %) |
| Setup / hold slack at 98.304 MHz | +0.256 / +0.012 ns | +0.283 / +0.031 ns | +0.439 / +0.017 ns |
| Power (Vivado estimate) | 0.58 W | 0.35 W | 0.40 W |
| Bitstream | `out/s50_both/acoustics.bit` | `out/s25_pinger/acoustics.bit` | `out/s25_modem/acoustics.bit` |

Built with Vivado 2024.2 in WSL (4 cores, 12 GB); the XC7S25 images two at a time; the rest of the build time is project set-up and reports. DRC: warnings only. Each bitstream holds the firmware (`fw/fw.elf`) in the MicroBlaze memory: the build stops if Vivado puts anything else there. The pinger image has the pinger receiver; the modem image the modem receiver and transmitter; both have the MicroBlaze, converter and USB. The build writes the reports of each to `out/<device>_<image>/` (utilisation, per block, timing, power, DRC, time of every step).

## 1. From MATLAB to SystemVerilog

Each MATLAB step has a fixed-point model in `model/` that does exactly what the hardware does, and one SV module.

| MATLAB (acoustics-system) | Step | Model | SV |
|---|---|---|---|
| `dsp/pinger_rx.m` | 1 down-converter: mix to 0 Hz, ±5 kHz, 192 → 96 kSPS | `fx_ddc.m` | `ddc.sv` |
| | 2 detector: 1 ms spectra every 0.25 ms, noise floors, votes | `fx_detect.m` | `pinger_detect.sv` |
| | 3-5 snapshot, start of the ping, equaliser | `fx_snap.m` | `pinger_snap.sv` |
| | 6 steered beam, 41 × 41 directions | `fx_beam.m` | `pinger_beam.sv` |
| `dsp/map_peak.m`, fusion of `validate/score_pings.m` | 7 fusion over pings, peak, parabola | `fx_peak.m` | `pinger_peak.sv` |
| `modem/modem_rx.m` | 1 down-converter: 54 kHz to 0 Hz, ±11 kHz, 192 → 48 kSPS | `fx_ddc.m` | `ddc.sv` |
| `modem/band_noise.m` | 2 noise per sub-band and hydrophone | `fx_tones.m` | `modem_tones.sv` |
| `modem/find_chirp.m` | 3 start chirp | `fx_chirp.m` | `modem_chirp.sv` |
| `modem_rx.m` (tones) | 4, 6 tone energies of each symbol | `fx_tones.m` | `modem_tones.sv` |
| `modem_rx.m` (soft) | 7 bit confidences | `fx_soft.m` | `modem_soft.sv` |
| `modem/viterbi_decode.m`, `interleaver.m`, `crc_bits.m` | 8 de-interleaver, Viterbi, CRC | (MATLAB's own) | `viterbi.sv`, `modem_rx.sv` |
| `modem_rx.m` | the steps in order, header then payload | `fx_modem_rx.m` | `modem_rx.sv` |
| `modem/modem_tx.m` | sending steps 1-6: CRC, code, interleaver, tones, hopping, chirps | `fx_modem_tx.m` | `modem_tx.sv` |
| (new) | H-bridge drive of the transmit hydrophone | `fx_pwm.m` | `hbridge.sv` |

Every table (filters, twiddles, chirp, windows, 1/√x) is made once in `model/fx_const.m`; `model/write_roms.m` writes it into `rtl/rom/*.mem` and `rtl/consts_pkg.sv`, so model and hardware use the same numbers.

The rest of the hardware: `adc_tdm.sv` (TLV320ADC6140, 4 × 24 bit at 192 kHz, the FPGA supplies the clocks), `ft245.sv` (FT2232H channel B), `acoustics_core.sv` (all of it plus the registers; parameters PINGER and MODEM choose what an image holds), `acoustics_top.sv` (clock, reset, MicroBlaze, pins), `sincos.sv` (sine table).

## 2. What changed on the way

The MATLAB receivers work on a finished recording in floating point. The FPGA works on samples as they arrive, in integers. Changes:

- **Fixed point everywhere.** Samples after the down-converters are 20-bit (one unit = 16 converter codes), sums are kept exact, rounding happens once at the end of each step. Constants that were decimals (0.19, 1/170, 36 dB, −33 dB) are integers or fixed ratios.
- **Chirp search while samples arrive** (`find_chirp.m` uses FFTs over the whole recording): the ten 2 kHz sub-bands come from 97-tap filters instead of FFT masks; the 10 ms levelling stays centred, so the signal is delayed by 5 ms to do it; the threshold is 9 × a running median of the matched filter output instead of the median of the whole recording; the chirp start is the largest value within 5 ms after the first crossing.
- **Noise of the sub-bands** comes from the 33 blocks of 6 ms just before the chirp, instead of the first 200 ms of the recording.
- **No speed correction from the end chirp** (receiving step 5). It needs the whole packet in memory (about 1 MB). Without it, MATLAB still delivered 15 of 15 packets at ±1 and ±1.5 m/s.
- **The three weakest tones are summed, not averaged**, in the bit confidences: a common factor that cancels.
- **Every tone starts at phase 0** when sending (MATLAB: random phase).

How much these cost, on the same simulated pings and packets (`model/fx_check_pinger.m`, `model/fx_check_modem.m`, results in `results/`):

Pinger: `fx_check_pinger([25e3 30e3 35e3 40e3], {'typical','echo','weak'}, 4, 'mid')`, 4 groups of 3 pings per case, 144 pings. Right = within 10° of the true heading, after one ping / after fusing three. **MATLAB and fixed point score the same in every case**, so one number each:

| Pinger | 25 kHz | 30 kHz | 35 kHz | 40 kHz |
|---|---|---|---|---|
| typical | 83 / 100 % | 92 / 100 % | 92 / 100 % | 92 / 100 % |
| echo | 100 / 100 % | 67 / 75 % | 100 / 100 % | 100 / 100 % |
| weak | 42 / 100 % | 25 / 75 % | 50 / 75 % | 33 / 100 % |
| heading difference between the two on the same ping (median) | 0.17-0.23° | 0-0.29° | 0.05-0.15° | 0.04-0.13° |

Modem: `fx_check_modem({'quiet','echo','m16_20','hop_20','snr_15'}, 4, 'mid')`, 4 packets per case; again the same for both:

| Modem | quiet | echo | M16 at 20 dB | frequency hopper at 20 dB | SNR 15 dB |
|---|---|---|---|---|---|
| header decoded | 100 % | 100 % | 75 % | 100 % | 75 % |
| packet delivered | 100 % | 100 % | 75 % | 75 % | 75 % |
| false packets | 0 | 0 | 0 | 0 | 0 |

These are small samples: enough to show that the changes cost nothing measurable, not to measure the receivers themselves (that is in `acoustics-system`).

## 3. Inside the FPGA

One clock, 98.304 MHz from a 24.576 MHz oscillator: 512 clocks per converter sample. The converter's bit clock is that clock / 4. Each block works through its job one step per clock with few multipliers; the clocks below are what it needs against what it has.

| Block | Work | Clocks available |
|---|---|---|
| Pinger down-converter | 396 per output | 1 024 |
| Ping detector | about 130 per sample; per hop up to about 1 400 (normalising one bit per clock) | 1 024 per sample, 24 576 per hop |
| Steered beam | about 190 per direction, about 3 ms per ping (estimated from the state machine; pings come every 0.5-2 s) | |
| Modem down-converter | 780 per output | 2 048 |
| Chirp search | filter banks 1 940 (bank A then B for each sub-band); matched filter 1 920 (hydrophones 1-2, then 3-4), at the same time | 2 048 |
| Tone energies | 46 080 per 6 ms block, 4 608 per symbol | 589 824 per block |
| Bit confidences and Viterbi | about 420 clocks per symbol and 70 per decoder step: about 1.5 ms after the last symbol of a packet | |

The MicroBlaze (`fw/main.c`, 9 KB of code in 32 KB) sets up the converter over I2C, writes the pinger registers for the frequency the robot computer asks for, and forwards pings, received packets and the hop mask over USB. It sends a packet when asked. ACKs, retries and listening before talking are left to the robot computer.

## 4. Area and timing

The first build of this design (all steps in, same clock) needed 61 minutes, filled 91 % of the LUTs and 94 % of the DSP slices, and missed timing by 11.3 ns. The changes since then keep every result the same bit for bit (the testbenches pass against the same vectors):

- **Chirp search** did every multiplication at once: 60 DSP slices and 7 600 LUTs, 3 300 of them its matched-filter buffer in LUT memory. Now a complex product takes 3 multipliers instead of 4 (c(a+b), a(d−c), b(c+d); the filter coefficients' sums fit 18 bits), the sums run in the DSP slices' own accumulators, banks A and B take turns on one sample buffer and the matched filter does two hydrophones per pass: 24 DSP slices, 2 200 LUTs.
- **Wide steps in one clock** (a 62-bit normaliser, barrel shifts, a 4-way maximum plus sum, a 5-value median, a 66-bit multiply and compare) were the failing paths. They now take one bit or one comparison per clock; the blocks have hundreds to thousands of clocks to spare.
- **Arrays read at a computed address** (Viterbi path metrics, the receiver's noise sums, the transmitter's bit buffer) had become flip-flops and wide multiplexers. They are small RAMs with one write port now.
- **Memories packed:** the chirp search's power history split into 4K + 1K entries (10.5 → 6.5 block RAMs), the block energies into 2K + 512, the sine table into 1 024 entries plus a constant (half a block RAM).

LUTs −47 %, DSP slices −35 %, block RAMs −14 %, build time 61 → 10 minutes, timing met with 0.26 ns to spare.

## 5. The XC7S25

Same FTGB196 package and the same pins. **Everything in one XC7S25 does not fit:** 17 887 LUTs of 14 600 (123 %) and 52.5 block RAMs of 45 (117 %) after synthesis (`out/s25_both/`). The robot never localises and talks at the same time, so the XC7S25 can hold one job at a time: **two images**, pinger and modem, each placed, routed and on time (table at the top).

- **Switching** (not built yet): both images in the configuration flash; the MicroBlaze asks the FPGA to reload the other one through ICAPE2 (MultiBoot: write WBSTAR, then IPROG). An image is about 0.9 MB, a few tens of ms from a quad-SPI flash (estimate); the MicroBlaze starts again in the new image, the FT2232H stays connected. Needs: ICAPE2 and a register in `acoustics_top.sv`, a USB command in `fw/main.c`, `write_cfgmem` for the flash file.
- **Room in the modem image:** it uses 43.5 of 45 block RAMs. 4 come back if the firmware fits 16 KB (the hop mask history from 256 to 128 blocks), 2.5 more with one sample buffer for the tone energies and the chirp search.
- **One image** would need at least 20 % fewer LUTs (30 % to leave room for routing) and 8 fewer block RAMs, with one down-converter, one sample buffer and the large memories shared between the two receivers. Possible, but the design would no longer map step for step onto the MATLAB.

## 6. Testing

| Testbench | Input | Compared with the model |
|---|---|---|
| `tb_pinger`, set p | one group of 3 strong pings at 30 kHz (Simulink, `acoustics-system`) | every down-converter output, the powers, noise floors and votes of every hop, triggers, snapshots, all 1 681 map values of each ping, headings |
| `tb_pinger`, set q | 3 faint pings (profile B) | the same |
| `tb_modem_rx` | a 2-byte packet from the transmitter model, through a simulated pool with noise | down-converter, matched filter output and running median at every sample, chirp start, tone energies of all 76 symbols, decoded packet |
| `tb_modem_tx` | the same packet | the 192 kHz waveform (111 744 samples), the H-bridge level and gates clock by clock for the first 40 samples of a symbol |
| `tb_core` | the strong pings, sent bit by bit by a model of the TLV320ADC6140 | heading of the first ping through the converter interface and the registers; one byte each way over USB |

Results on the final RTL (xsim, Vivado 2024.2):

| Testbench | Result | xsim time |
|---|---|---|
| `tb_pinger`, set p | PASS, 0 mismatches: 28 800 outputs, 1 200 hops, 3 triggers, 3 snapshots, 5 043 map values; headings −46.79°, −47.96°, −45.74° (fused −46.94°) | 2.2 min |
| `tb_pinger`, set q | PASS, 0 mismatches, the same counts; headings 148.82°, 143.13°, 147.09° (fused 147.09°) | 2.2 min |
| `tb_modem_rx` | PASS, 0 mismatches: 42 336 outputs, 41 137 chirp-search values, the chirp start, 76 symbol rows; packet "GO", header and payload CRC right | 26 min (a sample every 512 clocks, as in the system) |
| `tb_modem_tx` | PASS, 0 mismatches: 111 744 samples, 20 480 clocks of H-bridge level and gates | 2.0 min |
| `tb_core` | PASS: heading −46.79° through the converter model and the registers, 10 568 converter frames, one byte each way over USB | 3.6 min |

## 7. Running it

Needs MATLAB R2024a with Simulink (models, vectors) and Vivado 2024.2 with Spartan-7 devices (simulation, bitstream), on Linux or WSL for the shell scripts.

```matlab
cd model, fx_setup
write_roms                 % tables -> rtl/rom, rtl/consts_pkg.sv (only after changing fx_const.m)
make_vectors               % testbench inputs and expected outputs -> tb/vectors (about 2 minutes)
fx_check_pinger, fx_check_modem   % fixed point against the MATLAB receivers
```
```bash
tb/run.sh                                       # all testbenches in xsim (tb_modem_rx about 26 minutes, the others 2-4)
scripts/build.sh                                # XC7S50, everything -> out/s50_both/ (about 10 minutes)
scripts/build.sh xc7s25ftgb196-1 pinger         # XC7S25 images -> out/s25_pinger/, out/s25_modem/
scripts/build.sh xc7s25ftgb196-1 modem
scripts/build.sh xc7s25ftgb196-1 both synth     # utilisation only, no bitstream
```

## 8. Before a board

1. **Pins:** `constraints/pins.xdc` is arbitrary. Take the pins from the schematic; keep the converter (1.8 V) and the FT2232H (3.3 V) in banks of the right voltage, the oscillator on a clock-capable pin.
2. **I/O timing** is not constrained: every slow interface passes two flip-flops or is bit-banged (`constraints/timing.xdc` explains). Check the converter's SDOUT delay against the sampling point in `adc_tdm.sv` (PHASE) once the board's trace lengths are known.
3. **Firmware** is in the bitstream but was not simulated with the processor (`tb_core` drives the registers itself); the I2C set-up of the converter has not met a real chip.
4. **Transmit driver:** `hbridge.sv` assumes an H-bridge with separate gate inputs and 100 ns of dead time; adjust to the chosen gate driver and transformer.
5. **Converter details** to confirm on the bench: the BCLK edge on which SDOUT changes, and the slot offset (register 08).
6. **XC7S25:** image switching (section 5) is still to be built.
