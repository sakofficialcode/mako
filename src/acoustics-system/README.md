# RoboSub acoustics module

One underwater module that does two jobs, one at a time:

1. **Find the pinger:** give the direction to a pinger at 25, 30, 35 or 40 kHz.
2. **Talk to the other robot:** exchange short messages with one protocol, frequency-hopping 4-FSK at 44–64 kHz.

Four hydrophones listen, a fifth transmits, and a single converter running at 192 kHz serves both jobs.

**Status:** designed and tested in simulation. Simulink makes the pinger signals; MATLAB runs the receiver and the modem. Nothing here has been tested in water yet.

| | Simulated result |
|---|---|
| Heading to the pinger, ordinary pool | within 10° in **99%** of cases after three pings (95% after one) |
| With echoes stronger than the ping itself | 96% after three pings |
| While other teams' modems transmit | 98% after three pings |
| Competition pinger (177 dB), pool noise 30 dB louder than assumed | 99–100% after three pings |
| 16-byte message, ordinary pool | **100%** delivered at the first try, in 1.4 s |
| Same, with another team's modem 10 dB louder than ours | 98–100% at the first try |

## 1. Hardware

| Part | Choice |
|---|---|
| Receive | 4 × Teledyne RESON TC4013 in a horizontal plane, heads down: one in the centre, three around it at 16 mm. Positions (forward, left) in mm: (0, 0), (0, 16), (−13.9, −8), (13.9, −8). Lowest point of the robot |
| Transmit | 1 × TC4013, 30 cm behind the array and 5 cm higher, cable kept away from the receive cables |
| Front end | One charge amplifier per hydrophone: **30 dB** (110 pF feedback), 10 kHz high-pass |
| Converter | One TI TLV320ADC6140: 4 channels, 24 bit, **192 kHz** |
| Processing | Spartan-7 FPGA; its MicroBlaze sends headings and messages to the robot computer over USB |

**Why 192 kHz.** The TLV320ADC6140 can run four channels at up to 192 kHz; at 384 kHz only two. At 192 kHz its linear-phase filter is flat to 57.6 kHz, 0.5 dB down at 61.5 kHz and at least 70 dB down above 90.8 kHz. The pingers and the whole modem band fit below that, so a second converter is not needed.

**Why 30 dB.** The competition pinger is loud: 177 dB re 1 µPa at 1 m. With 40 dB of gain the signal reached the converter's full scale in simulated pools (pinger 2 m away or more); with 30 dB it stays below 40% of it. Pool noise is then still about 25 dB above the converter's own noise.

**Converter registers** (page 0, hexadecimal): `07`=`30` (TDM, 32-bit slots), `08`=`01` (data starts one bit after frame sync), `0B`–`0E`=`00`–`03` (slots), `6B`=`01` (linear-phase filter), `6C`=`00` (biquads off, required at 192 kHz), `73`=`F0` and `74`=`F0` (four channels on), `75`=`60` (power up). The FPGA supplies the clocks: 24.576 MHz bit clock, 128 bits per frame.

## 2. Finding the pinger

**The pinger** is a Teledyne Benthos ALP-365: 25–40 kHz, 4 ms pings, one every 0.5, 1 or 2 s. RoboSub uses 30, 40, 25 and 35 kHz for courses A to D, and only one of the four pings at a time. The 2023 handbook sets them to maximum power, 177 dB.

Stop, hold still, collect **three pings** (1–4 s from the first to the third), then move. The receiver works on one pinger frequency at a time, set by a register.

| Step | What it does |
|---|---|
| 1. Down-converter | Shifts the pinger frequency to 0 Hz, keeps ±5 kHz around it (48-tap filter) and halves the rate to 96 kHz |
| 2. Detector | Every 0.25 ms, compares the last 1 ms with the background. A ping must be 24 dB above the background, and stand out 15 dB more than the neighbouring frequencies (4 and 6 kHz away), on two of the four hydrophones, twice in a row |
| 3. Start picker | Goes back through a 4 ms memory to the first moment the ping rises above the background |
| 4. Equaliser | Sharpens the slow rise of the ping: y[n] − 27/32 · y[n−1]. Strong pings only |
| 5. Steered beam | Tries 41 × 41 directions. For each, undoes the travel-time differences between the hydrophones, adds them up and measures the power. Uses only the first 73 µs of the ping (42 µs for faint ones), before most echoes arrive |
| 6. Fusion | Raises each map to the 8th power, adds the maps of the three pings and takes the peak. The sum is cleared when the robot stops at a new place |

The answer is a heading (counter-clockwise from straight ahead) and an angle below the horizontal. A flat array cannot tell up from down, so the pinger is assumed to be below the robot.

![One simulated ping and its direction map](figures/ping.png)

### Results

3,600 simulated pings: 150 for every frequency and condition. They were made before the pinger's datasheet was at hand and are 20–42 dB weaker than the real one at 177 dB, so this is a hard test; section 4 uses the real level. **Right** is within 10° of the true heading, **wrong** more than 20° off, **missed** means no answer; the remainder were 10–20° off.

| Condition | One ping: right / wrong / missed | Three pings: right / wrong / missed | Right after three, at 25 / 30 / 35 / 40 kHz |
|---|---|---|---|
| Ordinary pool | 95 / 0 / 4 | **99 / 0 / 1** | 98 / 100 / 100 / 98 |
| Strong echoes | 92 / 1 / 3 | **96 / 1 / 1** | 96 / 92 / 96 / 100 |
| Second pinger 5 kHz away | 87 / 7 / 5 | **96 / 1 / 2** | 94 / 92 / 100 / 96 |
| Other teams' modems transmitting | 93 / 1 / 4 | **98 / 0 / 2** | 96 / 100 / 98 / 100 |
| Faint pings | 45 / 2 / 49 | **81 / 3 / 11** | 82 / 78 / 84 / 80 |
| Hydrophones not calibrated | 75 / 2 / 3 | **81 / 0 / 2** | 70 / 86 / 84 / 84 |

- **Three pings beat one** almost everywhere: a single unlucky echo gets outvoted. Typical error after three pings is 2°.
- **Calibration matters most.** Uncalibrated hydrophones are off by the same amount on every ping, so more pings do not help.
- **Faint pings are missed, rarely wrong.** The detector finds over 90% of pings that are 15 dB above the noise (in a 20 kHz band) and about half of those at 11 dB.
- **False alarms:** none in 5 minutes of simulated noise and interference. On real pool noise expect some: an earlier version of this detector, with the same thresholds but a ±11 kHz filter, triggered 5 times in 6.6 minutes of recorded noise.
- The angle below the horizontal is less accurate: typically 6° off, 17° or better in nine cases out of ten.

![Share of right headings against ping strength](figures/accuracy.png)

**Why ±5 kHz.** A wider filter lets other teams' modems in, which hurts the 40 kHz pinger most. Right after three pings, at 40 kHz with other modems on: 100% with ±5 kHz, 90% with ±8 kHz, 74% with ±11 kHz. In the other conditions the width made no clear difference. The width was picked on these same pings, so treat the last few percent with care.

## 3. Messages between robots

**Frequency-hopping 4-FSK, 44–64 kHz, with a hop mask.** The band is split into ten sub-bands of 2 kHz. Each symbol is one of four tones in one sub-band, and every symbol moves to another sub-band. Sub-bands that are noisy at the receiver are skipped.

### The packet

| Start chirp | Pause | Header | Payload | Pause | End chirp |
|---|---|---|---|---|---|
| 44 → 64 kHz, 20 ms | 5 ms | 38 symbols, always on 44–54 kHz | 150 symbols for 16 bytes, on the allowed sub-bands | 5 ms | 64 → 44 kHz, 20 ms |

- **Symbol:** a 6 ms tone with soft edges and a 1 ms pause, carrying 2 coded bits. The four tones lie 250, 750, 1250 and 1750 Hz above the lower edge of the sub-band.
- **Header, 24 bits:** type 2, from 3, to 3, sequence 1, length 5, hop mask 10.
- **Payload:** 1–32 bytes. 16 bytes take 1.4 s, about 94 bit/s.

![One packet while an M16 transmits](figures/packet.png)

### Sending

| Step | What it does | Code |
|---|---|---|
| 1. Checksums | Adds a CRC-8 to the header and a CRC-16 to the payload, so the receiver knows when a message is damaged | `crc_bits` |
| 2. Error correction | Turns every bit into two with a convolutional code (rate ½, K = 7, generators 171/133). Header and payload are coded separately | `conv_encode` |
| 3. Interleaver | Shuffles the coded bits over the whole header or payload, so a burst of interference damages scattered bits, which the code can repair | `interleaver` |
| 4. Tones | Every 2 bits pick one of four tones | `modem_tx` |
| 5. Hopping | Every symbol moves to the next allowed sub-band, every second one first, so consecutive symbols are seldom in neighbouring sub-bands | `hop_order` |
| 6. Chirps | Puts the start and end chirps around the symbols; the result goes to the transmit hydrophone | `modem_tx` |

### Receiving

| Step | What it does | Code |
|---|---|---|
| 1. Down-converter | Shifts 54 kHz to 0 Hz, keeps ±11 kHz (96-tap filter) and reduces 192 kHz to 48 kHz | `modem_rx` |
| 2. Noise | Measures each sub-band at each hydrophone in the 200 ms before the packet | `band_noise` |
| 3. Start chirp | Levels the ten sub-bands to equal power, so a loud transmitter can spoil only its own, then searches for the chirp with a matched filter. Found when the four hydrophones together exceed 9 × the median | `find_chirp` |
| 4. Header | Steps 6–8 on 44–54 kHz. A wrong CRC-8 ends the reception. The header gives the length and the sub-bands of the payload | `modem_rx` |
| 5. Motion | Compares the time between the two chirps with the expected time, and corrects symbol times and tone frequencies | `modem_rx` |
| 6. Tone energy | For each symbol, measures the four tones at each hydrophone, weights the hydrophones by their noise and adds them | `modem_rx` |
| 7. Bit confidence | Divides by the noise of that symbol, taken from its three weakest tones and its neighbours in the same sub-band. Symbols hit by interference then count for little | `modem_rx` |
| 8. Decoder | Undoes the shuffling, corrects errors with a soft-decision Viterbi decoder and checks the CRC | `viterbi_decode` |

**How two robots stay on the same frequencies.** Both know the hop order. The start chirp gives the timing, and the header, always on the same five sub-bands, says which sub-bands the payload uses. The receiver then only has to count symbols.

### Rules between robots

**Choosing sub-bands.** The receiver measures all ten for 2 s and skips those more than 6 dB noisier than the quietest three, but keeps at least four. It reports this mask in every ACK, and in a NACK when the header arrived but the message did not.

**Taking turns.** Listen before sending; if the band is busy, wait a random time. No answer: retry up to three times. Never look for the pinger while sending, and pause the search as soon as a valid header addressed to this robot arrives.

### Results

16-byte messages between robots 3–40 m apart, 60 random pools per condition, first try only. "Louder" compares total power at our hydrophones.

| Condition | Delivered |
|---|---|
| Ordinary pool | 100% |
| Echoes far longer than in our recordings (200 ms) | 93% |
| Robots closing or separating at up to 1 m/s | 100% |
| A 177 dB pinger pinging during the message | 100% |
| Four 177 dB pingers taking turns, 8 pings per second | 100% |
| M16 transmitting nonstop, equally loud / 10 / 20 / 30 dB louder | 98 / 100 / 98 / 98% |
| M16 transmitting half the time, 20 dB louder | 100% |
| Hopping modem on 50–65 kHz, equally loud / 10 / 20 dB louder | 100 / 98 / 90% |
| M16 and hopping modem together, 10 dB louder | 100% |

- **Skipping sub-bands is what beats an M16.** Its band is simply left out. Without a mask, on all ten sub-bands, a message still survives an M16 10 dB louder than us (100%), but only 60% survive one 20 dB louder. That is the situation of the first message, before the receiver has reported its mask; one retry after the NACK raises it to 93%.
- **A hopping modem on 50–65 kHz is survived, not just avoided.** The mask then keeps 44–50 kHz plus one sub-band inside its range. With the mask off, on all ten sub-bands, messages still arrive: 100 / 100 / 80% at equally loud / 10 / 20 dB louder. There the error correction repairs the symbols it hits.
- **Signal strength is not the limit.** In an ordinary pool a tone arrives about 49 dB above the noise. Messages start to fail below 15 dB: 90% arrive at 15 dB, 78% at 12 dB, 38% at 9 dB.
- **No false messages:** in 240 recordings where none of our robots transmitted (noise, M16, hopping modem or pinger only), the receiver never accepted a header or a message.
- **Not tested:** the turn-taking rules with several robots, and whether other teams' receivers notice our signal. Skipping the M16's sub-bands keeps us out of its band whenever we can hear it.
- **Real time is in the FPGA version:** the MATLAB receiver works on a finished recording, in floating point. [`acoustics-fpga`](../acoustics-fpga/README.md) searches for the chirp while samples arrive, in fixed point, and scores the same.

## 4. Louder pools

Extra noise was added on top of the assumed 60 dB re 1 µPa²/Hz, at the same average level for each kind.

| Kind of noise | Pinger at 177 dB, right after three pings: +20 / +30 / +40 dB | Messages delivered: +20 / +30 / +40 dB |
|---|---|---|
| Steady hiss | 100 / 100 / 94% | 100 / 95 / 45% |
| Our February 2026 pool noise, amplified | 100 / 100 / 89% | 100 / 100 / 60% |
| Splashes and bubbles, 20 short clicks per second | 100 / 100 / 99% | 100 / 100 / 95% |
| Thrusters: pulsing hiss plus 24 and 48 kHz tones | 100 / 99 / 85% | 100 / 90 / 45% |

80 groups of three pings and 20 messages per case. Without extra noise the pinger gives 100%, also at its lowest setting, 162 dB. The splash and thruster signals are guesses, not measurements.

- **Both have about 30 dB to spare.** Beyond that the messages fail first, because the pinger is about 30 dB louder than our transmitter.
- **When noise wins, the pinger goes silent, not wrong:** averaged over the four frequencies, about 1% of answers at most were more than 20° off.
- **Pingers of other courses do no harm.** With a second 177 dB pinger 5 kHz away there were no false triggers, and 99% of single pings were right when the two pings did not overlap, which is how RoboSub runs them. When they overlap, a single ping is right only half the time, but three pings still gave 100%.
- **A weak pinger is another matter.** With the 135–157 dB pings of section 2, 10 dB of extra hiss already costs about a quarter of the answers. Use at least the 162 dB setting when practising.
- **If no ping is heard:** stop the thrusters while listening and move closer. Halving the distance gains 6 dB.

## 5. How it was simulated

- **Pinger signals** (`sim/ping_sim.slx`): 4 ms tone → slow rise of the pinger → up to 40 sound paths to each hydrophone, with exact delays → pool noise → TC4013 (−211 dB re 1 V/µPa) → charge amplifier → converter filter, 192 kHz, 24 bit.
- **Pools:** random, 2–5 m deep, pinger 2–22 m away and 0.3–1.2 m above the floor. Echoes off surface, floor, walls and the robot frame, and sound scattered between the hydrophones themselves.
- **Strong echoes:** one echo up to 25 dB stronger than the ping, about 0.1 ms after it, as measured on our February 2026 recordings.
- **Faint:** 5–20 dB above the noise. **Not calibrated:** 15° phase and 1.5 dB level errors. **Calibrated** (all other rows): 3° and 0.5 dB left over, positions known to 0.5 mm.
- **Modem signals** (`modem/modem_trial.m`, MATLAB only, no Simulink): packet → pool → other transmitters and pool noise at the four hydrophones → converter filter at 192 kHz → receiver. Converter rounding and overload are not included.
- **Modem channel:** the same early echoes, then a random tail as long as in our recordings (sound drops 60 dB in 21, 41 or 83 ms at the 10th, 50th and 90th percentile).
- **Other teams:** the M16's exact signal is not public, so it is noise filling 54.6–62.4 kHz. The hopping modem is one tone changing frequency every 20 ms anywhere in 50–65 kHz. In the pinger tests both transmit nonstop, together 13 dB louder than a typical ping.
- **Pinger level:** 135–157 dB re 1 µPa at 1 m in section 2, 162 and 177 dB (datasheet) in section 4.

**Assumed, not measured:** pool noise 60 dB re 1 µPa²/Hz; pinger rise time constant 60 µs; hydrophone heads act like solid 6 mm cylinders; transmit drive 30 V rms, giving 147 dB re 1 µPa at 1 m from the TC4013 datasheet curve.

**The simulator was checked first** (`check_sim`, `check_modem`): phase between hydrophones within about 0.1° of exact geometry, noise level within 0.1 dB, converter filter within the datasheet limits above, CRCs equal to published values, decoder error rate in line with the theoretical bound, and 40 of 40 test packets decoded without a pool.

## 6. Running it

Needs MATLAB R2024a, Simulink, DSP System Toolbox and Signal Processing Toolbox. The Simulink model compiles itself, so a C compiler must be installed.

```matlab
addpath(pwd,'sim','dsp','modem','validate')
build_ping_sim          % creates sim/ping_sim.slx
check_sim, check_modem  % checks of the simulator
validate_pinger         % section 2, about 25 minutes
validate_modem          % section 3, about 45 minutes
check_other_pinger      % section 4, about 2 minutes
validate_noise pinger   % section 4; also: weak, messages
make_figures
```

| Folder | Contents |
|---|---|
| `acoustic_params.m`, `modem/modem_config.m` | every number of the system |
| `sim/` | pools, pinger, hydrophones, converter |
| `dsp/` | pinger receiver |
| `modem/` | sender, receiver, underwater channel |
| `validate/` | checks, tests and figures; each test writes one table into `results/` |

`validate_noise` adds the recorded pool noise only when it is given the folder with our February 2026 recordings, which are not included here.

## 7. Before using it in water

1. **Calibrate** the assembled array: same tone into all four hydrophones, at all four pinger frequencies.
2. **Transmit level:** ask Teledyne for the TC4013's maximum drive voltage. The datasheet does not give one.
3. **Measure the pool:** send the start chirp and record how long the echoes last.
4. **Record a real M16, and our own thrusters while holding position,** and rerun the tests with them.
5. **Choose a transmit driver:** the converter and power amplifier that feed the transmit hydrophone are not selected. The simulation assumes a perfect 30 V rms drive.
6. **FPGA:** pinger receiver, modem receiver and transmitter are in SystemVerilog in [`acoustics-fpga`](../acoustics-fpga/README.md), bit-exact with fixed-point models of this design; pins and the board are still to come.
7. **Rules:** post the modem's method and frequencies on the RoboSub Discord technical forum. Messages between robots must stay out of the pingers' 25–40 kHz; ours use 44–64 kHz. The organisers plan to replace the ALP-365, so check the current handbook.

## 8. References

- Teledyne RESON TC4013 datasheet, PLD16997-2
- Teledyne Benthos ALP-365 datasheet: https://robonation.org/app/uploads/sites/2/2021/06/Teledyne-Benthos-Locator-RobotX2022.pdf
- RoboSub 2026 Team Handbook, section 5.4: https://robonation.gitbook.io/robosub-resources/section-5-rules-and-requirements/5.4-competition-specifications
- RoboSub 2023 Team Handbook, sections 4.3.2 and 4.4.3: https://robonation.org/app/uploads/sites/4/2023/04/2023-RoboSub_Team-Handbook_v1.0.pdf
- Texas Instruments TLV320ADC6140 datasheet, SBAS992A
- Texas Instruments SBAA381, *TLV320ADCx140/PCMx140-Q1 Sampling Rates and Programmable Processing Blocks Supported*
- Water Linked Modem M16: https://waterlinked.github.io/modem-m16/modem-m16
