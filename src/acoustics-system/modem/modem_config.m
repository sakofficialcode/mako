function m = modem_config()
%MODEM_CONFIG  The one communication protocol: frequency-hopping 4-FSK, 44-64 kHz, with a hop mask.
p = acoustic_params(); m.fs = p.adc.fs; m.c = p.c;
m.f0 = 44e3; m.wsb = 2e3; m.nsb = 10; % ten sub-bands of 2 kHz: 44-46, 46-48, ..., 62-64 kHz
m.tone = 250+500*(0:3);               % four tones per sub-band = 2 bits, 500 Hz apart
m.Ton = 6e-3; m.T = 7e-3;             % symbol: 6 ms tone with soft edges, 1 ms pause
m.head = 1:5;                         % header always on sub-bands 1-5, 44-54 kHz
m.Tch = 20e-3; m.Tgap = 5e-3;         % chirps 44 -> 64 and 64 -> 44 kHz, 5 ms pause
m.nhdr = 24;                          % header bits, without the CRC-8
m.fc = 54e3; m.dec = 4;               % receiver: 54 kHz to 0 Hz, 48 kSPS
m.h = fir1(95,11e3/(m.fs/2));         % +-11 kHz channel filter
m.maxnoise = 4;                       % skip a sub-band 6 dB noisier than the quiet ones
m.minbands = 4;                       % but keep at least four
m.detect = 9;                         % start chirp: matched filter above 9 x its median
end
