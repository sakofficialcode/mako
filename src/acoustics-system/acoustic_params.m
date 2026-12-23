function p = acoustic_params()
%ACOUSTIC_PARAMS  Every fixed number of the acoustics module, in one place.
% Axes: x forward, y left, z up, metres, robot frame, array centre at the origin.
% Elevation is measured downwards from the horizontal (the pinger is below the robot).

p.c = 1482;                                   % speed of sound, m/s (fresh water, about 20 C)

% --- Hydrophones: 5 x Teledyne RESON TC4013 (datasheet PLD16997-2), 4 receive, 1 transmit
p.hyd.rx_sens_dB = -211;                      % dB re 1 V/uPa, +-3 dB, flat 5-120 kHz
p.hyd.tx_f_kHz   = [40 50 60 64];             % transmit response, read from the datasheet curve
p.hyd.tx_dB      = [112 116 119 120];         % dB re 1 uPa/V at 1 m
p.hyd.core_r     = 3e-3;                      % acoustic blocking: 6 mm solid core assumed
r = 16e-3; q = [90 210 330].'*pi/180;
p.rx = [0 0 0; r*cos(q) r*sin(q) zeros(3,1)]; % receive: centre plus three at 16 mm, heads down
p.tx = [-0.30 0 0.05];                        % transmitter: 30 cm behind the array, 5 cm higher

% --- Front end and converter: charge amplifier, one TLV320ADC6140
p.fe.gain_dB = 30;                            % 110 pF feedback; 40 dB overloads on a near pinger
p.fe.hp_hz   = 10e3;                          % first-order high-pass of the charge amplifier
p.adc.fs     = 192e3;                         % all four channels; 384 kHz allows only two
p.adc.fs_vrms = 2;                            % differential full scale at 0 dB channel gain
p.adc.bits   = 24;
p.adc.bclk   = 24.576e6;                      % TDM: 4 slots x 32 bits x 192 kHz
p.fsim       = 384e3;                         % rate of the acoustic part of the Simulink model

% --- Pinger
p.ping.f     = [25 30 35 40]*1e3;             % the four frequencies in use, Hz
p.ping.len   = 4e-3;                          % ping length, s
p.ping.SL    = [162 168 174 177];             % ALP-365 output settings, dB re 1 uPa at 1 m
p.ping.use   = [];                            % simulated output; [] = main test, 135-157 dB
p.ping.tau   = 60e-6;                         % ring-up time constant, s (assumed)
p.ping.slot  = 0.1;                           % simulation: 100 ms between pings, not 2 s
p.ping.on    = 0.05;                          % emission time inside each slot, s
p.NL         = 60;                            % dB re 1 uPa^2/Hz, flat, 10-100 kHz (assumed)
end
