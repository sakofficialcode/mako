function T = fx_const()
%FX_CONST  Every integer table and constant of the hardware. write_roms.m turns them into the SV ROM files,
% so the models and the hardware cannot drift apart. Sine values are 18-bit, full scale 131071 (Q1.17).
persistent C
if ~isempty(C), T = C; return, end
fx_setup(); p = acoustic_params(); m = modem_config();
T.fs = p.adc.fs; T.fclk = 98.304e6;                     % 512 clocks per converter sample
K = 131071;

% sine, one quarter period plus the end point: the hardware rebuilds the full period from it (fx_sincos)
T.qsin = round(sin(2*pi*(0:1024)'/4096)*K);

% pinger: down-converter, detector, snapshot, beam (dsp/pinger_config.m)
T.h_p   = round(fir1(47, 5e3/(T.fs/2))'*2^18);         % channel filter +-5 kHz, 48 taps
T.bins  = [-1 0 1 -6 -4 4 6];                           % detector bins, kHz: three on the pinger, four neighbours
T.w96   = round(exp(-2j*pi*(0:95)'/96)*K);              % 1 kHz steps at 96 kSPS
T.det   = struct('warm',160,'hold',200,'votes',2,'na_fast',round(.19*2^16),'na_slow',round(2^16/170));
T.level = 3981;                                         % 36 dB: strong ping, profile A
T.prof  = [struct('k',16,'drop',round(10^(-3.3)*2^24),'a',-5,'K',7,'eq',true), ...
           struct('k',8, 'drop',round(10^(-3.6)*2^24),'a',-1,'K',4,'eq',false)];
T.rsq   = round(2^32./sqrt(((0:767)'+256.5)*2^22));     % 1/sqrt, normalised input in [2^30, 2^32)

% modem receiver (modem/modem_config.m, modem_rx.m, band_noise.m, find_chirp.m)
T.inc_m = round(m.fc/T.fs*2^32);                        % 54 kHz to 0 Hz (exact)
T.h_m   = round(fir1(95, 11e3/(T.fs/2))'*2^18);         % +-11 kHz, 96 taps
T.twin  = round(tone_window(288)*K);                    % 6 ms tone window at 48 kSPS
T.w192  = round(exp(-2j*pi*(0:191)'/192)*K);            % tone m (0..39) is (2m-39)/192 of the sample rate
t = (0:959)'/48e3;
T.chirp = round(exp(2j*pi*((m.f0-m.fc)*t + m.nsb*m.wsb/(2*m.Tch)*t.^2))*K);
hp = fir1(96, 1e3/24e3);                                % sub-band filters for the chirp search: 2 kHz wide, 97 taps
T.fb = zeros(97,10);
for k = 1:10, T.fb(:,k) = round(hp(:).*exp(2j*pi*(-9e3+2e3*(k-1))*(0:96)'/48e3)*2^20); end
T.fb_delay = 48;  T.lev_half = 240;  T.warm_m = 9600;  T.win_m = 240;  T.lg9 = 811;   % log2(9) in Q.8
T.Lshift = 4;                                           % bit confidence to the Viterbi decoder: floor(L/16), +-127
T.ilq = zeros(1,32); for L = 1:32, T.ilq(L) = ilq(2*(8*L+22)); end
T.ilq_h = ilq(2*(m.nhdr+8+6));

% modem transmitter (modem/modem_tx.m): 48-bit phase at 98.304 MHz, envelope per 192 kHz sample
f = m.f0 + (0:9)'*m.wsb + m.tone;                       % 10 sub-bands x 4 tones
T.tinc  = round(f*2^48/T.fclk);
T.cinc  = round([m.f0 m.f0+m.nsb*m.wsb]*2^48/T.fclk);  % chirp start, up and down
T.dinc  = round(m.nsb*m.wsb/m.Tch*2^48/T.fclk^2);       % chirp rate per clock
T.trise = round((.5-.5*cos(2*pi*(0:287)'/576))*K);      % Tukey edges: tones (r = 0.5 of 1152 samples), chirps (0.2 of 3840)
T.crise = round((.5-.5*cos(2*pi*(0:383)'/768))*K);
T.tthr  = round(sqrt(1-(T.trise/K).^2)*K);              % H-bridge: on while |cos| exceeds this, fundamental ~ envelope
T.cthr  = round(sqrt(1-(T.crise/K).^2)*K);
C = T;
end

function q = ilq(n)
q = round(.618*n); while gcd(q,n) ~= 1, q = q+1; end
end
