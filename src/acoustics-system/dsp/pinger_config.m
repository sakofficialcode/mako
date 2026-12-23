function c = pinger_config(f, rx, bw)
%PINGER_CONFIG  Receiver settings for a pinger at f Hz. rx: 4 x 3 hydrophone positions in metres, bw:
% half width of the channel filter in Hz.
p = acoustic_params(); if nargin<2 || isempty(rx), rx = p.rx; end, if nargin<3, bw = 5e3; end
c.f = f; c.fs = p.adc.fs; c.bw = bw;
% 1. channel filter, 48 taps at 192 kHz, then every second sample: 96 kSPS IQ
c.h = fir1(47,bw/(c.fs/2));
% 2. detector: one decision every 0.25 ms, spectra over the last 1 ms
c.fiq = c.fs/2; c.hop = 24;
c.bins = [-1 0 1 -6 -4 4 6]*1e3;      % three bins on the pinger, four neighbours
c.rise = 256;                         % a ping is 256 x its own noise floor
c.tonal = 32;                         % and rises 32 x more than the neighbours
c.votes = 2;                          % on 2 of 4 hydrophones, twice in a row
c.warm = 160; c.hold = 200;           % settling 40 ms, no second trigger for 50 ms
% 3. snapshot: 384 IQ samples (4 ms), the trigger is at sample 288
c.pre = 288; c.win = 384;
% 4. start picker: first pair of samples above k x noise and peak x drop, window a..a+K-1 around it
c.level = 10^(36/10);                 % a ping peaking 36 dB above the noise uses A, otherwise B
c.A = struct('drop',10^(-33/10),'k',16,'a',-5,'K',7,'eq',true);
c.B = struct('drop',10^(-36/10),'k',8, 'a',-1,'K',4,'eq',false);
% 5. equaliser z[n] = y[n] - 27/32 y[n-1]: undoes a 60 us ring-up
c.eq = 27/32;
% 6. steered beam: 41 x 41 directions, steps of 0.05 in the direction cosines, pinger below the robot
c.c = p.c; c.P = rx-mean(rx,1);
[a,b] = ndgrid(-1:.05:1); r2 = a.^2+b.^2; c.ok = r2<=1.05; c.ux = a; c.uy = b;
uz = -sqrt(max(0,1-r2)); U = [a(:) b(:) uz(:)];
t = -(U*c.P.')/c.c; d = t*c.fiq;      % travel time difference per direction and hydrophone
c.dj = floor(d); c.dr = d-c.dj; c.ph = exp(2j*pi*f*t);
end
