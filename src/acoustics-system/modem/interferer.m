function s = interferer(kind, n, fs, rs)
%INTERFERER  Signals of other equipment in the pool, at the source, unit average power while active.
% 'm16'       nonstop M16-like signal filling 54.6-62.4 kHz
% 'm16burst'  the same, in 1.6 s packets half of the time
% 'hopper'    50-65 kHz tone hopping every 20 ms, like a hopping modem of another team
% 'both'      m16 plus hopper
% 'pinger'    a RoboSub pinger: 4 ms at 25-40 kHz every 2 s, 2nd harmonic 30 dB weaker (assumed)
% 'pingers'   four courses pinging in turn, each twice a second (the fastest setting)
switch kind
    case {'m16','m16burst'}
        N = 2^nextpow2(n); X = fft(randn(rs,N,1)); f = (0:N-1).'*fs/N; f = min(f,fs-f);
        X(f<54.6e3 | f>62.4e3) = 0; s = real(ifft(X)); s = s(1:n); s = s/rms(s);
        if strcmp(kind,'m16burst'), t = (0:n-1).'/fs+rand(rs)*3.2; s = s.*(mod(t,3.2)<1.6); end
    case 'hopper'
        nh = ceil(n/fs/20e-3)+1; f = 50e3+15e3*rand(rs,1,nh);
        f = repelem(f.',round(20e-3*fs));
        s = sqrt(2)*cos(2*pi*cumsum(f(1:n))/fs+2*pi*rand(rs));
    case 'both', s = (interferer('m16',n,fs,rs)+interferer('hopper',n,fs,rs))/sqrt(2);
    case 'pingers'
        t = (0:n-1).'/fs+rand(rs)*.5; k = floor(mod(t,.5)/.125); f = 1e3*[30;40;25;35];
        f = f(k+1); on = mod(t,.125); s = zeros(n,1); i = on<4e-3;
        s(i) = sqrt(2)*(cos(2*pi*f(i).*on(i))+.03*cos(4*pi*f(i).*on(i)));
    case 'pinger'
        f = 1e3*(25+5*randi(rs,4)-5); t = (0:n-1).'/fs; on = mod(t+rand(rs)*2,2);
        s = zeros(n,1); i = on<4e-3; s(i) = sqrt(2)*(cos(2*pi*f*t(i))+.03*cos(4*pi*f*t(i)));
end
end
