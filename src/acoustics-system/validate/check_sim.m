function check_sim()
%CHECK_SIM  Checks the simulator against exact results before anything is built on top of it.
here = fileparts(mfilename('fullpath')); addpath(fileparts(here),fullfile(here,'..','sim'));
p = acoustic_params();
% 1. converter filter stand-in against the TLV320ADC6140 datasheet limits
h = adc_filter(p.fsim); [H,f] = freqz(h,1,8192,p.fsim); m = 20*log10(abs(H));
fprintf('Converter filter: %d taps; ripple to 57.6 kHz %.3f dB (limit 0.05); loss at 61.5 kHz %.2f dB, 64 kHz %.2f dB; from 90.8 kHz at least %.1f dB down (limit 70)\n', ...
    numel(h),max(abs(m(f<=57.6e3))),-interp1(f,m,61.5e3),-interp1(f,m,64e3),-max(m(f>=90.8e3)));
% 2. hydrophone blocking: no effect for thin cylinders, and the size of the effect for the real ones
az = (0:15:345).'*pi/180; U = [cos(az) sin(az) 0*az];
g0 = cylinder_scatter(p.rx,40e3,U,1e-6,p.c);
g = cylinder_scatter(p.rx,40e3,U,p.hyd.core_r,p.c);
ph = angle(g./mean(g./abs(g),2));
fprintf('Blocking at 40 kHz, horizontal arrival: thin limit |g-1| < %.1e; 6 mm core: phase error %.1f deg rms, %.1f deg worst\n', ...
    max(abs(g0(:)-1)),rad2deg(rms(ph(:))),rad2deg(max(abs(ph(:)))));
% what the electronics should do: uPa to converter codes, times the charge amplifier's high-pass
code = 10^((p.hyd.rx_sens_dB+p.fe.gain_dB)/20)/(p.adc.fs_vrms*sqrt(2))*2^23;
a1 = exp(-2*pi*p.fe.hp_hz/p.fsim);
hp = @(f) abs(freqz((1+a1)/2*[1 -1],[1 -a1],2*pi*f/p.fsim));
% 3. Simulink: one direct sound, no echoes, no noise: the phase between hydrophones must equal the
% geometry
rs = RandStream('twister','Seed',5); ers = []; elr = [];
for f0 = p.ping.f
    n = 6;
    sc = struct('f',f0,'cond','check','n',n,'P',40,'az',zeros(n,1),'el',zeros(n,1), ...
        'snr',30*ones(n,1),'range',ones(n,1));
    sc.D = zeros(n,160); sc.A = zeros(n,160); base = 0.5e-3; dirs = zeros(n,3);
    for k = 1:n
        a = 2*pi*rand(rs)-pi; e = pi/2*rand(rs)*.8; u = [cos(e)*cos(a) cos(e)*sin(a) -sin(e)];
        dirs(k,:) = u;
        sc.D(k,1:40:160) = (base-(p.rx*u.').'/p.c)*p.fsim; sc.A(k,1:40:160) = 1e5;
        sc.az(k) = rad2deg(a); sc.el(k) = rad2deg(e);
    end
    sc.t2 = zeros(n,1); sc.D2 = zeros(n,8); sc.A2 = zeros(n,8); sc.f2 = f0; z = zeros(1,4);
    sc.mod = struct('gM16',0,'gFH',0,'dM16',z,'dFH',z);
    x = double(run_ping_sim(sc,p,1,false)); fs = p.adc.fs; ns = round(p.ping.slot*fs); e = zeros(n,3);
    for k = 1:n
        i = (k-1)*ns+round((p.ping.on+base+1.5e-3)*fs)+(1:round(2e-3*fs));
        t = (0:numel(i)-1).'/fs; b = exp(-2j*pi*f0*t).'*x(i,:)*2/numel(i);
        th = 2*pi*f0*(p.rx*dirs(k,:).').'/p.c; q = b./b(1).*exp(-1j*(th-th(1)));
        e(k,:) = angle(q(2:4)); amp = abs(b);
    end
    ers = [ers; e(:)]; %#ok<AGROW>
    elr = [elr; amp(:)/(1e5*code*mean(hp([f0 f0])))-1]; %#ok<AGROW>
end
fprintf('Simulink, direct sound only: hydrophone phase error %.3f deg rms, %.3f deg worst over %d values; level error %.3f %% worst\n', ...
    rad2deg(rms(ers)),rad2deg(max(abs(ers))),numel(ers),100*max(abs(elr)));
% 4. Simulink, noise only: noise level in the 20 kHz band around 30 kHz
sc.A(:) = 0; x = double(run_ping_sim(sc,p,2,true));
[P,fq] = pwelch(x-mean(x),hann(4096),2048,4096,fs); b = fq>20e3 & fq<40e3;
meas = 10*log10(sum(P(b,:))*(fq(2)-fq(1)));
want = p.NL+10*log10(20e3)+20*log10(code)+mean(20*log10(hp(fq(b))));
fprintf('Simulink, noise only: level in 20-40 kHz %.2f dB re 1 code^2, expected %.2f\n', ...
    mean(meas),want);
end
