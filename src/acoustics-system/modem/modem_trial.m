function r = modem_trial(o, m, p, seed)
%MODEM_TRIAL  One packet through a random pool. Fields of o (defaults in brackets):
%   snr     tone level above the noise in one 500 Hz tone, dB, per hydrophone [link budget at 30 V
%   rms]
%   range   distance to the partner, m [random, 3-40]
%   t60     echo decay, s [as measured, median 0.041]
%   int     interferer, see interferer.m ['none']
%   isr     interferer power over our tone power at the array, dB [0]
%   mask    'all' ten sub-bands, or 'rx' the mask found in 2 s of listening ['rx']
%   kind    extra pool noise, see pool_noise.m ['none']
%   level   its level, dB re 1 uPa^2/Hz [70]
%   rec     folder with the recordings, for kind 'recorded'
%   speed   closing speed, m/s [0]
%   bytes   payload length [16]
%   silent  nobody of ours transmits, to count false alarms [false]
%   rx      the receiver to test, called as rx(x, m) like modem_rx [modem_rx]
% r: found, hdr and ok (header and payload right), false (CRC passed but wrong), snr, nbands, dur (s)
rs = RandStream('twister','Seed',seed);
d = struct('snr',[],'range',[],'t60',[],'int','none','isr',0,'mask','rx','speed',0,'bytes',16, ...
    'silent',false,'kind','none','level',70,'rec','','rx',[]);
f = fieldnames(d); for k = 1:numel(f), if ~isfield(o,f{k}), o.(f{k}) = d.(f{k}); end, end
u = @(a,b) a+(b-a)*rand(rs);
pool = struct('Lx',u(25,50),'Ly',u(12,25),'D',u(2,5),'T60',o.t60);
if isempty(o.t60), pool.T60 = min(.15,.041*exp(.55*randn(rs))); end
if isempty(o.range), o.range = min(exp(u(log(3),log(40))),.8*pool.Lx); end
ok = false;
while ~ok
    rob = [u(.5,pool.Lx-.5) u(.5,pool.Ly-.5) -u(.4,min(2.5,pool.D-.4))]; a = u(0,2*pi);
    tx = [rob(1:2)+o.range*[cos(a) sin(a)] -u(.4,min(2.5,pool.D-.4))];
    ok = all(tx(1:2)>.3) && tx(1)<pool.Lx-.3 && tx(2)<pool.Ly-.3;
end
yaw = u(-pi,pi); arr = p.rx*[cos(yaw) sin(yaw) 0; -sin(yaw) cos(yaw) 0; 0 0 1]+rob;
h = pool_channel(rs,m,pool,tx,arr);
Hadc = adc_response(m.fs);                                         % converter roll-off above 57.6 kHz
bytes = randi(rs,[0 255],o.bytes,1); n0 = 10^(p.NL/10); sg = sqrt(n0*m.fs/2); pre = round(.4*m.fs);
amp = sqrt(2)*10^((interp1(p.hyd.tx_f_kHz,p.hyd.tx_dB,54)+20*log10(30))/20);    % peak pressure at 1 m

% --- our level at the array (needed to set the interferer), from a packet on all sub-bands
RandStream.setGlobalStream(RandStream('twister','Seed',seed));
[s,info] = modem_tx(bytes,true(1,m.nsb),m,[],o.speed/m.c); y = conv4(s,h)*amp;
Pt = mean(sum(y.^2,1))/((info.nh+info.nd)*m.Ton*m.fs); E1 = Pt*m.Ton/n0;
if ~isempty(o.snr)
    amp = amp*10^((o.snr-10*log10(E1))/20); Pt = Pt*10^((o.snr-10*log10(E1))/10);
    E1 = 10^(o.snr/10);
end
r.snr = 10*log10(E1); hi = [];
if ~strcmp(o.int,'none')
    ok = false;
    while ~ok, src = [u(.5,pool.Lx-.5) u(.5,pool.Ly-.5) -u(.3,pool.D-.3)]; ok = norm(src-rob)>1; end
    hi = pool_channel(rs,m,pool,src,arr);
end
other = @(n) interference(o,n,hi,m,rs,Pt,p)+extra(o,n,rs);

% --- hop mask: what the receiver reports after listening for 2 s
mk = true(1,m.nsb);
if strcmp(o.mask,'rx'), n = 2*m.fs; [~,mk] = band_noise(adc(other(n)+sg*randn(rs,n,4),Hadc),m); end
% --- the packet
RandStream.setGlobalStream(RandStream('twister','Seed',seed+1));
[s,info] = modem_tx(bytes,mk,m,[],o.speed/m.c); y = [zeros(pre,4); conv4(s,h)*amp*~o.silent];
n = size(y,1);
x = adc(y+other(n)+sg*randn(rs,n,4),Hadc);
if isempty(o.rx), q = modem_rx(x,m); else, q = o.rx(x,m); end
r.found = q.found; r.hdr = q.hdr_ok && isequal(q.hdr.mask,mk) && q.hdr.len==o.bytes;
r.ok = q.ok && isequal(double(q.bytes(:)),bytes); r.false = q.ok && (o.silent || ~r.ok);
r.nbands = nnz(mk); r.hdr_any = q.hdr_ok; r.dur = info.len/m.fs;
end

function z = extra(o,n,rs)
if strcmp(o.kind,'none')
    z = 0;
else
    z = 10^(o.level/20)*pool_noise(o.kind,n,rs,[44e3 64e3],o.rec);
end
end

function z = interference(o,n,hi,m,rs,Pt,p)
if isempty(hi), z = zeros(n,4); return, end
% echoes settled
s = interferer(o.int,n+size(hi,1),m.fs,rs); z = conv4(s,hi); z = z(size(hi,1)+(1:n),:);
if startsWith(o.int,'pinger')
    z = z*sqrt(2)*10^(max(p.ping.SL)/20);
else
    i = s(size(hi,1)+(1:n))~=0; z = z*sqrt(10^(o.isr/10)*Pt/max(mean(mean(z(i,:).^2)),1e-30));
end
end

function y = conv4(s,h)
n = numel(s)+size(h,1)-1; N = 2^nextpow2(n); y = ifft(fft(single(s),N).*fft(single(h),N));
y = double(real(y(1:n,:)));
end

function H = adc_response(fs)
h = adc_filter(2*fs); g = (0:200:fs/2).';
H = griddedInterpolant(g,abs(freqz(h,1,g,2*fs)),'linear');
end

function y = adc(x,H)
n = 2^nextpow2(size(x,1)); f = (0:n-1).'*192e3/n; f = min(f,192e3-f);
y = ifft(fft(single(x),n).*single(H(f))); y = double(real(y(1:size(x,1),:)));
end
