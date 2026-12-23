function [trig, D] = fx_detect(y)
%FX_DETECT  Ping detector, as rtl/pinger_detect.sv (step 2 of pinger_rx.m). y: 96 kSPS from fx_ddc.
% Every 24 samples (one hop, 0.25 ms): 1 ms spectra at 7 frequencies per hydrophone, noise floors, vote.
% trig: one row per trigger, [hop (0-based), noise level 12 hops earlier (Na, 4 fractional bits)].
% D: per hop, for checking the hardware: P, O (4 columns each), Na, hit.
T = fx_const(); d = T.det; H = floor(size(y,1)/24);
Y = reshape(y(1:24*H,:), 24, H, 4);
A = zeros(H, 7, 4);
for q = 0:3                                             % twiddles repeat every 4 hops (96 samples)
    E = T.w96(mod(T.bins'*(24*q+(0:23)), 96)+1);         % 7 x 24
    h = q+1:4:H;
    for k = 1:4, A(h,:,k) = (E*Y(:,h,k)).'; end
end
A = rnd(A, 17);                                         % 26 bits
S = A; S(2:end,:,:) = S(2:end,:,:)+A(1:end-1,:,:); S(3:end,:,:) = S(3:end,:,:)+A(1:end-2,:,:); S(4:end,:,:) = S(4:end,:,:)+A(1:end-3,:,:);
S = floor(real(S)/16) + 1j*floor(imag(S)/16);           % 24 bits
P = int64(squeeze(sum(abs2(S(:,1:3,:)),2)));  O = int64(squeeze(sum(abs2(S(:,4:7,:)),2)));
pw = int64(squeeze(sum(sum(abs2(Y),1),3))');
Nf = P(1,:)*512; Mf = O(1,:)*512; Na = pw(1)*16; run = 0; since = int64(2^30); hist = zeros(1,16,'int64'); trig = zeros(0,2);
D = struct('P',P,'O',O,'Na',zeros(H,1,'int64'),'hit',false(H,1));
for h = 0:H-1
    p = P(h+1,:); o = O(h+1,:);
    if h <= 3, Nf = p*512; Mf = o*512; end
    over = 2*p > Nf;
    ton = false(1,4); for k = 1:4, ton(k) = tonal(p(k), Mf(k), o(k), Nf(k)); end
    hit = h >= d.warm && sum(over & ton) >= d.votes;
    if h < d.warm, Nf = Nf + fdiv(p*512-Nf, 32); Mf = Mf + fdiv(o*512-Mf, 32);
    else, Nf = Nf + fdiv(min(p*512, 4*Nf)-Nf, 512); Mf = Mf + fdiv(min(o*512, 4*Mf)-Mf, 512); end
    hist = [hist(2:16) Na];
    if h <= 42, Na = Na + mulk(pw(h+1)*16-Na, d.na_fast); else, Na = Na + mulk(min(pw(h+1)*16, 4*Na)-Na, d.na_slow); end
    if hit, run = min(run+1, 3); else, run = 0; end
    since = min(since+1, int64(2^30));
    if run == 2 && since > d.hold, trig(end+1,:) = [h double(hist(4))]; since = int64(0); %#ok<AGROW>
    elseif run > 2, since = int64(0); end
    D.Na(h+1) = Na; D.hit(h+1) = hit;
end
end

function t = tonal(p, mf, o, nf)
% P*Mf > 32*O*Nf, compared on 18-bit mantissas
[mp, ep] = mant(p); [mm, em] = mant(mf); [mo, eo] = mant(o); [mn, en] = mant(nf);
L = mp*mm; R = mo*mn; s = eo + en + 5 - ep - em;
if s >= 0, t = fdiv(L, 2^s) > R; else, t = L > fdiv(R, 2^-s); end
end
function [m, e] = mant(x)
e = max(int64(0), nbits(x)-18); m = fdiv(x, 2^double(e));
end
function n = nbits(x), n = int64(sum(x >= int64(2).^int64(0:62))); end
function q = fdiv(a, b), q = idivide(int64(a), int64(b), 'floor'); end
function r = mulk(d, k)                                 % floor(d*k/2^16) without overflow
hi = fdiv(d, 2^16); r = hi*k + fdiv((d-hi*2^16)*k, 2^16);
end
function v = rnd(z, b), v = floor((real(z)+2^(b-1))/2^b) + 1j*floor((imag(z)+2^(b-1))/2^b); end
function v = abs2(z), v = real(z).^2 + imag(z).^2; end
