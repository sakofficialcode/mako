function h = pool_channel(rs, m, pool, src, rx)
%POOL_CHANNEL  Impulse responses at 192 kHz from a source in the pool to the four hydrophones
% (columns).
% pool: struct Lx, Ly, D (m), T60 (60 dB echo decay, s). src: 1 x 3 position, rx: 4 x 3 hydrophone
% positions (metres, pool coordinates).
% Early echoes: mirror images. Late echoes: random sound arriving from all directions,
% whose level follows from the room volume and the decay time (Sabine), as in ordinary room acoustics.
c = m.c; fs = m.fs; u = @(a,b) a+(b-a)*rand(rs); cs = -u(.85,1); cf = u(.2,.8)*sign(randn(rs));
cw = [u(.4,.85) u(.4,.85) u(.4,.85) u(.4,.85)].*sign(randn(rs,1,4));
[I,R] = mirror_images(src,pool,cs,cf,cw);
c0 = mean(rx,1); d0 = norm(src-c0); L = vecnorm(I-c0,2,2); keep = (L-d0)/c < 5e-3;
I = I(keep,:); R = R(keep);
n = round(1.2*max(pool.T60,.02)*fs); h = zeros(n,size(rx,1)); t0 = 64;     % direct sound at sample t0
for j = 1:size(rx,1)
    d = vecnorm(I-rx(j,:),2,2); tau = (d-d0)/c*fs+t0; a = R./d;
    for k = 1:numel(tau)                                 % exact fractional delay: short windowed sinc
        i = floor(tau(k))+(-15:16); i = i(i>0 & i<=n); x = i-tau(k);
        h(i,j) = h(i,j)+a(k)*(sinc(x).*(.5+.5*cos(pi*x/16))).';
    end
end

% absorption area, decay rate of the energy
A = 55.3*pool.Lx*pool.Ly*pool.D/(c*pool.T60); g = 13.8155/pool.T60;
% late echo energy per sample, relative to the direct sound at 1 m
t = (0:n-1).'/fs; e = 16*pi/A*g*exp(-g*t)/fs; e(t<5e-3+t0/fs) = 0;
% 16 mm apart: the late sound is unrelated between hydrophones (coherence -0.14 at 54 kHz)
h = h+sqrt(e).*randn(rs,n,size(rx,1));
end
