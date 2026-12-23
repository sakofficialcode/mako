function s = fx_snap(y, h, N)
%FX_SNAP  Snapshot, start picker and equaliser, as rtl/pinger_snap.sv (steps 3-5 of pinger_rx.m).
% y: 96 kSPS, h: trigger hop (0-based), N: noise level from fx_detect (Na, 4 fractional bits, per hop of 24 samples).
% s.z: 20 samples x 4 hydrophones around the start, equalised for strong pings; s.strong; s.start: sample of the start.
T = fx_const();
e = (h+5)*24;                                           % 4 hops after the trigger hop
w = y(e-383:e, :);                                       % 384 samples, MATLAB rows 1..384
p = int64(sum(real(w).^2 + imag(w).^2, 2));
m = max(p(96:351));
s.strong = 384*m > T.level*int64(N);
q = T.prof(2 - s.strong);
T2 = idivide(m*q.drop, int64(2^24), 'floor');
above = 384*p > q.k*int64(N) & p > T2;
i = find(above(96:350) & above(97:351), 1);
if isempty(i), j = 288; else, j = 95 + i; end
z = w(j-9:j+10, :);
if q.eq, z(2:end,:) = z(2:end,:) - (floor(27*real(z(1:end-1,:))/32) + 1j*floor(27*imag(z(1:end-1,:))/32)); end
s.z = z; s.start = e - 384 + (j-1); s.j = j; s.m = m;
end
