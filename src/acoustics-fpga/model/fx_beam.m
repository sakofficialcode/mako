function [M8, M] = fx_beam(z, strong, R)
%FX_BEAM  Steered beam over 41 x 41 directions, as rtl/pinger_beam.sv (step 6 of pinger_rx.m, function beam).
% z: 20 x 4 samples from fx_snap, R: beam registers from fx_beam_regs. For every direction and hydrophone:
% delay K samples by interpolation, normalise them to unit energy, rotate by the carrier phase, add the hydrophones.
% M: score per direction (Q.32, at most 16); M8 = (M/16)^8 in Q0.24, the sharpened map that is fused.
T = fx_const(); q = T.prof(2 - strong);
[a, b] = ndgrid(-20:20); a = a(:); b = b(:);             % ux and uy steps of 0.05 (rows: ux, like ndgrid in pinger_config)
acc = zeros(numel(a), q.K);
for h = 1:4
    d = a*R.DX(h) + b*R.DY(h);  dj = floor(d/65536);  dr = d - 65536*dj;
    [cs, sn] = fx_sincos(floor(mod(a*R.FX(h) + b*R.FY(h), 2^32)/2^20));
    i0 = 9 + q.a + (0:q.K-1) + dj;                       % 0-based sample index, n x K
    z0 = z(i0+1 + 20*(h-1));  z1 = z(i0+2 + 20*(h-1));  zd = z1 - z0;
    v = z0 + floor((dr.*real(zd) + 2^15)/2^16) + 1j*floor((dr.*imag(zd) + 2^15)/2^16);
    E = sum(real(v).^2 + imag(v).^2, 2);
    nb = floor(log2(max(E,1))) + 1;  nb(E >= 2.^nb) = nb(E >= 2.^nb) + 1;  nb(E < 2.^(nb-1)) = nb(E < 2.^(nb-1)) - 1;   % exact bit length
    e = floor((nb - 31)/2);  Ep = E.*4.^(-e);
    G = T.rsq(min(max(floor(Ep/2^22) - 256, 0), 767) + 1);
    gr = floor((cs.*G + 2^16)/2^17);  gi = floor((sn.*G + 2^16)/2^17);
    sh = 2.^(16+e);
    U = floor((real(v).*gr - imag(v).*gi + sh/2)./sh) + 1j*floor((real(v).*gi + imag(v).*gr + sh/2)./sh);
    U(E == 0, :) = 0;
    acc = acc + U;
end
M = sum(real(acc).^2 + imag(acc).^2, 2);
M(a.^2 + b.^2 > 420) = 0;                                % outside the unit circle (|u|^2 > 1.05)
Mn = min(floor(M/2^12), 2^24-1);
m2 = floor(Mn.^2/2^24); m4 = floor(m2.^2/2^24); M8 = floor(m4.^2/2^24);
M = reshape(M, 41, 41); M8 = reshape(M8, 41, 41);
end
