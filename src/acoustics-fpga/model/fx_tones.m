function P = fx_tones(y, s0, tones)
%FX_TONES  Tone energies of one 6 ms window, as rtl/modem_tones.sv (modem_rx.m tones(), band_noise.m).
% y: 48 kSPS from fx_ddc, s0: first sample (0-based), tones: tone numbers 0..39 (sub-band k = floor(m/4)+1).
% P: numel(tones) x 4 hydrophones, |X|^2 with X in units of 2^23 of the raw sum.
T = fx_const(); n = (0:287)';
w = y(s0+1:s0+288, :);
yw = floor((real(w).*T.twin + 2^16)/2^17) + 1j*floor((imag(w).*T.twin + 2^16)/2^17);   % window first
P = zeros(numel(tones), 4);
for i = 1:numel(tones)
    X = T.w192(mod(n*(2*tones(i)-39), 192)+1).' * yw;    % 1 x 4, exact
    X = floor((real(X)+2^22)/2^23) + 1j*floor((imag(X)+2^22)/2^23);
    P(i,:) = real(X).^2 + imag(X).^2;
end
end
