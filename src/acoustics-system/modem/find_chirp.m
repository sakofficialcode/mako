function s = find_chirp(y, m, up)
%FIND_CHIRP  Matched filter for the start chirp (up = true) or end chirp (up = false) on the 48 kSPS
% signal y (samples x 4 hydrophones).
% Every 2 kHz sub-band is first levelled to constant power (10 ms average), so a loud transmitter can
% spoil only its own sub-bands.
% s: summed power of the four hydrophones at each possible chirp start.
fb = m.fs/m.dec; N = size(y,1); nt = round(m.Tch*fb); t = (0:nt-1).'/fb;
c = exp(2j*pi*((m.f0-m.fc)*t+m.nsb*m.wsb/(2*m.Tch)*t.^2));
if ~up, c = conj(c); end
nf = 2^nextpow2(N+nt); F = (0:nf-1).'/nf*fb; F(F>=fb/2) = F(F>=fb/2)-fb;
Y = fft(single(y),nf); a = zeros(nf,4,'single');
for k = 1:m.nsb
    lo = m.f0-m.fc+(k-1)*m.wsb; q = ifft(Y.*(F>=lo & F<lo+m.wsb));
    a = a+q./sqrt(movmean(mean(abs(q).^2,2),round(.01*fb))+1e-30);
end
z = ifft(fft(a).*conj(fft(c,nf))); s = double(sum(abs(z(1:N,:)).^2,2));
end
