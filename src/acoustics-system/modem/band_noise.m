function [Nb,quiet,y] = band_noise(x, m)
%BAND_NOISE  Noise in each 2 kHz sub-band at each hydrophone (energy of a 6 ms tone window), and the
% hop mask that avoids the noisy ones.
% A sub-band is noisy when its 90th percentile over time is more than 6 dB above the quietest three;
% at least four sub-bands are kept.
n = (0:size(x,1)-1).'; y = filter(m.h,1,x.*exp(-2j*pi*m.fc/m.fs*n)); y = y(1:m.dec:end,:);
fb = m.fs/m.dec;
nw = round(m.Ton*fb); tw = (0:nw-1).'/fb; np = floor(size(y,1)/nw);
W = reshape(y(1:np*nw,:),nw,np,4); Nb = zeros(m.nsb,4); Nq = zeros(m.nsb,1);
for k = 1:m.nsb
    f = m.f0+(k-1)*m.wsb+m.tone-m.fc;
    e = reshape(mean(abs(pagemtimes(tone_window(nw).*exp(-2j*pi*f.*tw),'transpose',W,'none')).^2, ...
        1),np,4);
    Nb(k,:) = mean(e,1); Nq(k) = prctile(mean(e,2),90);
end
s = sort(Nq); quiet = Nq < m.maxnoise*mean(s(1:3));
if nnz(quiet)<m.minbands, [~,o] = sort(Nq); quiet(:) = false; quiet(o(1:m.minbands)) = true; end
quiet = quiet.';
end
