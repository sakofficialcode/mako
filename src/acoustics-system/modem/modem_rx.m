function r = modem_rx(x, m)
%MODEM_RX  Decodes the strongest packet in x (samples x 4 at 192 kHz). The first 200 ms must be free
% of the packet: they give the noise level.
% r.found, r.hdr_ok, r.hdr (type, from, to, seq, len, mask), r.ok (payload CRC), r.bytes, r.noise
% (noise per sub-band and hydrophone), r.quiet (hop mask to report)
r = struct('found',false,'hdr_ok',false,'hdr',[],'ok',false,'bytes',[],'noise',[],'quiet',[], ...
    'peak',0,'a',0);
% noise from the 200 ms before the packet
fb = m.fs/m.dec; [Nb,r.quiet] = band_noise(x(1:round(.2*m.fs),:),m); r.noise = Nb;
n = (0:size(x,1)-1).'; y = filter(m.h,1,x.*exp(-2j*pi*m.fc/m.fs*n)); y = y(1:m.dec:end,:);
N = size(y,1);

% --- start chirp
s = find_chirp(y,m,true); s(1:round(.2*fb)) = 0; md = median(s(round(.2*fb)+1:end));
[pk,i0] = max(s); r.peak = pk/md; if pk < m.detect*md, return, end, r.found = true;

% --- header, on the fixed sub-bands
nh = m.nhdr+8+6; X = tones(y,i0,hop_order(m.head,nh),0,m,fb,0);
L = soft(X,hop_order(m.head,nh),Nb); b = viterbi_decode(L(interleaver(2*nh)));
if any(crc_bits(b(1:m.nhdr),8)~=b(m.nhdr+1:end)), return, end
v = @(i) sum(b(i).'.*2.^(numel(i)-1:-1:0));
h = struct('type',v(1:2),'from',v(3:5),'to',v(6:8),'seq',v(9),'len',v(10:14)+1, ...
    'mask',logical(b(15:24).'));
% an all-zero header would pass its CRC: it names no sub-bands
if nnz(h.mask)<m.minbands, return, end
r.hdr_ok = true; r.hdr = h;

% --- time compression from the postamble (relative motion, clock difference)
nd = (8*h.len+16+6); tend = (m.Tch+m.Tgap+(nh+nd)*m.T)*fb;
w = round(i0+tend)+(-round(4e-3*fb):round(4e-3*fb)); w = w(w>0 & w<=N);
if ~isempty(w)
    i = max(1,w(1)-1000):min(N,w(end)+round(m.Tch*fb)+1000); z = find_chirp(y(i,:),m,false);
    [pp,j] = max(z(w-i(1)+1));
    if pp > .1*pk, r.a = tend/(w(j)-i0)-1; end
end

% --- payload
X = tones(y,i0,hop_order(find(h.mask),nd),nh,m,fb,r.a);
L = soft(X,hop_order(find(h.mask),nd),Nb); d = viterbi_decode(L(interleaver(2*nd)));
r.ok = all(crc_bits(d(1:end-16),16)==d(end-15:end));
r.bytes = uint8(bin2dec(char(reshape(d(1:end-16),8,[]).'+'0')));
end

function X = tones(y,i0,band,first,m,fb,a)
% complex amplitude of the four tones of every symbol at every hydrophone: symbols x 4 tones x 4
% hydrophones
nw = round(m.Ton*fb); tw = (0:nw-1).'/fb; X = zeros(numel(band),4,4); wn = tone_window(nw);
for k = 1:numel(band)
    i = round(i0+(m.Tch+m.Tgap+(first+k-1)*m.T)/(1+a)*fb)+(0:nw-1); if i(end)>size(y,1), break, end
    f = (m.f0+(band(k)-1)*m.wsb+m.tone)*(1+a)-m.fc; X(k,:,:) = (wn.*exp(-2j*pi*f.*tw)).'*y(i,:);
end
end

function L = soft(X,band,Nb)
% energy of each tone, hydrophones weighted by their noise, then scaled by the noise of that symbol:
% the larger of its own three weakest tones and the median of the five nearest symbols in the same
% sub-band
E = zeros(size(X,1),4);
for k = 1:size(X,1), E(k,:) = sum(squeeze(abs(X(k,:,:)).^2)./Nb(band(k),:),2).'; end
e = sort(E,2); nz = mean(e(:,1:3),2); md = nz;
for b = unique(band)
    i = find(band==b);
    for k = 1:numel(i)
        q = abs((1:numel(i))-k); [~,o] = sort(q); md(i(k)) = median(nz(i(o(1:min(5,end)))));
    end
end
A = sqrt(E./max(max(nz,md),eps));
L = [max(A(:,1:2),[],2)-max(A(:,3:4),[],2) max(A(:,[1 3]),[],2)-max(A(:,[2 4]),[],2)].';
L = L(:);
end
