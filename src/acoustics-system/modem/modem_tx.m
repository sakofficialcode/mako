function [s,info] = modem_tx(bytes, mask, m, hdr, a)
%MODEM_TX  Builds one packet as samples at 192 kHz (peak amplitude 1).
% bytes: payload (1-32 bytes), mask: 1 x 10 logical, sub-bands to use, hdr: struct type, from, to,
% seq, a: time compression from motion (0 = none).
if nargin<4 || isempty(hdr), hdr = struct('type',0,'from',1,'to',2,'seq',0); end
if nargin<5, a = 0; end
bits = @(v,n) double(bitget(v,n:-1:1)).';
h = [bits(hdr.type,2); bits(hdr.from,3); bits(hdr.to,3); bits(hdr.seq,1); bits(numel(bytes)-1,5); ...
    double(mask(:))];
h = [h; crc_bits(h,8)];
d = reshape(double(dec2bin(bytes(:),8)-'0').',[],1); d = [d; crc_bits(d,16)];
ch = conv_encode(h); cd = conv_encode(d); th = zeros(size(ch));
th(interleaver(numel(ch))) = ch; td = zeros(size(cd)); td(interleaver(numel(cd))) = cd;
% two bits -> tone 0..3
nh = numel(th)/2; nd = numel(td)/2; sym = [reshape(th,2,[]) reshape(td,2,[])];
tone = 2*sym(1,:)+sym(2,:);
band = [hop_order(m.head,nh) hop_order(find(mask),nd)]; f = m.f0+(band-1)*m.wsb+m.tone(tone+1);
t1 = m.Tch+m.Tgap; ts = t1+(0:nh+nd-1)*m.T; tend = t1+(nh+nd)*m.T;
N = ceil((tend+m.Tch+m.Tgap)/(1+a)*m.fs); t = (0:N-1).'/m.fs*(1+a);
s = chirp(t,0,m,1)+chirp(t,tend,m,-1); ph = 2*pi*rand(1,numel(f));
for k = 1:numel(f)
    i = find(t>=ts(k) & t<ts(k)+m.Ton);
    s(i) = tukey((t(i)-ts(k))/m.Ton,.5).*cos(2*pi*f(k)*(t(i)-ts(k))+ph(k));
end
info = struct('nh',nh,'nd',nd,'tend',tend,'len',N,'bits',d(1:end-16),'band',band);
end

% up = 1: 44 to 64 kHz (start), -1: 64 to 44 kHz (end), so the receiver cannot mix them up
function y = chirp(t,t0,m,up)
u = t-t0; i = u>=0 & u<m.Tch; y = zeros(size(t)); f1 = m.f0+(up<0)*m.nsb*m.wsb;
r = up*(m.nsb*m.wsb)/(2*m.Tch);
y(i) = tukey(u(i)/m.Tch,.2).*cos(2*pi*(f1*u(i)+r*u(i).^2));
end

function w = tukey(x,r)
w = ones(size(x)); i = x<r/2; w(i) = .5-.5*cos(2*pi*x(i)/r); i = x>1-r/2;
w(i) = .5-.5*cos(2*pi*(1-x(i))/r);
end
