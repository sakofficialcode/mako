function X = fx_modem_tx(bytes, hdr, mask)
%FX_MODEM_TX  One packet, as rtl/modem_tx.sv (modem/modem_tx.m). Same bits, tones, hopping and chirps; every tone
% starts at phase 0 instead of a random phase. The phase advances at 98.304 MHz (48 bits); the envelope changes at 192 kHz.
% X.s: the waveform at 192 kHz (peak 131071), X.band, X.tone: per symbol; X.inc, X.n0: per segment, for fx_pwm.
fx_setup(); T = fx_const(); m = modem_config(); K = 131071;
bits = @(v,n) double(bitget(v,n:-1:1)).';
h = [bits(hdr.type,2); bits(hdr.from,3); bits(hdr.to,3); bits(hdr.seq,1); bits(numel(bytes)-1,5); double(mask(:))];
h = [h; crc_bits(h,8)];                                  % sending step 1
d = reshape(double(dec2bin(bytes(:),8)-'0').',[],1); d = [d; crc_bits(d,16)];
ch = conv_encode(h); cd = conv_encode(d);                % step 2
th = zeros(size(ch)); th(interleaver(numel(ch))) = ch; td = zeros(size(cd)); td(interleaver(numel(cd))) = cd;   % step 3
nh = numel(th)/2; nd = numel(td)/2; sym = [reshape(th,2,[]) reshape(td,2,[])];
X.tone = 2*sym(1,:) + sym(2,:);                          % step 4
X.band = [hop_order(m.head,nh) hop_order(find(mask),nd)];                % step 5
ns = nh + nd; tend = 4800 + 1344*ns; N = tend + 4800;   % step 6: chirp, 5 ms, symbols of 7 ms, chirp, 5 ms
X.s = zeros(N,1); X.thr = zeros(N,1); X.n0 = []; X.inc = []; X.dinc = [];
seg(0, 3840, T.cinc(1), T.dinc, T.crise, T.cthr);
for k = 0:ns-1, seg(4800+1344*k, 1152, T.tinc(X.band(k+1), X.tone(k+1)+1), 0, T.trise, T.tthr); end
seg(tend, 3840, T.cinc(2), -T.dinc, T.crise, T.cthr);
X.nh = nh; X.nd = nd; X.bits_h = h; X.bits_d = d;
    function seg(n0, len, inc, dinc, rise, thr)
        mm = (0:len-1)'; c = int64(512*mm);
        ph = mod(c*int64(inc) + int64(dinc)*idivide(c.*(c-1), int64(2)), int64(2)^48);
        [cs, ~] = fx_sincos(double(idivide(ph, int64(2)^36)));
        r = numel(rise); e = K*ones(len,1); t = zeros(len,1);
        e(1:r) = rise; e(end-r+2:end) = rise(end:-1:2); t(1:r) = thr; t(end-r+2:end) = thr(end:-1:2);
        X.s(n0+1:n0+len) = floor((e.*cs + 2^16)/2^17); X.thr(n0+1:n0+len) = t;
        X.n0(end+1) = n0; X.inc(end+1) = inc; X.dinc(end+1) = dinc;
    end
end
