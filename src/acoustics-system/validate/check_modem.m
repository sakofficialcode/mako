function check_modem()
%CHECK_MODEM  Checks the building blocks of the modem against known answers, then whole packets
% without a pool.
here = fileparts(mfilename('fullpath')); root = fileparts(here);
addpath(root,fullfile(root,'modem'),fullfile(root,'sim'),here); m = modem_config();
s = reshape(double(dec2bin(double('123456789'),8)-'0').',[],1);
hx = @(b) dec2hex(sum(b(:).'.*2.^(numel(b)-1:-1:0)));
fprintf('CRC of "123456789": CRC-8 %s (published F4), CRC-16 %s (published 29B1)\n',hx(crc_bits(s, ...
    8)),hx(crc_bits(s,16)));
rng(1);
for n = [38 54 76 150 300 552], q = interleaver(n); assert(isequal(sort(q),1:n)); end
disp('interleaver: every length is a permutation');
for eb = [2 3 4]
    e = 0; nb = 0;
    while nb < 4e5 && e < 400
        b = randi([0 1],1000,1); c = conv_encode(b); s2 = 10^(-eb/10);
        L = (1-2*c)+sqrt(s2)*randn(size(c)); e = e+sum(viterbi_decode(L)~=b); nb = nb+1000;
    end
    % distance spectrum of the 171/133 code
    d = 10:2:28; B = [36 211 1404 11633 77433 502690 3322763 21292910 134365911 843425871];
    ub = sum(B.*erfc(sqrt(d*10^(eb/10)/2))/2);
    fprintf('Viterbi at Eb/N0 %d dB: bit error rate %.1e, union bound %.1e\n',eb,e/nb,ub);
end

% packets with random length, mask, addresses and speed; one straight path to each hydrophone
ok = 0; N = 40;
for k = 1:N
    b = randi([0 255],randi(32),1); mk = false(1,m.nsb);
    mk(randperm(m.nsb,randi([m.minbands m.nsb]))) = true;
    h = struct('type',1,'from',randi(7),'to',0,'seq',1); v = (rand*2-1)*1.5;
    s = modem_tx(b,mk,m,h,v/m.c); x = [zeros(.4*m.fs,1); s; zeros(.05*m.fs,1)];
    x = x+1e-3*randn(size(x)); r = modem_rx([x circshift(x,1) circshift(x,2) x],m);
    good = r.ok && isequal(double(r.bytes(:)),b) && isequal(r.hdr.mask, ...
        mk) && r.hdr.from==h.from && r.hdr.seq==1;
    ok = ok+good;
    if ~good, fprintf('  packet %d failed: found %d header %d\n',k,r.found,r.hdr_ok); end
end
fprintf('Straight path, no noise: %d of %d packets right (lengths 1-32 bytes, random hop masks, speeds up to 1.5 m/s); 16-byte packet lasts %.2f s\n', ...
    ok,N,modem_len(16,m));
end

function T = modem_len(n,m), [~,i] = modem_tx(zeros(n,1),true(1,m.nsb),m); T = i.len/m.fs; end
