function [pk, D] = fx_modem_rx(x)
%FX_MODEM_RX  The modem receiver in fixed point, working on samples as they arrive, as rtl/modem_rx.sv (modem_rx.m).
% x: converter codes, samples x 4 at 192 kHz. pk(k): one entry per start chirp found: i0 (48 kSPS sample of the
% chirp start), hdr_ok, hdr (type, from, to, seq, len, mask), ok, bytes. D: intermediate values for the testbenches.
% Steps as in modem_rx.m: 1 down-converter; 2 noise per sub-band from the 33 blocks of 6 ms before the chirp;
% 3 chirp (fx_chirp); 4 header; 6 tone energies; 7 bit confidences (fx_soft); 8 Viterbi and CRC.
% Not done: step 5, the speed correction from the end chirp, which needs the whole packet in memory; without it,
% packets still arrive at 1.5 m/s (tested in MATLAB). After a chirp the search ignores starts until the header
% ends (bad header) or until the end chirp has passed (good header).
fx_setup(); T = fx_const(); m = modem_config();
y = fx_ddc(x, T.inc_m, T.h_m, 4);
nB = floor(size(y,1)/288); EB = zeros(nB, 10, 4, 'int64');   % step 2: every 6 ms block, all 40 tones
for b = 1:nB, EB(b,:,:) = reshape(sum(reshape(int64(fx_tones(y, 288*(b-1), 0:39)), 4, 10, 4), 1, 'native'), 1, 10, 4); end
C = fx_chirp(y);
nh = m.nhdr+8+6; pk = struct('i0',{},'hdr_ok',{},'hdr',{},'ok',{},'bytes',{});
D = struct('C',C,'EB',EB,'y',y,'E',{{}},'L',{{}},'Nb',{{}});
free = 0; tau = T.warm_m; ns = numel(C.s);
while true
    t = find(C.lg(tau+1:end) > C.L(tau+1:end) + T.lg9, 1);               % next crossing of 9 x the running median
    if isempty(t), break, end
    t = tau + t - 1;                                                     % 0-based
    if t < free, tau = free; continue, end
    w = t:min(t+T.win_m-1, ns-1);                                        % strongest within 5 ms
    [~, j] = max(C.s(w+1)); i0 = w(j) - T.fb_delay;
    bl = floor(i0/288) - 1; Nb = idivide(reshape(sum(EB(max(bl-32,0)+1:bl+1,:,:), 1, 'native'), 10, 4), int64(256), 'floor');   % 10 x 4
    W = idivide(65536*repmat(min(Nb,[],2),1,4), max(Nb,1), 'floor'); W(Nb == 0) = 65536;   % weight of each hydrophone, 1 = 65536
    r = struct('i0',i0,'hdr_ok',false,'hdr',[],'ok',false,'bytes',[]);
    [b, E, L] = section(y, i0, 0, hop_order(m.head, nh), W, T.ilq_h);
    D.E{end+1} = E; D.L{end+1} = L; D.Nb{end+1} = Nb;
    free = i0 + 1200 + 336*nh;
    if ~isempty(b) && all(crc_bits(b(1:m.nhdr), 8) == b(m.nhdr+1:end))
        v = @(i) sum(b(i)'.*2.^(numel(i)-1:-1:0));
        h = struct('type',v(1:2),'from',v(3:5),'to',v(6:8),'seq',v(9),'len',v(10:14)+1,'mask',logical(b(15:24)'));
        if nnz(h.mask) >= m.minbands
            r.hdr_ok = true; r.hdr = h; nd = 8*h.len + 22;
            [d, E, L] = section(y, i0, nh, hop_order(find(h.mask), nd), W, T.ilq(h.len));
            D.E{end+1} = E; D.L{end+1} = L;
            if ~isempty(d)
                r.ok = all(crc_bits(d(1:end-16), 16) == d(end-15:end));
                r.bytes = uint8(sum(reshape(d(1:end-16), 8, []).*2.^(7:-1:0)', 1))';
            end
            free = i0 + 1200 + 336*(nh+nd) + 960;
        end
    end
    pk(end+1) = r; %#ok<AGROW>
    tau = max(t + T.win_m, free);
end
end

function [b, E, L] = section(y, i0, first, band, W, q)
% steps 6-8 for the header (first = 0) or the payload (first = number of header symbols)
n = numel(band); E = zeros(n, 4); b = []; L = [];
s = i0 + 1200 + 336*(first + (0:n-1));
if s(end) + 288 > size(y,1) || s(1) < 0, return, end
for k = 1:n
    P = fx_tones(y, s(k), 4*(band(k)-1) + (0:3));        % 4 tones x 4 hydrophones
    E(k,:) = double(idivide(sum(int64(P).*W(band(k),:), 2, 'native'), int64(65536), 'floor'))';
end
L = fx_soft(E, band);
p = mod((0:2*n-1)*q, 2*n) + 1;                           % interleaver(2n), with the same step q
b = viterbi_decode(L(p));
end
