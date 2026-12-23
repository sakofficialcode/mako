function Lq = fx_soft(E, band)
%FX_SOFT  Bit confidences, as rtl/modem_soft.sv (receiving step 7, function soft in modem_rx.m).
% E: symbols x 4 tone energies (hydrophones already weighted by their noise), band: sub-band of each symbol.
% Noise of a symbol: the larger of its three weakest tones and the median of the 5 nearest symbols in the same
% sub-band. Here the three weakest are summed, not averaged: a common factor of 3 that cancels.
% Lq: two values per symbol, in the order sent, integers -127..127 (positive means bit 0).
T = fx_const(); E = int64(E); N = size(E,1);
nz = sum(E, 2, 'native') - max(E, [], 2);
md = nz;
for b = unique(band(:))'
    i = find(band(:) == b); n = numel(i);
    for j = 1:n
        if n <= 5, w = 1:n; else, s = min(max(j-2, 1), n-4); w = s:s+4; end
        v = sort(nz(i(w)));
        if mod(numel(v),2), md(i(j)) = v((numel(v)+1)/2); else, md(i(j)) = idivide(v(numel(v)/2) + v(numel(v)/2+1), int64(2), 'floor'); end
    end
end
den = max(max(nz, md), 1);
R = idivide(E*65536, repmat(den,1,4), 'floor');       % den is the same for the 4 tones of a symbol
A = @(i, j) isq(max(R(:,i), R(:,j)));
L = [A(1,2) - A(3,4), A(1,3) - A(2,4)]';                 % first bit: tones 0,1 vs 2,3; second: 0,2 vs 1,3
Lq = min(max(floor(double(L(:))/2^T.Lshift), -127), 127);
end
function r = isq(x)                                      % floor(sqrt(x)), exact
r = int64(floor(sqrt(double(x))));
r(r.*r > x) = r(r.*r > x) - 1; r((r+1).*(r+1) <= x) = r((r+1).*(r+1) <= x) + 1;
end
