function [U, ix, A0] = fx_peak(A)
%FX_PEAK  Highest point of a 41 x 41 map with parabola refinement, as rtl/pinger_peak.sv (dsp/map_peak.m).
% U = [ux uy] in units of 0.05/32768 (direction cosines); heading = atan2(U(2), U(1)).
[a, b] = ndgrid(-20:20); ok = a.^2 + b.^2 <= 420;
[A0, j] = max(A(:));                                     % first maximum, column-major like MATLAB
[m, n] = ind2sub([41 41], j); ix = [m n]; U = [0 0];
for d = 1:2
    lo = ix; hi = ix; lo(d) = lo(d)-1; hi(d) = hi(d)+1;
    l = val(A, lo, ok); r = val(A, hi, ok);
    if l < 0, l = r; end, if r < 0, r = l; end
    den = 2*(2*A0 - l - r); g = 0;
    if den > 0, g = sign(r-l)*min(floor(abs(r-l)*2^15/den), 2^14); end
    U(d) = (ix(d)-21)*32768 + g;
end
end
function v = val(A, i, ok)
if all(i >= 1 & i <= 41) && ok(i(1), i(2)), v = A(i(1), i(2)); else, v = -1; end
end
