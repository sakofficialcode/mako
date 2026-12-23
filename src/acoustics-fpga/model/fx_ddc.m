function y = fx_ddc(x, inc, h, dec)
%FX_DDC  Down-converter, as rtl/ddc.sv: mix to 0 Hz, FIR, keep every dec-th sample (pinger: step 1 of pinger_rx.m;
% modem: receiving step 1 of modem_rx.m). x: converter codes, samples x 4. Output: complex integers, 20 bits each,
% one unit = 16 converter codes.
n = (0:size(x,1)-1)';
ph = mod(n*inc, 2^32);                                   % phase accumulator, 32 bits
[c, s] = fx_sincos(floor(ph/2^20));
x = double(x);
xi = floor((x.*c + 2^16)/2^17);  xq = floor((-x.*s + 2^16)/2^17);       % x * exp(-j phase), 24 bits
ai = filter(h, 1, xi);  aq = filter(h, 1, xq);                         % exact: every sum stays below 2^53
k = 1:dec:size(x,1);
y = sat(floor((ai(k,:)+2^21)/2^22), 19) + 1j*sat(floor((aq(k,:)+2^21)/2^22), 19);
end
function v = sat(v, b), v = min(max(v, -2^b), 2^b-1); end
