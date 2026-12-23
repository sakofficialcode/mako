function [c, s] = fx_sincos(a)
%FX_SINCOS  Cosine and sine of a*2*pi/4096 (a integer), 18 bits, built from a quarter table like rtl/sincos.sv.
T = fx_const(); a = mod(a, 4096);
s = qs(a, T.qsin); c = qs(mod(a+1024, 4096), T.qsin);
end
function v = qs(a, q)
r = mod(a, 1024); d = floor(a/1024);
v = q(r+1);
i = d==1 | d==3; v(i) = q(1024-r(i)+1);
v(d>=2) = -v(d>=2);
end
