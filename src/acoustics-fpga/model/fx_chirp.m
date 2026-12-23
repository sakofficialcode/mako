function C = fx_chirp(y)
%FX_CHIRP  Start-chirp search while samples arrive, as rtl/modem_chirp.sv (receiving step 3, modem/find_chirp.m).
% Same steps as find_chirp.m: split into ten 2 kHz sub-bands, level each to constant power over 10 ms (centred,
% so the hardware delays the signal by 5 ms), add, matched filter, sum of the four hydrophones.
% Differences, because the hardware cannot wait for the whole recording: the sub-bands use 97-tap filters
% instead of FFT masks (48 samples of delay), and the threshold is 9 x a running median instead of 9 x the median
% of the whole recording. C.s: matched filter output per start sample tau; C.lg, C.L: its log2 and the running median.
T = fx_const(); N = size(y,1);
q = zeros(N, 10, 4);
for k = 1:10
    Q = filter(T.fb(:,k), 1, y);                         % exact
    q(:,k,:) = reshape(sat(floor((real(Q)+2^19)/2^20), 19) + 1j*sat(floor((imag(Q)+2^19)/2^20), 19), N, 1, 4);
end
pk = sum(real(q).^2 + imag(q).^2, 3);                    % N x 10
cs = [zeros(1,10); cumsum(pk)];
lo = max((0:N-1)' - T.lev_half, 0); hi = min((0:N-1)' + T.lev_half - 1, N-1);
S = cs(hi+2,:) - cs(lo+1,:);                             % sum over t-240 .. t+239
nb = floor(log2(max(S,1))) + 1; nb(S >= 2.^nb) = nb(S >= 2.^nb) + 1; nb(S < 2.^(nb-1)) = nb(S < 2.^(nb-1)) - 1;
e = floor((nb - 31)/2); Sp = S.*4.^(-e);
G = T.rsq(min(max(floor(Sp/2^22) - 256, 0), 767) + 1); G = reshape(G, N, 10); G(S == 0) = 0;
sh = 2.^(18+e);
a = zeros(N, 4);
for h = 1:4
    t = q(:,:,h).*G;                                     % exact: below 2^37
    a(:,h) = sum(floor((real(t) + sh/2)./sh) + 1j*floor((imag(t) + sh/2)./sh), 2);
end
z = filter(conj(flipud(T.chirp)), 1, a);                % z(tau) = sum_n a(tau+n) conj(c(n)), at row tau+960
z = z(960:end, :);
z = floor((real(z)+2^21)/2^22) + 1j*floor((imag(z)+2^21)/2^22);
C.s = sum(real(z).^2 + imag(z).^2, 2);                   % tau = 0 .. N-960
C.lg = lg2(C.s);
L = zeros(size(C.s)); l = 0;
for t = 1:numel(C.s)
    L(t) = l;                                            % the median before this sample is used for it
    d = 1 + 15*(t-1 < T.warm_m);
    if C.lg(t) > l, l = l + d; elseif C.lg(t) < l, l = l - d; end
end
C.L = L; C.a = a; C.q = q; C.S = S;
end
function v = lg2(s)                                      % log2 in Q.8: exponent and 8 bits of mantissa
v = zeros(size(s)); i = s >= 1;
e = floor(log2(s(i))); e(s(i) >= 2.^(e+1)) = e(s(i) >= 2.^(e+1)) + 1; e(s(i) < 2.^e) = e(s(i) < 2.^e) - 1;
v(i) = 256*e + floor((s(i) - 2.^e)./2.^(e-8));
end
function v = sat(v, b), v = min(max(v, -2^b), 2^b-1); end
