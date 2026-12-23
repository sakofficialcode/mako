function [lvl, g] = fx_pwm(inc, dinc, thr, dt)
%FX_PWM  H-bridge drive of one segment (tone or chirp), as rtl/hbridge.sv. Clock by clock at 98.304 MHz:
% +1 while cos(phase) > thr, -1 while cos(phase) < -thr, else 0 (thr from the envelope, per 192 kHz sample).
% The fundamental of this three-level wave is 4/pi times the envelope. g: gates [A high, A low, B high, B low],
% with dt clocks with both switches of a leg off whenever that leg changes.
c = int64(0:512*numel(thr)-1)';
ph = mod(c*int64(inc) + int64(dinc)*idivide(c.*(c-1), int64(2)), int64(2)^48);
cs = fx_sincos(double(idivide(ph, int64(2)^36)));
t = thr(floor(double(c)/512)+1);
lvl = (cs > t) - (cs < -t);
g = false(numel(c), 4); want = [lvl > 0, lvl < 0];       % leg A high for +1, leg B high for -1, else low
for L = 1:2
    s = 0; cnt = 0;                                      % s: 0 low side on, 1 high side on; cnt: dead time left
    for i = 1:numel(c)
        if want(i,L) ~= s && cnt == 0, cnt = dt; s = want(i,L); end
        if cnt > 0, cnt = cnt - 1; else, g(i, 2*L-1) = s; g(i, 2*L) = ~s; end
    end
end
end
