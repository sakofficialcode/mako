function R = fx_beam_regs(f, rx)
%FX_BEAM_REGS  Register values for a pinger at f Hz: down-converter increment and, per hydrophone, the delay (DX, DY:
% samples at 96 kSPS x 2^16) and carrier phase (FX, FY: turns x 2^32) per 0.05 step of ux and uy. The firmware writes these.
fx_setup(); p = acoustic_params(); if nargin < 2, rx = p.rx; end
P = rx - mean(rx, 1);
R.inc = round(f/p.adc.fs*2^32);
R.DX = round(-0.05*P(:,1)*96e3/p.c*2^16);  R.DY = round(-0.05*P(:,2)*96e3/p.c*2^16);
R.FX = mod(round(-0.05*P(:,1)*f/p.c*2^32), 2^32);  R.FY = mod(round(-0.05*P(:,2)*f/p.c*2^32), 2^32);
end
