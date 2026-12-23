function out = fx_pinger(x, f, group)
%FX_PINGER  The whole pinger receiver in fixed point, as the hardware runs it (dsp/pinger_rx.m and the fusion of
% validate/score_pings.m). x: converter codes, samples x 4 at 192 kHz. group: pings fused before the map is cleared
% (the firmware does this when the robot stops; 3 in the tests).
% out(k): hop, start, strong, Us (this ping), Uf (fused), M8 (map), and the snapshot.
if nargin < 3, group = 3; end
T = fx_const(); R = fx_beam_regs(f);
y = fx_ddc(x, R.inc, T.h_p, 2);
trig = fx_detect(y);
W = zeros(41); out = struct('hop',{},'start',{},'strong',{},'Us',{},'Uf',{},'M8',{},'snap',{});
for k = 1:size(trig,1)
    if trig(k,1)*24 + 120 > size(y,1), continue, end
    s = fx_snap(y, trig(k,1), trig(k,2));
    M8 = fx_beam(s.z, s.strong, R);
    if mod(k-1, group) == 0, W(:) = 0; end
    W = W + M8;
    out(end+1) = struct('hop',trig(k,1),'start',s.start,'strong',s.strong,'Us',fx_peak(M8),'Uf',fx_peak(W),'M8',M8,'snap',s); %#ok<AGROW>
end
end
