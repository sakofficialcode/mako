function [R,false_trig] = score_pings(T, sc, p, c)
%SCORE_PINGS  Compares the receiver's answers with the known directions.
% R, one row per ping (NaN: no answer):
%   1  detected: 0 no, 1 yes, -1 triggered before the sound arrived
%   2  heading error, degrees (180 when triggered too early)
%   3  error of the angle below the horizontal, degrees
%   4  heading error after fusing this ping with the earlier ones of its group of three
% false_trig: triggers before the sound of a ping arrived or more than 20 ms after it
ns = round(p.ping.slot*p.adc.fs); t0 = (p.ping.on+sc.base)*p.adc.fs; R = nan(sc.n,4);
s = [T.sample]; W = zeros(41);
for i = 1:sc.n
    if mod(i-1,3)==0, W(:) = 0; end                     % the robot has stopped: start a new fused map
    j = find(s>(i-1)*ns & s<=i*ns,1); R(i,1) = 0;
    if ~isempty(j)
        R(i,1) = 1-2*(s(j) < (i-1)*ns+t0-20); W = W+T(j).map.^8;
        er = @(a) abs(mod(a-sc.az(i)+180,360)-180);
        R(i,2) = er(T(j).az); if R(i,1)==-1, R(i,2) = 180; end
        R(i,3) = T(j).el-sc.el(i); [a,~] = map_peak(W,c); R(i,4) = er(a);
    elseif any(W(:)), [a,~] = map_peak(W,c); R(i,4) = abs(mod(a-sc.az(i)+180,360)-180);
    end
end
s = mod(s,ns); false_trig = sum(s<t0-20 | s>t0+20e-3*p.adc.fs);
end
