function check_other_pinger()
%CHECK_OTHER_PINGER  A second pinger as loud as ours (177 dB at 1 m, level at the array within 10 dB
% of ours), 5 kHz away, pinging at random times. About 2 minutes.
here = fileparts(mfilename('fullpath')); root = fileparts(here);
addpath(root,fullfile(root,'sim'),fullfile(root,'dsp'),here);
p = acoustic_params(); p.ping.use = max(p.ping.SL); right = []; apart = [];
for f = p.ping.f
    seed = 8000+f/1e3; sc = make_scenarios('pinger2',f,20,seed,p); c = pinger_config(f);
    [R,ft] = score_pings(pinger_rx(run_ping_sim(sc,p,seed),c),sc,p,c);
    fprintf('%.0f kHz: right after three pings %.0f%%, false triggers %d\n',f/1e3, ...
        100*mean(R(3:3:end,4)<=10),ft);
    right = [right; R(:,2)<=10]; apart = [apart; abs(sc.t2/p.fsim-p.ping.on)>=8e-3]; %#ok<AGROW>
end
fprintf('single pings, right: %.0f%% of %d when the two pings are apart, %.0f%% of %d when they overlap (within 8 ms)\n', ...
    100*mean(right(apart==1)),nnz(apart),100*mean(right(apart==0)),nnz(~apart));
end
