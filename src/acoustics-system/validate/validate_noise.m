function validate_noise(what, rec, sel, N, tag)
%VALIDATE_NOISE  Both receivers in a louder pool: extra noise (sim/pool_noise.m) on top of the usual
% 60 dB.
% validate_noise('pinger')    pinger at 177 dB: +20, +30, +40 dB of noise; no extra noise at 177 and
%                             162 dB
% validate_noise('weak')      the 135-157 dB pings of validate_pinger: +10, +20, +30 dB
% validate_noise('messages')  packets: +20, +30, +40 dB
% rec  folder with our recordings: adds the 'recorded' noise
% sel  pinger frequencies (Hz), or noise levels for messages (dB re 1 uPa^2/Hz)
% N    groups of three pings, or packets
% Results: results/noise_<what>_<tag>.csv
here = fileparts(mfilename('fullpath')); root = fileparts(here);
addpath(root,fullfile(root,'sim'),fullfile(root,'dsp'),fullfile(root,'modem'),here);
p = acoustic_params(); t0 = tic;
if nargin<2, rec = ''; end
if nargin<3 || isempty(sel)
    if strcmp(what,'messages'), sel = [80 90 100]; else, sel = p.ping.f; end
end
if nargin<4, N = 20; end
if nargin<5, tag = 'full'; end
kinds = {'steady','recorded','pops','motors'}; if isempty(rec), kinds(2) = []; end
out = fullfile(root,'results',['noise_' what '_' tag '.csv']); fid = fopen(out,'w');
if strcmp(what,'messages')
    m = modem_config();
    fprintf(fid,'kind,level_db,packets,header_ok,delivered,false_accepted,mean_subbands\n');
    for k = 1:numel(kinds)
        for l = sel
            z = zeros(N,4);
            for j = 1:N
                r = modem_trial(struct('kind',kinds{k},'level',l,'rec',rec),m,p,1000+j);
                z(j,:) = [r.hdr r.ok r.false r.nbands];
            end
            fprintf(fid,'%s,%d,%d,%.0f,%.0f,%d,%.1f\n',kinds{k},l,N,100*mean(z(:,1)), ...
                100*mean(z(:,2)),sum(z(:,3)),mean(z(:,4)));
        end
        fprintf('%s done (%.0f s)\n',kinds{k},toc(t0));
    end
else
    fprintf(fid,'freq_khz,source_db,kind,level_db,median_snr_db,pings,right1,wrong1,missed1,right3,wrong3,missed3,false_triggers\n');
    if strcmp(what,'weak')
        use = {[]}; levels = [70 80 90];
    else
        use = {max(p.ping.SL),min(p.ping.SL)}; levels = [80 90 100];
    end
    for f = sel
        for q = 1:numel(use)
            p.ping.use = use{q}; one_level(fid,f,N,p,kinds(1:end*(q==1)),levels,rec);
            fprintf('%.0f kHz, %s dB done (%.0f s)\n',f/1e3,mat2str(use{q}),toc(t0));
        end
    end
end
fclose(fid); type(out);
end

function one_level(fid,f,N,p,kinds,levels,rec)
% the same pings without and with every kind and level of extra noise
seed = 5000+round(f/1e3); sc = make_scenarios('typical',f,N,seed,p);
x = double(run_ping_sim(sc,p,seed)); c = pinger_config(f);
rs = RandStream('twister','Seed',seed);
% uPa to converter codes; high-pass of the charge amplifier
code = 10^((p.hyd.rx_sens_dB+p.fe.gain_dB)/20)/(p.adc.fs_vrms*sqrt(2))*2^23;
a = exp(-2*pi*p.fe.hp_hz/p.adc.fs);
report(fid,'none',60,x,sc,p,c);
for k = 1:numel(kinds)
    z = filter((1+a)/2*[1 -1],[1 -a],pool_noise(kinds{k},size(x,1),rs,f+[-1 1]*10e3,rec))*code;
    for l = levels, report(fid,kinds{k},l,max(-2^23,min(2^23-1,round(x+z*10^(l/20)))),sc,p,c); end
end
end

function report(fid,kind,l,x,sc,p,c)
[R,ft] = score_pings(pinger_rx(x,c),sc,p,c); q = @(e) 100*[mean(e<=10) mean(e>20) mean(isnan(e))];
snr = median(sc.snr); if ~strcmp(kind,'none'), snr = snr-10*log10(1+10^((l-p.NL)/10)); end
SL = [p.ping.use NaN];
fprintf(fid,'%g,%g,%s,%d,%.1f,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d\n',sc.f/1e3,SL(1),kind,l,snr, ...
    sc.n,q(R(:,2)),q(R(3:3:end,4)),ft);
end
