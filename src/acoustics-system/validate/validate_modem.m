function validate_modem(which, N, tag)
%VALIDATE_MODEM  Packets of 16 bytes through random pools (modem_trial.m).
% validate_modem()                      all groups (about 45 minutes)
% validate_modem({'quiet'},20,'quick')  a short run
% Results are added to results/modem_<tag>.csv
here = fileparts(mfilename('fullpath')); root = fileparts(here);
addpath(root,fullfile(root,'modem'),fullfile(root,'sim'),here); m = modem_config();
p = acoustic_params();
G = {
    'quiet',    'Pool noise and echoes only',                       struct()
    'echo',     'Very long echoes (200 ms)',                        struct('t60',.2)
    'm16_0',    'M16 nonstop, as strong as us',                     struct('int','m16','isr',0)
    'm16_10',   'M16 nonstop, 10 dB stronger',                      struct('int','m16','isr',10)
    'm16_20',   'M16 nonstop, 20 dB stronger',                      struct('int','m16','isr',20)
    'm16_30',   'M16 nonstop, 30 dB stronger',                      struct('int','m16','isr',30)
    'burst_20', 'M16 packets half the time, 20 dB stronger',        struct('int','m16burst','isr',20)
    'hop_0',    'Hopping modem 50-65 kHz, as strong as us',         struct('int','hopper','isr',0)
    'hop_10',   'Hopping modem 50-65 kHz, 10 dB stronger',          struct('int','hopper','isr',10)
    'hop_20',   'Hopping modem 50-65 kHz, 20 dB stronger',          struct('int','hopper','isr',20)
    'both_10',  'Both, 10 dB stronger',                             struct('int','both','isr',10)
    'pinger',   'RoboSub pinger (177 dB) during the packet',        struct('int','pinger')
    'motion',   'Closing speed up to 1 m/s either way',             struct('speed','random')
    'snr_3',    'Very faint: 3 dB',                                 struct('snr',3)
    'snr_6',    'Very faint: 6 dB',                                 struct('snr',6)
    'snr_9',    'Very faint: 9 dB',                                 struct('snr',9)
    'snr_12',   'Faint: 12 dB',                                     struct('snr',12)
    'snr_15',   'Faint: 15 dB',                                     struct('snr',15)
    'no_none',  'Nobody of ours sends: pool noise',                 struct('silent',true)
    'no_burst', 'Nobody of ours sends: M16 packets',                struct('silent',true,'int','m16burst','isr',20)
    'no_hop',   'Nobody of ours sends: hopping modem',              struct('silent',true,'int','hopper','isr',20)
    'no_ping',  'Nobody of ours sends: pinger',                     struct('silent',true,'int','pinger')
    'pingers',  'Four pingers in turn, 8 pings per second, 177 dB', struct('int','pingers')
    };
if nargin<1 || isempty(which), which = G(:,1).'; end
if nargin<2, N = 60; end
if nargin<3, tag = 'full'; end
out = fullfile(root,'results',['modem_' tag '.csv']);
if ~exist(out,'file')
    fid = fopen(out,'w');
    fprintf(fid,'group,label,packets,found,header_ok,delivered_first,delivered_second,false_accepted,mean_snr_db,mean_subbands,duration_s\n');
    fclose(fid);
end
for g = 1:size(G,1)
    if ~any(strcmp(which,G{g,1})), continue, end
    o = G{g,3}; z = zeros(N,7); t0 = tic;
    for k = 1:N
        q = o; if isfield(q,'speed') && ischar(q.speed), q.speed = 2*mod(k*.618,1)-1; end
        r = modem_trial(q,m,p,1000*g+k);
        if isfield(q,'silent'), r.hdr = r.hdr_any; end
        z(k,1:6) = [r.found r.hdr r.ok r.false r.snr r.nbands]; d = r.dur;
        % first message, before the receiver has reported a mask: all sub-bands, then a retry
        if ismember(G{g,1},{'m16_0','m16_10','m16_20'})
            q.mask = 'all'; a = modem_trial(q,m,p,1000*g+k); z(k,7) = a.ok; first(k) = a.ok;
            hdr1(k) = a.hdr;
        end
    end
    s2 = 100*mean(z(:,3)); lab = G{g,2};
    if ismember(G{g,1},{'m16_0','m16_10','m16_20'})
        s2 = 100*mean(first(1:N) | (hdr1(1:N) & z(:,3).'));
        lab = [lab ' [first message without mask: ' sprintf('%.0f%%', ...
            100*mean(first(1:N))) ', header ' sprintf('%.0f%%',100*mean(hdr1(1:N))) ']'];
    end
    fid = fopen(out,'a');
    fprintf(fid,'%s,"%s",%d,%.0f,%.0f,%.0f,%.0f,%d,%.1f,%.1f,%.2f\n',G{g,1},lab,N, ...
        100*mean(z(:,1)),100*mean(z(:,2)),100*mean(z(:,3)),s2,sum(z(:,4)),mean(z(:,5)), ...
        mean(z(:,6)),d);
    fclose(fid);
    fprintf('%-9s %3d packets: found %3.0f%%, header %3.0f%%, payload %3.0f%%, false %d (%.0f s)\n', ...
        G{g,1},N,100*mean(z(:,1)),100*mean(z(:,2)),100*mean(z(:,3)),sum(z(:,4)),toc(t0));
end
end
