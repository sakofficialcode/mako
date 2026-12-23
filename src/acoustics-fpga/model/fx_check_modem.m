function fx_check_modem(groups, N, tag)
%FX_CHECK_MODEM  Fixed-point receiver (fx_modem_rx) against the MATLAB receiver (modem/modem_rx.m) on the same packets,
% through modem_trial.m of acoustics-system, which accepts the receiver to test as option 'rx'.
% fx_check_modem({'quiet'}, 10) is a short run. Results: results/modem_<tag>.csv
[R, ~] = fx_setup(); p = acoustic_params(); m = modem_config(); if nargin < 3, tag = 'check'; end
G = {'quiet',struct(); 'echo',struct('t60',.2); 'm16_20',struct('int','m16','isr',20); 'm16_30',struct('int','m16','isr',30);
     'burst_20',struct('int','m16burst','isr',20); 'hop_10',struct('int','hopper','isr',10); 'hop_20',struct('int','hopper','isr',20);
     'pinger',struct('int','pinger'); 'motion',struct('speed','random'); 'snr_12',struct('snr',12); 'snr_15',struct('snr',15);
     'no_none',struct('silent',true); 'no_burst',struct('silent',true,'int','m16burst','isr',20); 'no_hop',struct('silent',true,'int','hopper','isr',20)};
if nargin < 1 || isempty(groups), groups = G(:,1)'; end, if nargin < 2, N = 20; end
out = fullfile(R, 'results', ['modem_' tag '.csv']); if ~exist(fileparts(out),'dir'), mkdir(fileparts(out)); end
fid = fopen(out, 'w'); fprintf(fid, 'group,packets,float_header,fixed_header,float_delivered,fixed_delivered,float_false,fixed_false\n');
for g = find(ismember(G(:,1)', groups))
    z = zeros(N, 6);
    for k = 1:N
        o = G{g,2}; if isfield(o,'speed'), o.speed = 2*mod(k*.618,1)-1; end
        a = modem_trial(o, m, p, 7000*g+k); o.rx = @fx_rx; b = modem_trial(o, m, p, 7000*g+k);
        if isfield(o,'silent'), a.hdr = a.hdr_any; b.hdr = b.hdr_any; end
        z(k,:) = [a.hdr b.hdr a.ok b.ok a.false b.false];
    end
    fprintf(fid, '%s,%d,%.0f,%.0f,%.0f,%.0f,%d,%d\n', G{g,1}, N, 100*mean(z(:,1:4)), sum(z(:,5)), sum(z(:,6)));
    fprintf('%-9s header %3.0f%% / %3.0f%%, delivered %3.0f%% / %3.0f%% (float / fixed), false %d / %d\n', G{g,1}, 100*mean(z(:,1:4)), sum(z(:,5)), sum(z(:,6)));
end
fclose(fid);
end

function q = fx_rx(x, ~)
% modem_trial passes sound pressure at 192 kHz; the hardware sees converter codes
p = acoustic_params();
k = 10^((p.hyd.rx_sens_dB + p.fe.gain_dB)/20)/(p.adc.fs_vrms*sqrt(2))*2^23;
pk = fx_modem_rx(min(max(round(x*k), -2^23), 2^23-1));
q = struct('found',~isempty(pk),'hdr_ok',false,'hdr',[],'ok',false,'bytes',[],'a',0,'peak',0);
i = find([pk.hdr_ok], 1); if isempty(i), i = 1; end
if ~isempty(pk), q.hdr_ok = pk(i).hdr_ok; q.hdr = pk(i).hdr; q.ok = pk(i).ok; q.bytes = pk(i).bytes; end
end
