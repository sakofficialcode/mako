function validate_pinger(freqs, conds, nG, tag, rx)
%VALIDATE_PINGER  Simulink pings -> MATLAB receiver -> comparison with the known directions.
% validate_pinger()                                    all four frequencies and six conditions, 50
%                                                      groups of 3 pings each (about 25 minutes)
% validate_pinger(30e3,{'typical'},10,'quick')         a short run
% Results go to results/pinger_<tag>.csv: one row per frequency, condition and channel filter.
here = fileparts(mfilename('fullpath')); root = fileparts(here);
addpath(root,fullfile(root,'sim'),fullfile(root,'dsp'),here);
p = acoustic_params();
if nargin<1 || isempty(freqs), freqs = p.ping.f; end
if nargin<2 || isempty(conds), conds = {'typical','echo','weak','uncal','pinger2','modem'}; end
if nargin<3, nG = 50; end, if nargin<4, tag = 'full'; end, if nargin<5, rx = p.rx; end
bws = [5 8 11]*1e3; out = fullfile(root,'results',['pinger_' tag '.csv']);
each = fullfile(root,'results',['pings_' tag '.csv']);
fid = fopen(out,'w');
fprintf(fid,'freq_khz,condition,filter_khz,pings,right1,between1,wrong1,missed1,right3,between3,wrong3,missed3,median_err1,median_err3,median_el_err,false_triggers_per_min\n');
fclose(fid);
fid = fopen(each,'w');
fprintf(fid,'freq_khz,condition,filter_khz,ping,snr_db,range_m,elevation,detected,err1,el_err1,err_fused\n');
fclose(fid);
for f = freqs
    for ci = 1:numel(conds)
        seed = 1000*round(f/1e3)+ci; sc = make_scenarios(conds{ci},f,nG,seed,p,rx);
        x = run_ping_sim(sc,p,seed);
        for bw = bws
            c = pinger_config(f,rx,bw); T = pinger_rx(x,c); [R,ft] = score_pings(T,sc,p,c);
            e1 = R(:,2); e3 = R(3:3:end,4);
            q = @(e) 100*[mean(e<=10) mean(e>10&e<=20) mean(e>20) mean(isnan(e))];
            a = q(e1); b = q(e3);
            fid = fopen(out,'a');
            fprintf(fid,'%g,%s,%g,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f\n', ...
                f/1e3,conds{ci},bw/1e3,sc.n,a,b, median(e1(R(:,1)==1)),median(e3,'omitnan'), ...
                median(R(R(:,1)==1,3),'omitnan'),ft/(sc.n*(p.ping.slot-20e-3)/60));
            fclose(fid);
            fid = fopen(each,'a');
            fprintf(fid,['%g,' conds{ci} ',%g,%d,%.1f,%.1f,%.1f,%d,%.1f,%.1f,%.1f\n'], ...
                [f/1e3*ones(1,sc.n); bw/1e3*ones(1,sc.n); 1:sc.n; sc.snr.'; sc.range.'; sc.el.'; ...
                R.']);
            fclose(fid);
        end
        clear x
        fprintf('%.0f kHz %s done\n',f/1e3,conds{ci});
    end
end
disp(readtable(out));
end
