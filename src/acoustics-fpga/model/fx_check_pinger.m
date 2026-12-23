function fx_check_pinger(freqs, conds, nG, tag)
%FX_CHECK_PINGER  Fixed point (fx_pinger) against the MATLAB receiver (dsp/pinger_rx.m) on the same Simulink pings,
% scored like validate_pinger: right = within 10 deg of the true heading, wrong = more than 20 deg off.
% fx_check_pinger(30e3, {'typical'}, 10) is a short run. Results: results/pinger_<tag>.csv
[R, ~] = fx_setup(); p = acoustic_params(); if nargin < 4, tag = 'check'; end
if nargin < 1 || isempty(freqs), freqs = p.ping.f; end
if nargin < 2 || isempty(conds), conds = {'typical','echo','weak','uncal','pinger2','modem'}; end
if nargin < 3, nG = 20; end
all_conds = {'typical','echo','weak','uncal','pinger2','modem'};
out = fullfile(R, 'results', ['pinger_' tag '.csv']); if ~exist(fileparts(out),'dir'), mkdir(fileparts(out)); end
fid = fopen(out, 'w'); fprintf(fid, 'freq_khz,condition,pings,float_right1,fixed_right1,float_right3,fixed_right3,float_wrong3,fixed_wrong3,same_trigger,median_diff_deg\n');
ns = round(p.ping.slot*p.adc.fs);
for f = freqs
    for c = conds
        ci = find(strcmp(all_conds, c{1})); seed = 1000*round(f/1e3) + ci;             % the seeds of validate_pinger
        sc = make_scenarios(c{1}, f, nG, seed, p); x = run_ping_sim(sc, p, seed);
        cf = pinger_config(f); Tf = pinger_rx(x, cf); Rf = score_pings(Tf, sc, p, cf);
        F = fx_pinger(x, f, Inf); n = sc.n; e1 = nan(n,1); e3 = nan(n,1); W = zeros(41); same = 0; df = [];
        hd = @(U) atan2d(U(2), U(1)); er = @(U, i) abs(mod(hd(U) - sc.az(i) + 180, 360) - 180);
        st = 48*[F.hop];                                                            % 192 kHz sample of each trigger
        for i = 1:n
            if mod(i-1, 3) == 0, W(:) = 0; end
            j = find(st > (i-1)*ns & st <= i*ns, 1);
            if ~isempty(j)
                W = W + F(j).M8; e1(i) = er(F(j).Us, i); e3(i) = er(fx_peak(W), i);
                if early(st(j), i, ns, sc, p), e1(i) = 180; end
                k = find(abs([Tf.sample] - st(j)) <= 2*48, 1); if ~isempty(k), same = same + 1; df(end+1) = abs(mod(Tf(k).az - hd(F(j).Us) + 180, 360) - 180); end %#ok<AGROW>
            elseif any(W(:))
                e3(i) = er(fx_peak(W), i);
            end
        end
        r1 = @(e) 100*mean(e <= 10); w3 = @(e) 100*mean(e > 20);
        fprintf(fid, '%g,%s,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%.2f\n', f/1e3, c{1}, n, r1(Rf(:,2)), r1(e1), r1(Rf(3:3:end,4)), r1(e3(3:3:end)), ...
            w3(Rf(3:3:end,4)), w3(e3(3:3:end)), same, median(df));
        fprintf('%.0f kHz %-8s float %5.1f / %5.1f  fixed %5.1f / %5.1f (one / three pings right); same trigger %d of %d; median difference %.2f deg\n', ...
            f/1e3, c{1}, r1(Rf(:,2)), r1(Rf(3:3:end,4)), r1(e1), r1(e3(3:3:end)), same, numel(F), median(df));
    end
end
fclose(fid);
end
function b = early(s, i, ns, sc, p)
b = s < (i-1)*ns + (p.ping.on + sc.base)*p.adc.fs - 20;
end
