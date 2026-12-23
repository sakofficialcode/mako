function make_vectors(which)
%MAKE_VECTORS  Inputs and expected outputs for the testbenches, from the models, into tb/vectors/.
% which: 'pinger', 'modem', 'tx' or 'all'. The pinger set needs Simulink (one simulated group of three pings).
R = fx_setup(); if nargin < 1, which = 'all'; end
d = fullfile(R, 'tb', 'vectors'); if ~exist(d, 'dir'), mkdir(d); end
p = acoustic_params(); T = fx_const();
if any(strcmp(which, {'pinger','all'})), for set = {'p', 3012; 'q', 3009}'    % strong pings (profile A); faint ones (profile B)
    f = 30e3; sc = make_scenarios('typical', f, 1, set{2}, p); x = double(run_ping_sim(sc, p, set{2}));
    Rg = fx_beam_regs(f);
    y = fx_ddc(x, Rg.inc, T.h_p, 2);
    [trig, D] = fx_detect(y);
    F = fx_pinger(x, f, 3);
    hw(d, [set{1} '_x'], pk(x(:,4:-1:1), 24));                                     % hydrophone 4 in the high bits, like the RTL ports
    yy = [y(:,4) y(:,3) y(:,2) y(:,1)]; hw(d, [set{1} '_y'], pk([real(yy) imag(yy)], 20));   % {I4 I3 I2 I1, Q4 Q3 Q2 Q1}
    hw(d, [set{1} '_hp'], pk(D.P(:,4:-1:1), 52));  hw(d, [set{1} '_ho'], pk(D.O(:,4:-1:1), 52));
    hw(d, [set{1} '_hn'], pk([D.Na double(D.hit)], [56 4]));
    hw(d, [set{1} '_trig'], pk(trig, [32 56]));
    z = {}; info = {}; m8 = {}; res = {};
    for k = 1:numel(F)
        s = F(k).snap; zz = s.z(:);                       % hydrophone 1 samples 1..20, then hydrophone 2, ...
        z{end+1} = pk([real(zz) imag(zz)], 24); info{end+1} = pk([s.start s.strong], [32 4]); %#ok<AGROW>
        m8{end+1} = pk(F(k).M8(:), 24); res{end+1} = pk([F(k).Us F(k).Uf], 24); %#ok<AGROW>
    end
    hw(d, [set{1} '_z'], vertcat(z{:})); hw(d, [set{1} '_info'], vertcat(info{:})); hw(d, [set{1} '_m8'], vertcat(m8{:})); hw(d, [set{1} '_res'], vertcat(res{:}));
    hw(d, [set{1} '_regs'], pk([Rg.inc; Rg.DX; Rg.DY; Rg.FX; Rg.FY], 32));
    f = fopen(fullfile(d, [set{1} '_n.txt']), 'w'); fprintf(f, '%d %d %d %d %d\n', size(x,1), size(y,1), numel(D.Na), size(trig,1), numel(F)); fclose(f);
    fprintf('pinger vectors %s: %d samples, %d hops, %d triggers, %d pings\n', set{1}, size(x,1), numel(D.Na), size(trig,1), numel(F)); end
end
if any(strcmp(which, {'modem','all'}))
    % one packet from the fixed-point transmitter, through a pool (modem/pool_channel.m) with noise, to converter codes
    m = modem_config(); rs = RandStream('twister', 'Seed', 11);
    bytes = uint8('GO'); hdr = struct('type',1,'from',2,'to',5,'seq',1); mask = logical([1 1 1 1 1 0 0 1 1 1]);
    X = fx_modem_tx(bytes, hdr, mask);
    pool = struct('Lx',30,'Ly',15,'D',3,'T60',.041); arr = p.rx + [10 6 -1]; h = pool_channel(rs, m, pool, [22 9 -1.2], arr);
    amp = sqrt(2)*10^((interp1(p.hyd.tx_f_kHz, p.hyd.tx_dB, 54) + 20*log10(30))/20);          % 30 V rms drive, as modem_trial
    pre = round(.25*m.fs); post = round(.05*m.fs);
    s = [zeros(pre,1); X.s/131071; zeros(post,1)]; n = numel(s);
    y = zeros(n,4); for c = 1:4, z = conv(s, h(:,c))*amp; y(:,c) = z(1:n); end
    y = y + sqrt(10^(p.NL/10)*m.fs/2)*randn(rs, n, 4);
    k = 10^((p.hyd.rx_sens_dB + p.fe.gain_dB)/20)/(p.adc.fs_vrms*sqrt(2))*2^23;
    x = min(max(round(y*k), -2^23), 2^23-1);
    [P, D] = fx_modem_rx(x);
    hw(d, 'm_x', pk(x(:,4:-1:1), 24));
    yy = D.y(:, 4:-1:1); hw(d, 'm_y', pk([real(yy) imag(yy)], 20));
    ns = numel(D.C.s) - 240;                                 % the running sum is complete up to here
    hw(d, 'm_s', pk([D.C.s(1:ns) D.C.lg(1:ns) D.C.L(1:ns)], [52 16 16]));
    hw(d, 'm_e', pk(vertcat(D.E{:}), 48));
    hw(d, 'm_pkt', pk([[P.i0]' [P.hdr_ok]' [P.ok]'], [32 4 4]));
    f = fopen(fullfile(d, 'm_n.txt'), 'w'); fprintf(f, '%d %d %d %d %d\n', n, size(D.y,1), ns, size(vertcat(D.E{:}),1), numel(P)); fclose(f);
    % transmitter: the same packet
    hw(d, 't_s', pk(X.s, 20));
    hw(d, 't_cfg', pk([hdr.type hdr.from hdr.to hdr.seq numel(bytes) sum(mask.*2.^(0:9))], [8 8 8 8 8 16]));  hw(d, 't_bytes', pk(double(bytes(:)), 8));
    [lvl, g] = fx_pwm(X.inc(2), 0, X.thr(4801:4801+39), 10);                       % first symbol, 40 samples
    hw(d, 't_lvl', pk(lvl + 1, 4));  hw(d, 't_g', pk(double(g) * [8; 4; 2; 1], 4));
    f = fopen(fullfile(d, 't_n.txt'), 'w'); fprintf(f, '%d %d\n', numel(X.s), numel(lvl)); fclose(f);
    fprintf('modem vectors: %d samples, %d chirps found, header %d, payload %d (%s)\n', n, numel(P), P(1).hdr_ok, P(1).ok, char(P(1).bytes'));
end
end

function s = pk(a, w)                                    % hex text, one row per row of a, first column in the high digits
if isscalar(w), w = repmat(w, 1, size(a,2)); end
s = repmat('', size(a,1), 0);
for c = 1:size(a,2)
    v = a(:,c); if ~isinteger(v), v = int64(v); end
    v(v < 0) = v(v < 0) + int64(2)^w(c);                % two's complement; every field here is at most 56 bits
    s = [s dec2hex(v, w(c)/4)]; %#ok<AGROW>
end
end
function hw(d, name, s)
f = fopen(fullfile(d, [name '.mem']), 'w'); fprintf(f, '%s\n', string(s)); fclose(f);
end
