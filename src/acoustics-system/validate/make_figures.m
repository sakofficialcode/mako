function make_figures(which)
%MAKE_FIGURES  Draws the figures of README.md into figures/. which: 'ping', 'snr', 'packet' or 'all'.
here = fileparts(mfilename('fullpath')); root = fileparts(here);
addpath(root,fullfile(root,'sim'),fullfile(root,'dsp'),fullfile(root,'modem'),here);
p = acoustic_params(); if nargin<1, which = 'all'; end
ink = [25 25 25]/255; mut = [102 102 102]/255; C = [37 125 224; 244 114 48; 0 184 148]/255;
if any(strcmp(which,{'ping','all'}))                 % one simulated ping: waveforms and direction map
    sc = make_scenarios('typical',30e3,1,303,p); x = double(run_ping_sim(sc,p,303));
    c = pinger_config(30e3); T = pinger_rx(int32(x),c); ns = round(p.ping.slot*p.adc.fs);
    k = find([T.sample]>ns & [T.sample]<=2*ns,1); t0 = ns+(p.ping.on+sc.base)*p.adc.fs;
    i = round(t0-0.4e-3*p.adc.fs):round(t0+1.6e-3*p.adc.fs); v = x(i,:)/2^23*2*sqrt(2)*1e3;
    % delay of the converter filter
    lag = (numel(adc_filter(p.fsim))-1)/2/p.fsim*p.adc.fs; t0 = t0+lag;
    tt = (i-t0)/p.adc.fs*1e3;
    f = figure('Visible','off','Color','w','Position',[0 0 1150 440]);
    a = axes('Position',[.04 .14 .5 .74]); hold(a,'on'); s = 1.2*max(abs(v(:)));
    nm = arrayfun(@(h) sprintf('hydrophone %d',h),1:4,'UniformOutput',false);
    ts = (T(k).start-t0)/p.adc.fs*1e3; top = 1.75*s;
    for h = 1:4
        plot(a,tt,v(:,h)-(h-1)*s*2,'Color',C(1,:),'LineWidth',1);
        text(a,-.4,-(h-1)*s*2+.7*s,nm{h},'Color',ink,'FontSize',10);
    end
    plot(a,[0 0],[-7.2*s top],'--','Color',mut,'LineWidth',1.5);
    plot(a,[ts ts],[-7.2*s top],'-','Color',C(2,:),'LineWidth',2);
    text(a,-.02,top,'sound arrives','Color',ink,'FontSize',10,'HorizontalAlignment','right', ...
        'VerticalAlignment','top');
    text(a,ts+.02,top,'start found by the receiver','Color',ink,'FontSize',10,'VerticalAlignment', ...
        'top');
    a.YTick = []; xlabel(a,'milliseconds');
    title(a,'One simulated 30 kHz ping','FontSize',11,'Color',ink); style(a,mut);
    a.YAxis.Visible = 'off'; xlim(a,[-.4 1.6]); ylim(a,[-7.2*s top]);
    b = axes('Position',[.6 .06 .36 .8]); hold(b,'on'); M = T(k).map/max(T(k).map(:));
    M(~c.ok) = nan; im = imagesc(b,[-1 1],[-1 1],fliplr(M)); im.AlphaData = ~isnan(fliplr(M));
    colormap(b,seq()); clim(b,[0 1]);
    q = linspace(0,2*pi,200); plot(b,cos(q),sin(q),'-','Color',mut,'LineWidth',1);
    axis(b,'equal','off'); xlim(b,[-1.25 1.25]); ylim(b,[-1.2 1.2]);
    % forward, left
    u = cosd(sc.el(2))*[cosd(sc.az(2)) sind(sc.az(2))];
    w = cosd(T(k).el)*[cosd(T(k).az) sind(T(k).az)];
    h1 = plot(b,-u(2),u(1),'o','MarkerSize',12,'LineWidth',2.5,'Color',C(2,:));
    h2 = plot(b,-w(2),w(1),'x','MarkerSize',10,'LineWidth',2.5,'Color',ink);
    text(b,0,1.04,'ahead','HorizontalAlignment','center','VerticalAlignment','bottom','Color',mut);
    text(b,-1.04,0,'left','HorizontalAlignment','right','Color',mut);
    text(b,1.04,0,'right','Color',mut);
    text(b,0,-1.04,'behind','HorizontalAlignment','center','VerticalAlignment','top','Color',mut);
    title(b,'Score of every direction, seen from above','FontSize',11,'Color',ink);
    legend(b,[h1 h2],{sprintf('true heading, %.0f%c',mod(sc.az(2),360),176), ...
        sprintf('answer, %.0f%c',mod(T(k).az,360),176)},'Location','southoutside','Orientation', ...
        'horizontal','Box','off','FontSize',10);
    exportgraphics(f,fullfile(root,'figures','ping.png'),'Resolution',150); close(f);
end
if any(strcmp(which,{'snr','all'}))         % share of right headings against the strength of the ping
    Q = readtable(fullfile(root,'results','pings_full.csv'));
    Q = Q(Q.filter_khz==5 & ismember(Q.condition,{'typical','weak'}),:);
    last = mod(Q.ping,3)==0;
    % mean strength of the three pings
    snr3 = Q.snr_db;
    for r = find(last).', snr3(r) = mean(Q.snr_db(r-2:r)); end
    e1 = Q.err1; e1(Q.detected==-1) = 180; ok1 = e1<=10; ok3 = Q.err_fused<=10;
    ed = 5:2.5:42.5; mid = ed(1:end-1)+1.25; y1 = nan(size(mid)); y3 = y1;
    for b = 1:numel(mid)
        i = Q.snr_db>=ed(b) & Q.snr_db<ed(b+1);
        if nnz(i)>=20, y1(b) = 100*mean(ok1(i)); end
        j = last & snr3>=ed(b) & snr3<ed(b+1);
        if nnz(j)>=12, y3(b) = 100*mean(ok3(j)); end
    end
    f = figure('Visible','off','Color','w','Position',[0 0 760 420]);
    a = axes('Position',[.09 .14 .86 .74]); hold(a,'on');
    plot(a,mid,y1,'-o','Color',C(1,:),'LineWidth',2,'MarkerFaceColor',C(1,:),'MarkerSize',7, ...
        'MarkerEdgeColor','w');
    plot(a,mid,y3,'-o','Color',C(2,:),'LineWidth',2,'MarkerFaceColor',C(2,:),'MarkerSize',7, ...
        'MarkerEdgeColor','w');
    legend(a,{'one ping','three pings together'},'Location','southeast','Box','off');
    ylim(a,[0 105]); xlim(a,[5 45]);
    xlabel(a,'strength of the ping above the pool noise in 20 kHz, dB');
    ylabel(a,'headings within 10 degrees, %');
    title(a,'Right headings against ping strength, all four frequencies','FontSize',11,'Color',ink);
    style(a,mut); exportgraphics(f,fullfile(root,'figures','accuracy.png'),'Resolution',150);
    close(f);
end
if any(strcmp(which,{'packet','all'}))                             % one packet while an M16 transmits
    m = modem_config(); rs = RandStream('twister','Seed',4); rng(4);
    pool = struct('Lx',50,'Ly',23,'D',3,'T60',.041); rob = [20 10 -1]; arr = p.rx+rob;
    h = pool_channel(rs,m,pool,[32 14 -1.2],arr);
    hi = pool_channel(rs,m,pool,[17 15 -1.5],arr); mask = [true(1,5) false(1,5)];
    [s,info] = modem_tx(uint8('GO TO GATE 2').',mask,m,[],0);
    y = fftconv(s,h(:,1)); n = numel(y)+round(.1*m.fs); y(n) = 0;
    z = fftconv(interferer('m16',n+size(hi,1),m.fs,rs),hi(:,1)); z = z(size(hi,1)+(1:n));
    y = y/rms(y); z = z/rms(z)*10^(10/20)*2; x = y+z+.02*randn(n,1);
    [~,ff,tt,P] = spectrogram(x,hann(512),384,1024,m.fs); i = ff>=42e3 & ff<=66e3;
    D = 10*log10(P(i,:)); D = D-max(D(:));
    f = figure('Visible','off','Color','w','Position',[0 0 1150 400]);
    a = axes('Position',[.06 .15 .92 .73]); imagesc(a,tt*1e3,ff(i)/1e3,D); axis(a,'xy');
    colormap(a,seq()); clim(a,[-55 -5]); hold(a,'on');
    t1 = (m.Tch+m.Tgap)*1e3; t2 = t1+info.nh*m.T*1e3; te = info.tend*1e3;
    for q = [t1 t2 te], plot(a,[q q],[42 66],'--','Color',mut,'LineWidth',1); end
    lab = {'chirp','header, always on 44-54 kHz','message, only on sub-bands without the M16', ...
        'chirp'};
    xx = [2 (t1+t2)/2 (t2+te)/2 te+3]; al = {'left','center','center','left'};
    for q = 1:4
        text(a,xx(q),66.7,lab{q},'HorizontalAlignment',al{q},'Color',ink,'FontSize',10,'Clipping', ...
            'off');
    end
    text(a,te-20,58.5,'another team''s M16, 54.6-62.4 kHz','HorizontalAlignment','right', ...
        'Color',ink,'BackgroundColor',[1 1 1 .7],'FontSize',10);
    xlabel(a,'milliseconds'); ylabel(a,'kHz'); style(a,mut); a.YGrid = 'off'; a.XGrid = 'off';
    exportgraphics(f,fullfile(root,'figures','packet.png'),'Resolution',150); close(f);
end
end

function style(a,mut)
a.Box = 'off'; a.TickDir = 'out'; a.XColor = mut; a.YColor = mut; a.FontSize = 10;
a.YGrid = 'on'; a.GridColor = [.886 .886 .886]; a.GridAlpha = 1; a.LineWidth = .75;
end

function c = seq()
x = linspace(0,1,256).'; c = (1-x).*[1 1 1]+x.*[20 62 118]/255;
c = c.*(1-.35*x)+.35*x.*[.05 .2 .45];
end

function y = fftconv(s,h)
n = numel(s)+numel(h)-1; N = 2^nextpow2(n); y = ifft(fft(s,N).*fft(h,N)); y = y(1:n);
end
