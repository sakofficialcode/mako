function T = pinger_rx(x, c)
%PINGER_RX  Finds pings in the converter samples x (samples x 4, 192 kHz) and maps their directions.
% Returns a structure array, one element per trigger:
%   sample, start  converter sample of the trigger and of the ping's start (filter delay removed)
%   strong         profile A was used
%   map            41 x 41 score of every direction
%   az, el         degrees, from this ping alone

% --- 1 down-converter: mix the pinger to 0 Hz, channel filter, keep every second sample
n = size(x,1); y = complex(zeros(floor(n/2),4)); zi = complex(zeros(47,4)); blk = 192000;
for s = 0:blk:n-1
    i = (s+1:min(n,s+blk)).';
    [q,zi] = filter(c.h,1,double(x(i,:)).*exp(-2j*pi*c.f/c.fs*(i-1)),zi);
    y((s/2+1:s/2+floor(numel(i)/2)).',:) = q(1:2:2*floor(numel(i)/2),:);
end

% --- 2 detector: 1 ms spectra at 7 frequencies, updated every 0.25 ms, against tracked noise floors
H = floor(size(y,1)/c.hop); Y = reshape(y(1:H*c.hop,:),c.hop,H,4); A = complex(zeros(H,7,4));
for q = 0:3
    E = exp(-2j*pi*(q*c.hop+(0:c.hop-1)).'*c.bins/c.fiq); h = (q+1:4:H);
    for k = 1:4, A(h,:,k) = Y(:,h,k).'*E; end
end
S = A; S(2:end,:,:) = S(2:end,:,:)+A(1:end-1,:,:); S(3:end,:,:) = S(3:end,:,:)+A(1:end-2,:,:);
S(4:end,:,:) = S(4:end,:,:)+A(1:end-3,:,:);
P = squeeze(sum(abs(S(:,1:3,:)).^2,2)); O = squeeze(sum(abs(S(:,4:7,:)).^2,2));
pw = squeeze(sum(sum(abs(Y).^2,1),3)).'/c.hop;
Nf = P(1,:); Mf = O(1,:); Na = pw(1); run = 0; since = 1e9; hist = zeros(1,16); trig = zeros(0,2);
for h = 1:H
    if h <= 4, Nf = P(h,:); Mf = O(h,:); end
    hit = h>c.warm && sum(P(h,:)>c.rise*Nf & P(h,:).*Mf>c.tonal*O(h,:).*Nf) >= c.votes;
    if h <= c.warm
        Nf = Nf+(P(h,:)-Nf)/32; Mf = Mf+(O(h,:)-Mf)/32;
    else
        Nf = Nf+(min(P(h,:),4*Nf)-Nf)/512; Mf = Mf+(min(O(h,:),4*Mf)-Mf)/512;
    end
    hist = [hist(2:16) Na];
    if h <= 43, Na = Na+(pw(h)-Na)*.19; else, Na = Na+(min(pw(h),4*Na)-Na)/170; end
    if hit, run = min(run+1,3); else, run = 0; end, since = since+1;
    if run==2 && since>c.hold, trig(end+1,:) = [h hist(4)]; since = 0; elseif run>2, since = 0; end %#ok<AGROW>
end
T = struct('sample',{},'start',{},'strong',{},'map',{},'az',{},'el',{});
for k = 1:size(trig,1)
    e = (trig(k,1)+4)*c.hop; if e > size(y,1), continue, end                % 4 hops after the trigger
    w = y(e-c.win+1:e,:); p = sum(abs(w).^2,2); N = trig(k,2);                          % 3 snapshot
    % 4 start picker
    r = p(c.pre-192:c.pre+63); m = max(r);
    if m > c.level*N, q = c.A; else, q = c.B; end
    th = max(q.k*N,m*q.drop); j = c.pre;
    i = find(p(c.pre-192:c.pre+62)>th & p(c.pre-191:c.pre+63)>th,1);
    if ~isempty(i), j = c.pre-193+i; end
    % 5 equaliser; the start is row 10
    w = w(j-9:j+10,:);
    if q.eq, w = [w(1,:); w(2:end,:)-c.eq*w(1:end-1,:)]; end
    [az,el,M] = beam(w,q,c);                                                          % 6 steered beam
    T(end+1) = struct('sample',(trig(k,1)*c.hop)*2,'start',(e-c.win+j)*2-1-23.5, ...
        'strong',m>c.level*N,'map',M,'az',az,'el',el);
end
end

function [az,el,M] = beam(w,q,c)
nd = size(c.dj,1); acc = complex(zeros(nd,q.K));
for h = 1:4
    % shift by whole and part samples
    i = 10+q.a+(0:q.K-1)+c.dj(:,h); z = w(:,h); v = z(i).*(1-c.dr(:,h))+z(i+1).*c.dr(:,h);
    % undo the carrier delay, equal weight for every hydrophone
    acc = acc+v.*(c.ph(:,h)./sqrt(sum(abs(v).^2,2)+1e-30));
end
M = reshape(sum(abs(acc).^2,2),size(c.ux)); M(~c.ok) = 0; [az,el] = map_peak(M.^8,c);
end
