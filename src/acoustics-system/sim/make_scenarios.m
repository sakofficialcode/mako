function sc = make_scenarios(cond, f, nG, seed, p, rx)
%MAKE_SCENARIOS  Random pool geometries for the Simulink ping model.
% cond: 'typical'  ordinary pool, ranges 2-22 m
%       'echo'     one echo 0-25 dB stronger than the direct sound, about 0.1 ms later
%       'weak'     faint pings: 5-20 dB above the noise in a 20 kHz band
%       'uncal'    hydrophones not calibrated: 15 deg rms phase and 1.5 dB rms level errors
%       'pinger2'  second pinger 5 kHz away, pinging at random times
%       'modem'    an M16 (54.6-62.4 kHz) and a 50-65 kHz hopping modem transmitting all the time
% Three pings per group: one pool, one position of the robot. Tables are in samples at p.fsim,
% relative to the emission of the ping.
if nargin<6, rx = p.rx; end
s = RandStream('twister','Seed',seed); u = @(a,b,n) a+(b-a)*rand(s,n,1);
g = @(sd,varargin) sd*randn(s,varargin{:});
% base: direct sound arrives 0.5 ms after emission
P = 40; H = 4; c = p.c; fs = p.fsim; n = 3*nG; tmax = 4e-3; w = 2*pi*f; base = 0.5e-3;
sc.D = zeros(n,H*P); sc.A = zeros(n,H*P); sc.az = zeros(n,1); sc.el = zeros(n,1);
sc.range = zeros(n,1); sc.snr = zeros(n,1);
NL20 = p.NL+10*log10(20e3);                                        % pool noise in 20 kHz, dB re 1 uPa
if strcmp(cond,'uncal'), calDeg = 15; gaindB = 1.5; else, calDeg = 3; gaindB = 0.5; end
for k = 1:nG
    % --- pool and robot (the same for the three pings of the group)
    Dp = u(2,5,1); Lx = u(15,50,1); Ly = u(10,25,1); hp = u(.3,1.2,1);
    zr = -u(.4,min(2.5,Dp-hp-.3),1);
    r = exp(u(log(2),log(22),1)); ok = false; pp = [u(.5,Lx-.5,1); u(.5,Ly-.5,1); -Dp+hp];
    while ~ok
        a = u(0,2*pi,1); q = pp(1:2)+r*[cos(a);sin(a)];
        ok = all(q>.5) && q(1)<Lx-.5 && q(2)<Ly-.5;
        if ~ok, r = max(1.5,.95*r); end
    end
    yaw = u(-pi,pi,1); rob = [q; zr];
    cs = -u(.85,1,1); cf = u(.2,.8,1)*exp(2j*pi*rand(s)); cw = u(.4,.85,4).*exp(2j*pi*rand(s,4,1));
    [I,R] = mirror_images(pp,struct('Lx',Lx,'Ly',Ly,'D',Dp),cs,cf,cw);
    d0 = find(all(abs(I-pp.')<1e-9,2),1); R = R.*10.^(g(1.5,size(R))/20); R(d0) = 1;
    % leftover calibration and position errors
    ce = exp(1j*deg2rad(g(calDeg,1,H))).*10.^(g(gaindB,1,H)/20); perr = g(.5e-3,H,3);
    % reflections off the robot frame
    sp = [u(-.3,.3,5) u(-.23,.23,5) u(.04,.35,5)];
    sb = exp(u(log(.005),log(.03),5)).*exp(2j*pi*rand(s,5,1));
    SL = u(12,34,1)+20+NL20;                      % source level giving 12-34 dB (20 kHz band) at 10 m
    if ~isempty(p.ping.use), SL = p.ping.use; end                        % or the pinger's real output
    % strong-echo case: one direction for the group, 1 deg jitter per ping
    dirE = [u(-180,180,1) u(0,70,1)];
    for j = 1:3
        i = 3*(k-1)+j; pos = rob+g(.01,3,1); y = yaw+deg2rad(g(.5,1,1));
        Rz = [cos(y) sin(y) 0; -sin(y) cos(y) 0; 0 0 1]; v = (Rz*(I.'-pos)).';
        L = vecnorm(v,2,2); L0 = L(d0);
        % small waves change the echo phases a little from ping to ping
        amp = R.*(1./L); amp = amp.*exp(1j*g(.25,size(amp)));
        keep = L-L0 < tmax*c; v = v(keep,:); L = L(keep); amp = amp(keep);
        [L,o] = sort(L); v = v(o,:); amp = amp(o);

        % --- sound scattered by five points of the robot frame, by the four earliest arrivals
        for q = 1:min(4,numel(L))
            for b = 1:5
                src = v(q,:)-sp(b,:); L1 = norm(src); L2 = norm(sp(b,:)); v = [v; sp(b,:)];
                L = [L; L1+L2]; amp = [amp; amp(q)*L(q)/L1*sb(b)/L2];
            end
        end
        U = v./vecnorm(v,2,2); T = zeros(numel(L),H);
        % extra path to each hydrophone, seen from the array centre
        for h = 1:H, hp3 = rx(h,:)+perr(h,:); T(:,h) = (vecnorm(v-hp3,2,2)-vecnorm(v,2,2))/c; end
        T = (L-L0)/c+T;
        if strcmp(cond,'echo')
            [T,amp,U,az,el] = strong_echo(s,rx+perr,c,w,dirE+g(1,1,2)); amp = amp/L0;
        else
            az = atan2d(U(1,2),U(1,1)); el = asind(-U(1,3));
        end
        if strcmp(cond,'weak')
            snr = u(5,20,1); SLk = snr+20*log10(L0)+NL20;
        else
            SLk = SL; snr = SL-20*log10(L0)-NL20;
        end
        % paths x hydrophones, complex at the pinger frequency
        B = amp.*cylinder_scatter(rx+perr,f,U,p.hyd.core_r,c).*ce;
        % a phase shift is the same as a small delay for a tone
        T = T-angle(B)/w; A = abs(B)*sqrt(2)*10^(SLk/20);
        % keep the earliest P paths
        [~,o] = sort(mean(T,2)); m = min(numel(o),P); T = T(o(1:m),:); A = A(o(1:m),:);
        T(end+1:P,:) = 0; A(end+1:P,:) = 0;
        sc.D(i,:) = reshape((T+base)*fs,1,[]); sc.A(i,:) = reshape(A,1,[]);
        sc.az(i) = az; sc.el(i) = el; sc.range(i) = L0; sc.snr(i) = snr;
    end
end
sc.D = max(sc.D,0); sc.base = base; sc.f = f; sc.cond = cond; sc.n = n; sc.P = P;

% --- a second pinger 5 kHz away: direct sound and surface echo, its own random timing
o = p.ping.f; cand = o(abs(abs(o-f)-5e3)<1); sc.f2 = cand(randi(s,numel(cand)));
sc.D2 = zeros(n,2*H); sc.A2 = zeros(n,2*H);
sc.t2 = round(rand(s,n,1)*(p.ping.slot-p.ping.len-4e-3)*fs);
for i = 1:n
    a = u(0,2*pi,1); e = u(0,50,1)*pi/180; r = u(3,25,1);
    uv = [cos(e)*cos(a) cos(e)*sin(a) -sin(e)]; us = [uv(1:2) -uv(3)];
    lv = sqrt(2)*10^((sc.snr(i)+u(-10,10,1)+NL20)/20)*strcmp(cond,'pinger2');
    sc.D2(i,:) = (reshape([-(rx*uv.')/c; 3e-3-(rx*us.')/c],1,[])+base)*fs;
    sc.A2(i,:) = lv*[ones(1,H) -.9*ones(1,H)];
end

% --- other teams' modems: level 10 dB above the typical direct ping, from fixed directions
on = strcmp(cond,'modem'); lvm = sqrt(2)*10^((median(sc.snr)+10+NL20)/20)*on;
ud = @(a,e) [cosd(e)*cosd(a) cosd(e)*sind(a) -sind(e)];
sc.mod = struct('gM16',lvm/sqrt(2),'gFH',lvm,'dM16',(base*fs-(rx*ud(u(-180,180,1), ...
    u(0,40,1)).').'/c*fs),'dFH',(base*fs-(rx*ud(u(-180,180,1),u(0,40,1)).').'/c*fs));
end

function [T,amp,U,az,el] = strong_echo(s,rx,c,w,dir)
% One echo 0-25 dB stronger than the direct sound, 60-450 us later, a weak precursor, small early
% arrivals and a tail; per-hydrophone random phases
uu = @(a,e) [cos(e)*cos(a) cos(e)*sin(a) -sin(e)]; r = @(a,b) a+(b-a)*rand(s); H = size(rx,1);
az = dir(1); el = dir(2); u0 = uu(deg2rad(az),deg2rad(el)); ae = 10^(r(0,25)/20);
U = u0; amp = 1; T = 0; ph = zeros(1,H);
add = @(u,a,t,sd) deal([U;u],[amp;a],[T;t],[ph;sd*2*pi*rand(s,1,H)]);
if rand(s)<.5, [U,amp,T,ph] = add(u0,10^(-(25+4*randn(s))/20),-r(40e-6,100e-6),1); end
for q = 1:2, [U,amp,T,ph] = add(u0,.1*abs(randn(s)),r(0,50e-6),1); end
ue = uu(deg2rad(az)+deg2rad(50)*randn(s),deg2rad(r(-60,60)));
[U,amp,T,ph] = add(ue,ae,min(max(120e-6*exp(.6*randn(s)),60e-6),450e-6),0);
for q = 1:8
    d = r(.5e-3,4e-3);
    [U,amp,T,ph] = add(uu(2*pi*rand(s),deg2rad(r(-60,60))),ae*exp(-d/5e-3)*10^(4*randn(s)/20),d,0);
end
amp = amp.*exp(1j*2*pi*rand(s,numel(amp),1).*[0;ones(numel(amp)-1,1)]);
T = T - (U*rx.')/c + ph/w;                              % random phase per hydrophone as a small delay
end
