function z = pool_noise(kind, n, rs, band, rec)
%POOL_NOISE  Extra pool noise: n x 4 samples at 192 kHz, average 1 uPa^2/Hz inside band = [f1 f2] Hz.
% 'steady'    even hiss, unrelated between the hydrophones
% 'recorded'  our February 2026 pool recordings (folder rec) with the pings cut out
% 'pops'      splashes and bubbles: 20 short clicks per second, each from its own direction
% 'motors'    thrusters: hiss from one direction, pulsing 100 times a second, plus 24 and 48 kHz tones
% The last two are guesses of ours, not measurements.
% arrival time differences of a random direction, in samples
fs = 192e3; p = acoustic_params(); dirn = @() -(p.rx*unit(randn(rs,3,1)))/p.c*fs;
switch kind
    case 'steady', z = randn(rs,n,4);
    case 'recorded'
        T = readtable(fullfile(rec,'index.csv'),'Delimiter',',');
        T = T(startsWith(T.name,'2.2'),:); h = adc_filter(2*fs); z = zeros(n,4); e = 0;
        r = (0:959).'/960;
        while e < n
            k = randi(rs,height(T)); fid = fopen(fullfile(rec,[T.name{k} '.bin']),'r');
            y = fread(fid,[4 inf],'int16=>double').'; fclose(fid);
            % the ping starts here
            y = filter(h,1,y-mean(y)); y = y(500:2:end,:); i = round(T.tref(k)*fs)-250;
            % the longer stretch without the ping and its echoes
            if i-1920 > size(y,1)-(i+115200), y = y(1:i-1920,:); else, y = y(i+115200:end,:); end
            if size(y,1) < .3*fs, continue, end
            % each hydrophone by itself: one old one was 20 dB noisier
            for q = 1:4, y(:,q) = level(y(:,q),band,fs); end
            s = max(0,e-960); m = min(n-s,size(y,1)); y = y(1:m,:);    % joined with a 5 ms cross-fade
            if s>0
                q = min(960,m); y(1:q,:) = y(1:q,:).*sqrt(r(1:q));
                z(s+(1:q),:) = z(s+(1:q),:).*sqrt(1-r(1:q));
            end
            z(s+(1:m),:) = z(s+(1:m),:)+y; e = s+m;
        end
    case 'pops'
        z = zeros(n+512,4); w = 2*pi*[0:127 -128:-1].'/256;
        for k = 1:max(1,round(20*n/fs))
            q = fft([zeros(24,1); randn(rs,232,1).*exp(-(0:231).'/19)]*exp(.7*randn(rs)));
            i = randi(rs,n);
            z(i+(0:255),:) = z(i+(0:255),:)+real(ifft(q.*exp(-1j*w*dirn().')));
        end
        z = z(1:n,:);
    case 'motors'
        N = 2^nextpow2(n); w = 2*pi*[0:N/2-1 -N/2:-1].'/N;
        z = real(ifft(fft(randn(rs,N,1)).*exp(-1j*w*dirn().'))); t = (0:n-1).'/fs;
        z = level(z(1:n,:).*(1+.9*sin(2*pi*100*t)),band,fs);
        % each tone half as strong as all the hiss in the band
        z = z+sqrt(diff(band))*(cos(2*pi*24e3*t+2*pi*rand(rs,1,4))+cos(2*pi*48e3*t+2*pi*rand(rs,1, ...
            4)));
end
z = level(z,band,fs);
end

function z = level(z,band,fs)
w = filter(fir1(200,band/(fs/2)),1,z); z = z/sqrt(mean(w(:).^2)/diff(band));
end

function u = unit(v), v(3) = -abs(v(3)); u = v/norm(v); end
