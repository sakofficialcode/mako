function w = tone_window(n)
%TONE_WINDOW  Soft edges of every tone (Tukey, a quarter of the length at each end), n samples. The
% receiver measures tones with the same
% window, so a loud transmitter elsewhere in the band leaks far less into our tones than with a hard
% cut.
x = ((0:n-1).'+.5)/n; w = ones(n,1); i = x<.25; w(i) = .5-.5*cos(4*pi*x(i)); i = x>.75;
w(i) = .5-.5*cos(4*pi*(1-x(i)));
end
