function h = adc_filter(fs_in)
%ADC_FILTER  Stand-in for the TLV320ADC6140 linear-phase decimation filter at 192 kHz.
% Datasheet limits (SBAS992A): flat within +-0.05 dB to 57.6 kHz (0.3 fs), at least 70 dB down from
% 90.8 kHz (0.473 fs).
% fs_in is the rate the filter runs at (384 kHz in the Simulink model).
f = [0 57.6e3 90.8e3 fs_in/2]/(fs_in/2);
w = [1 10^(70/20)*(10^(0.05/20)-1)];              % ripple in the passband against the stopband target
for n = 40:2:200
    h = firpm(n,f,[1 1 0 0],w);
    [H,ff] = freqz(h,1,4096,fs_in); m = 20*log10(abs(H)+1e-12);
    if max(abs(m(ff<=57.6e3)))<=0.05 && max(m(ff>=90.8e3))<=-70, break, end
end
end
