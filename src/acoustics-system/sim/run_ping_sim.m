function x = run_ping_sim(sc, p, seed, noise)
%RUN_PING_SIM  Runs sim/ping_sim.slx for the scenarios sc (from make_scenarios). Returns int32
% converter codes, samples x 4, at 192 kHz.
if nargin<4, noise = true; end
% keep build files out of this folder
q = fullfile(tempdir,'ping_sim_build');
Simulink.fileGenControl('set','CacheFolder',q,'CodeGenFolder',q,'createDir',true);
PS.fs = p.fsim; PS.frame = 96; PS.slotFrames = round(p.ping.slot*p.fsim/PS.frame);
PS.f = sc.f; PS.f2 = sc.f2;
PS.tOn = round(p.ping.on*p.fsim)*ones(sc.n,1); PS.t2 = sc.t2; PS.len = round(p.ping.len*p.fsim);
[PS.Hb,PS.Ha] = ringup(sc.f,p); [PS.Hb2,PS.Ha2] = ringup(sc.f2,p);
PS.D = sc.D; PS.A = sc.A; PS.D2 = sc.D2; PS.A2 = sc.A2;
PS.dmax = ceil(max([sc.D(:);sc.D2(:);sc.mod.dM16(:);sc.mod.dFH(:)]))+10;
PS.hM16 = fir1(200,[54.6e3 62.4e3]/(p.fsim/2)); PS.hM16 = PS.hM16/sqrt(sum(PS.hM16.^2));
PS.gM16 = sc.mod.gM16; PS.gFH = sc.mod.gFH;
PS.dM16 = sc.mod.dM16; PS.dFH = sc.mod.dFH; PS.dwell = round(20e-3*p.fsim); PS.seed = double(seed);
PS.sigma = noise*sqrt(10^(p.NL/10)*p.fsim/2);             % uPa per sample from the noise level per Hz
PS.sens = 10^(p.hyd.rx_sens_dB/20); PS.gfe = 10^(p.fe.gain_dB/20); PS.fsv = p.adc.fs_vrms*sqrt(2);
a = exp(-2*pi*p.fe.hp_hz/p.fsim); PS.Bhp = (1+a)/2*[1 -1]; PS.Ahp = [1 -a];
PS.hadc = adc_filter(p.fsim); PS.Tstop = sc.n*p.ping.slot-PS.frame/PS.fs;
assignin('base','PS',PS); assignin('base','adc_out',[]);
% compiled to C, same output as normal mode, about 3x faster
mdl = fullfile(fileparts(mfilename('fullpath')),'ping_sim.slx'); load_system(mdl);
set_param('ping_sim','SimulationMode','accelerator');
set_param('ping_sim/Pool noise/Noise','rawSeed',num2str(1000+4*seed));
set_param('ping_sim/Other teams'' modems/Noise for M16','rawSeed',num2str(7000+seed));
set_param('ping_sim','Dirty','off');                        % nothing to save: avoids an autosave file
o = sim('ping_sim','ReturnWorkspaceOutputs','on'); x = o.get('adc_out');
if ndims(x)==3, x = reshape(permute(x,[2 1 3]),size(x,2),[]).'; end     % frames to samples x channels
end

function [b,a] = ringup(f,p)
% second-order resonance with ring-up time constant tau, unit gain at f
r = exp(-1/(p.ping.tau*p.fsim)); w = 2*pi*f/p.fsim; a = [1 -2*r*cos(w) r^2]; b = [1 0 -1];
b = b/abs(freqz(b,a,[w w])*[1;0]);
end
