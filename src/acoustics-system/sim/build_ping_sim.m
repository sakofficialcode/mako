function build_ping_sim()
%BUILD_PING_SIM  Creates sim/ping_sim.slx: pinger, pool, hydrophones, charge amplifiers, converter.
% Every number comes from the workspace structure PS (see run_ping_sim.m): no editing by hand.
here = fileparts(mfilename('fullpath')); m = 'ping_sim';
load_system('dspsrcs4'); load_system('dspsigops'); load_system('dspmlti4');
if bdIsLoaded(m), close_system(m,0); end
new_system(m); load_system(m);
Ts = 'PS.frame/PS.fs';
set_param(m,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep',Ts,'StopTime', ...
    'PS.Tstop', 'SignalLogging','off','SaveTime','off','SaveOutput','off', ...
    'SingleTaskRateTransMsg','none');
lib = 'simulink/';
sub(m,'Pinger',[40 60 180 120],{},{'pressure at 1 m'});
sub(m,'Pool: 40 sound paths to 4 hydrophones',[260 40 460 140],{'ping'},{'pressure at hydrophones'});
sub(m,'Second pinger',[260 200 460 260],{},{'p2'});
sub(m,'Other teams'' modems',[260 320 460 380],{},{'pm'});
sub(m,'Pool noise',[260 440 460 500],{},{'pn'});
add_block([lib 'Math Operations/Add'],[m '/Sum of sounds'],'Inputs','++++', ...
    'Position',[540 60 570 480]);
sub(m,'Charge amplifiers and TLV320ADC6140',[640 200 860 300],{'pressure'},{'adc'});
add_block([lib 'Sinks/To Workspace'],[m '/adc'],'VariableName','adc_out','SaveFormat','Array', ...
    'Save2DSignal','2-D array (concatenate along first dimension)','Position',[920 235 1000 265]);
wire(m,{
    'Pinger/1',                                'Pool: 40 sound paths to 4 hydrophones/1'
    'Pool: 40 sound paths to 4 hydrophones/1', 'Sum of sounds/1'
    'Second pinger/1',                         'Sum of sounds/2'
    'Other teams'' modems/1',                  'Sum of sounds/3'
    'Pool noise/1',                            'Sum of sounds/4'
    'Sum of sounds/1',                         'Charge amplifiers and TLV320ADC6140/1'
    'Charge amplifiers and TLV320ADC6140/1',   'adc/1'
    });
gate = sprintf(['function g = gate(tOn,len,slotFrames)\n%%#codegen\n' ...
    '%% 1 while the pinger is on: from sample tOn(k) of slot k, for len samples. Frames of 96 samples.\n' ...
    'persistent n; if isempty(n), n = 0; end\n' ...
    'k = min(floor(n/slotFrames)+1,numel(tOn)); t = mod(n,slotFrames)*96+(0:95)'';\n' ...
    'g = double(t>=tOn(k) & t<tOn(k)+len); n = n+1;\n']);
table = sprintf(['function [d,M] = paths(D,A,slotFrames)\n%%#codegen\n' ...
    '%% Delays (samples) and levels of the current ping: row k of the tables D and A, columns = hydrophone 1 paths, hydrophone 2 paths, ...\n' ...
    'persistent n; if isempty(n), n = 0; end\n' ...
    'k = min(floor(n/slotFrames)+1,size(D,1)); n = n+1;\n' ...
    'q = size(D,2)/4; d = D(k,:); M = zeros(4*q,4);\n' ...
    'for h = 1:4, for j = 1:q, M((h-1)*q+j,h) = A(k,(h-1)*q+j); end, end\n']);
hop = sprintf(['function y = hopper(dwell,seed)\n%%#codegen\n' ...
    '%% Frequency-hopping tones in 50-65 kHz, one new frequency every dwell samples, continuous phase, frames of 96 samples at 384 kHz.\n' ...
    'persistent ph f c; if isempty(ph), ph = 0; f = 57e3; c = 0; rng(seed); end\n' ...
    'y = zeros(96,1);\nfor i = 1:96\n  if c == 0, f = 50e3+15e3*rand; c = dwell; end\n' ...
    '  ph = mod(ph+2*pi*f/384e3,2*pi); y(i) = cos(ph); c = c-1;\nend\n']);

% --- pinger: gated tone through the transducer resonance (this makes the ring-up)
s = [m '/Pinger']; pinger_source(s,'PS.f','PS.tOn','PS.Hb','PS.Ha',gate);

% --- pool
s = [m '/Pool: 40 sound paths to 4 hydrophones']; propagate(s,'PS.D','PS.A',table);

% --- second pinger
s = [m '/Second pinger']; pinger_source(s,'PS.f2','PS.t2','PS.Hb2','PS.Ha2',gate,'src');
propagate(s,'PS.D2','PS.A2',table,'src');

% --- modems of other teams
s = [m '/Other teams'' modems'];
add_block('dspsrcs4/Random Source',[s '/Noise for M16'],'SrcType','Gaussian','MeanVal','0', ...
    'VarVal','1','SampTime','1/PS.fs','SampFrame','PS.frame','Position',[20 30 100 70]);
add_block([lib 'Discrete/Discrete FIR Filter'],[s '/M16 band 54.6-62.4 kHz'],'Coefficients', ...
    'PS.hM16','InputProcessing','Columns as channels (frame based)','Position',[140 30 240 70]);
add_block([lib 'Math Operations/Gain'],[s '/M16 level'],'Gain','PS.gM16*ones(1,4)', ...
    'Multiplication','Matrix(u*K)','Position',[280 30 340 70]);
add_block('dspsigops/Variable Fractional Delay',[s '/M16 direction'],'modeActive','Farrow', ...
    'FarrowL','4','dmax','PS.dmax','Position',[400 30 480 90]);
add_block([lib 'Sources/Constant'],[s '/M16 delays'],'Value','PS.dM16','VectorParams1D','off', ...
    'Position',[280 100 340 120]);
fcn(s,'Hopping modem',hop,[20 200 140 260]);
add_block([lib 'Sources/Constant'],[s '/dwell'],'Value','PS.dwell','Position',[-80 200 -20 220]);
add_block([lib 'Sources/Constant'],[s '/seed'],'Value','PS.seed','Position',[-80 240 -20 260]);
add_block([lib 'Math Operations/Gain'],[s '/hopper level'],'Gain','PS.gFH*ones(1,4)', ...
    'Multiplication','Matrix(u*K)','Position',[280 210 340 250]);
add_block('dspsigops/Variable Fractional Delay',[s '/hopper direction'],'modeActive','Farrow', ...
    'FarrowL','4','dmax','PS.dmax','Position',[400 200 480 260]);
add_block([lib 'Sources/Constant'],[s '/hopper delays'],'Value','PS.dFH','VectorParams1D','off', ...
    'Position',[280 270 340 290]);
add_block([lib 'Math Operations/Add'],[s '/sum'],'Inputs','++','Position',[540 100 570 180]);
wire(s,{
    'Noise for M16/1',          'M16 band 54.6-62.4 kHz/1'
    'M16 band 54.6-62.4 kHz/1', 'M16 level/1'
    'M16 level/1',              'M16 direction/1'
    'M16 delays/1',             'M16 direction/2'
    'dwell/1',                  'Hopping modem/1'
    'seed/1',                   'Hopping modem/2'
    'Hopping modem/1',          'hopper level/1'
    'hopper level/1',           'hopper direction/1'
    'hopper delays/1',          'hopper direction/2'
    'M16 direction/1',          'sum/1'
    'hopper direction/1',       'sum/2'
    'sum/1',                    'pm/1'
    });

% --- pool noise, independent at each hydrophone
s = [m '/Pool noise'];
add_block('dspsrcs4/Random Source',[s '/Noise'],'SrcType','Gaussian','MeanVal','zeros(1,4)', ...
    'VarVal','PS.sigma^2*ones(1,4)','SampTime','1/PS.fs','SampFrame','PS.frame', ...
    'Position',[40 40 140 80]);
wire(s,{'Noise/1','pn/1'});

% --- hydrophone, charge amplifier, converter
s = [m '/Charge amplifiers and TLV320ADC6140'];
add_block([lib 'Math Operations/Gain'],[s '/TC4013, -211 dB re 1 V per uPa'],'Gain','PS.sens', ...
    'Position',[60 40 140 80]);
add_block([lib 'Math Operations/Gain'],[s '/Charge amplifier'],'Gain','PS.gfe', ...
    'Position',[180 40 240 80]);
add_block([lib 'Discrete/Discrete Filter'],[s '/High-pass 10 kHz'],'Numerator','PS.Bhp', ...
    'Denominator','PS.Ahp','InputProcessing','Columns as channels (frame based)', ...
    'Position',[280 40 360 80]);
add_block([lib 'Math Operations/Gain'],[s '/Full scale 2 Vrms'],'Gain','1/PS.fsv', ...
    'Position',[400 40 460 80]);
add_block('dspmlti4/FIR Decimation',[s '/Converter filter, 384 to 192 kHz'],'FilterSource', ...
    'Dialog parameters','h','PS.hadc','D','2','Position',[500 40 600 80]);
add_block([lib 'Discontinuities/Quantizer'],[s '/24-bit quantiser'],'QuantizationInterval', ...
    '2^-23','Position',[640 40 700 80]);
add_block([lib 'Discontinuities/Saturation'],[s '/Clip'],'UpperLimit','1-2^-23','LowerLimit','-1', ...
    'Position',[740 40 790 80]);
add_block([lib 'Math Operations/Gain'],[s '/Integer code'],'Gain','2^23','Position',[830 40 880 80]);
add_block([lib 'Signal Attributes/Data Type Conversion'],[s '/int32'],'OutDataTypeStr','int32', ...
    'RndMeth','Nearest','Position',[920 40 970 80]);
wire(s,{
    'pressure/1',                         'TC4013, -211 dB re 1 V per uPa/1'
    'TC4013, -211 dB re 1 V per uPa/1',   'Charge amplifier/1'
    'Charge amplifier/1',                 'High-pass 10 kHz/1'
    'High-pass 10 kHz/1',                 'Full scale 2 Vrms/1'
    'Full scale 2 Vrms/1',                'Converter filter, 384 to 192 kHz/1'
    'Converter filter, 384 to 192 kHz/1', '24-bit quantiser/1'
    '24-bit quantiser/1',                 'Clip/1'
    'Clip/1',                             'Integer code/1'
    'Integer code/1',                     'int32/1'
    'int32/1',                            'adc/1'
    });
Simulink.BlockDiagram.arrangeSystem(m);
for q = find_system(m,'SearchDepth',1,'BlockType','SubSystem').'
    Simulink.BlockDiagram.arrangeSystem(q{1});
end
save_system(m,fullfile(here,[m '.slx'])); close_system(m,0);
end

function sub(m,name,pos,in,out)
b = [m '/' name]; add_block('simulink/Ports & Subsystems/Subsystem',b,'Position',pos);
Simulink.SubSystem.deleteContents(b);
for k = 1:numel(in)
    add_block('simulink/Sources/In1',[b '/' in{k}],'Position',[-150 50+60*k -120 64+60*k]);
end
for k = 1:numel(out)
    add_block('simulink/Sinks/Out1',[b '/' out{k}],'Position',[1100 50+60*k 1130 64+60*k]);
end
end

function wire(s,L), for k = 1:size(L,1), add_line(s,L{k,1},L{k,2},'autorouting','smart'); end, end

function fcn(s,name,code,pos)
b = [s '/' name]; add_block('simulink/User-Defined Functions/MATLAB Function',b,'Position',pos);
c = find(sfroot,'-isa','Stateflow.EMChart','Path',b); c.Script = code;
end

function pinger_source(s,f,tOn,Hb,Ha,gate,~)
% gated tone -> 2nd-order resonance; connected to the output port of the subsystem unless a seventh
% argument is given
fcn(s,'Ping gate',gate,[-60 40 40 100]);
add_block('simulink/Sources/Constant',[s '/On time in each slot'],'Value',tOn, ...
    'Position',[-180 30 -110 50]);
add_block('simulink/Sources/Constant',[s '/Ping length'],'Value','PS.len', ...
    'Position',[-180 60 -110 80]);
add_block('simulink/Sources/Constant',[s '/Frames per slot'],'Value','PS.slotFrames', ...
    'Position',[-180 90 -110 110]);
add_block('dspsrcs4/Sine Wave',[s '/Pinger tone'],'Frequency',f,'Amplitude','1','OutComplex', ...
    'Real','SampleTime','1/PS.fs','SamplesPerFrame','PS.frame','Position',[-60 130 40 170]);
add_block('simulink/Math Operations/Product',[s '/Ping'],'Position',[80 70 110 110]);
add_block('simulink/Discrete/Discrete Filter',[s '/Transducer ring-up'],'Numerator',Hb, ...
    'Denominator',Ha,'InputProcessing','Columns as channels (frame based)', ...
    'Position',[150 70 230 110]);
wire(s,{
    'On time in each slot/1', 'Ping gate/1'
    'Ping length/1',          'Ping gate/2'
    'Frames per slot/1',      'Ping gate/3'
    'Ping gate/1',            'Ping/1'
    'Pinger tone/1',          'Ping/2'
    'Ping/1',                 'Transducer ring-up/1'
    });
if nargin<7
    o = find_system(s,'SearchDepth',1,'BlockType','Outport'); n = get_param(o{1},'Name');
    add_line(s,'Transducer ring-up/1',[n '/1'],'autorouting','smart');
end
end

function propagate(s,D,A,table,~)
% one tone, many paths: delay every path exactly (Farrow interpolation), then add the paths of each
% hydrophone.
% With a fifth argument the tone comes from pinger_source in the same subsystem, otherwise from its
% input port.
% The delays run only while the pinger has sounded within the longest delay; the rest of the time
% their output is zero anyway.
fcn(s,'Paths of this ping',table,[-60 220 60 300]);
add_block('simulink/Sources/Constant',[s '/Delay table'],'Value',D,'Position',[-180 210 -110 230]);
add_block('simulink/Sources/Constant',[s '/Level table'],'Value',A,'Position',[-180 250 -110 270]);
add_block('simulink/Sources/Constant',[s '/Frames per slot '],'Value','PS.slotFrames', ...
    'Position',[-180 290 -110 310]);
fcn(s,'Sound in the water',sprintf(['function on = active(x,dmax)\n%%#codegen\n' ...
    '%% 1 while the pinger has sounded within the last dmax samples (plus one frame)\n' ...
    'persistent n; if isempty(n), n = 1e9; end\n' ...
    'if any(abs(x)>1e-6), n = 0; else, n = n+numel(x); end\non = double(n<=dmax+2*numel(x));\n']),[60 0 160 40]);
add_block('simulink/Sources/Constant',[s '/Longest delay'],'Value','PS.dmax', ...
    'Position',[-60 10 0 30]);
e = [s '/Echoes'];
add_block('simulink/Ports & Subsystems/Enabled Subsystem',e,'Position',[280 60 460 160]);
Simulink.SubSystem.deleteContents(e);
for k = {'ping',1;'delays',2;'levels',3}.'
    add_block('simulink/Sources/In1',[e '/' k{1}],'Port',num2str(k{2}), ...
        'Position',[20 40*k{2} 50 40*k{2}+14]);
end
add_block('simulink/Ports & Subsystems/Enable',[e '/Enable'],'StatesWhenEnabling','held', ...
    'Position',[200 -40 220 -20]);
add_block('simulink/Sinks/Out1',[e '/sum'],'OutputWhenDisabled','reset','InitialOutput','0', ...
    'Position',[700 60 730 74]);
add_block('simulink/Math Operations/Gain',[e '/One copy per path'], ...
    'Gain',['ones(1,size(' D ',2))'],'Multiplication','Matrix(u*K)','Position',[120 30 180 70]);
add_block('dspsigops/Variable Fractional Delay',[e '/Travel time'],'modeActive','Farrow', ...
    'FarrowL','4','dmax','PS.dmax','Position',[260 40 340 100]);
add_block('simulink/Math Operations/Product',[e '/Level and sum'],'Multiplication','Matrix(*)', ...
    'Position',[420 50 450 110]);
wire(e,{
    'ping/1',              'One copy per path/1'
    'One copy per path/1', 'Travel time/1'
    'delays/1',            'Travel time/2'
    'Travel time/1',       'Level and sum/1'
    'levels/1',            'Level and sum/2'
    'Level and sum/1',     'sum/1'
    });
if nargin<5
    i = find_system(s,'SearchDepth',1,'BlockType','Inport');
    from = [get_param(i{1},'Name') '/1'];
else
    from = 'Transducer ring-up/1';
end
o = find_system(s,'SearchDepth',1,'BlockType','Outport'); n = get_param(o{1},'Name');
wire(s,{
    'Delay table/1',        'Paths of this ping/1'
    'Level table/1',        'Paths of this ping/2'
    'Frames per slot /1',   'Paths of this ping/3'
    from,                   'Echoes/1'
    'Paths of this ping/1', 'Echoes/2'
    'Paths of this ping/2', 'Echoes/3'
    from,                   'Sound in the water/1'
    'Longest delay/1',      'Sound in the water/2'
    'Echoes/1',             [n '/1']
    });
add_line(s,'Sound in the water/1','Echoes/Enable','autorouting','smart');
end
