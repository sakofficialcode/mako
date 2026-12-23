function [R, A] = fx_setup()
%FX_SETUP  Paths: R is this folder (acoustics-fpga), A the MATLAB design it implements (acoustics-system, next to it).
R = fileparts(fileparts(mfilename('fullpath')));
A = fullfile(fileparts(R), 'acoustics-system');
addpath(fullfile(R,'model'), A, fullfile(A,'sim'), fullfile(A,'dsp'), fullfile(A,'modem'), fullfile(A,'validate'));
end
