function runSmoke()
%RUNSMOKE Run the CPU-only checks from a source checkout with base MATLAB.
% T30 requires Simulink and T61–70 exercise the interactive dashboard.
runTests([1:29 31:60 71:88]);
runV3Tests(false);
runV4Tests(false);
end
