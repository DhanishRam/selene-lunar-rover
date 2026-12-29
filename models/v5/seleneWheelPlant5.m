function seleneWheelPlant5(block)
%SELENEWHEELPLANT5 Level-2 MATLAB S-function, Normal simulation mode only.
% Physical truth at output 2 is isolated from the feedback channel (port 1).
block.NumDialogPrms=2;
block.DialogPrmsTunable={'Nontunable','Nontunable'};
block.NumInputPorts=1;block.NumOutputPorts=2;
block.SetPreCompPortInfoToDefaults;
block.InputPort(1).Dimensions=2;
block.InputPort(1).DirectFeedthrough=false;
block.OutputPort(1).Dimensions=2;
block.OutputPort(2).Dimensions=29;
block.SampleTimes=[.05 0];
block.SimStateCompliance='DefaultSimState';
block.RegBlockMethod('PostPropagationSetup',@work);
block.RegBlockMethod('InitializeConditions',@initial);
block.RegBlockMethod('Outputs',@output);
block.RegBlockMethod('Update',@advance);
end

function work(block)
block.NumDworks=1;
block.Dwork(1).Name='plant';
block.Dwork(1).Dimensions=29;
block.Dwork(1).DatatypeID=0;
block.Dwork(1).Complexity='Real';
block.Dwork(1).UsedAsDiscState=true;
end

function initial(block)
block.Dwork(1).Data=v5.roverInitial(block.DialogPrm(2).Data)';
end

function output(block)
s=block.Dwork(1).Data;t=block.CurrentTime;
% Quantised 20 Hz middle encoders and gyro with deterministic test errors.
% The controller never sees simulation position, grade, friction or ground speed.
enc=.14*mean(round(s([11 14])*100)/100)+.002*sin(23*t);
gyro=s(6)+.001+.0025*sin(17*t+.7);
block.OutputPort(1).Data=[enc;gyro];
block.OutputPort(2).Data=s;
end

function advance(block)
s=block.Dwork(1).Data';
s=v5.roverStep(s,block.DialogPrm(1).Data,block.InputPort(1).Data,.05);
block.Dwork(1).Data=s';
end
