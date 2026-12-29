function seleneBus5(b)
%SELENEBUS5 Discrete, normal-mode MATLAB adapter. No algebraic feedthrough.
b.NumDialogPrms=0;b.NumInputPorts=1;b.NumOutputPorts=1;
b.SetPreCompPortInfoToDefaults;
b.InputPort(1).Dimensions=21;b.InputPort(1).DirectFeedthrough=false;
b.OutputPort(1).Dimensions=10;b.SampleTimes=[.05 0];
b.SimStateCompliance='DisallowSimState';
b.RegBlockMethod('PostPropagationSetup',@work);
b.RegBlockMethod('InitializeConditions',@init);
b.RegBlockMethod('Outputs',@outputs);
b.RegBlockMethod('Update',@update);
end
function work(b)
b.NumDworks=1;b.Dwork(1).Name='heldCommand';b.Dwork(1).Dimensions=10;
b.Dwork(1).DatatypeID=0;b.Dwork(1).Complexity='Real';b.Dwork(1).UsedAsDiscState=true;
end
function init(b)
b.Dwork(1).Data=zeros(10,1);
end
function outputs(b)
b.OutputPort(1).Data=b.Dwork(1).Data;
end
function update(b)
bus=get_param(b.BlockHandle,'UserData');
b.Dwork(1).Data=bus.update(b.CurrentTime,b.InputPort(1).Data(:)');
end
