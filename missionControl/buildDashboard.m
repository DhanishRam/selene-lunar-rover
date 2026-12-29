function buildDashboard()
%BUILDDASHBOARD Recreate the editable App Designer host on MATLAB R2026b.
% This build step uses release-specific App Designer serialization services.
% The generated app and the console itself use ordinary runtime UI APIs.
folder=fileparts(mfilename('fullpath'));
target=fullfile(folder,'SeleneDashboard.mlapp');
source=fileread(fullfile(folder,'SeleneDashboard.m.txt'));
f=uifigure('Visible','off','Position',[80 90 1230 780],...
    'Color',[.04 .07 .11],'Name','SELENE  /  Mission Control');
cleanup=onCleanup(@()delete(f));
station=uipanel(f,'Position',[1 1 1230 780],'BorderType','none','BackgroundColor',f.Color);
designName(f,'UIFigure');
designName(station,'Station');
writer=appdesigner.internal.serialization.MLAPPSerializer(target,f);
writer.OverwriteTargetFile=true;
writer.MatlabCodeText=source;
lines=splitlines(string(source));
edit=find(contains(lines,'properties (Access = public)'),1,'last');
start=find(contains(lines,'function startupFcn(app)'));
writer.EditableSectionCode=cellstr(lines(edit:edit+2));
writer.StartupCallback=struct('Name','startupFcn','Code',{cellstr(lines(start+1:start+3))});
writer.save();
% Confirm that the design model is loadable, including its startup code.
rehash
reader=appdesigner.internal.serialization.MLAPPDeserializer(target,{});
model=reader.getAppData();
fig=model.components.UIFigure;
closeDesign=onCleanup(@()delete(fig));
assert(strcmp(fig.Children(1).DesignTimeProperties.CodeName,'Station'));
assert(strcmp(model.code.StartupCallback.Name,'startupFcn'));
appdesigner.internal.application.getComponentAdapterMap();
[status,design]=appdesigner.internal.application.loadApp(target);
assert(strcmp(status.Status,'success') && isempty(design.ErroredComponents.CodeNames));
assert(strcmp(design.ComponentData.Children.PropertyValues.CodeName,'Station'));
end

function designName(component,name)
if ~isprop(component,'DesignTimeProperties')
    addprop(component,'DesignTimeProperties');
end
component.DesignTimeProperties=struct('CodeName',name,'GroupId','','ComponentCode',{{}},...
    'ImageRelativePath','','DirtyProps',struct());
end
