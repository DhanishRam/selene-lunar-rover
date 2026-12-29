function filename = exportReplay4(logs,labels,filename)
%EXPORTREPLAY4 Write recorded missions for the offline viewer in docs/.
% exportReplay4({q1,q2},{'Double detour','Protective stop'})
% The optional third argument redirects the export, e.g. to a temporary file.
if nargin<3
    filename=fullfile(fileparts(mfilename('fullpath')),'docs','telemetry.js');
end
labels=string(labels);
assert(iscell(logs) && ~isempty(logs) && numel(labels)==numel(logs) ...
    && all(strlength(strip(labels(:)))>0),'Supply one label per mission log.');
missions=cell(1,numel(logs));
for k=1:numel(logs)
    missions{k}=recording(logs{k},labels(k));
end
% A local script also loads under file://, where fetch() is often unavailable.
payload=['window.SELENE_REPLAYS = ' jsonencode(missions) ';' newline];
bytes=unicode2native(payload,'UTF-8');
[fid,message]=fopen(filename,'wb');
assert(fid>=0,'Unable to open replay file. %s',message);
closeFile=onCleanup(@()fclose(fid));
assert(fwrite(fid,bytes,'uint8')==numel(bytes),'Incomplete replay export.');
end

function r=recording(q,label)
c=q.config; m=q.map; n=numel(q.t);
assert(n>1 && all(abs(q.t(:)-(1:n)'*c.dt)<1e-8),'Expected regular post-motion samples.');
r.label=label;
r.seed=c.seed;
r.revision=c.revision;
r.dt=c.dt;
r.capacity=c.capacity;
r.startWh=c.startWh;
r.reserve=c.reserve;
r.outcome=q.summary.outcome;
r.start=m.start;
r.goal=m.goal;
r.z=round(m.z,4);
r.blocked=double(m.blocked);
margin=repmat(c.margin,n,1);
if isfield(q,'margin'),margin(:)=q.margin(:);end
% Each row represents the end of one original tick. Position (m), heading
% (rad), energy (Wh), power (W), encoder speed (m/s), swept gap (m),
% required margin (m) and the held alarm flag remain time aligned.
rows=[q.estimate(:,1:3) q.truth(:,1:3) q.obs(:,9) q.power(:) ...
      mean(q.obs(:,1:2),2) q.clearance(:) margin q.flags(:,1)];
assert(all(isfinite(rows),'all'),'Nonfinite replay telemetry.');
r.rows=round(rows,6);
r.events=cell(1,numel(q.events));
for j=1:numel(q.events)
    e=q.events(j);
    r.events{j}=struct('tick',round(e.time/c.dt),'mode',e.mode,'reason',e.reason);
end
r.plans=cell(1,numel(q.plans));
for j=1:numel(q.plans)
    p=q.plans(j);
    % Preserve a one-cell scan as [[x,y]], never a flat pair. An empty
    % route invalidates the prior plan while the rover stops to replan.
    plan.tick=round(p.time/c.dt);
    plan.path=num2cell(round(p.path,5),2);
    plan.panel=num2cell(p.panel,2);
    r.plans{j}=plan;
end
end
