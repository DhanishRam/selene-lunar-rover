function result = verifySpin5(file)
%VERIFYSPIN5 Check independent MATLAB inference on recorded sensor rows.
% With no argument, exercise both the nominal and shifted test fixtures.
root = fileparts(mfilename('fullpath'));
if nargin==0
    file = fullfile(root,'portable','fixtures','spin.csv');
end
archive = fullfile(root,'documentation','evidence','v5','slipstudy.json');
s = jsondecode(fileread(archive));
t = readmatrix(file,'NumHeaderLines',1);
assert(size(t,2)==10 && all(isfinite(t),'all'),'Invalid fixture.');
seeds = unique(t(:,1),'stable');
assert(numel(seeds)>=2 && size(t,1)==300*numel(seeds),'Incomplete drive set.');
if nargin==0
    assert(isequal(seeds,[61001;62001]),'Unexpected test fixtures.');
end
worst = 0;
positives = 0;
for seed = seeds'
    rows = t(t(:,1)==seed,:);
    assert(isequal(rows(:,2),(1:300)'),'Drive ticks missing or out of order.');
    inputs = rows(:,3:8);
    [p,alert] = v5.spinPredict(inputs,s.model);
    expected = rows(10:10:end,9:10);
    assert(isequal(double(alert),expected(:,2)),'Mismatched decision.');
    worst = max(worst,max(abs(p-expected(:,1))));
    positives = positives+nnz(alert);
    prefix = v5.spinPredict(inputs(1:105,:),s.model);
    assert(numel(prefix)==10 && all(abs(prefix-p(1:10))<1e-12),'Noncausal result.');
end
assert(worst<1e-10,'Probability mismatch.');
bad = inputs;
bad(2,5) = 1;
caught = false;
try
    v5.spinPredict(bad,s.model);
catch err
    caught = strcmp(err.identifier,'SELENE:spinTime');
end
assert(caught,'Accepted a stale fix.');
result = table(numel(seeds),size(t,1)/10,positives,worst, ...
    'VariableNames',{'drives','decisions','alerts','maxAbsError'});
disp(result);
end
