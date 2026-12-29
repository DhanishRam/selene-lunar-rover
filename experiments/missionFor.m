function c=missionFor(row,model)
method=char(row.policy);
if row.split=="extension",method='C';end
c=seleneConfig(row.seed,char(row.condition),method,row.rep);
c.key=char(row.key);c.revision=char(row.version);
if row.split=="extension"
    c.detector=char(row.policy);
    if row.policy=="tree",c.model=model;end
end
assert(c.noiseSeed==row.noise);
end
