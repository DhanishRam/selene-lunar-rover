function alert=ruleDetector(f,previous,c)
threshold=c.entry;
if previous,threshold=c.exit;end
alert=f(1)>.15 && (f(4)>.072 || f(8)>.158 || (f(5)<1.3 && ~f(7) && f(6)>threshold));
end
