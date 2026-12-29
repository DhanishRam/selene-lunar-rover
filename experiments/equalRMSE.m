function v=equalRMSE(mses)
if isempty(mses)||any(~isfinite(mses)),v=nan;else,v=sqrt(mean(mses));end
end
