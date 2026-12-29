function n=sensorNoise(seed,count)
% Columns are independent and indexed by simulation tick, even on dropout.
n=zeros(count,9);
for j=1:9
    rs=RandStream('mt19937ar','Seed',seed*13+j);
    n(:,j)=randn(rs,count,1);
end
end
