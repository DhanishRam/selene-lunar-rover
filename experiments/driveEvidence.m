function driveEvidence()
folder=campaignFolder('tests');if ~isfolder(folder),mkdir(folder);end
T=checkDrive(30,true);
writetable(T,fullfile(folder,'modelAgreement.csv'),'WriteRowNames',true);
for k=1:3
    f=findall(groot,'type','figure','Name',sprintf('SELENE drive agreement %d',k));
    exportgraphics(f(1),fullfile(folder,sprintf('overlay%d.png',k)),'Resolution',105);close(f(1));
end
end
