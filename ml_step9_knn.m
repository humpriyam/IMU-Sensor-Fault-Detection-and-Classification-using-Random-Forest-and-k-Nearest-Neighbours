load('dataset.mat');%F,y,g,names,W,H,Fs
load('model.mat');%random forest mdl, for comparison
cls={'healthy','bias','stuck','drop','noise'};
isTr=g<=190;isVa=g>190 & g<=240;isTe=g>240;%train / validation / test runs

kList=[1 3 5 7 9 15 25];%candidate k
f1v=zeros(size(kList));
for n=1:numel(kList)
    knn=fitcknn(F(isTr,:),y(isTr),'NumNeighbors',kList(n),'Standardize',true, ...
        'Prior','uniform','ClassNames',0:4);%z-scored euclidean kNN
    f1v(n)=macroF1(y(isVa),predict(knn,F(isVa,:)));
    fprintf('k = %2d   validation macro-F1 = %.3f\n',kList(n),f1v(n));
end
[~,b]=max(f1v);kBest=kList(b);
fprintf('best k = %d\n',kBest);

knn=fitcknn(F(g<=240,:),y(g<=240),'NumNeighbors',kBest,'Standardize',true, ...
    'Prior','uniform','ClassNames',0:4);%retrain on runs 1-240
tic;ypK=predict(knn,F(isTe,:));tK=toc;
tic;ypR=predict(mdl,F(isTe,:));tR=toc;
yte=y(isTe);

[f1K,pK,rK]=macroF1(yte,ypK);
[f1R,pR,rR]=macroF1(yte,ypR);
fprintf('\n%-8s %14s %14s\n','class','kNN rec / F1','RF rec / F1');
for c=1:5
    fK=2*pK(c)*rK(c)/(pK(c)+rK(c));fR=2*pR(c)*rR(c)/(pR(c)+rR(c));
    fprintf('%-8s %6.3f / %.3f %6.3f / %.3f\n',cls{c},rK(c),fK,rR(c),fR);
end
fprintf('macro-F1  kNN %.3f   RF %.3f\n',f1K,f1R);
fprintf('predict time for %d windows: kNN %.3f s, RF %.3f s\n',numel(yte),tK,tR);

figure('Name','kNN confusion');
confusionchart(categorical(yte,0:4,cls),categorical(ypK,0:4,cls),'RowSummary','row-normalized');
title(sprintf('kNN (k = %d), test runs 241-300',kBest));
save('model_knn.mat','knn','kBest','names','W','H','Fs');

function [m,prec,rec]=macroF1(yt,yp)
C=confusionmat(yt,yp,'Order',0:4);%rows true, columns predicted
TP=diag(C);
prec=TP./max(sum(C,1)',1);rec=TP./max(sum(C,2),1);%max(...,1) avoids 0/0
f1=2*prec.*rec./max(prec+rec,eps);
m=mean(f1);
end