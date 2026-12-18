load('dataset.mat');%F,y,g,names,W,H,Fs
cls={'healthy','bias','stuck','drop','noise'};
isTest=g>240;%runs 241-300 for testing
Ftr=F(~isTest,:);ytr=y(~isTest);
Fte=F(isTest,:);yte=y(isTest);
fprintf('train %d windows, test %d windows\n',numel(ytr),numel(yte));

rng(1);
tic
mdl=fitcensemble(Ftr,ytr,'Method','Bag','NumLearningCycles',100, ...
    'Learners',templateTree('Reproducible',true),'Prior','uniform', ...
    'PredictorNames',names,'ClassNames',0:4);%random forest, classes weighted equally
fprintf('trained in %.1f s\n',toc);

yp=predict(mdl,Fte);
C=confusionmat(yte,yp,'Order',0:4);%rows true, columns predicted
TP=diag(C);
prec=TP./sum(C,1)';rec=TP./sum(C,2);f1=2*prec.*rec./(prec+rec);
fprintf('\n%-8s %9s %7s %6s\n','class','precision','recall','F1');
for c=1:5,fprintf('%-8s %9.3f %7.3f %6.3f\n',cls{c},prec(c),rec(c),f1(c));end
fprintf('accuracy %.3f   macro-F1 %.3f\n',sum(TP)/sum(C(:)),mean(f1));

figure('Name','confusion');
confusionchart(categorical(yte,0:4,cls),categorical(yp,0:4,cls),'RowSummary','row-normalized');
title('test runs 241-300');

imp=oobPermutedPredictorImportance(mdl);%how much each feature matters
[s,o]=sort(imp,'descend');
figure('Name','importance');
barh(s(10:-1:1));yticklabels(strrep(names(o(10:-1:1)),'_','\_'));xlabel('OOB permutation importance');grid on
title('top 10 features');

save('model.mat','mdl','names','W','H','Fs');%used later for testing on new data