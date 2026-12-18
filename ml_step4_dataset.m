T=readtable("data1.csv");
[~,iu]=unique(T.t_s);T=T(iu,:);
t=T.t_s-T.t_s(1);
X=[T.ax_g T.ay_g T.az_g T.gx_rads T.gy_rads T.gz_rads];%healthy signal
M=[T.mx_uT T.my_uT T.mz_uT];%magnetometer, used as clean reference
Fs=1/median(diff(t));
W=round(2*Fs);H=round(W/2);%2 s windows, 50 % overlap

nRuns=300;%number of faulty copies
nSlot=3;%faults per copy (one per slot)
slot=t(end)/nSlot;%slot length (s)
rng(42);%repeatable dataset
Fc=cell(nRuns,1);yc=Fc;gc=Fc;
tic
for r=1:nRuns
    Xf=X;lab=zeros(size(t));
    for s=1:nSlot
        type=randi(4);ax=randi(6);%random fault type and axis
        dur=3+5*rand;%3-8 s
        t0=(s-1)*slot+rand*(slot-dur);%start inside this slot
        switch type
            case 1,mag=(0.05+0.25*rand)*sign(randn);%bias +/-
            case 2,mag=0;%stuck
            case 3,mag=0.2+0.6*rand;%drop probability
            case 4
                if ax<=3,mag=0.03+0.12*rand;else,mag=0.05+0.15*rand;end%noise sigma
        end
        [Xf,l]=injectFault(Xf,t,type,ax,t0,dur,mag);
        lab=max(lab,l);
    end
    [F,y]=extractFeatures(Xf,X,lab,t,W,H,M);
    keep=y>=0;%drop mixed windows
    Fc{r}=F(keep,:);yc{r}=y(keep);gc{r}=r*ones(nnz(keep),1);
end
F=cell2mat(Fc);y=cell2mat(yc);g=cell2mat(gc);
[~,~,~,names]=extractFeatures(X,X,zeros(size(t)),t,W,H,M);%feature names
fprintf('built in %.1f s: %d windows, %d features\n',toc,size(F,1),size(F,2));

cls={'healthy','bias','stuck','drop','noise'};
cnt=histcounts(y,-0.5:1:4.5);
for c=1:5,fprintf('%-8s %6d  (%.1f %%)\n',cls{c},cnt(c),100*cnt(c)/numel(y));end
save('dataset.mat','F','y','g','names','W','H','Fs');%used by ml_step5_train