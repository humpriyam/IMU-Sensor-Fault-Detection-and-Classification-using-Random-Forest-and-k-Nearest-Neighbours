csvFile="data1.csv";%change to data2.csv for the new recording
load('model.mat');%mdl,names,W,H,Fs
T=readtable(csvFile);
[~,iu]=unique(T.t_s);T=T(iu,:);
t=T.t_s-T.t_s(1);
X=[T.ax_g T.ay_g T.az_g T.gx_rads T.gy_rads T.gz_rads];%sensor data as logged
M=[T.mx_uT T.my_uT T.mz_uT];%magnetometer
FsNew=1/median(diff(t));
if abs(FsNew-Fs)/Fs>0.1,warning('Fs %.1f Hz differs from training Fs %.1f Hz',FsNew,Fs);end

[F,~,tw]=extractFeatures(X,X,zeros(size(t)),t,W,H,M);%no labels, real data
yp=predict(mdl,F);%raw prediction per window
ys=yp;%3-window majority vote
for k=2:numel(yp)-1,ys(k)=mode(yp(k-1:k+1));end

cls={'healthy','bias','stuck','drop','noise'};
fprintf('%s: %d windows\n%-8s %5s %7s\n',csvFile,numel(yp),'class','raw','voted');
for c=0:4,fprintf('%-8s %5d %7d\n',cls{c+1},nnz(yp==c),nnz(ys==c));end

figure('Name',"apply "+csvFile);
subplot(3,1,1);plot(t,X(:,1:3));ylabel('acc (g)');legend('ax','ay','az');grid on;title(csvFile,'Interpreter','none')
subplot(3,1,2);plot(t,X(:,4:6));ylabel('gyro (rad/s)');legend('gx','gy','gz');grid on
subplot(3,1,3);plot(tw,yp,'ro','MarkerSize',4);hold on;stairs(tw,ys,'b','LineWidth',1.5);
ylim([-0.5 4.5]);yticks(0:4);yticklabels(cls);xlabel('t (s)');legend('raw','voted');grid on