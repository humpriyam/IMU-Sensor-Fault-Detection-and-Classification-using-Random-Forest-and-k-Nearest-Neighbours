load('model.mat');%mdl,names,W,H,Fs
T=readtable("data1.csv");
[~,iu]=unique(T.t_s);T=T(iu,:);
t=T.t_s-T.t_s(1);
X=[T.ax_g T.ay_g T.az_g T.gx_rads T.gy_rads T.gz_rads];%healthy signal
M=[T.mx_uT T.my_uT T.mz_uT];%magnetometer
rng(7);%new seed, not used in training

[X1,l1]=injectFault(X,t,1,4,11,7,0.1);%small gx bias 0.1 rad/s during roll motion
[X2,l2]=injectFault(X1,t,4,1,44,6,0.06);%ax noise 0.06 g during pitch motion
[Xf,l3]=injectFault(X2,t,2,6,70,6,0);%gz stuck during yaw turn
lab=max([l1 l2 l3],[],2);

[F,y,tw]=extractFeatures(Xf,X,lab,t,W,H,M);
yp=predict(mdl,F);%predicted class per window
ok=y>=0;
fprintf('windows %d, correct %d of %d (%.1f %%), mixed windows %d\n',numel(y),nnz(yp(ok)==y(ok)),nnz(ok),100*mean(yp(ok)==y(ok)),nnz(~ok));

cls={'mixed','healthy','bias','stuck','drop','noise'};
figure('Name','timeline');
subplot(3,1,1);plot(t,Xf(:,1:3));ylabel('acc (g)');legend('ax','ay','az');grid on;title('faulty run (new)')
subplot(3,1,2);plot(t,Xf(:,4:6));ylabel('gyro (rad/s)');legend('gx','gy','gz');grid on
subplot(3,1,3);stairs(tw,y,'k','LineWidth',2);hold on;plot(tw,yp,'ro','MarkerFaceColor','r','MarkerSize',4);
ylim([-1.5 4.5]);yticks(-1:4);yticklabels(cls);xlabel('t (s)');legend('true','predicted');grid on