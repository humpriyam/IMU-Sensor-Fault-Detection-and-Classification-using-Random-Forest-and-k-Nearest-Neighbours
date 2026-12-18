T=readtable("data1.csv");
[~,iu]=unique(T.t_s);T=T(iu,:);
t=T.t_s-T.t_s(1);
X=[T.ax_g T.ay_g T.az_g T.gx_rads T.gy_rads T.gz_rads];%healthy signal
rng(1);%repeatable random numbers

[X1,l1]=injectFault(X,t,1,5,12,6,0.2);%gy bias +0.2 rad/s, 12-18 s
[X2,l2]=injectFault(X1,t,2,2,28,6,0);%ay stuck, 28-34 s
[X3,l3]=injectFault(X2,t,3,3,44,6,0.4);%accel drop 40 %, 44-50 s
[Xf,l4]=injectFault(X3,t,4,6,76,6,0.15);%gz noise 0.15 rad/s, 76-82 s
lab=max([l1 l2 l3 l4],[],2);%combined label

figure('Name','fault injection test');
subplot(3,1,1);plot(t,Xf(:,1:3));hold on;plot(t,X(:,1:3),'k:');ylabel('acc (g)');grid on
subplot(3,1,2);plot(t,Xf(:,4:6));hold on;plot(t,X(:,4:6),'k:');ylabel('gyro (rad/s)');grid on
subplot(3,1,3);stairs(t,lab,'LineWidth',1.5);ylim([-0.5 4.5]);yticks(0:4);
yticklabels({'healthy','bias','stuck','drop','noise'});xlabel('t (s)');grid on