%% ml_step1_inspect.m
T=readtable("data1.csv");%load the logged data
[~,iu]=unique(T.t_s);T=T(iu,:);%remove duplicate timestamps
t=T.t_s-T.t_s(1);%time from 0 (s)
dt=diff(t);
Fs=1/median(dt);%measured sample rate (Hz)
fprintf('%d samples, %.1f s, Fs = %.1f Hz, gaps(>1.5Ts) = %d\n',height(T),t(end),Fs,nnz(dt>1.5/Fs));

A=[T.ax_g T.ay_g T.az_g];%accel (g)
G=[T.gx_rads T.gy_rads T.gz_rads];%gyro (rad/s)
aNorm=vecnorm(A,2,2);%|a| should be ~1 g when still
gNorm=vecnorm(G,2,2);%|w| rad/s

win=round(0.5*Fs);%0.5 s moving window
still=movstd(aNorm,win)<0.02 & movmean(gNorm,win)<0.05;%still detector
fprintf('still: %.1f %%   moving: %.1f %%\n',100*mean(still),100*mean(~still));

figure('Name','data1 inspect');
subplot(3,1,1);plot(t,A);ylabel('acc (g)');legend('ax','ay','az');grid on
subplot(3,1,2);plot(t,G);ylabel('gyro (rad/s)');legend('gx','gy','gz');grid on
subplot(3,1,3);plot(t,aNorm);hold on;area(t,still*max(aNorm),'FaceAlpha',0.15,'EdgeColor','none');
ylabel('|a| (g)');xlabel('t (s)');legend('|a|','still');grid on