function [F,y,tw,names]=extractFeatures(Xf,X,lab,t,W,H,M)
%Xf:faulty N x 6, X:healthy N x 6, lab:N x 1 sample labels, t:time (s)
%W:window length (samples), H:hop (samples), M:N x 3 magnetometer (uT), never faulted
a=Xf(:,1:3);w=Xf(:,4:6);%accel (g), gyro (rad/s)
phi=atan2(a(:,2),a(:,3));%roll from accel (rad)
th=atan2(-a(:,1),sqrt(a(:,2).^2+a(:,3).^2));%pitch from accel (rad)
hx=M(:,1).*cos(th)+sin(th).*(M(:,2).*sin(phi)+M(:,3).*cos(phi));%tilt-compensated mag
hy=M(:,2).*cos(phi)-M(:,3).*sin(phi);
psi=atan2(-hy,hx);%yaw from mag (rad)
thc=max(min(th,deg2rad(85)),-deg2rad(85));%keep pitch away from +-90 deg
phiD=w(:,1)+sin(phi).*tan(thc).*w(:,2)+cos(phi).*tan(thc).*w(:,3);%Euler rates from gyro
thD=cos(phi).*w(:,2)-sin(phi).*w(:,3);
psiD=(sin(phi).*w(:,2)+cos(phi).*w(:,3))./cos(thc);
dt=[diff(t);median(diff(t))];%sample periods (s)
Ig=[0 0 0;cumsum([phiD thD psiD].*dt)];%integrated gyro angles, Ig(k)=sum of first k-1 steps
Aa=unwrap([phi th psi]);%continuous accel/mag angles

N=size(Xf,1);
starts=1:H:N-W+1;%first sample of each window
nw=numel(starts);
F=zeros(nw,30);y=zeros(nw,1);tw=zeros(nw,1);
for k=1:nw
    i=starts(k):starts(k)+W-1;%samples in this window
    S=Xf(i,:);D=diff(S);
    mu=mean(S);sd=std(S);%mean and spread per axis
    z=mean(abs(D)<1e-6);%fraction of unchanged samples
    J=max(abs(D));%largest jump
    an=vecnorm(S(:,1:3),2,2);%|a| (g)
    gn=vecnorm(S(:,4:6),2,2);%|w| (rad/s)
    Tw=t(i(end))-t(i(1));%window duration (s)
    r=abs((Aa(i(end),:)-Aa(i(1),:))-(Ig(i(end),:)-Ig(i(1),:)))/Tw;%gyro vs accel/mag disagreement (rad/s)
    F(k,:)=[mu sd z J mean(abs(an-1)) min(an) mean(gn) r];
    tw(k)=t(i(end));%window end time
    lf=lab(i);lf=lf(lf>0);%faulty samples in window
    if isempty(lf)
        y(k)=0;%healthy
    elseif numel(lf)>=W/2
        effect=max(abs(S-X(i,:)),[],'all');%how much the fault changed the data
        if effect>0.01,y(k)=mode(lf);else,y(k)=0;end%invisible fault = healthy
    else
        y(k)=-1;%mixed window, not used
    end
end
ax={'ax','ay','az','gx','gy','gz'};
names=[strcat('mu_',ax) strcat('sd_',ax) strcat('z_',ax) strcat('J_',ax) {'aNormErr','aNormMin','gNormMean','rRoll','rPitch','rYaw'}];
end