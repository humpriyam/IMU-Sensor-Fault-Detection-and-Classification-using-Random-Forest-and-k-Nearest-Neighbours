function [Xf,lab]=injectFault(X,t,type,ax,t0,dur,mag)
%X:N x 6 [ax ay az gx gy gz], t:N x 1 time (s)
%type:1 bias,2 stuck,3 drop,4 noise; ax:column 1..6; t0,dur:start and length (s); mag:see table
Xf=X;%faulty copy
lab=zeros(size(X,1),1);%0 = healthy
idx=find(t>=t0 & t<t0+dur);%samples inside the fault interval
if isempty(idx),return;end
n=numel(idx);
switch type
    case 1
        Xf(idx,ax)=X(idx,ax)+mag;%constant offset
    case 2
        Xf(idx,ax)=X(idx(1),ax);%frozen at first value
    case 3
        cols=3*(ceil(ax/3)-1)+(1:3);%all 3 axes of that sensor
        m=rand(n,1)<mag;%which samples are lost
        Xf(idx(m),cols)=0;%failed read returns zeros
    case 4
        Xf(idx,ax)=X(idx,ax)+mag*randn(n,1);%extra white noise
end
lab(idx)=type;%label every sample in the interval
end