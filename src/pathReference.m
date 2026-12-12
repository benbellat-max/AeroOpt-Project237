function r=pathReference(q,s,p)
% q=[T/75, six dimensionless path coefficients]. Endpoint derivatives
% through order four vanish; two independent free 3-D shape functions.
s=s(:); T=75*q(1); a=reshape(q(2:7),3,2)*20;
[r.pos,r.vel,r.acc,j,sp]=kin(s,T,a,p);
u=r.vel-p.wind'; n=sqrt(sum(u.^2,2)+1e-8); nd=sum(u.*r.acc,2)./n;
ndd=(sum(r.acc.^2+u.*j,2)-nd.^2)./n;
k=0.5*p.rho*p.CdA;
f=p.mass*(r.acc+[0 0 p.g])+k*n.*u;
fd=p.mass*j+k*(nd.*u+n.*r.acc);
fdd=p.mass*sp+k*(ndd.*u+2*nd.*r.acc+n.*j);
[z,zd,zdd]=unitDerivatives(f,fd,fdd);
head=repmat([1 0 0],numel(s),1);
[y,yd,ydd]=unitDerivatives(cross(z,head,2),cross(zd,head,2),cross(zdd,head,2));
x=cross(y,z,2); xd=cross(yd,z,2)+cross(y,zd,2);
xdd=cross(ydd,z,2)+2*cross(yd,zd,2)+cross(y,zdd,2);
nn=numel(s); r.R=zeros(3,3,nn); r.F=sqrt(sum(f.^2,2)); r.rate=zeros(nn,3); r.alpha=zeros(nn,3); r.tau=zeros(nn,3); r.w2=zeros(nn,4);
for ii=1:nn
    M=[x(ii,:)' y(ii,:)' z(ii,:)']; Md=[xd(ii,:)' yd(ii,:)' zd(ii,:)']; Mdd=[xdd(ii,:)' ydd(ii,:)' zdd(ii,:)'];
    W=M'*Md; A=Md'*Md+M'*Mdd; w=vee((W-W')/2); alpha=vee((A-A')/2);
    tau=p.J*alpha+cross(w,p.J*w);
    r.R(:,:,ii)=M; r.rate(ii,:)=w'; r.alpha(ii,:)=alpha'; r.tau(ii,:)=tau';
    r.w2(ii,:)=(p.mix\[r.F(ii);tau])';
end
r.t=s*T; r.tilt=acos(max(-1,min(1,z(:,3))));
end
function [e,ed,edd]=unitDerivatives(v,vd,vdd)
n=max(sqrt(sum(v.^2,2)),1e-9); e=v./n; nd=sum(e.*vd,2);
ed=(vd-e.*nd)./n; ndd=sum(ed.*vd+e.*vdd,2);
edd=(vdd-e.*ndd-2*ed.*nd)./n;
end
function x=vee(A), x=[A(3,2); A(1,3); A(2,1)]; end
function [pos,vel,acc,j,sp]=kin(s,T,a,p)
% 126s^5-420s^6+540s^7-315s^8+70s^9
c=[70 -315 540 -420 126 0 0 0 0 0];
b=1024*conv([-1 5 -10 10 -5 1],[1 0 0 0 0 0]); b2=conv(b,[2 -1]);
C=[zeros(1,2) c; 0 b; b2]; weights=[p.goal-p.start a]';
y=zeros(numel(s),3,5);
for ii=1:3
    cd=C(ii,:);
    for d=1:5, y(:,ii,d)=polyval(cd,s); cd=polyder(cd); end
end
pos=p.start'+y(:,:,1)*weights; vel=y(:,:,2)*weights/T; acc=y(:,:,3)*weights/T^2;
j=y(:,:,4)*weights/T^3; sp=y(:,:,5)*weights/T^4;
end
