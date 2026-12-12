function tr=trackMission(ref,p)
% Independent closed-loop forward simulation, not used by the optimizer.
% States: position, velocity, rotation matrix, body rate, four rotor speeds, SOC.
% RK4 with fixed 0.02 s max step; orthogonalize rotation after each step.
T=ref.t(end); n=ceil(T/0.02)+1; t=linspace(0,T,n)'; dt=t(2)-t(1);
X=zeros(n,23); R=ref.R(:,:,1);
X(1,:)=[ref.pos(1,:) ref.vel(1,:) reshape(R,1,9) ref.rate(1,:) ref.w(1,:) p.soc0];
P=zeros(n,1); V=P; I=P; C=zeros(n,4); duty=C;
% Interpolate reference arrays once, including midpoints for RK stages.
tq=linspace(0,T,2*n-1)';
A=interp1(ref.t,[ref.pos ref.vel ref.acc ref.rate ref.tau],tq,'pchip');
for k=1:n
    x=X(k,:)'; [k1,o]=rhs(x,A(2*k-1,:),p); P(k)=o.power; V(k)=o.voltage; I(k)=o.pack; C(k,:)=o.current'; duty(k,:)=o.duty';
    if k==n, break; end
    k2=rhs(x+dt*k1/2,A(2*k,:),p); k3=rhs(x+dt*k2/2,A(2*k,:),p);
    k4=rhs(x+dt*k3,A(2*k+1,:),p); y=x+dt*(k1+2*k2+2*k3+k4)/6;
    [U,~,W]=svd(reshape(y(7:15),3,3)); M=U*diag([1 1 det(U*W')])*W'; y(7:15)=M(:); X(k+1,:)=y';
end
tr.t=t; tr.pos=X(:,1:3); tr.vel=X(:,4:6); tr.w=X(:,19:22); tr.soc=X(:,23);
tr.power=P; tr.V=V; tr.pack=I; tr.current=C; tr.duty=duty; tr.Wh=trapz(t,P)/3600;
rr=interp1(ref.t,ref.pos,t,'pchip'); tr.error=sqrt(sum((rr-tr.pos).^2,2));
tr.endpoint=norm(tr.pos(end,:)'-p.goal); tr.rms=sqrt(mean(tr.error.^2));
tr.maxError=max(tr.error); tr.finalSpeed=norm(tr.vel(end,:));
end
function [dx,o]=rhs(x,a,p)
pos=x(1:3); v=x(4:6); R=reshape(x(7:15),3,3); w=x(16:18); om=x(19:22); soc=x(23);
rel=v-p.wind; drag=-0.5*p.rho*p.CdA*sqrt(rel'*rel+1e-8)*rel;
ac=a(7:9)'+0.6*(a(1:3)'-pos)+1.4*(a(4:6)'-v);
f=p.mass*(ac+[0;0;p.g])-drag; z=f/max(norm(f),1e-6); yy=cross(z,[1;0;0]); yy=yy/max(norm(yy),1e-6); Rd=[cross(yy,z),yy,z];
E=(Rd'*R-R'*Rd)/2; er=[E(3,2);E(1,3);E(2,1)];
tau=a(13:15)'-diag([0.75 0.75 0.65])*er-diag([0.20 0.20 0.20])*(w-a(10:12)');
F=max(0,dot(f,R(:,3))); cmd=sqrt(min(p.wMax^2,max(p.wMin^2,p.mix\[F;tau])));
cur=max(0,min(p.iMax,(p.Jm*(cmd-om)/0.08+p.kQ*om.^2+p.Bm*om)/p.Kt));
% Enforce bus-dependent voltage/current limits by iterating pack and ESC.
for j=1:5
    vm=p.Rm*cur+p.Ke*om; load=sum(vm.*cur)/p.eta+p.aux; [ib,vb]=batteryPackModel(soc,load,p);
    cur=min(cur,max(0,(vb-p.Ke*om)/p.Rm));
    if ib>p.packMax, cur=cur*(p.packMax/ib); end
end
vm=p.Rm*cur+p.Ke*om; [ib,vb]=batteryPackModel(soc,sum(vm.*cur)/p.eta+p.aux,p);
wrench=p.mix*(om.^2); dpos=v; dv=(R(:,3)*wrench(1)+drag)/p.mass-[0;0;p.g];
S=[0 -w(3) w(2);w(3) 0 -w(1);-w(2) w(1) 0]; dR=R*S;
dw=p.J\(wrench(2:4)-cross(w,p.J*w)); dom=(p.Kt*cur-p.kQ*om.^2-p.Bm*om)/p.Jm;
dx=[dpos;dv;dR(:);dw;dom;-ib/(3600*p.QAh)];
o=struct('power',vb*ib,'voltage',vb,'pack',ib,'current',cur,'duty',vm/max(vb,1e-6));
end
