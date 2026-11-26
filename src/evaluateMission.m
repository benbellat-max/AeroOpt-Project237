function r = evaluateMission(p,T,shape)
% ChatGPT-assisted draft; review and validate before submission.
% Horizontal cruise at fixed altitude; smooth rest-to-rest reference.
u=linspace(0,1,1001)'; t=T*u;
s=10*u.^3-15*u.^4+6*u.^5;
ds=30*u.^2-60*u.^3+30*u.^4;
dds=60*u-180*u.^2+120*u.^3;
% Shape parameter redistributes speed while preserving endpoints.
b=u.^3.*(1-u).^3; db=3*u.^2-12*u.^3+15*u.^4-6*u.^5;
ddb=6*u-36*u.^2+60*u.^3-30*u.^4;
d=p.goal-p.start;
r.position=p.start+(s+shape*b)*d;
v=(ds+shape*db)*d/T; a=(dds+shape*ddb)*d/T^2;
vr=v-p.wind; air=sqrt(sum(vr.^2,2));
drag=0.5*p.rho*p.CdA*air.*vr;
thrust=p.mass*a+drag+[0 0 p.mass*9.81]; F=sqrt(sum(thrust.^2,2));
% Approximate forward-flight momentum theory and profile power.
v0=sqrt(F/(2*p.rho*p.diskArea));
vi=sqrt(2*v0.^4./(sqrt(air.^4+4*v0.^4)+air.^2));
P=(p.kappa*F.*vi+p.profile*(1+3*air.^2/p.tipSpeed^2)+0.5*p.rho*p.CdA*air.^3)/p.efficiency+p.aux;
r.t=t; r.power=P; r.energy=cumtrapz(t,P)/3600; r.Wh=r.energy(end);
r.speed=sqrt(sum(v.^2,2)); r.accel=sqrt(sum(a.^2,2)); r.thrust=F;
r.soc=1-r.energy/p.capacityWh; r.T=T; r.shape=shape;
r.feasible=max(r.speed)<=p.maxSpeed+1e-9 && max(r.accel)<=p.maxAccel+1e-9 && max(F)<=p.maxThrust+1e-9 && min(r.soc)>=p.reserve && min(ds+shape*db)>=-1e-9 && max(air)<=p.maxAir;
end
