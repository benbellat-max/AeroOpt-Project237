function [best,base,info]=solveMission(p)
s=linspace(0,1,p.N)'; q0=[1;zeros(6,1)]; ref=pathReference(q0,s,p);
z0=[q0; reshape(sqrt(max(ref.w2,1))/600,[],1)];
lo=[30/75; -ones(6,1); repmat((p.wMin+1)/600,4*p.N,1)];
hi=[120/75; ones(6,1); repmat((p.wMax-1)/600,4*p.N,1)];
opts=optimoptions('fmincon','Algorithm','sqp','Display','none', ...
 'MaxIterations',250,'MaxFunctionEvaluations',100000,'ConstraintTolerance',1e-6, ...
 'OptimalityTolerance',1e-5,'StepTolerance',1e-9,'FiniteDifferenceType','forward');
[c0,h0]=constraints(z0,s,p); assert(max(c0)<1e-6 && max(abs(h0))<1e-6,'Baseline infeasible on planning mesh.');
[z,fval,flag,output]=fmincon(@(z)cost(z,s,p),z0,[],[],[],[],lo,hi,@(z)planningConstraints(z,s,p),opts);
[c,h]=constraints(z,s,p); info=struct('exitflag',flag,'iterations',output.iterations, ...
 'objective',fval,'maxInequality',max([0;c]),'maxEquality',max(abs(h)));
assert(flag>0 && info.maxInequality<1e-5 && info.maxEquality<1e-5,'Solver did not return a converged feasible solution.');
base=dense(q0,p); best=dense(z(1:7),p);
best.nodeTime=s*best.t(end); best.nodeOmega=reshape(z(8:end),p.N,4)*600; best.pathVariables=z(1:7);
info.nodeRotorError=max(abs(interp1(best.t,best.w,s*best.t(end),'linear')-reshape(z(8:end),p.N,4)*600),[],'all');
assert(info.nodeRotorError<0.2,'Rotor node consistency failed.');
assert(best.e.energy(end)+p.lambda*best.t(end)/3600<=base.e.energy(end)+p.lambda*base.t(end)/3600+0.02,'Dense objective exceeds baseline.');
end
function J=cost(z,s,p)
t=s*75*z(1); w=reshape(z(8:end),numel(s),4)*600; e=electrical(t,w,p);
J=e.energy(end)+p.lambda*t(end)/3600;
end
function r=dense(q,p)
s=linspace(0,1,p.Ndense)'; r=pathReference(q,s,p); assert(min(r.w2,[],'all')>0,'Negative rotor squared speed.');
r.w=sqrt(r.w2); z=[q;reshape(r.w/600,[],1)]; [c,~,~,e]=constraints(z,s,p); r.e=e;
assert(max(c)<2e-3 && min(r.w,[],'all')>=p.wMin-0.1 && max(r.w,[],'all')<=p.wMax+0.1,'Dense-grid feasibility failed: refine mesh or limits.');
assert(norm(r.pos(1,:)'-p.start)<1e-7 && norm(r.pos(end,:)'-p.goal)<1e-7 && norm(r.vel(end,:))<1e-7,'Endpoint error.');
end

function [c,h]=planningConstraints(z,s,p)
[c,h]=constraints(z,s,p); c(1:4*numel(s))=c(1:4*numel(s))+0.004;
end
