function tests=testModels
tests=functiontests(localfunctions);
end
function setupOnce(tc)
root=fileparts(fileparts(mfilename('fullpath'))); addpath(fullfile(root,'src'));
end
function testHover(tc)
p=parameters(2,[0;0;0]); w=sqrt(p.mass*p.g/(4*p.kT));
verifyEqual(tc,p.mix*(ones(4,1)*w^2),[p.mass*p.g;0;0;0],'AbsTol',1e-9);
e=electrical([0;1;2],ones(3,4)*w,p);
verifyGreaterThan(tc,e.energy(end),0); verifyLessThan(tc,e.soc(end),e.soc(1));
verifyEqual(tc,e.V.*e.pack,e.load,'AbsTol',1e-8);
verifyEqual(tc,p.Kt*e.current,p.kQ*w^2+p.Bm*w+zeros(3,4),'AbsTol',1e-9);
end
function testPath(tc)
p=parameters(2,[0;4;0]); q=[1;0.1;0.2;0.1;-0.1;0.15;-0.2]; r=pathReference(q,[0;0.5;1],p);
verifyEqual(tc,r.pos(1,:)',p.start,'AbsTol',1e-7); verifyEqual(tc,r.pos(end,:)',p.goal,'AbsTol',1e-7);
verifyEqual(tc,r.vel([1 3],:),zeros(2,3),'AbsTol',1e-7); verifyGreaterThan(tc,abs(r.pos(2,2)),0);
for k=1:3, verifyEqual(tc,r.R(:,:,k)'*r.R(:,:,k),eye(3),'AbsTol',1e-9); end
end
function testBattery(tc)
p=parameters(2,[0;0;0]); [i,v,d]=batteryPackModel(0.9,220,p);
verifyGreaterThan(tc,d,0); verifyEqual(tc,i*v,220,'AbsTol',1e-9); verifyLessThan(tc,v,13.2+3.6*0.9);
end
