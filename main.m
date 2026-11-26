% Project 237: one-click MATLAB entry point. Base MATLAB R2022 target.
clear; clc; close all;
root=fileparts(mfilename('fullpath')); addpath(fullfile(root,'src'));
p=struct('start',[0 0 30],'goal',[300 0 30],'wind',[0 0 0], ...
'mass',2,'rho',1.225,'CdA',0.08,'diskArea',4*pi*0.15^2, ...
'kappa',1.15,'profile',35,'tipSpeed',100,'efficiency',0.8,'aux',8, ...
'capacityWh',111,'maxSpeed',18,'maxAccel',3,'maxThrust',38,'reserve',0.2,'maxAir',25);
D=readtable(fullfile(root,'data','sample','missions.csv'));
out=fullfile(root,'results'); if ~exist(out,'dir'), mkdir(out); end
n=height(D); A=zeros(n,6);
for k=1:n
 p.mass=D.mass(k); p.wind=[D.windX(k) D.windY(k) 0];
 base=evaluateMission(p,75,0); best=[]; fastest=[];
 for T=30:0.5:120
  for h=-8:2:8
   r=evaluateMission(p,T,h);
   if r.feasible
    if isempty(fastest) || r.T<fastest.T || (r.T==fastest.T && r.Wh<fastest.Wh), fastest=r; end
    if isempty(best) || r.Wh<best.Wh, best=r; end
   end
  end
 end
 assert(base.feasible && ~isempty(best),'No feasible solution or baseline');
 assert(best.Wh<=fastest.Wh+1e-9 && best.Wh<=base.Wh+1e-9);
 assert(norm(best.position(end,:)-p.goal)<1e-8 && abs(best.speed(end))<1e-8);
 A(k,:)=[base.Wh fastest.Wh best.Wh best.T best.shape 100*(1-best.Wh/base.Wh)];
 if k==1
  f=figure; plot3(best.position(:,1),best.position(:,2),best.position(:,3),'LineWidth',2); grid on; xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)'); title('Optimized reference path'); saveas(f,fullfile(out,'trajectory.png'));
  f=figure; tiledlayout(2,2); nexttile; plot(best.t,best.speed); ylabel('Speed (m/s)'); nexttile; plot(best.t,best.power); ylabel('Power (W)'); nexttile; plot(best.t,best.energy); ylabel('Energy (Wh)'); nexttile; plot(best.t,100*best.soc); ylabel('SOC (%)'); saveas(f,fullfile(out,'mission.png'));
 end
end
R=array2table(A,'VariableNames',{'BaselineWh','FastestWh','OptimalWh','DurationSec','Shape','SavingsPct'}); R=[D(:,1) R]; disp(R); writetable(R,fullfile(out,'metrics.csv'));
f=figure; bar(A(:,1:3)); xticks(1:n); xticklabels(string(D.scenario)); xtickangle(25); ylabel('Energy (Wh)'); legend('Fixed duration','Fastest feasible','Optimized'); grid on; saveas(f,fullfile(out,'comparison.png'));
disp('Feasibility and endpoint assertions passed.');
