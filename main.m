% AeroOpt Project 237 V2: MATLAB R2022b + Optimization Toolbox.
clear; clc; close all;
root=fileparts(mfilename('fullpath')); addpath(fullfile(root,'src'));
assert(exist('fmincon','file')==2 && license('test','Optimization_Toolbox'),'Optimization Toolbox is required.');
D=readtable(fullfile(root,'data','sample','missions.csv'),'TextType','string');
out=fullfile(root,'results'); if ~exist(out,'dir'), mkdir(out); end
% Avoid accidentally reporting old results after a failed run.
if isfile(fullfile(out,'metrics.csv')), delete(fullfile(out,'metrics.csv')); end
A=zeros(height(D),15); allResults=cell(height(D),1);
for k=1:height(D)
    p=parameters(D.mass(k),[D.windX(k);D.windY(k);0]);
    fprintf('Solving %s...\n',char(D.scenario(k)));
    [r,b,info]=solveMission(p); tr=trackMission(r,p); tb=trackMission(b,p);
    % Separate forward-validation gates, independent of optimizer endpoint.
    assert(tr.endpoint<1 && tr.rms<1 && tr.finalSpeed<0.5,'Closed-loop tracking validation failed.');
    assert(tb.endpoint<1 && tb.rms<1 && tb.finalSpeed<0.5,'Baseline tracking validation failed.');
    assert(min(tr.soc)>=p.socMin && min(tr.V)>=p.Vmin && max(tr.pack)<=p.packMax+0.05,'Forward battery limit failed.');
    assert(max(tr.current,[],'all')<=p.iMax+0.01 && max(tr.duty,[],'all')<=1.01 && max(tr.w,[],'all')<=p.wMax+1,'Forward motor limit failed.');
    A(k,:)=[b.e.energy(end),r.e.energy(end),100*(1-r.e.energy(end)/b.e.energy(end)),r.t(end), ...
        tb.Wh,tr.Wh,100*(1-tr.Wh/tb.Wh),tr.endpoint,tr.rms,tr.finalSpeed,r.e.soc(end), ...
        info.exitflag,info.maxEquality,info.maxInequality,info.nodeRotorError];
    tab=array2table([r.t r.pos r.vel r.w r.e.current r.e.voltage r.e.V r.e.pack r.e.soc r.e.energy], ...
        'VariableNames',{'time_s','x_m','y_m','z_m','vx','vy','vz','omega1','omega2','omega3','omega4', ...
        'I1','I2','I3','I4','Vm1','Vm2','Vm3','Vm4','Vpack','Ipack','SoC','EnergyWh'});
    writetable(tab,fullfile(out,char(D.scenario(k)+"_reference.csv")));
    nodes=array2table([r.nodeTime r.nodeOmega],'VariableNames',{'time_s','omega1','omega2','omega3','omega4'});
    writetable(nodes,fullfile(out,char(D.scenario(k)+"_solver_nodes.csv")));
    allResults{k}=struct('reference',r,'baseline',b,'tracking',tr,'baselineTracking',tb,'solver',info,'parameters',p);
    plotMission(r,b,tr,out,char(D.scenario(k)));
end
M=array2table(A,'VariableNames',{'BaselineWh','OptimalWh','SavingsPct','DurationSec','BaselineTrackingWh','TrackingWh','TrackingSavingsPct','EndpointError_m','RMSerror_m','FinalSpeed_mps','FinalSoC','Exitflag','MaxEquality','MaxInequality','RotorNodeError_radps'});
M=[D M]; disp(M);
f=figure('Visible','off'); bar(A(:,1:2)); xticks(1:height(D)); xticklabels(D.scenario); ylabel('Reference energy (Wh)'); legend('75 s baseline','Optimized'); grid on; exportgraphics(f,fullfile(out,'comparison.png')); close(f);
save(fullfile(out,'validation.mat'),'allResults','M'); writetable(M,fullfile(out,'metrics.csv'));
disp('All six solver and independent tracking gates passed.');
