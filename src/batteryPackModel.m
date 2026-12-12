function [i,v,d]=batteryPackModel(soc,power,p)
% 4S OCV = 13.2 + 3.6*SoC; Thevenin R0. Low-current physical root.
oc=13.2+3.6*soc; d=oc.^2-4*p.R0*power;
% Finite extension for infeasible solver trials; disc constraint rejects it.
i=2*power./max(oc+sqrt(max(d,1e-8)),1e-8); v=oc-p.R0*i;
end
