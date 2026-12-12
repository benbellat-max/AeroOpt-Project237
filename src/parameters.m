function p = parameters(mass,wind)
% Illustrative 4S quadrotor parameters; SI units unless specified.
p.mass=mass; p.wind=wind(:); p.start=[0;0;30]; p.goal=[300;0;30];
p.g=9.81; p.rho=1.225; p.CdA=0.08; p.J=diag([0.035 0.035 0.065])*(mass/2);
p.arm=0.23; p.kT=1.3e-5; p.kQ=1.6e-7; p.Kt=0.018; p.Ke=0.018;
p.Rm=0.12; p.Jm=2e-5; p.Bm=1e-6; p.eta=0.95; p.aux=8;
p.QAh=7.5; p.R0=0.045; p.soc0=0.95; p.socMin=0.2; p.Vmin=12.8;
p.wMin=150; p.wMax=800; p.iMax=12; p.packMax=55;
p.maxSpeed=18; p.maxAir=25; p.maxAccel=3; p.maxTilt=deg2rad(35);
p.N=31; p.Ndense=301; p.lambda=0; % W, optional time penalty
p.mix=[ones(1,4)*p.kT; 0 p.arm*p.kT 0 -p.arm*p.kT; ...
       -p.arm*p.kT 0 p.arm*p.kT 0; p.kQ -p.kQ p.kQ -p.kQ];
end
