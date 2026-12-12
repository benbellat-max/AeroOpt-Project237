function e=electrical(t,w,p)
% Quasi-static winding voltage, dynamic rotor inertia. No regeneration.
n=numel(t); wd=zeros(size(w));
for j=1:4, wd(:,j)=gradient(w(:,j),t); end
e.current=(p.Jm*wd+p.kQ*w.^2+p.Bm*w)/p.Kt;
e.voltage=p.Rm*e.current+p.Ke*w;
e.load=sum(e.voltage.*e.current,2)/p.eta+p.aux;
e.soc=zeros(n,1); e.soc(1)=p.soc0; e.pack=zeros(n,1); e.V=e.pack; e.disc=e.pack;
for k=1:n
    [e.pack(k),e.V(k),e.disc(k)]=batteryPackModel(e.soc(k),e.load(k),p);
    if k<n
        dt=t(k+1)-t(k); sn=e.soc(k)-dt*e.pack(k)/(3600*p.QAh);
        % Implicit trapezoid solved by fixed-point iteration (small dt/Q).
        for j=1:5
            in=batteryPackModel(sn,e.load(k+1),p);
            sn=e.soc(k)-dt*(e.pack(k)+in)/(2*3600*p.QAh);
        end
        e.soc(k+1)=sn;
    end
end
e.energy=cumtrapz(t,e.V.*e.pack)/3600;
end
