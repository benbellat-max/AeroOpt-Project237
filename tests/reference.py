"""Independent Python numerical check of MATLAB model; requires NumPy."""
import numpy as np, csv
from pathlib import Path
root=Path(__file__).resolve().parents[1]
u=np.linspace(0,1,1001); ds=30*u**2-60*u**3+30*u**4; dds=60*u-180*u**2+120*u**3; db=3*u**2-12*u**3+15*u**4-6*u**5; ddb=6*u-36*u**2+60*u**3-30*u**4

def evaluate(m,wx,wy,T,h):
 v=300*(ds+h*db)/T; a=300*(dds+h*ddb)/T**2
 air=np.hypot(v-wx,wy); dx=.5*1.225*.08*air*(v-wx); dy=.5*1.225*.08*air*(-wy)
 F=np.sqrt((m*a+dx)**2+dy**2+(m*9.81)**2); v0=np.sqrt(F/(2*1.225*4*np.pi*.15**2)); vi=np.sqrt(2*v0**4/(np.sqrt(air**4+4*v0**4)+air**2))
 P=(1.15*F*vi+35*(1+3*air**2/100**2)+.5*1.225*.08*air**3)/.8+8
 E=np.trapz(P,u*T)/3600
 ok=np.max(abs(v))<=18+1e-9 and np.max(abs(a))<=3+1e-9 and np.max(F)<=38+1e-9 and E<=111*.8 and np.min(ds+h*db)>=-1e-9 and np.max(air)<=25
 return E,ok
rows=[]
for p in csv.DictReader(open(root/'data/sample/missions.csv')):
 m,wx,wy=map(float,[p['mass'],p['windX'],p['windY']]); base,ok=evaluate(m,wx,wy,75,0); assert ok
 candidates=[]
 for T in np.arange(30,120.01,.5):
  for h in range(-8,9,2):
   E,ok=evaluate(m,wx,wy,T,h)
   if ok: candidates.append((E,T,h))
 best=min(candidates); fast=min(candidates,key=lambda x:(x[1],x[0])); assert best[0]<=min(base,fast[0])+1e-9
 rows.append([p['scenario'],base,fast[0],best[0],best[1],best[2],100*(1-best[0]/base)])
with open(root/'docs/reference_results.csv','w',newline='') as f:
 w=csv.writer(f); w.writerow(['scenario','baseline_Wh','fastest_Wh','optimized_Wh','duration_s','shape','savings_pct']); w.writerows(rows)
print(*rows,sep='\n')
