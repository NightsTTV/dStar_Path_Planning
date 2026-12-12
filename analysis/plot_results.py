import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt, csv
N=[8,12,16,20,24,36,72]
D={ # time, dist, collisions, closest, total D* Lite, straight line
 "A":dict(t=[537.5,503.7,473.9,458.5,447.9,456.5,443.3],d=[99.0,94.6,92.0,83.5,83.7,82.9,81.1],c=[2,0,4,1,5,0,0],m=[0,.06,0,0,0,.06,.12],p=[27.7,30.1,30.4,33.2,31.2,37.2,43.7],s=20.8),
 "B":dict(t=[157.5,163.1,156.9,157.1,155.7,155.1,155.3],d=[26.5,26.6,26.6,26.6,26.5,26.6,26.6],c=[0]*7,m=[.15,.17,.17,.17,.17,.17,.16],p=[3.3,4.2,4.2,5.0,5.4,6.4,6.9],s=24.1),
 "C":dict(t=[499.3,446.3,464.6,438.1,431.7,450.5,438.9],d=[94.6,92.4,90.6,90.3,88.9,89.0,88.5],c=[0,0,0,1,0,0,0],m=[.07,.03,.08,0,.08,.08,.12],p=[38.6,43.7,47.0,54.2,51.8,53.5,56.5],s=20.6)}
lab={"A":"A: (−9, 1) → (9, −9.25), dead ends","B":"B: (−9, −9) → (7, 9), corridors","C":"C: (−9, 9) → (9, −1), dead ends"}
col={"A":"#2a6fdb","B":"#2a9d55","C":"#d9822b"}
with open("results.csv","w",newline="") as f:
    w=csv.writer(f); w.writerow(["pair","beams","time_s","distance_m","ratio","collisions","closest_m","total_dstar_s"])
    for k,v in D.items():
        for i,n in enumerate(N): w.writerow([k,n,v["t"][i],v["d"][i],round(v["d"][i]/v["s"],2),v["c"][i],v["m"][i],v["p"][i]])
def ax_fmt(a,title,yl):
    a.set_xscale("log"); a.set_xticks(N); a.set_xticklabels(N); a.minorticks_off()
    a.set_title(title,fontsize=11,loc="left"); a.set_ylabel(yl); a.set_xlabel("LiDAR beams")
    a.grid(alpha=.3); a.spines[["top","right"]].set_visible(False)
fig,ax=plt.subplots(2,2,figsize=(13,9))
for k,v in D.items():
    ax[0,0].plot(N,v["t"],"o-",c=col[k],label=lab[k])
    ax[0,1].plot(N,[d/v["s"] for d in v["d"]],"o-",c=col[k],label=lab[k])
    ax[1,0].plot(N,v["p"],"o-",c=col[k],label=lab[k])
    ax[1,1].plot(N,v["m"],"o-",c=col[k],label=lab[k])
    hits=[i for i in range(7) if v["c"][i]]
    ax[1,1].scatter([N[i] for i in hits],[v["m"][i] for i in hits],s=160,facecolors="none",edgecolors="red",linewidths=2,zorder=5)
    for i in hits: ax[1,1].annotate(f'{k}: {v["c"][i]} hit' + ("s" if v["c"][i]>1 else ""),(N[i],0),xytext=(0,-16 if k=="A" else -28),textcoords="offset points",ha="center",fontsize=8,color=col[k])
ax_fmt(ax[0,0],"1. Time to reach the goal","seconds")
ax_fmt(ax[0,1],"2. Distance driven ÷ straight line","ratio")
ax_fmt(ax[1,0],"3. Total D* Lite planning time per run","seconds")
ax_fmt(ax[1,1],"4. Closest approach to a wall (red ring = collision)","metres")
ax[1,1].set_ylim(-0.06,0.2)
ax[0,0].legend(fontsize=9,frameon=False)
fig.suptitle("Sensor-count test, closedLoopv2: one run per beam count (pair A ran before the Nov 24 planner fix; B and C after)",fontsize=13,x=0.01,ha="left")
fig.tight_layout(); fig.savefig("sensor_count_overview.png",dpi=150)
# dead-end detection on pair C
fig,a=plt.subplots(figsize=(7,4.2))
det=[73,50,69,43,41,48,41]
a.plot(det,D["C"]["t"],"o",c=col["C"],ms=8)
off={72:(-20,9),20:(8,2),24:(8,-6)}; a.set_xlim(37,77)
for n,x,y in zip(N,det,D["C"]["t"]): a.annotate(f"{n} beams",(x,y),xytext=off.get(n,(6,4)),textcoords="offset points",fontsize=9)
import numpy as np; r=np.corrcoef(det,D["C"]["t"])[0,1]; a.text(0.02,0.95,f"r = {r:.2f} (7 runs)",transform=a.transAxes,va="top",fontsize=9)
print("r",r)
a.set_xlabel("Time the top-corridor dead end was noticed (s)"); a.set_ylabel("Total run time (s)")
a.set_title("5. Pair C: run time follows when the dead end is noticed",fontsize=11,loc="left")
a.grid(alpha=.3); a.spines[["top","right"]].set_visible(False)
fig.tight_layout(); fig.savefig("pairC_deadend_vs_time.png",dpi=150)
