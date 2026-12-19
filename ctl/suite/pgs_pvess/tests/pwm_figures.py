"""Plot the saved PWM FFT replay with matplotlib. No hardware access."""
import csv
from pathlib import Path
import argparse
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.ticker import FixedLocator
import numpy as np

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("main", type=Path)
parser.add_argument("fault", type=Path)
parser.add_argument("out", type=Path)
args=parser.parse_args()
args.out.mkdir(parents=True,exist_ok=True)
fonts={f.name for f in font_manager.fontManager.ttflist}
cn=next((f for f in ("Microsoft YaHei","Noto Sans CJK SC","SimHei","SimSun") if f in fonts),"sans-serif")
ink,blue,teal,red,slate,pale="#183149","#22639F","#008477","#C04E25","#51697C","#DDE7ED"
plt.rcParams.update({"font.family":cn,"font.size":10.5,"axes.labelcolor":ink,"axes.titlecolor":ink,
                     "axes.titleweight":"bold","axes.titlesize":12.8,"axes.titlepad":12,
                     "axes.spines.top":False,"axes.spines.right":False,"axes.edgecolor":"#B8C9D4",
                     "text.color":ink,"xtick.color":slate,"ytick.color":slate,"axes.unicode_minus":False,
                     "legend.frameon":False,"legend.fontsize":9.7,"axes.axisbelow":True})
def panel(ax,title):
    ax.set_title(title,loc="left")
    ax.grid(True,axis="y",lw=.75,color=pale)
def header(fig,title,desc):
    fig.text(.069,.955,title,fontsize=19,weight="bold",va="top")
    fig.text(.07,.898,desc,fontsize=11.4,color=slate,va="top")
def save(fig,key,foot):
    fig.text(.069,.026,foot,fontsize=10,color=slate)
    fig.savefig(args.out/(key+".png"),dpi=205)
    fig.savefig(args.out/(key+"_preview.png"),dpi=90)
    plt.close(fig)
def data(path):
    with (path/"errors.csv").open(encoding="utf8") as f:
        return {r["mode"]:{k:float(v) for k,v in r.items() if k!="mode"} for r in csv.DictReader(f)}
m=data(args.main)
g=data(args.fault)
z=np.load(args.main/"spectra.npz")
freq=z["hz"]/1000
ref=z["ref1ns"]
fig,ax=plt.subplots(2,2,figsize=(14.8,9.6))
fig.subplots_adjust(left=.075,right=.97,top=.795,bottom=.12,hspace=.5,wspace=.255)
header(fig,"PWM 边沿的时域定位与载波频谱","AM2434 实测六路调制指令  /  GFL → GFM，X+D  /  SCR 2.50 → 1.85  /  440–460 ms，400 个载波周期")
a=ax[0,0]
panel(a,"A    一个 1 μs 基础步内的两次翻转")
edges=np.loadtxt(args.main/"edge_audit.csv",delimiter=",",skiprows=1,max_rows=2)
points=[4.,*(edges[:,0]*.001),5.]
for j,(lo,hi) in enumerate(zip(points,points[1:])):
    a.axvspan(lo,hi,color=["#ECF4FA","#DBF1EA","#ECF4FA"][j],zorder=-2)
    a.text((lo+hi)*.5,2.53,f"{(hi-lo)*1000:.0f} ns",ha="center",weight="bold")
for y,c,t in zip([1.4,0],[blue,teal],points[1:3]):
    a.plot([3.94,t,t,5.06],[y,y,y+.7,y+.7],c=c,lw=2.8)
    a.axvline(t,color=c,ls=":",lw=1.2)
    a.scatter(t,y+.7,s=30,c=c,zorder=4)
a.set(xlim=(3.94,5.06),ylim=(-.23,2.85),yticks=[.35,1.75],yticklabels=["PV-A","ESS-A"],
      xticks=points,xticklabels=[f"{t:.2f}" for t in points],xlabel="相对 440 ms 的时间 / μs")
a.grid(False)
a=ax[0,1]
panel(a,"B    三相去零序后，桥压主峰移至载波两侧")
band=(freq>=19.65)&(freq<=20.35)
for j,c,o,name in [(0,blue,-.009,"PV-A 上管门极"),(1,teal,.009,"PV-A 桥压 / pu")]:
    a.bar(freq[band]+o,abs(ref[band,j]),width=.017,color=c,label=name)
a.set(ylim=(0,.46),xlim=(19.65,20.35),xlabel="频率 / kHz",ylabel="单边幅值")
a.legend(loc="upper right",fontsize=9.5)
for x,y in [(19.9,.18),(20.1,.18)]:
    a.text(x,y,f"{x:.1f}",ha="center",color=teal,fontsize=10,weight="bold")
a=ax[1,0]
panel(a,"C    PV-A 电流谱，取整会引入额外谱线")
band=(freq>=19.5)&(freq<=20.5)
for key,c,name,lw,mk in [("grid50",red,"1 μs 取整",1.5,"o"),("ref1ns",ink,"1 ns 参考",2.6,None),("edge50x1",teal,"1 μs 切分",1.2,"o")]:
    a.semilogy(freq[band],np.abs(z[key][band,2]),lw=lw,color=c,label=name,marker=mk,ms=4.6,mfc="white")
a.set(xlabel="频率 / kHz",ylabel="单边幅值 / pu",xlim=(19.48,20.52),ylim=(8e-7,.14))
a.legend(ncol=3,loc="upper center",columnspacing=1)
a=ax[1,1]
panel(a,"D    PV-A 电流与 1 ns 参考的复频谱差值")
band=(freq>=15)&(freq<=25)
for key,c,name in [("grid50",red,"1 μs 取整"),("grid100ns",blue,"100 ns 取整"),("edge50x1",teal,"1 μs 切分")]:
    a.semilogy(freq[band],np.abs((z[key]-ref)[band,2]),lw=1.1,color=c,label=name)
a.set(xlabel="频率 / kHz",ylabel="复数差的模 / pu",xlim=(15,25),ylim=(1e-12,1e-2))
a.legend(ncol=3,loc="upper center",columnspacing=1)
save(fig,"pwm_fft","采样取各时间格中点，统一到 10 ns 网格。图 C 的参考与切分结果近乎重合，图 D 保留相位差。20 ms 矩形窗的频率间隔为 50 Hz。")

fig,ax=plt.subplots(2,2,figsize=(14.8,9.6))
fig.subplots_adjust(left=.083,right=.97,top=.795,bottom=.12,hspace=.55,wspace=.25)
header(fig,"边沿切分与局部加密的精度、计算量对照","冻结相同的 20 kHz 调制指令，同窗 1 ns 积分作参考  /  常规切换与 450 ms 起 0.5 pu、+15° 故障")
keys=["grid50","grid100ns","edge50x1","edge100x1","edge100ns","grid10ns"]
labels=["1 μs\n取整","100 ns\n取整","1 μs\n切分","0.5 μs\n切分","100 ns\n切分","10 ns\n对齐"]
q=np.arange(len(keys))
for a,metric,title,unit in [(ax[0,0],"current_carrier_pct","A    15–25 kHz 复频谱相对误差","相对误差 / %"),
                             (ax[0,1],"current_rms","B    时域电流误差","电流误差 RMS / pu")]:
    panel(a,title)
    for d,c,mk,name in [(m,blue,"o","常规切换"),(g,red,"D","故障切换")]:
        v=[d[k][metric] for k in keys]
        a.semilogy(q,v,c=c,ls="-" if d is m else "--",lw=1.5,marker=mk,markersize=6,label=name,mfc="white" if d is g else c)
    a.set(ylabel=unit,xticks=q,xticklabels=labels,xlim=(-.35,5.35))
    a.legend(loc="upper right")
    a.yaxis.set_minor_locator(FixedLocator([]))
keys=["edge50x1","edge50x2","edge50x4","edge50x8"]
q=np.arange(4)
a=ax[1,0]
panel(a,"C    仅加密边沿两侧，误差变化方向不同")
for metric,c,name in [("current_carrier_pct",teal,"频带误差"),("current_rms",blue,"时域 RMS")]:
    for d in (m,g):
        v=np.array([d[k][metric] for k in keys])
        a.plot(q,100*(v/v[0]-1),ls="-" if d is m else "--",lw=2,marker="o" if d is m else "D",c=c,
               mfc=c if d is m else "white",label=name+(" · 常规" if d is m else " · 故障"))
a.set(xticks=q,xticklabels=["1","2","4","8"],ylim=(-7.5,6.8),xlabel="边沿相邻区间等分数 m（基础步长 1 μs）",ylabel="相对 m = 1 的变化 / %")
a.legend(loc="upper left",ncol=2)
a=ax[1,1]
panel(a,"D    常规切换窗口内实际 MNA 积分次数")
v=[m[k]["intervals"] for k in ["grid50",*keys,"edge100x1"]]
bars=a.bar(range(len(v)),v,width=.64,color=[red,teal,teal,teal,teal,blue])
a.set(xticks=range(6),xticklabels=["1 μs\n取整","1 μs\nm = 1","1 μs\nm = 2","1 μs\nm = 4","1 μs\nm = 8","0.5 μs\nm = 1"],ylabel="积分次数 / 万次",ylim=(0,92500),yticks=[0,20000,40000,60000,80000],yticklabels=["0","2","4","6","8"])
a.bar_label(bars,labels=[f"{x:,.0f}" for x in v],padding=4,fontsize=10)
save(fig,"pwm_convergence","A、B 纵轴采用对数刻度。C 的基准为各自工况的 1 μs 切分结果。D 统计 20 ms 窗口内的积分次数，不含预热、重采样、FFT 和文件写入。")

