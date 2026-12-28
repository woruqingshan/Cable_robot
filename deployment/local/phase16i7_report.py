"""Rebuild public V9 tables, figures and self-contained HTML without ROS or private data."""
import base64
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.distance import pdist
from scipy.spatial.transform import Rotation
from scipy.stats import t

ROOT=Path("docs/real_operation/experiments/phase16i7/v9")


def stats(values):
    x=np.asarray(values,float)
    n=len(x)
    if not n:
        return dict(n=0)
    sd=x.std(ddof=1) if n>1 else None
    return dict(n=n,mean=x.mean(),median=np.median(x),mae=np.mean(abs(x)),
                rmse=np.sqrt(np.mean(x*x)),maximum_abs=max(abs(x)),sd=sd,
                ci95=(x.mean()+np.array([-1,1])*t.ppf(.975,n-1)*sd/np.sqrt(n)).tolist() if n>1 else None)


def errors(rows):
    result={}
    for key in ("tag","fk"):
        valid=[r for r in rows if key in r]
        result[key]=dict(actual=stats([r[key] for r in valid]),
                         error=stats([r[key]-r["command"] for r in valid]),
                         ratio=stats([r[key]/r["command"] for r in valid if r["command"]]))
    for key in ("angle","off_axis","base_error_mm","fk_deg","tag_deg","ik_mm","quantization_mm","tracking_mm"):
        result[key]=stats([r[key] for r in rows if r.get(key) is not None])
    result["axes"]={k:stats([r["vector_error"][i] for r in rows]) for i,k in enumerate("XYZ")}
    return result


def paired(rows):
    out={}
    for g in "ABCD":
        pairs={}
        for r in rows:
            if r["group"]==g:
                pairs.setdefault(r["cycle"],{})[r["direction"][0]]=r
        for k in ("tag","fk"):
            delta={i:q["+"][k]-q["-"][k] for i,q in pairs.items() if len(q)==2 and all(k in r for r in q.values())}
            out[g+k]=dict(cycles=delta,stats=stats(list(delta.values())))
    return out


def repeat(rows):
    result={}
    for sign,name in [("+","P1"),("-","P0")]:
        group=[r for r in rows if r["group"]=="E" and r["direction"][0]==sign]
        result[name]=dict(n=len(group))
        if len(group)<2:
            continue
        for source,pos,rot in [("fk","end_xyz","end_R"),("tag","tag1","tag_R")]:
            p=np.array([r[pos] for r in group])
            R=Rotation.from_matrix(np.array([r[rot] for r in group]))
            result[name][source]=dict(rms=np.sqrt(np.mean(np.sum((p-p.mean(0))**2,axis=1))),
                maximum=pdist(p).max(),sd=p.std(0,ddof=1).tolist(),drift=(p[-1]-p[0]).tolist(),
                pose_deg=stats(np.degrees((R.mean().inv()*R).magnitude())))
        result[name]["fk_target_residual"]=stats([r["base_error_mm"] for r in group])
    return result


def models(rows, key):
    """Forward predictions, leave both directions of one full cycle out."""
    rows=[r for r in rows if r["group"] in "ACD" and key in r]
    ids=[(r["group"],r["cycle"]) for r in rows]
    rows=[r for r,i in zip(rows,ids) if ids.count(i)==2]
    result={}
    for mode in range(5):
        folds=[]
        for held in sorted({r["label"][:-1] for r in rows}):
            train=[r for r in rows if r["label"][:-1]!=held]
            test=[r for r in rows if r["label"][:-1]==held]
            if not train:
                continue
            def features(r):
                x=r["distance"]
                return [[],[1],[x],[x,1],[int(r["direction"]=="+X"),int(r["direction"]=="-X")]][mode]
            X=np.array([features(r) for r in train])
            if mode and np.linalg.matrix_rank(X)<X.shape[1]:
                continue
            y=np.array([r[key]-(0 if mode in (2,3) else r["distance"]) for r in train])
            beta=np.linalg.lstsq(X,y,rcond=None)[0] if mode else np.array([])
            folds.append(dict(held=held,params=beta.tolist(),residuals={
                r["label"]:float(np.dot(features(r),beta)+(0 if mode in (2,3) else r["distance"])-r[key])
                for r in test}))
        result["M"+str(mode)]=dict(folds=folds,validation=stats([v for f in folds for v in f["residuals"].values()]))
    return result


def summarize(rows):
    issued=[r for r in rows if r["published"]]
    complete=[r for r in issued if r["complete"]]
    formal=[r for r in issued if r["formal"]]
    sets=dict(formal=formal,normal_including_unmatched=complete,
              protected=[r for r in issued if r["protection"]])
    out=dict(planned=60,attempts=len(rows),published=len(issued),complete=len(complete),formal_count=len(formal),
             measured=sum(r["endpoint_ok"] for r in issued),dynamic=sum(r["dynamic_ok"] for r in issued),
             images=sum(r["png"] for r in issued),frames=sum(r["frames"] for r in issued),
             repeat=repeat(formal),groups={})
    for name,subset in sets.items():
        out[name]=dict(by_direction={},paired=paired(subset),models={k:models(subset,k) for k in ("tag","fk")})
        for g in "ABCDE":
            for sign in "+-":
                take=lambda r:r["group"]==g and r["direction"][0]==sign
                group=list(filter(take,subset))
                out[name]["by_direction"][g+sign]=errors(group)
                sent=sum(map(take,issued))
                done=sum(map(take,complete))
                out["groups"][g+sign]=dict(sent=sent,complete=done,rate=done/sent if sent else None)
    return out


def plots(rows,summary,root):
    issued=[r for r in rows if r["published"]]
    normal=[r for r in issued if r["complete"]]
    labels=[r["label"] for r in issued]
    colors=["#15796d" if r["formal"] else "#49629f" if r["complete"] else "#ba4936" for r in issued]
    x=np.arange(len(issued))
    plt.rcParams.update({"font.size":10,"axes.spines.top":False,"axes.spines.right":False,
                         "svg.fonttype":"none","svg.hashsalt":"I7","axes.titleweight":"bold"})
    files=[]
    def panel(title,three=False):
        fig=plt.figure(figsize=(8.6,4.4),layout="constrained")
        ax=fig.add_subplot(projection="3d" if three else None)
        ax.set_title(title,loc="left",pad=14)
        ax.grid(alpha=.17)
        return ax
    def finish(ax,unit="mm"):
        ax.set_ylabel(unit)
        filename=f"figure{len(files)+1:02}.svg"
        ax.figure.savefig(root/filename,metadata={"Date":None})
        svg=root/filename
        svg.write_text("\n".join(line.rstrip() for line in svg.read_text().splitlines())+"\n")
        plt.close(ax.figure)
        files.append(filename)
    def missing(ax,text):
        ax.text(.5,.55,text,ha="center",va="center",transform=ax.transAxes,color="#8c372c",fontsize=13)
        ax.set_axis_off()
    ax=panel("01   Command and measured length  /  all issued strokes")
    ax.bar(x,[r["distance"] for r in issued],color="#e3e7ee",label="command")
    for i,r in enumerate(issued):
        ax.scatter(i,r["fk"],marker="s",color="#315b93",label="FK" if not i else None)
        if "tag" in r:
            ax.scatter(i,r["tag"],color="#d55b33",label="Tag" if not i else None)
    ax.set_xticks(x,[r["label"]+" "+r["direction"] for r in issued],rotation=20)
    ax.legend(ncol=3,loc="lower left")
    finish(ax)
    ax=panel("02   Signed Tag length errors  /  dots retain sample status")
    for i,c in enumerate(["+X","-X","+Z","-Z"]):
        pts=[(r["tag"]-r["command"],color) for r,color in zip(issued,colors) if r["direction"]==c and "tag" in r]
        if len(pts)>1:
            ax.boxplot([a for a,_ in pts],positions=[i],widths=.35,showfliers=False)
        for j,(v,color) in enumerate(pts):
            ax.scatter(i+.08*(j-(len(pts)-1)/2),v,color=color,zorder=4)
    ax.axhline(0,color="grey",lw=.8)
    ax.set_xticks(range(4),["+X 10","-X 10","+Z 10","-Z 10"])
    finish(ax)
    ax=panel("03   X 10 mm  /  paired Tag length errors")
    for cycle in sorted(set(r["cycle"] for r in normal if r["group"]=="A")):
        pair=[r for r in normal if r["group"]=="A" and r["cycle"]==cycle]
        if len(pair)==2:
            ax.plot([0,1],[r["tag"]-10 for r in pair],"o-",label=f"Cycle {cycle} "+("matched" if all(r["matched"] for r in pair) else "unmatched"))
    ax.axhline(0,color="grey",lw=.8)
    ax.set_xticks([0,1],["+X","−X"])
    ax.legend()
    finish(ax)
    ax=panel("04   Relative X scaling  /  historical series kept separate")
    ax.plot([0,21],[0,21],":",color="black")
    with (root.parents[1]/"phase16i6_20261225/summary.csv").open() as f:
        old=[r for r in csv.DictReader(f) if r["condition"] in ("+X","-X") and r["supervision"]=="complete"]
    ax.scatter([float(r["command_mm"]) for r in old],[float(r["tag_mm"]) for r in old],marker="x",label="I6 history",color="gray")
    for n in ("Xplus","Xminus"):
        a=json.loads((root.parent/"v81"/(n+".json")).read_text())
        ax.scatter(10,a["lengths"][3],marker="^",label="V8.1 "+n+("" if a["complete"] else " stopped"))
    for sign in ("+X","-X"):
        pts=[r for r in normal if r["direction"]==sign and "tag" in r]
        ax.scatter([r["distance"] for r in pts],[r["tag"] for r in pts],label="V9 "+sign,facecolors="none",edgecolors="#004e59" if sign=="+X" else "#da5730",s=65)
    ax.legend()
    ax.set_xlabel("Command (mm)")
    finish(ax,"Tag (mm)")
    ax=panel("05   Quantized FK, late feedback FK and optical displacement")
    for j,k in enumerate(("quantized","fk","tag")):
        ax.bar(x+(j-1)*.23,[r.get(k,np.nan) for r in issued],.23,label=k,color=["#8a9bb0","#33497c","#0f8679"][j])
    ax.set_xticks(x,labels)
    ax.legend(ncol=3)
    finish(ax)
    ax=panel("06   Base-frame FK from live joint samples  /  relative to start",True)
    for r in issued:
        p=np.array(r["path"])
        ax.plot(*p.T,label=r["label"],lw=1.1)
    ax.set_xlabel("X (mm)")
    ax.set_zlabel("Z (mm)")
    ax.legend(loc="center left",bbox_to_anchor=(1,0.5))
    finish(ax,"Y (mm)")
    ax=panel("07   Orientation change  /  all issued strokes")
    ax.scatter(x,[r["fk_deg"] for r in issued],c=colors,label="FK")
    ax.scatter(x,[r.get("tag_deg",np.nan) for r in issued],marker="x",c=colors,label="Tag")
    ax.set_xticks(x,labels)
    ax.legend()
    finish(ax,"degrees")
    ax=panel("08   Fixed Cartesian repeatability  /  E")
    for sign,point in [("-","P0"),("+","P1")]:
        pts=np.array([r["end_xyz"] for r in normal if r["group"]=="E" and r["direction"][0]==sign])
        if len(pts):
            ax.scatter(pts[:,0],pts[:,2],label=point)
    if not ax.collections:
        missing(ax,"P0 and P1: no issued strokes\nTag pose rejected before dispatch")
    finish(ax,"Z (mm)")
    ax=panel("09   Relative X cycle closure  /  not fixed-point repeatability")
    for cycle in (1,2):
        pair=[r for r in normal if r["group"]=="A" and r["cycle"]==cycle]
        if len(pair)==2:
            ax.bar(cycle-.15,np.linalg.norm(np.subtract(pair[-1]["end_xyz"],pair[0]["start_xyz"])),.3,color="#315b93",label="FK" if cycle==1 else None)
            ax.bar(cycle+.15,np.linalg.norm(np.subtract(pair[-1]["tag1"],pair[0]["tag0"])),.3,color="#0f8679",label="Tag" if cycle==1 else None)
    ax.set_xticks([1,2],["Cycle 1","Cycle 2 (unmatched)"])
    ax.legend()
    finish(ax)
    ax=panel("10   Leave-one-cycle-out  /  exploratory X 10 mm only")
    m=summary["normal_including_unmatched"]["models"]["tag"]
    for j,k in enumerate(("mae","rmse")):
        ax.bar(np.arange(5)+(j-.5)*.32,[v["validation"].get(k,np.nan) for v in m.values()],.32,label=k.upper(),color=["#315b93","#0f8679"][j])
    ax.set_xticks(range(5),["M0","M1","M2","M3\nnot identified","M4"])
    ax.legend()
    finish(ax)
    return files


def html(root,rows,files):
    titles=["指令与实测长度","有符号误差","正反向配对","距离响应与历史对照","量化与反馈","名义 FK 轨迹","姿态变化","固定点重复性","相对往返闭合","模型留出验证"]
    notes=["灰柱为指令，蓝方块为反馈 FK，橙点为相机系 Tag 位移。C01p 无有效视觉终点。",
           "绿色为正式样本，蓝色为起点不匹配，红色为保护退出。箱线仅描述两个点的跨度。",
           "第一轮满足同向起点要求。第二轮起点偏离参考 4.26 和 3.16 mm。",
           "I6、V8.1、V9 独立显示。V9 缺少 5 和 20 mm 有效光学结果。",
           "目标取整误差和控制跟踪误差是向量，数值不能直接相加。",
           "每段原点平移至零。XYZ 是基座方向，未标定真实 TCP。",
           "彩点为 FK，叉号为 Tag。颜色与误差图一致。",
           "E01p 发令前视觉质量不达标，无重复定位估计。",
           "前后端点在同一坐标系内相减，包含整个循环的漂移。",
           "仅两轮 X 10 mm 交替留出，第二轮起点失配。不能据此选择补偿参数。"]
    data=["data:image/svg+xml;base64,"+base64.b64encode((root/f).read_bytes()).decode() for f in files]
    page="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>I7 · 整臂精度实验</title>
<style>
body{margin:0;background:#eff3f6;color:#16324b;font:16px/1.65 system-ui,sans-serif}
main{max-width:1080px;margin:auto;padding:3vw}h1{font-size:clamp(24px,4vw,40px);margin:6px 0}
small{color:#136b65;letter-spacing:.12em;font-weight:650}section{background:white;padding:2vw;border-radius:14px;margin:18px 0}
nav{display:flex;flex-wrap:wrap;gap:7px}button,select{padding:9px 13px;border:1px solid #d5dfe9;background:white;color:#16324b;border-radius:8px;cursor:pointer}
button.active{background:#125c59;color:white}img{display:block;width:100%;max-width:850px;margin:auto}
table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums;white-space:nowrap;font-size:14px}
td,th{text-align:right;padding:9px;border-bottom:1px solid #d9e2e8}td:first-child,th:first-child{text-align:left}
.scroll{overflow:auto}b{color:#116b62}p{margin:8px 0}#note{padding:10px;background:#eef6f5}summary{cursor:pointer}
</style><main><small>JETROVER / I7　·　V9　·　2026-12-28</small>
<h1>整臂笛卡尔精度实验</h1>
<p>计划 60 段　·　尝试 10 段　·　发令 7 段　·　正常完成 5 段　·　正式样本 3 段</p>
<section><b>10 mm 前进和后退的 Tag 位移均值为 9.83 和 6.90 mm。</b>
<p>这两个均值包含一对起点失配样本。仅取匹配的一对，结果为 8.78 和 7.27 mm。暂不采用偏差补偿。</p>
<p>Tag 位于 J5 上游。夹爪工具中心和相机外参待标定。未执行插拔。</p></section>
<section><nav></nav><img id="fig" alt="实验图"><p id="note"></p></section>
<section><h2>逐段记录</h2>
<select id="filter"><option>所有尝试</option><option>正式统计</option><option>正常完成</option><option>保护退出</option><option>未发令</option></select>
<p id="count"></p><div class="scroll"><table><thead><tr><th>编号</th><th>指令 mm</th><th>状态</th><th>Tag mm</th><th>FK mm</th><th>三维误差 mm</th><th>方向 °</th><th>FK 姿态 °</th><th>Tag 姿态 °</th></tr></thead><tbody></tbody></table></div>
<p>方向误差为反馈 FK 与指令方向的夹角。空值表示没有合格测量。</p></section>
<section><h2>工位试摆</h2><p>网口中心在 J1 正前 225 mm，横偏 0，离桌高度取 J2 实测高度加 220 mm。面板正面朝向小车。先测量和校准，保持非接触。</p></section>
</main><script>
const [rows,files,titles,notes]=DATA;
const el=s=>document.querySelector(s);
function show(i){el('#fig').src=files[i];el('#fig').alt=titles[i];el('#note').textContent=notes[i];
document.querySelectorAll('nav button').forEach((b,j)=>b.classList.toggle('active',i===j))}
titles.forEach((t,i)=>{const b=document.createElement('button');b.textContent=(i+1)+' '+t;b.onclick=()=>show(i);el('nav').append(b)});show(0);
const fmt=v=>v==null?'—':v.toFixed(2);
function render(){let list=rows.filter(r=>[true,r.formal,r.complete,r.protection,!r.published][el('#filter').selectedIndex]);
el('#count').textContent=list.length+' 条记录';el('tbody').replaceChildren();
for(const r of list){let tr=el('tbody').insertRow();let state=!r.published?'未发令':r.protection?'保护退出':r.formal?'正式':'起点失配';
for(const v of [r.label,r.direction+' '+r.distance,state,...['tag','fk','base_error_mm','angle','fk_deg','tag_deg'].map(k=>fmt(r[k]))])tr.insertCell().textContent=v}}
el('#filter').onchange=render;render();
</script></html>"""
    (root/"report.html").write_text(page.replace("=DATA;", "="+json.dumps([rows,data,titles,notes]).replace("</","<\\/")+";"))


if __name__=="__main__":
    rows=json.loads((ROOT/"observations.json").read_text())
    summary=summarize(rows)
    (ROOT/"summary.json").write_text(json.dumps(summary,indent=2,allow_nan=False)+"\n")
    with (ROOT/"strokes.csv").open("w",newline="") as f:
        keys=list(dict.fromkeys(k for r in rows for k in r if k not in ("path","settled_window","end_R","tag_R")))
        writer=csv.DictWriter(f,fieldnames=keys,extrasaction="ignore",lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    html(ROOT,rows,plots(rows,summary,ROOT))
