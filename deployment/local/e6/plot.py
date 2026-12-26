"""PNG diagnostics with OpenCV, one task per set. No camera pixels."""
import cv2
import numpy as np


def draw(root,rows,values,summary):
    folder = root/"figures"
    folder.mkdir()
    for idx,task in enumerate(sorted({r["task"] for r in rows})):
        rr = [r for r in rows if r["task"]==task]
        vv = [v for v in values if v["task"]==task]
        keys = sorted({v["key"] for v in vv})
        # Plot one row per condition. Split scan into labeled axes.
        blocks = [[k for k in keys if k.startswith(axis+":")] for axis in "xyzXYZg"] if len(keys)>20 else [keys]
        for page,labels in enumerate(blocks):
            if not labels:
                continue
            if ":" in labels[0]:
                labels = sorted(labels,key=lambda k:float(k.split(":")[1]))
            def chart(title,fields,series,heat=False):
                w,h = max(1000,170+len(fields)*106),120+len(labels)*46
                img = np.full((h,w,3),251,np.uint8)
                def text(s,x,y,scale=.52):
                    cv2.putText(img,str(s),(x,y),cv2.FONT_HERSHEY_SIMPLEX,scale,(65,46,24),1,cv2.LINE_AA)
                text(task+"   /   "+title,25,36,.7)
                for j,f in enumerate(fields):
                    text(f,152+106*j,78)
                    cells = [series(k,j) for k in labels]
                    flat = [abs(x) for c in cells for x in c if x is not None]
                    peak = max(flat+[1e-12])
                    for n,(k,c) in enumerate(zip(labels,cells)):
                        x,y = 150+j*106,108+n*46
                        if not j:
                            text(k,24,y)
                        data = [t for t in c if t is not None]
                        if not data:
                            text("NA",x,y)
                            continue
                        mean = np.mean(data)
                        length = int(92*abs(mean)/peak)
                        if heat:
                            cv2.rectangle(img,(x,y-19),(x+96,y+6),(230,248-int(length*.6),239-length),-1)
                        else:
                            cv2.rectangle(img,(x,y+4),(x+length,y+9),(145,120,17),-1)
                            for t in data:
                                cv2.circle(img,(x+int(92*abs(t)/peak),y+7),2,(34,66,190),-1)
                        text(f"{mean:.4g}",x,y,.47)
                if not cv2.imwrite(str(folder/f"{idx}_{page}_{title}.png"),img):
                    raise IOError(title)
            def table(name,fields,data=vv):
                chart(name,fields,lambda k,j:[r.get(fields[j]) for r in data if r["key"]==k])
            table("response",["length","tokens_changed","bins_changed","l2","vs_zero","raw_l2","first","delta_mm","delta_rad","grip"])
            table("feasibility",["ik1","pass1","pass3","pass5","pass10","H","margin","mean_mm","mean_rad"])
            table("motion",["arm","magnitude","source_mm","path_mm","joint_path","target_angle","outside"])
            table("resources",["ms","peak_GiB","seed_sd_mm"],[dict(v,ms=None if v["cold"] else v["ms"],
                peak_GiB=v["peak_bytes"]/2**30 if v["peak_bytes"] else None,
                seed_sd_mm=summary[task+"/"+v["key"]]["seed_sd_mm"]) for v in vv])
            for field in ("channels","state","normalized","bins"):
                names = ["x","y","z","rx","ry","rz"]+(["grip"] if field=="channels" else ["g1","g2"])
                chart(field,names,lambda k,j:[r[field][j] for r in (vv if field=="channels" else rr) if r["key"]==k],True)
            if ":" in labels[0]:
                img = np.full((390,930,3),250,np.uint8)
                peak = max([v["l2"] for v in vv if v["key"] in labels]+[1e-10])
                for s,color in zip([7,19,41],[(130,111,0),(51,83,195),(162,44,122)]):
                    pts = []
                    for n,k in enumerate(labels):
                        v = next((v for v in vv if v["seed"]==s and v["key"]==k),None)
                        if v:
                            x = 50+n*105
                            pts.append([x,int(320-255*v["l2"]/peak)])
                            cv2.putText(img,k,(x-18,355),0,.48,(45,45,45),1)
                    if pts:
                        cv2.polylines(img,[np.int32(pts)],False,color,2)
                        cv2.putText(img,str(s),(580+[7,19,41].index(s)*90,32),0,.6,color,2)
                cv2.putText(img,f"{task} | L2 vs B1 | range 0 to {peak:.4g}",(22,32),0,.6,(45,45,45),1)
                cv2.imwrite(str(folder/f"{idx}_{page}_curve.png"),img)
        img = np.full((480,1050,3),250,np.uint8)
        for j,v in enumerate([min(vv,key=lambda x:x["H"]),max(vv,key=lambda x:x["H"])]):
            pts = np.asarray(v["trajectory_mm"])
            extent = max(1,np.abs(pts).max())
            for axis,color in enumerate([(125,97,0),(30,68,199),(167,58,121)]):
                xy = np.int32([[40+j*520+42*t,248-161*p[axis]/extent] for t,p in enumerate(pts)])
                cv2.polylines(img,[xy],False,color,2)
                for pt in xy:
                    cv2.circle(img,tuple(pt),3,color,-1)
                cv2.putText(img,"xyz"[axis],(40+j*520+axis*50,450),0,.6,color,2)
            cv2.putText(img,f"{v['key']} seed {v['seed']} H={v['H']} +/-{extent:.2f} mm",(25+j*520,42),0,.65,(44,44,44),1)
        cv2.imwrite(str(folder/f"{idx}_prefix.png"),img)
