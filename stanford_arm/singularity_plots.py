"""P3 静态姿态复用 P1 RobotScene；数值图只绘制实验保存的数据。"""

from pathlib import Path

import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np

from .kinematics import frame_transforms
from .motion import DemoMotion
from .visualization import RobotScene


BLOCKS=("arm_position","wrist_rotation","tcp")
COLORS=("#305f85","#2c8d83","#b56537")


def plot_singularity_results(cases, arrays, model, length_scale, rtol, directory):
    directory=Path(directory)
    directory.mkdir(parents=True,exist_ok=True)
    available={font.name for font in font_manager.fontManager.ttflist}
    font=next((name for name in ("Microsoft YaHei","Noto Sans CJK SC","WenQuanYi Micro Hei","SimHei") if name in available),"DejaVu Sans")
    text=lambda zh,en: zh if font!="DejaVu Sans" else en
    names=[]
    case_labels=[text("正常","Normal"),text("腕部奇异","Wrist singular"),text("本体奇异","Arm singular")]
    block_labels=[text(r"本体位置 $\bar A$",r"Arm position $\bar A$"),text("腕角速度 $C$","Wrist rotation $C$"),text(r"完整 TCP $\bar J$",r"Full TCP $\bar J$")]
    style={"font.family":font,"font.size":10,"axes.unicode_minus":False,"text.color":"#263947",
           "axes.labelcolor":"#263947","grid.color":"#e5eaee","grid.linewidth":0.6}

    def header(fig,zh,en,subtitle):
        fig.suptitle(text(zh,en),fontsize=17,fontweight="bold",y=0.99,va="top")
        fig.text(0.5,1-0.55/fig.get_figheight(),subtitle,ha="center",fontsize=10,color="#586772")

    def save(fig,name):
        fig.savefig(directory/name,dpi=160,facecolor="white")
        plt.close(fig); names.append(name)

    with mpl.rc_context(style):
        q=np.array([case["q"] for case in cases])
        motion=DemoMotion(np.arange(3,dtype=float),q,tuple(case_labels),((),(),()),1,3.0)
        scene=RobotScene(model,motion,width=1000,height=800)
        try:
            # 只保留 P1 的机械臂视图；移除动画 UI，避免把独立姿态画成轨迹。
            for ax in scene.fig.axes:
                if ax is not scene.ax: ax.set_visible(False)
            for item in scene.fig.texts: item.set_visible(False)
            scene.trail.set_visible(False)
            scene.fig.set_facecolor("white"); scene.ax.set_facecolor("white")
            scene.ax.set_position([0.035,0.22,0.93,0.64])
            for label in scene.labels.values():
                label.set_fontsize(10)
                label.set_zorder(20)
            for label in scene.tool_labels: label.set_fontsize(8)
            for axis in (scene.ax.xaxis,scene.ax.yaxis,scene.ax.zaxis): axis.label.set_fontsize(11)
            scene.ax.tick_params(labelsize=9)
            axis4,=scene.ax.plot([],[],[],color="#a24e80",lw=2.0,label="z4")
            axis6,=scene.ax.plot([],[],[],color="#21899c",ls="--",lw=2.0,label="z6")
            label4=scene.ax.text(0,0,0,"z4",color="#a24e80",fontsize=11)
            label6=scene.ax.text(0,0,0,"z6",color="#21899c",fontsize=11)
            lost,=scene.ax.plot([],[],[],color="#c5504c",ls="--",lw=2,marker="x",markevery=[1])
            lost_label=scene.ax.text(0,0,0,"lost v_w",color="#c5504c",fontsize=10)
            heading=scene.fig.text(0.5,0.97,"",ha="center",fontsize=17,fontweight="bold")
            row1=scene.fig.text(0.5,0.13,"",ha="center",fontsize=12)
            row2=scene.fig.text(0.5,0.09,"",ha="center",fontsize=12)
            ranks=scene.fig.text(0.5,0.035,"",ha="center",fontsize=12)
            snapshots=[]
            for i,case in enumerate(cases):
                scene.update(i)
                frames=frame_transforms(q[i],model); wrist=frames[3,:3,3]
                scene.labels["J1"].set_position_3d(frames[1,:3,3]+[0.11,-0.10,0.02])
                z4,z6=frames[4,:3,2],frames[6,:3,2]
                axis4.set_data_3d(np.array([wrist-0.04*z4,wrist+0.20*z4]).T)
                axis6.set_data_3d(np.array([wrist-0.04*z6,wrist+0.28*z6]).T)
                label4.set_position_3d(wrist+0.20*z4+[-0.05,0,0.01])
                label6.set_position_3d(wrist+0.28*z6+[0.02,0,0])
                lost.set_visible(i==2); lost_label.set_visible(i==2)
                if i==2:
                    missing_direction=np.array([-np.sin(q[i,0]),np.cos(q[i,0]),0])
                    end=wrist+0.23*missing_direction
                    lost.set_data_3d(np.array([wrist,end]).T)
                    lost_label.set_position_3d(end+[0,0,0.16])
                heading.set_text(case_labels[i])
                d=np.rad2deg(q[i,[0,1,3,4,5]])
                row1.set_text(f"q1={d[0]:+.0f}°   q2={d[1]:+.0f}°   q3={q[i,2]:.2f} m")
                row2.set_text(f"q4={d[2]:+.0f}°   q5={d[3]:+.0f}°   q6={d[4]:+.0f}°")
                r=[case["metrics"][key]["rank"] for key in BLOCKS]
                ranks.set_text(f"rank (Abar, C, Jbar) = ({r[0]}, {r[1]}, {r[2]})")
                scene.fig.canvas.draw()
                snapshots.append(np.asarray(scene.fig.canvas.buffer_rgba()).copy())
                scene.fig.savefig(directory/f"pose_{case['name']}.png",dpi=100)
        finally:
            plt.close(scene.fig)
        fig,axes=plt.subplots(1,3,figsize=(18,6.3))
        header(fig,"正常与两种奇异位形：沿用 P1 机械臂几何","Normal and singular configurations: unchanged P1 geometry",
               text(f"L={length_scale:g} m；数值秩：σ > {rtol:g} σ_max；三个姿态独立，不连成轨迹。",f"L={length_scale:g} m; rank: sigma > {rtol:g} sigma_max; independent static poses."))
        fig.subplots_adjust(left=0.005,right=0.995,bottom=0.065,top=0.84,wspace=0.01)
        for ax,pixels in zip(axes,snapshots): ax.imshow(pixels); ax.axis("off")
        fig.text(0.5,0.025,text("紫实线 z4 / 蓝虚线 z6；腕奇异时重合。红虚线为本体缺失的腕中心瞬时速度方向。","Magenta z4 / cyan z6 coincide at wrist singularity; red dashed line is the lost arm-position direction."),ha="center",fontsize=10)
        save(fig,"p3_pose_comparison.png")

        fig,axes=plt.subplots(1,2,figsize=(11.7,5.3))
        header(fig,"接近奇异位形时的最小/最大奇异值比","Approaching singularities: minimum/maximum singular-value ratio",
               text(f"L={length_scale:g} m；曲线从 20° 正侧逼近 1e-6°；精确 0° 单独验证。",f"L={length_scale:g} m; approach from +20 to +1e-6 degrees; exact zero checked separately."))
        fig.subplots_adjust(left=0.085,right=0.98,bottom=0.18,top=0.76,wspace=0.24)
        angles=arrays["angles_deg"]
        for j,(prefix,symbol) in enumerate([("q2","q_2"),("q5","q_5")]):
            ax=axes[j]
            for key,label,color in zip(BLOCKS,block_labels,COLORS):
                ax.loglog(angles,arrays[f"{prefix}_{key}_ratio"],color=color,lw=1.8,label=label)
            ax.axhline(rtol,color="#76828b",ls="--",lw=1.1)
            ax.invert_xaxis()
            ax.set(xlabel=f"${symbol}$ [deg]",ylabel=r"$\sigma_{min}/\sigma_{max}$",ylim=(rtol/10,1.2))
            ax.set_title(text("本体候选：q2 → 0","Arm candidate: q2 to 0") if j==0 else text("腕部候选：q5 → 0","Wrist candidate: q5 to 0"),fontsize=12,pad=9)
            ax.grid(True,which="major"); ax.spines[["top","right"]].set_visible(False)
        handles,labels=axes[0].get_legend_handles_labels()
        fig.legend(handles,labels,loc="center",bbox_to_anchor=(0.52,0.835),ncol=3,frameon=False,fontsize=10)
        fig.text(0.5,0.045,text("虚线为相对秩阈值；曲线不包含 0°。角度越接近零，对应子矩阵及完整 J 的比值越小。","Dashed line: relative rank threshold. Curves exclude zero; exact-zero ranks are reported separately."),ha="center",fontsize=9)
        save(fig,"p3_singularity_trends.png")

        fig,axes=plt.subplots(1,3,figsize=(12,5.3))
        header(fig,"三种位形的归一化奇异值谱","Normalized singular-value spectra of the three configurations",
               text(f"Abar、C、Jbar 均无长度量纲；L={length_scale:g} m。",f"Abar, C and Jbar are length-dimensionless; L={length_scale:g} m."))
        fig.subplots_adjust(left=0.07,right=0.98,bottom=0.20,top=0.76,wspace=0.26)
        for ax,key,label in zip(axes,BLOCKS,block_labels):
            for i,(case,case_label,color,marker,linestyle) in enumerate(zip(cases,case_labels,COLORS,["o","s","^"],["-","--",":"])):
                values=np.array(case["metrics"][key]["singular_values"])
                ax.semilogy(np.arange(1,len(values)+1),np.maximum(values,1e-16),label=case_label,color=color,ls=linestyle,
                            marker=marker,markersize=6-i,markerfacecolor="white",lw=1.5)
            ax.set(title=label,xlabel=text("奇异值序号（由大到小）","Singular-value index"),ylabel=text("奇异值（无量纲）","Singular value"),ylim=(5e-17,3))
            ax.set_xticks(np.arange(1,len(values)+1)); ax.grid(True,which="major")
            ax.spines[["top","right"]].set_visible(False)
        handles,labels=axes[0].get_legend_handles_labels()
        fig.legend(handles,labels,loc="center",bbox_to_anchor=(0.52,0.835),ncol=3,frameon=False)
        fig.text(0.5,0.075,text("仅绘图时将 <1e-16 的值置于底线；原始数值保留。子矩阵谱重合表示相应机制未受另一个候选改变。","Display only: values below 1e-16 sit on the floor; raw values retained. Coincident submatrix spectra are expected."),ha="center",fontsize=9)
        save(fig,"p3_singular_values.png")
    return {"figures":names,"font":font,"chinese_titles":font!="DejaVu Sans"}
