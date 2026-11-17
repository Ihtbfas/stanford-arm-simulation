"""P2 数据绘图；这里不生成运动学位置，也不拟合/填充工作空间边界。"""

from pathlib import Path

import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.colors import Normalize
from matplotlib.patches import Circle
import numpy as np


BLUE, TEAL, ORANGE = "#305f85", "#2c8d83", "#cc7844"


def plot_workspace_study(wrists, tool, model, directory: str | Path) -> dict:
    """四类图使用保存的同一份样本；中文字体不可用时使用英文回退。"""
    available = {font.name for font in font_manager.fontManager.ttflist}
    font = next((name for name in ("Microsoft YaHei","Noto Sans CJK SC","WenQuanYi Micro Hei","SimHei","Noto Sans SC") if name in available), "DejaVu Sans")
    chinese = font != "DejaVu Sans"
    text = lambda zh, en: zh if chinese else en
    directory = Path(directory)
    directory.mkdir(parents=True,exist_ok=True)
    names = []
    baseline = wrists[-1]
    count = len(baseline.q)
    normalizer = Normalize(model.joint_limits[2,0],model.joint_limits[2,1])
    span = max(1.0,np.ceil((np.max(np.abs(baseline.points[:,:2]))+0.05)*10)/10)
    zcenter = round(float((baseline.points[:,2].min()+baseline.points[:,2].max())/2),1)
    zlimits = (zcenter-span,zcenter+span)
    subtitle = text(f"每组 {count:,} 个合法构型  |  seed={baseline.seed}  |  世界坐标，单位 m",
                    f"{count:,} configurations per case  |  seed={baseline.seed}  |  world coordinates [m]")

    def title(fig, zh, en, sub=subtitle):
        fig.suptitle(text(zh,en),fontsize=17,fontweight="bold",y=0.99,va="top")
        # 固定物理间距，避免短横图的标题与副标题重叠。
        fig.text(0.5,1-0.55/fig.get_figheight(),sub,ha="center",fontsize=10,color="#586772")

    def decorate(ax, horizontal, vertical, ylim=None):
        ax.set(xlabel=f"{horizontal} [m]",ylabel=f"{vertical} [m]",xlim=(-span,span),ylim=ylim or (-span,span))
        ax.set_aspect("equal",adjustable="box")
        ax.grid(True,color="#e8edf0",lw=0.6,zorder=0)
        ax.set_axisbelow(True)
        ax.spines[["top","right"]].set_visible(False)
        ax.tick_params(labelsize=9)

    def save(fig, name):
        fig.savefig(directory/name,dpi=160,facecolor="white")
        plt.close(fig)
        names.append(name)

    style = {"font.family":font,"font.size":10,"axes.unicode_minus":False,"grid.color":"#dfe5e9","grid.linewidth":0.6,
             "axes.labelcolor":"#263947","text.color":"#263947","axes.edgecolor":"#7d8b94"}
    with mpl.rc_context(style):
        p = baseline.points
        fig = plt.figure(figsize=(8.6,6.8))
        ax = fig.add_subplot(111,projection="3d")
        title(fig,"腕中心三维位置工作空间","Wrist-centre position workspace")
        scatter = ax.scatter(p[:,0],p[:,1],p[:,2],c=baseline.q[:,2],cmap="viridis",norm=normalizer,
                             s=1.4,alpha=0.27,edgecolors="none",depthshade=False,rasterized=True)
        ztop = np.ceil((p[:,2].max()+0.05)*10)/10
        ax.set(xlabel="X [m]",ylabel="Y [m]",zlabel="Z [m]",xlim=(-span,span),ylim=(-span,span),zlim=(0,ztop))
        ax.set_box_aspect((2*span,2*span,ztop))
        ax.set_proj_type("ortho")
        ax.view_init(elev=25,azim=-52)
        ax.set_xticks(np.linspace(-0.8*span,0.8*span,5))
        ax.set_yticks(np.linspace(-0.8*span,0.8*span,5))
        ax.scatter([0],[0],[model.base_height],color="#243b48",s=25,marker="x")
        for axis in (ax.xaxis,ax.yaxis,ax.zaxis):
            axis.set_pane_color((1,1,1,0))
        bar = fig.colorbar(mpl.cm.ScalarMappable(norm=normalizer,cmap="viridis"),ax=ax,shrink=0.65,pad=0.08)
        bar.set_label(text("J3 伸长 $q_3$ [m]","J3 extension $q_3$ [m]"))
        fig.subplots_adjust(left=0.01,right=0.91,bottom=0.09,top=0.88)
        fig.text(0.5,0.035,text("叉号为基座原点；点的疏密由关节采样决定，点云不是精确边界或体积。","Cross: base origin. Joint-uniform samples; the cloud is not an exact boundary or volume."),ha="center",fontsize=9)
        save(fig,"p2_wrist_3d.png")

        fig = plt.figure(figsize=(12,4.6))
        title(fig,"腕中心位置工作空间的三个投影","Wrist-centre position projections")
        grid = fig.add_gridspec(1,4,width_ratios=[1,1,1,0.045],left=0.065,right=0.94,bottom=0.17,top=0.81,wspace=0.30)
        for j,(a,b,label) in enumerate([(0,1,"XY"),(0,2,"XZ"),(1,2,"YZ")]):
            ax = fig.add_subplot(grid[0,j])
            ax.scatter(p[:,a],p[:,b],c=baseline.q[:,2],cmap="viridis",norm=normalizer,s=1.3,alpha=0.24,edgecolors="none",rasterized=True)
            decorate(ax,"XYZ"[a],"XYZ"[b],None if b==1 else zlimits)
            ax.set_title(label,fontsize=12,pad=10)
        fig.colorbar(mpl.cm.ScalarMappable(norm=normalizer,cmap="viridis"),cax=fig.add_subplot(grid[0,3])).set_label(text("J3 伸长 [m]","J3 extension [m]"))
        fig.text(0.5,0.045,text("三个面板中 1 m 的物理显示长度相同；仅表示腕中心位置。","Equal metric scales across panels; wrist-centre positions only."),ha="center",fontsize=9)
        save(fig,"p2_wrist_projections.png")

        fig, axes = plt.subplots(2,len(wrists),figsize=(max(9,4*len(wrists)),7.8),squeeze=False)
        title(fig,"第三关节最大伸长距离对腕中心空间的影响","Effect of maximum J3 extension on wrist-centre positions")
        fig.subplots_adjust(left=0.07,right=0.98,bottom=0.10,top=0.82,wspace=0.26,hspace=0.20)
        for j,sample in enumerate(wrists):
            color = (BLUE,TEAL,ORANGE)[j%3]
            for row,vertical in enumerate([1,2]):
                ax = axes[row,j]
                ax.scatter(sample.points[:,0],sample.points[:,vertical],s=1.2,alpha=0.22,color=color,edgecolors="none",rasterized=True)
                decorate(ax,"X","XYZ"[vertical],None if row==0 else zlimits)
                if row==0:
                    ax.set_title(f"$q_3$: {model.joint_limits[2,0]:.2f}–{sample.q3_max:.2f} m",fontsize=12,pad=10)
            axes[0,0].set_ylabel(text("XY 投影\nY [m]","XY projection\nY [m]"))
            axes[1,0].set_ylabel(text("XZ 投影\nZ [m]","XZ projection\nZ [m]"))
        fig.text(0.5,0.035,text("各组复用相同 J1/J2 与 J3 单位随机数；只改变伸长上限，不修改 P0。","Paired J1/J2 and J3 unit draws; only the sampled upper extension changes."),ha="center",fontsize=10)
        save(fig,"p2_extension_comparison.png")

        if tool is not None:
            fig, axes = plt.subplots(1,2,figsize=(9,5.5))
            title(fig,"腕中心与工具点：中心区域的 XY 位置对照","Wrist centre vs tool point: central XY region")
            fig.subplots_adjust(left=0.09,right=0.97,bottom=0.22,top=0.79,wspace=0.28)
            for ax,sample,color,zh,en in zip(axes,[baseline,tool],[BLUE,ORANGE],["腕中心",f"工具点（含 {model.tool_length:g} m 偏置）"],["Wrist centre",f"Tool point ({model.tool_length:g} m offset)"]):
                ax.scatter(sample.points[:,0],sample.points[:,1],s=2.0,color=color,alpha=0.38,edgecolors="none",rasterized=True)
                decorate(ax,"X","Y")
                ax.set(xlim=(-0.30,0.30),ylim=(-0.30,0.30))
                ax.set_title(text(zh,en),fontsize=12,pad=9)
                ax.add_patch(Circle((0,0),abs(model.joints[1].d_offset),fill=False,color="#65737b",ls="--",lw=0.9))
            radius = abs(model.joints[1].d_offset)
            fig.text(0.5,0.09,text(f"局部放大；虚线为肩偏置半径 {radius:g} m 的解析参考，不是点云拟合。",f"Zoomed region; dashed circle: analytic {radius:g} m shoulder-offset reference."),ha="center",fontsize=9)
            fig.text(0.5,0.04,text("前三关节样本完全配对；工具点另采样 J4～J6。这是位置对照，不是完整位姿空间。","Same J1–J3 draws; tool points additionally vary J4–J6. Position spaces, not full poses."),ha="center",fontsize=9)
            save(fig,"p2_tool_comparison.png")
    return {"figures":names,"font":font,"chinese_titles":chinese}
