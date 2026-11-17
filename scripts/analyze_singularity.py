"""P3 可复现实验：几何雅可比、世界角速度差分、秩/SVD 与静态姿态。"""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import shutil
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))


def main():
    # Windows 重定向时也保持 UTF-8，中文绘图诊断可被调用者正确读取。
    for stream in (sys.stdout,sys.stderr):
        if hasattr(stream,"reconfigure"): stream.reconfigure(encoding="utf-8")
    parser=argparse.ArgumentParser(description="P3 Stanford Arm geometric Jacobian and separate singularity mechanisms")
    parser.add_argument("--length-scale",type=float,help="characteristic length [m]; default: midpoint of P0 q3 limits")
    parser.add_argument("--rtol",type=float,default=1e-9,help="relative SVD rank threshold")
    parser.add_argument("--sweep-points",type=int,default=121)
    parser.add_argument("--random-checks",type=int,default=16)
    parser.add_argument("--seed",type=int,default=20261117)
    parser.add_argument("--output-dir",type=Path,default=Path("outputs/p3"))
    parser.add_argument("--media-dir",type=Path,help="optional copy of the three main PNGs")
    args=parser.parse_args()
    if args.sweep_points<2 or args.random_checks<0 or args.seed<0:
        parser.error("sweep-points >=2, random-checks >=0 and seed >=0 are required")
    if not np.isfinite(args.rtol) or not 0<args.rtol<1:
        parser.error("rtol must be finite and within (0,1)")
    if args.length_scale is not None and (not np.isfinite(args.length_scale) or args.length_scale<=0):
        parser.error("length-scale must be finite and positive [m]")
    import matplotlib
    matplotlib.use("Agg")
    from stanford_arm.model import load_model
    from stanford_arm.kinematics import frame_transforms
    from stanford_arm.singularity import geometric_jacobian,finite_difference_jacobian,normalize_jacobian,normalized_blocks,matrix_metrics
    from stanford_arm.singularity_plots import plot_singularity_results,BLOCKS

    try:
        model=load_model()
        nominal=float(np.mean(model.joint_limits[2]))
        length=nominal if args.length_scale is None else args.length_scale
        angles=np.deg2rad([25,40,-35,50,20])
        normal=np.array([angles[0],angles[1],nominal,angles[2],angles[3],angles[4]])
        wrist=normal.copy(); wrist[4]=0
        arm=normal.copy(); arm[1]=0
        examples=[("normal",normal),("wrist",wrist),("arm",arm)]
        cases=[]; arrays={}
        for name,q in examples:
            J=geometric_jacobian(q,model)
            blocks=normalized_blocks(q,model,length)
            frames=frame_transforms(q,model)
            cases.append({"name":name,"q":q.tolist(),"geometric_J":J.tolist(),
                          "normalized_blocks":{key:value.tolist() for key,value in blocks.items()},
                          "metrics":{key:matrix_metrics(value,args.rtol) for key,value in blocks.items()},
                          "wrist_axis4_axis6_dot":float(frames[4,:3,2]@frames[6,:3,2])})
            arrays["q_"+name]=q; arrays["J_"+name]=J
        # 在限位内部采样，排除接近 q2/q5=0 的候选作为随机正常核验。
        limits=model.joint_limits; span=limits[:,1]-limits[:,0]
        rng=np.random.default_rng(args.seed)
        pool=rng.uniform(limits[:,0]+0.2*span,limits[:,1]-0.2*span,(max(64,4*args.random_checks),6))
        pool=pool[(np.abs(pool[:,1])>np.deg2rad(5)) & (np.abs(pool[:,4])>np.deg2rad(5))]
        if len(pool)<args.random_checks: raise ValueError("insufficient regular FD samples; change seed or sample request")
        fd_q=np.vstack([normal,wrist,arm,pool[:args.random_checks]])
        full_errors=[]; wrist_errors=[]; analytic=[]; numerical=[]; wrist_numerical=[]
        for q in fd_q:
            J=geometric_jacobian(q,model)
            fd=finite_difference_jacobian(q,model)
            Jw=geometric_jacobian(q,model,"wrist")
            fdw=finite_difference_jacobian(q,model,"wrist")
            full_errors.append(np.max(np.abs(normalize_jacobian(J-fd,length)),axis=0))
            wrist_errors.append(np.max(np.abs(normalize_jacobian(Jw-fdw,length)),axis=0))
            analytic.append(J); numerical.append(fd); wrist_numerical.append(fdw)
        full_errors=np.array(full_errors); wrist_errors=np.array(wrist_errors)
        max_error=float(full_errors.max()); max_wrist_error=float(wrist_errors.max())
        if max(max_error,max_wrist_error)>1e-7:
            raise ValueError("finite-difference discrepancy exceeds the 1e-7 normalized tolerance")
        arrays.update(fd_q=fd_q,fd_analytic=np.array(analytic),fd_numerical=np.array(numerical),
                      fd_wrist_numerical=np.array(wrist_numerical),fd_column_errors=full_errors,fd_wrist_column_errors=wrist_errors)
        sweep_angles=np.geomspace(20,1e-6,args.sweep_points)
        arrays["angles_deg"]=sweep_angles
        for prefix,index in [("q2",1),("q5",4)]:
            collected={key:[] for key in BLOCKS}
            for angle in sweep_angles:
                q=normal.copy(); q[index]=np.deg2rad(angle)
                blocks=normalized_blocks(q,model,length)
                for key in BLOCKS: collected[key].append(matrix_metrics(blocks[key],args.rtol))
            for key,items in collected.items():
                arrays[f"{prefix}_{key}_sigma"]=np.array([item["singular_values"] for item in items])
                arrays[f"{prefix}_{key}_ratio"]=np.array([item["ratio"] for item in items])
                arrays[f"{prefix}_{key}_rank"]=np.array([item["rank"] for item in items])
        args.output_dir.mkdir(parents=True,exist_ok=True)
        data_path=args.output_dir/"singularity_data.npz"
        np.savez_compressed(data_path,**arrays)
        with np.load(data_path,allow_pickle=False) as saved:
            arrays={key:saved[key] for key in saved.files}
            if not all(np.isfinite(value).all() for value in arrays.values()):
                raise ValueError("nonfinite saved experiment data")
        plot_info=plot_singularity_results(cases,arrays,model,length,args.rtol,args.output_dir)
        report={"reference_point":"P0 TCP; world-expressed linear velocity and angular velocity", 
                "q_units":["rad","rad","m","rad","rad","rad"],"length_scale_m":length,"rank_rtol":args.rtol,
                "normalization":"x=[q1,q2,q3/L,q4,q5,q6]; output=[v/L;omega]; Jbar=diag(I/L,I) J diag(1,1,L,1,1,1)",
                "model_internal_units":"angles rad; lengths m","model":asdict(model),"cases":cases,
                "fd":{"rotation_step_rad":1e-6,"prismatic_step_m":1e-6,"error_tolerance":1e-7,
                      "checked_configurations":len(fd_q),"random_seed":args.seed,"random_regular_configurations":args.random_checks,
                      "max_normalized_error":max_error,"max_normalized_wrist_error":max_wrist_error,
                      "column_max_normalized_errors":full_errors.max(axis=0).tolist()},
                "sweeps":{"points_per_direction":args.sweep_points,"angle_range_deg":[20,1e-6],"side":"positive; exact zero stored as separate case"},
                "data_file":data_path.name,**plot_info}
        (args.output_dir/"analysis.json").write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")
        if args.media_dir:
            args.media_dir.mkdir(parents=True,exist_ok=True)
            for name in plot_info["figures"]:
                source,destination=args.output_dir/name,args.media_dir/name
                if source.resolve()!=destination.resolve(): shutil.copyfile(source,destination)
        for case in cases:
            ranks=[case["metrics"][key]["rank"] for key in BLOCKS]
            print(f"{case['name']}: ranks (Abar,C,Jbar)={ranks}")
        print(f"FD {len(fd_q)} configurations: normalized TCP error {max_error:.3e}; wrist error {max_wrist_error:.3e}")
        print(f"Saved {len(plot_info['figures'])} main figures and data in {args.output_dir}")
    except (OSError,ValueError) as error:
        parser.error(str(error))


if __name__=="__main__": main()
