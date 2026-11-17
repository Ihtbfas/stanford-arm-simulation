"""P2 统一入口：P0 FK 采样、可复现数据、腕中心图与工具点对照。"""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import shutil
import sys
import time

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))


def main():
    parser = argparse.ArgumentParser(description="P2 wrist-centre position workspace using unchanged P0 FK")
    # 研究参数集中在入口；机器人参数始终只读取 P0 config.json。
    parser.add_argument("--samples",type=int,default=24000,help="joint-uniform samples per case")
    parser.add_argument("--seed",type=int,default=20261117)
    parser.add_argument("--q3-max",type=float,nargs="+",help="comparison upper extensions [m]; P0 full range is always included")
    parser.add_argument("--include-tool",action="store_true",help="additional paired tool-point data and central XY comparison")
    parser.add_argument("--output-dir",type=Path,default=Path("outputs/p2"))
    parser.add_argument("--media-dir",type=Path,help="optional copy of PNG results for GitHub preview")
    args = parser.parse_args()
    if args.samples <= 0 or args.seed < 0:
        parser.error("samples must be positive and seed must be nonnegative")
    import matplotlib
    matplotlib.use("Agg")
    from stanford_arm.model import load_model
    from stanford_arm.workspace import WorkspaceSample, sample_workspace, audit_sample
    from stanford_arm.workspace_plots import plot_workspace_study

    try:
        model = load_model()
        lower, full_upper = model.joint_limits[2]
        requested = args.q3_max if args.q3_max is not None else [0.45,0.65]
        if any(not np.isfinite(value) or not lower <= value <= full_upper for value in requested):
            parser.error("q3-max values must be finite and within the P0 prismatic limits [m]")
        upper_values = sorted(set([*requested,float(full_upper)]))
        wrists = []
        for upper in upper_values:
            start = time.perf_counter()
            sample = sample_workspace(model,count=args.samples,seed=args.seed,q3_max=upper)
            wrists.append(sample)
            print(f"Computed wrist q3=[{lower:g},{upper:g}] m: {len(sample.q)} samples in {time.perf_counter()-start:.2f} s",flush=True)
        tool = sample_workspace(model,count=args.samples,seed=args.seed,target="tool") if args.include_tool else None
        pairs = [(f"wrist_{i}",sample) for i,sample in enumerate(wrists)]
        if tool is not None:
            pairs.append(("tool",tool))
        args.output_dir.mkdir(parents=True,exist_ok=True)
        arrays = {}
        for key,sample in pairs:
            arrays[key+"_q"],arrays[key+"_points"] = sample.q,sample.points
        data_path = args.output_dir/"workspace_samples.npz"
        np.savez_compressed(data_path,**arrays)
        cases = []
        # 对真正保存/重载的数组抽查，避免只验证内存中的同一份计算结果。
        with np.load(data_path,allow_pickle=False) as saved:
            for key,sample in pairs:
                reloaded = WorkspaceSample(saved[key+"_q"],saved[key+"_points"],sample.target,sample.seed,sample.q3_max)
                audit = audit_sample(reloaded,model)
                p = reloaded.points
                cases.append({
                    "key":key,"target":sample.target,"count":len(sample.q),"q3_range_m":[float(lower),sample.q3_max],
                    "varied_joints_1_based":[1,2,3] if sample.target=="wrist" else [1,2,3,4,5,6],
                    "audit":audit,"observed_min_xyz_m":p.min(axis=0).tolist(),"observed_max_xyz_m":p.max(axis=0).tolist(),
                    "observed_horizontal_radius_m":[float(np.linalg.norm(p[:,:2],axis=1).min()),float(np.linalg.norm(p[:,:2],axis=1).max())],
                })
        pairing = {"same_j1_j2_and_unit_q3_draws":True}
        if tool is not None:
            if not np.array_equal(wrists[-1].q[:,:3],tool.q[:,:3]):
                raise ValueError("tool and wrist samples are not paired")
            offset_error = float(np.max(np.abs(np.linalg.norm(tool.points-wrists[-1].points,axis=1)-model.tool_length)))
            if offset_error > 1e-12:
                raise ValueError("paired tool offset disagrees with the P0 model")
            pairing.update(tool_offset_m=model.tool_length,max_tool_offset_norm_error_m=offset_error)
        plot_info = plot_workspace_study(wrists,tool,model,args.output_dir)
        metadata = {
            "samples_per_case":args.samples,"seed":args.seed,"method":"uniform independent joint values (not Cartesian-uniform)",
            "q_units":["rad","rad","m","rad","rad","rad"],"position_units":"m","position_frame":"world",
            "q3_max_values_m":upper_values,"model_internal_units":"angles rad; lengths m","model":asdict(model),
            "wrist_fixed_joints_4_to_6_rad":list(model.reference_q[3:]),"pairing":pairing,
            "cases":cases,"data_file":data_path.name,**plot_info,
            "interpretation":"Finite point samples of position reachability; no exact boundary, volume or full-pose claim.",
        }
        (args.output_dir/"metadata.json").write_text(json.dumps(metadata,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")
        if args.media_dir:
            args.media_dir.mkdir(parents=True,exist_ok=True)
            for name in plot_info["figures"]:
                source,destination = args.output_dir/name,args.media_dir/name
                if source.resolve()!=destination.resolve():
                    shutil.copyfile(source,destination)
        print(f"Saved {len(cases)} datasets and {len(plot_info['figures'])} figures in {args.output_dir}",flush=True)
        print("Reloaded NPZ: finite/limits checked for all rows; 64 or fewer rows per case recalculated with P0 FK.",flush=True)
    except (OSError,ValueError) as error:
        parser.error(str(error))


if __name__=="__main__":
    main()
