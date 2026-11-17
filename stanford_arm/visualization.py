"""P1 低面数实体绘图。所有关节原点、方向、TCP 均来自 P0 FK。"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import to_rgb
from matplotlib.patches import Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from .kinematics import forward_kinematics, frame_transforms
from .model import RobotModel
from .motion import DemoMotion, NATIVE_DURATION


NAVY = "#284e65"
ORANGE = "#d77830"
SILVER = "#a8bac5"
TEXT = "#213744"
BG = "#f8fafb"
AXIS_COLORS = ("#cd4a45", "#399b71", "#3974b8")


def choose_format(requested: str) -> str:
    """auto 优先 MP4；没有系统 FFmpeg 时使用独立的 Pillow GIF writer。"""
    from matplotlib.animation import FFMpegWriter

    if requested not in ("auto", "mp4", "gif"):
        raise ValueError("format must be auto, mp4 or gif")
    if requested == "gif":
        return "gif"
    if FFMpegWriter.isAvailable():
        return "mp4"
    if requested == "mp4":
        raise RuntimeError("FFmpeg unavailable; install it or use --format gif")
    return "gif"


def export_animation(scene, path):
    """把同一个绘图更新函数用于真实 MP4/GIF 导出。"""
    from pathlib import Path
    from matplotlib.animation import FFMpegWriter, FuncAnimation, PillowWriter

    path = Path(path)
    if path.suffix.lower() not in (".mp4", ".gif"):
        raise ValueError("animation output must be .mp4 or .gif")
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.suffix.lower() == ".mp4":
        choose_format("mp4")
        writer = FFMpegWriter(fps=scene.motion.fps, codec="libx264", bitrate=2200,
                              extra_args=["-pix_fmt", "yuv420p", "-movflags", "+faststart"])
    else:
        writer = PillowWriter(fps=scene.motion.fps)
    animation = FuncAnimation(scene.fig, scene.update, frames=len(scene.motion.q),
                              interval=1000 / scene.motion.fps, blit=False, cache_frame_data=False)

    def progress(frame, total):
        if frame % 100 == 0 or frame == total - 1:
            print(f"Rendering {path.name}: {frame + 1}/{total}", flush=True)

    animation.save(path, writer=writer, dpi=100, progress_callback=progress)


def cylinder_faces(start, end, radius: float, sides: int = 18) -> list[np.ndarray]:
    """圆柱侧面与两端盖；中心线严格经过输入端点，零长度时不绘制。"""
    start, end = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
    axis = end - start
    length = np.linalg.norm(axis)
    if length < 1e-12:
        return []
    axis /= length
    helper = np.eye(3)[np.argmin(np.abs(axis))]
    x = np.cross(axis, helper)
    x /= np.linalg.norm(x)
    y = np.cross(axis, x)
    angles = np.linspace(0, 2 * np.pi, sides, endpoint=False)
    radial = radius * (np.cos(angles)[:, None] * x + np.sin(angles)[:, None] * y)
    first, last = start + radial, end + radial
    faces = [np.array([first[i], first[(i + 1) % sides], last[(i + 1) % sides], last[i]]) for i in range(sides)]
    return faces + [first[::-1], last]


class RobotScene:
    """持有一组可重复更新的 artists，避免每帧重建坐标轴。"""

    axis_length = 0.10

    def __init__(self, model: RobotModel, motion: DemoMotion, width: int = 1280, height: int = 720):
        self.model, self.motion = model, motion
        # 缓存调用既有 FK 的结果；没有另一套运动学或外观修正矩阵。
        self.frames = np.array([frame_transforms(q, model) for q in motion.q])
        self.tools = np.array([forward_kinematics(q, model) for q in motion.q])
        self.path = self.tools[:, :3, 3]
        self.scale = width / 1280
        self.fig = plt.figure(figsize=(width / 100, height / 100), dpi=100, facecolor=BG)
        self.ax = self.fig.add_axes([0.015, 0.115, 0.735, 0.755], projection="3d", facecolor=BG)
        self.ax.set_proj_type("ortho")
        self.ax.view_init(elev=23, azim=-100)
        points = np.concatenate([self.frames[:, :, :3, 3].reshape(-1, 3), self.path])
        bound = max(0.65, np.max(np.abs(points[:, :2])) + 0.19)
        ztop = max(1.1, np.max(points[:, 2]) + 0.20)
        self.ax.set(xlim=(-bound, bound), ylim=(-bound, bound), zlim=(-0.04, ztop))
        self.ax.set_box_aspect((2 * bound, 2 * bound, ztop + 0.04), zoom=1.16)
        for axis, label in zip((self.ax.xaxis, self.ax.yaxis, self.ax.zaxis), ("X [m]", "Y [m]", "Z [m]")):
            axis.set_pane_color((1, 1, 1, 0))
            axis.label.set_color(TEXT)
            axis.label.set_fontsize(12 * self.scale)
            axis.set_label_text(label)
        self.ax.tick_params(labelsize=10 * self.scale, colors="#677b88", pad=0)
        self.ax.grid(False)
        for value in np.linspace(-bound, bound, 9):
            self.ax.plot([-bound, bound], [value, value], [0, 0], color="#e4eaf0", lw=0.6 * self.scale)
            self.ax.plot([value, value], [-bound, bound], [0, 0], color="#e4eaf0", lw=0.6 * self.scale)

        self.fig.text(0.04, 0.935, "STANFORD ARM", fontsize=25 * self.scale, weight="bold", color=TEXT)
        self.fig.text(0.04, 0.895, "RRPRRR  /  joint-space motion  /  P0 forward kinematics", fontsize=11 * self.scale, color="#647986")
        self.cylinders = {}
        for name, color in [("foot", NAVY), ("pedestal", NAVY), ("turntable", SILVER), ("shoulder", NAVY),
                            ("hinge", ORANGE), ("sleeve", NAVY), ("collar", ORANGE), ("rod", SILVER),
                            ("wrist", NAVY), ("tool", ORANGE)]:
            mesh = Poly3DCollection([], edgecolors="none", zsort="average")
            shades = 0.72 + 0.28 * (0.5 + 0.5 * np.cos(np.linspace(0, 2 * np.pi, 18, endpoint=False)))
            mesh.set_facecolor([np.array(to_rgb(color)) * s for s in [*shades, 0.80, 1.0]])
            self.ax.add_collection3d(mesh)
            self.cylinders[name] = mesh
        self.wrist_rings = [self.ax.plot([], [], [], color=c, lw=3.4 * self.scale)[0] for c in ("#d19546", "#5e9e9b", "#8b77ac")]
        self.tool_axes = [self.ax.plot([], [], [], color=c, lw=2.3 * self.scale)[0] for c in AXIS_COLORS]
        self.tool_labels = [self.ax.text(0, 0, 0, label, color=c, fontsize=10 * self.scale, weight="bold") for label, c in zip(("xT", "yT", "zT"), AXIS_COLORS)]
        self.gripper, = self.ax.plot([], [], [], color="#385366", lw=3.3 * self.scale)
        self.tool_flag, = self.ax.plot([], [], [], color=ORANGE, lw=5 * self.scale)
        self.trail, = self.ax.plot([], [], [], color="#c85857", lw=1.5 * self.scale, alpha=0.8)
        self.labels = {name: self.ax.text(0, 0, 0, name, fontsize=10 * self.scale, color=TEXT) for name in ("J1", "J2", "J3 (P)", "J4 / J5 / J6", "TCP")}

        # 同一工具旋转矩阵的放大方向指示，便于看清 J6；不是额外机械结构。
        compass = self.fig.add_axes([0.045, 0.64, 0.17, 0.20], projection="3d", facecolor=BG)
        compass.set(xlim=(-1.2, 1.2), ylim=(-1.2, 1.2), zlim=(-1.2, 1.2))
        compass.set_box_aspect((1, 1, 1))
        compass.set_proj_type("ortho")
        compass.view_init(elev=23, azim=-100)
        compass.set_axis_off()
        self.orientation_axes = [compass.plot([], [], [], color=c, lw=2.5 * self.scale)[0] for c in AXIS_COLORS]
        self.orientation_labels = [compass.text(0, 0, 0, label, color=c, fontsize=11 * self.scale) for label, c in zip("xyz", AXIS_COLORS)]
        self.fig.text(0.06, 0.835, "TOOL ORIENTATION", fontsize=9 * self.scale, weight="bold", color="#677b88")

        panel = self.fig.add_axes([0.77, 0.18, 0.21, 0.68], facecolor=BG)
        panel.set(xlim=(0, 1), ylim=(0, 1))
        panel.axis("off")
        self.phase_text = panel.text(0, 0.98, "", fontsize=17 * self.scale, weight="bold", color=TEXT)
        self.time_text = panel.text(0, 0.91, "", fontsize=11 * self.scale, color="#677b88")
        panel.text(0, 0.83, "JOINT COMMANDS", fontsize=10 * self.scale, color="#677b88", weight="bold")
        self.q_text, self.bars = [], []
        for i in range(6):
            y = 0.76 - 0.087 * i
            panel.text(0, y, f"J{i + 1}", color=TEXT, fontsize=12 * self.scale, weight="bold")
            self.q_text.append(panel.text(0.27, y, "", fontsize=12 * self.scale, color=TEXT, family="DejaVu Sans Mono"))
            panel.add_patch(Rectangle((0.02, y - 0.030), 0.93, 0.009, color="#e2e8ec"))
            bar = Rectangle((0.02, y - 0.030), 0.5, 0.009, color=SILVER)
            panel.add_patch(bar)
            self.bars.append(bar)
        panel.text(0, 0.18, "TCP POSITION [m]", fontsize=10 * self.scale, color="#677b88", weight="bold")
        self.position_text = panel.text(0, 0.035, "", fontsize=12 * self.scale, family="DejaVu Sans Mono", color=TEXT, linespacing=1.4)
        self.note = self.fig.text(0.77, 0.13, "", fontsize=10 * self.scale, color="#677b88")
        self.fig.text(0.04, 0.020, "Red trail: tool point (TCP)  |  Tool axes: x red, y green, z blue", fontsize=10 * self.scale, color="#677b88")
        timeline = self.fig.add_axes([0.045, 0.065, 0.925, 0.013])
        timeline.set(xlim=(0, 24), ylim=(0, 1))
        timeline.axis("off")
        for start, end, color in [(0, 1, "#b9c8d1"), (1, 11, NAVY), (11, 15, ORANGE), (15, 23, "#57998c"), (23, 24, "#b9c8d1")]:
            timeline.add_patch(Rectangle((start, 0), end - start - 0.06, 1, facecolor=color))
        self.time_cursor, = timeline.plot([0, 0], [-0.2, 1.2], color=TEXT, lw=2 * self.scale, clip_on=False)
        self.update(0)

    def _cylinder(self, name, start, end, radius):
        self.cylinders[name].set_verts(cylinder_faces(start, end, radius))

    def update(self, index: int):
        frames, tool = self.frames[index], self.tools[index]
        o1, shoulder, wrist = frames[1, :3, 3], frames[2, :3, 3], frames[3, :3, 3]
        u3 = frames[3, :3, 2]
        hinge_axis = frames[2, :3, 2]  # 改进 DH：J2 沿 z2，而不是 z1。
        tcp = tool[:3, 3]
        # 下列半径/厚度仅为显示外形，不改变关节中心或 FK。
        self._cylinder("foot", [0, 0, 0], [0, 0, 0.065], 0.13)
        self._cylinder("pedestal", [0, 0, 0.065], o1, 0.065)
        self._cylinder("turntable", o1 - [0, 0, 0.035], o1 + [0, 0, 0.025], 0.09)
        self._cylinder("shoulder", o1, shoulder, 0.055)
        self._cylinder("hinge", shoulder - 0.04 * hinge_axis, shoulder + 0.04 * hinge_axis, 0.065)
        # 固定套筒止于最小伸长距离；细内杆从套筒内延伸到真正的腕中心。
        sleeve_length = self.model.joint_limits[2, 0]
        sleeve_end = shoulder + sleeve_length * u3
        self._cylinder("sleeve", shoulder, sleeve_end, 0.044)
        self._cylinder("collar", sleeve_end - 0.014 * u3, sleeve_end + 0.014 * u3, 0.049)
        self._cylinder("rod", shoulder + 0.7 * sleeve_length * u3, wrist, 0.022)
        self._cylinder("wrist", wrist - 0.026 * u3, wrist + 0.026 * u3, 0.035)
        self._cylinder("tool", frames[6, :3, 3], tcp, 0.012)
        angles = np.linspace(0, 2 * np.pi, 49)
        for ring, frame, radius in zip(self.wrist_rings, frames[4:7], (0.067, 0.055, 0.043)):
            points = wrist + radius * (np.cos(angles)[:, None] * frame[:3, 0] + np.sin(angles)[:, None] * frame[:3, 1])
            ring.set_data_3d(points.T)
        for axis, (artist, label) in enumerate(zip(self.tool_axes, self.tool_labels)):
            end = tcp + self.axis_length * tool[:3, axis]
            artist.set_data_3d(np.array([tcp, end]).T)
            label.set_position_3d(end + 0.01 * tool[:3, axis])
            self.orientation_axes[axis].set_data_3d(np.array([np.zeros(3), tool[:3, axis]]).T)
            self.orientation_labels[axis].set_position_3d(1.18 * tool[:3, axis])
        # 抓手处于工具局部 x-z 平面；不对称色条让 J6 的滚转清晰可见。
        x, z = tool[:3, 0], tool[:3, 2]
        grip = np.array([tcp - 0.032 * x, tcp - 0.032 * x - 0.035 * z,
                         tcp + 0.032 * x - 0.035 * z, tcp + 0.032 * x])
        self.gripper.set_data_3d(grip.T)
        self.tool_flag.set_data_3d(np.array([tcp - 0.025 * z, tcp - 0.025 * z + 0.047 * x]).T)
        self.trail.set_data_3d(self.path[:index + 1].T)
        positions = {"J1": o1 + [-0.10, -0.02, 0.04], "J2": shoulder + [-0.07, 0.06, 0.04],
                     "J3 (P)": shoulder + 0.55 * sleeve_length * u3 + [-0.09, 0, 0.04],
                     "J4 / J5 / J6": wrist + [-0.16, 0.02, 0.11], "TCP": tcp + [0.07, -0.05, -0.03]}
        for name, position in positions.items():
            self.labels[name].set_position_3d(position)
        active = self.motion.active[index]
        self.phase_text.set_text(self.motion.phases[index])
        self.time_text.set_text(f"{self.motion.times[index]:05.2f} / {self.motion.duration:.1f} s")
        q = self.motion.q[index]
        limits = self.model.joint_limits
        for i, (text, bar) in enumerate(zip(self.q_text, self.bars)):
            value = f"{q[i]:.3f} m" if i == 2 else f"{np.rad2deg(q[i]):+6.1f} deg"
            text.set_text(value)
            text.set_color(ORANGE if i in active else TEXT)
            bar.set_width(0.93 * (q[i] - limits[i, 0]) / (limits[i, 1] - limits[i, 0]))
            bar.set_facecolor(ORANGE if i in active else SILVER)
        self.position_text.set_text("\n".join(f"{axis} {value:+.3f}" for axis, value in zip("xyz", tcp)))
        notes = {0: "Fixed camera / metric axes", 1: "One joint moves at a time", 6: "All six joints move together"}
        note = "J3: fixed sleeve + sliding rod" if active == (2,) else notes[len(active)]
        if active == (5,):
            note = "J6: TCP stays, xT/yT rotate"
        self.note.set_text(note)
        native_time = self.motion.times[index] * NATIVE_DURATION / self.motion.duration
        self.time_cursor.set_xdata([native_time, native_time])
        return []
