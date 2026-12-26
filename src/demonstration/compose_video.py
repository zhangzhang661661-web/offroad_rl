"""读取录屏与同次实测CSV，合成无声演示视频，不运行仿真。"""
import argparse
from pathlib import Path
import csv
import json
import math
import statistics
from copy import deepcopy

import gi
import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFont

from src.simple_vehicle.model import ROOT

gi.require_version("Gst", "1.0")
from gi.repository import Gst
Gst.init(None)
CONFIG = ROOT / "configs/demonstration/video.yaml"
WIDTH, HEIGHT = 1280, 720
FONTPATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
F = {n: ImageFont.truetype(FONTPATH, n) for n in [15,17,19,22,25,28,34,42]}
NAVY, MUTED, ORANGE, BLUE, BG = "#14243b", "#557089", "#e9752c", "#247eb7", "#f1f5f8"
CONTROLLERS = {"original_sac": "Original SAC", "full_random_sac": "Full-Random SAC"}


class Reader:
    def __init__(self,path):
        self.pipeline=Gst.parse_launch(f'filesrc location="{path}" ! matroskademux ! vp8dec ! videoconvert ! video/x-raw,format=RGB ! appsink name=sink sync=false max-buffers=3')
        self.sink=self.pipeline.get_by_name('sink')
        self.pipeline.set_state(Gst.State.PLAYING)
        self.last=None;self.last_t=-1.
        self.frame_times=[]

    def frame(self,t):
        while self.last_t<t:
            sample=self.sink.emit('try-pull-sample',5*Gst.SECOND)
            if sample is None:break
            buf=sample.get_buffer();caps=sample.get_caps().get_structure(0)
            w,h=caps.get_value('width'),caps.get_value('height')
            ok,data=buf.map(Gst.MapFlags.READ)
            if not ok:raise RuntimeError('Cannot read captured frame')
            stride=((w*3+3)//4)*4
            self.last=Image.frombytes('RGB',(w,h),data.data,'raw','RGB',stride)
            buf.unmap(data);self.last_t=buf.pts/Gst.SECOND
            self.frame_times.append(self.last_t)
        if self.last is None:raise RuntimeError('Video has no decodable frames')
        return self.last

    def close(self):self.pipeline.set_state(Gst.State.NULL)

    def capture_stats(self):
        """从实际解码帧时间戳核对采集能力，不把目标帧率当作实测帧率。"""
        times = self.frame_times
        span = times[-1]-times[0] if len(times)>1 else 0.
        return {"decoded_frame_count":len(times),
                "measured_capture_fps":(len(times)-1)/span if span>0 else None,
                "max_capture_frame_interval_s":float(max(np.diff(times))) if len(times)>1 else None}


class VideoWriter:
    def __init__(self, path, fps):
        self.fps, self.count = fps, 0
        self.pipeline = Gst.parse_launch(
            f'appsrc name=source format=time is-live=false block=true '
            f'caps=video/x-raw,format=RGB,width={WIDTH},height={HEIGHT},framerate={fps}/1 '
            f'! queue ! videoconvert ! vp8enc deadline=10000 cpu-used=4 target-bitrate=3000000 '
            f'! webmmux ! filesink location="{path}"')
        self.source = self.pipeline.get_by_name("source")
        self.pipeline.set_state(Gst.State.PLAYING)

    def append(self, image):
        content = image.tobytes()
        buffer = Gst.Buffer.new_allocate(None, len(content), None)
        buffer.fill(0, content)
        buffer.pts = self.count * Gst.SECOND // self.fps
        buffer.dts, buffer.duration = buffer.pts, Gst.SECOND // self.fps
        if self.source.emit("push-buffer", buffer) != Gst.FlowReturn.OK:
            raise RuntimeError("视频编码失败")
        self.count += 1

    def finish(self):
        self.source.emit("end-of-stream")
        message = self.pipeline.get_bus().timed_pop_filtered(
            90*Gst.SECOND, Gst.MessageType.EOS | Gst.MessageType.ERROR)
        self.pipeline.set_state(Gst.State.NULL)
        if message is None:
            raise RuntimeError("视频编码收尾超时")
        if message.type == Gst.MessageType.ERROR:
            raise RuntimeError(message.parse_error())


def graph_base(seed, controller):
    image=Image.new('RGB',(WIDTH,HEIGHT),BG);d=ImageDraw.Draw(image)
    d.rectangle((0,0,WIDTH,96),fill=NAVY)
    d.rounded_rectangle((18,112,828,648),radius=8,fill='#111111')
    d.rounded_rectangle((844,112,1262,648),radius=8,fill='white')
    # 图轴：全段固定范围，曲线仅显示播放时刻及之前的实测数据。
    left,right,top,bottom=899,1238,400,597
    for v in range(6):
        y=bottom-v/5*(bottom-top)
        d.line((left,y,right,y),fill='#e5eaef',width=1)
        d.text((left-24,y-11),str(v),font=F[15],fill=MUTED)
    for t in [0,5,10,15,20]:
        x=left+t/20*(right-left)
        d.line((x,top,x,bottom),fill='#e5eaef',width=1)
        d.text((x-8,bottom+6),str(t),font=F[15],fill=MUTED)
    y=bottom-3/5*(bottom-top)
    for x in range(left,right,13):d.line((x,y,min(x+7,right),y),fill=BLUE,width=2)
    d.text((865,358),'速度 / (m/s)',font=F[17],fill=NAVY)
    d.text((1112,619),'仿真时间 / s',font=F[15],fill=MUTED)
    d.line((1040,370,1066,370),fill=ORANGE,width=3);d.text((1072,358),'实际',font=F[15],fill=MUTED)
    d.line((1140,370,1166,370),fill=BLUE,width=2);d.text((1172,358),'目标',font=F[15],fill=MUTED)
    d.text((22,665),f'原车 / {controller} / seed {seed}   |   Gazebo Sim 8.15.0 · DART',font=F[17],fill=NAVY)
    d.text((22,690),'物理步长 1 ms · 控制周期 20 ms · 按仿真时间播放 · 速度及指令来自本次实测 CSV',font=F[15],fill=MUTED)
    return image,(left,right,top,bottom)


def recording_plan(folder, fallback):
    """优先使用录制时配置，避免后改配置影响已有视频。"""
    snapshot = folder / "video_config.yaml"
    if snapshot.is_file():
        return yaml.safe_load(snapshot.read_text())
    plan = deepcopy(fallback)
    if (folder / "low_to_high_friction" / "config.json").is_file():
        plan["scenes"] = plan["scenes"][:2] + [{
            "name": "low_to_high_friction", "scene": "scenes/mixed_friction/mixed_friction.sdf",
            "title": "03  低摩擦起步 → 高摩擦", "subtitle": "原录制场景及同次实测数据"}]
    return plan


def load_recording(folder):
    recorded = json.loads((folder / "config.json").read_text())
    timing = json.loads((folder / "capture_timing.json").read_text())
    with (folder / "timeseries.csv").open() as file:
        rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(file)]
    if not rows or rows[-1]["time_s"] != recorded["settings"]["duration_s"]:
        raise RuntimeError(f"录制未完成：{folder}")
    return recorded, timing, rows


def compose_mass(OUT, plan, encoder):
    """三组分别录制，同一仿真时刻并排，上方车辆、下方对应速度曲线。"""
    scenarios = [s for s in plan["scenes"] if s.get("comparison_group") == "mass"]
    if len(scenarios) != 3:
        raise ValueError("质量并排演示需要三组独立录制")
    datasets = []
    for scenario in scenarios:
        folder = OUT / scenario["name"]
        recorded, timing, rows = load_recording(folder)
        parameters = json.loads((folder / "mass_parameters.json").read_text())
        if (timing["raw_capture_fps"] != encoder.fps or rows[-1]["time_s"] != 20.0
                or recorded["mass_ratio"] != scenario["mass_ratio"]
                or parameters["mass_ratio"] != scenario["mass_ratio"]):
            raise ValueError("质量录制的参数、时长或帧率不一致")
        datasets.append({"folder": folder, "rows": rows, "timing": timing, "mass": parameters, "recorded": recorded,
                         "times": np.array([0.]+[r["time_s"] for r in rows]),
                         "walls": np.array([0.]+[r["wall_time_s"] for r in rows]),
                         "speeds": np.array([0.]+[r["speed_m_s"] for r in rows])})
    reference = datasets[0]["recorded"]
    for data in datasets:
        if any(data["recorded"][key] != reference[key]
               for key in ("controller", "training_seed", "model_sha256")):
            raise ValueError("三组质量录像的控制器、seed或网络权重不一致")
    controller = CONTROLLERS[reference["controller"]]
    title, subtitle = plan["mass_comparison"]["title"], plan["mass_comparison"]["subtitle"]
    card = Image.new("RGB", (WIDTH, HEIGHT), NAVY)
    draw = ImageDraw.Draw(card)
    draw.text((75,235), title, font=F[42], fill="white")
    draw.text((78,315), subtitle, font=F[25], fill="#a9c5df")
    draw.text((78,390), "质量与对应惯量同比缩放，车辆尺寸及控制约束不变", font=F[22], fill="#a9c5df")
    slow_start = plan["mass_comparison"].get("slow_start_s",0.)
    slow_rate = plan["mass_comparison"].get("slow_playback_rate",1.)
    if not 0 <= slow_start <= 20 or not 0 < slow_rate <= 1:
        raise ValueError("慢放区间应在0～20秒内，播放倍率应在(0,1]内")
    if slow_start:
        draw.text((78,450),f"前{slow_start:g}秒统一{slow_rate:g}倍慢放，之后恢复正常速度",font=F[22],fill="#a9c5df")
    for _ in range(2*encoder.fps):
        encoder.append(card)
    readers = []
    try:
        readers = [Reader(data["folder"] / "capture.webm") for data in datasets]
        playback_duration = slow_start/slow_rate + 20-slow_start
        for frame in range(round(playback_duration*encoder.fps)):
            playback_time = (frame+1)/encoder.fps
            slow = playback_time <= slow_start/slow_rate
            t = playback_time*slow_rate if slow else slow_start+playback_time-slow_start/slow_rate
            image = Image.new("RGB", (WIDTH, HEIGHT), BG)
            draw = ImageDraw.Draw(image)
            draw.rectangle((0,0,WIDTH,96), fill=NAVY)
            draw.text((22,10), title, font=F[28], fill="white")
            draw.text((24,54), subtitle, font=F[19], fill="#b7cce0")
            draw.text((1065,25),f"{slow_rate:g}×慢放" if slow else "正常速度",font=F[22],fill="white")
            for column, (data, reader) in enumerate(zip(datasets, readers)):
                x = 16 + 420*column
                rows, times = data["rows"], data["times"]
                wall = data["timing"]["record_start_lead_s"] + float(np.interp(t,times,data["walls"]))
                raw = reader.frame(wall)
                view = raw.crop((380,257,900,600)).resize((408,269), Image.Resampling.LANCZOS)
                draw.rounded_rectangle((x,108,x+408,649), radius=8, fill="white")
                mass = data["mass"]
                draw.text((x+12,115), f'm/m0 = {mass["mass_ratio"]:.1f}   |   {mass["total_mass_kg"]:g} kg',
                          font=F[22], fill=NAVY)
                image.paste(view,(x,155))
                row = rows[min(len(rows)-1, max(0, int(np.searchsorted(times,t,side="right"))-2))]
                draw.text((x+12,433), f'{t:.2f} s   实际速度 {row["speed_m_s"]:.2f} m/s', font=F[19], fill=NAVY)
                left, right, top, bottom = x+40, x+392, 493, 609
                draw.text((x+12,467), "速度 / (m/s)", font=F[15], fill=MUTED)
                for v in range(6):
                    y = bottom-v/5*(bottom-top)
                    draw.line((left,y,right,y), fill="#e5eaef")
                    draw.text((left-22,y-10), str(v), font=F[15], fill=MUTED)
                for tick in [0,5,10,15,20]:
                    xx = left+tick/20*(right-left)
                    draw.line((xx,top,xx,bottom), fill="#e5eaef")
                    draw.text((xx-8,bottom+3), str(tick), font=F[15], fill=MUTED)
                target = row["target_speed_m_s"]
                y = bottom-target/5*(bottom-top)
                for xx in range(left,right,13):
                    draw.line((xx,y,min(xx+7,right),y), fill=BLUE, width=2)
                count = np.searchsorted(times,t,side="right")
                points = [(left+tt/20*(right-left),bottom-v/5*(bottom-top))
                          for tt,v in zip(times[:count],data["speeds"][:count])]
                if len(points)>1:
                    draw.line(points, fill=ORANGE, width=3)
                draw.text((x+256,628), "仿真时间 / s", font=F[15], fill=MUTED)
            draw.text((22,663), f'{controller} / seed {reference["training_seed"]}   |   三组独立录制，按仿真时间对齐',
                      font=F[17], fill=NAVY)
            draw.text((22,691), "橙色：实际速度   蓝色虚线：目标速度   |   曲线分别来自各自Gazebo实测CSV", font=F[15], fill=MUTED)
            encoder.append(image)
    finally:
        for reader in readers:
            reader.close()
    return [{"scene": s["name"], "controller": controller, "mass_ratio": s["mass_ratio"],
             "total_mass_kg": data["mass"]["total_mass_kg"], "training_seed": plan["training_seed"],
             "speed_rmse_m_s": math.sqrt(statistics.mean(r["speed_error_m_s"]**2 for r in data["rows"])),
             "final_speed_m_s": data["rows"][-1]["speed_m_s"], "csv": f'{s["name"]}/timeseries.csv',
             **reader.capture_stats()}
            for s,data,reader in zip(scenarios,datasets,readers)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result_dir", nargs="?", help="录制目录；省略时读取最新完整录制")
    args = parser.parse_args()
    plan = yaml.safe_load(CONFIG.read_text())

    def complete(folder):
        candidate = recording_plan(folder, plan)
        return all((folder / scene["name"] / name).is_file()
                   for scene in candidate["scenes"]
                   for name in (("capture.webm", "timeseries.csv", "capture_timing.json", "config.json")
                                + (("mass_parameters.json",) if scene.get("comparison_group") == "mass" else ())))

    if args.result_dir:
        OUT = ROOT / args.result_dir
    else:
        folders = sorted(path for path in (ROOT / plan["result_dir"]).glob("*") if complete(path))
        if not folders:
            parser.error("没有完整录制，请先运行 bash scripts/demonstration/record_video.sh")
        OUT = folders[-1]
    plan = recording_plan(OUT, plan)
    if not complete(OUT):
        parser.error(f"录制数据不完整：{OUT}")
    # 合成沿用实际录制帧率，避免提高新配置帧率后无法重新合成旧录像。
    first_scene = OUT / plan["scenes"][0]["name"]
    FPS = json.loads((first_scene / "capture_timing.json").read_text())["raw_capture_fps"]
    print(f"读取录制：{OUT}", flush=True)
    encoder = VideoWriter(OUT / "demonstration.webm", FPS)
    manifest=[]
    for scenario in plan["scenes"]:
        if scenario.get("comparison_group") == "mass":
            continue
        name, title, subtitle = scenario["name"], scenario["title"], scenario["subtitle"]
        folder=OUT/name
        recorded = json.loads((folder / "config.json").read_text())
        if recorded["source_scene"] != scenario["scene"]:
            # 早期录像没有根目录配置快照，不能用新路线标题误标旧恒定坡道。
            title = f'{title.split()[0]}  {Path(recorded["source_scene"]).stem}'
            subtitle = "沿用原录像场景和同次实测数据，未重新录制"
        with (folder/'timeseries.csv').open() as file:
            rows=[{k:float(v) for k,v in row.items()} for row in csv.DictReader(file)]
        if not rows or rows[-1]["time_s"] != recorded["settings"]["duration_s"]:raise RuntimeError(f'Incomplete recording: {name}')
        times=np.array([0.]+[r['time_s'] for r in rows])
        walls=np.array([0.]+[r['wall_time_s'] for r in rows])
        speeds=np.array([0.]+[r['speed_m_s'] for r in rows])
        card=Image.new('RGB',(WIDTH,HEIGHT),NAVY);d=ImageDraw.Draw(card)
        d.text((75,235),title,font=F[42],fill='white')
        d.text((78,315),subtitle,font=F[25],fill='#a9c5df')
        d.text((78,390),'同一车辆 · 同一冻结网络 · 初速度 0 m/s · 每段仿真 20 s',font=F[22],fill='#a9c5df')
        for _ in range(2*FPS):encoder.append(card)
        timing=json.loads((folder/'capture_timing.json').read_text())
        if timing['raw_capture_fps'] != FPS:raise ValueError('录制帧率与合成配置不一致')
        reader=Reader(folder/'capture.webm')
        controller = CONTROLLERS[recorded["controller"]]
        background,axes=graph_base(recorded["training_seed"],controller);left,right,top,bottom=axes
        for frame in range(20*FPS):
            t=(frame+1)/FPS
            # 从原始录屏的真实时间定位到对应仿真时刻；不修改物理轨迹。
            wall=timing["record_start_lead_s"]+float(np.interp(t,times,walls))
            raw=reader.frame(wall)
            view=raw.crop((380,257,900,600)).resize((808,533),Image.Resampling.LANCZOS)
            image=background.copy();image.paste(view,(19,113));d=ImageDraw.Draw(image)
            d.text((22,10),title,font=F[28],fill='white')
            d.text((24,54),subtitle,font=F[19],fill='#b7cce0')
            index=min(999,max(0,round(t/.02)-1));row=rows[index]
            d.text((866,130),f'仿真时间  {t:5.2f} s',font=F[22],fill=NAVY)
            d.text((866,173),f'{row["speed_m_s"]:.2f}',font=F[42],fill=ORANGE)
            d.text((1040,195),'m/s   实际车速',font=F[19],fill=MUTED)
            d.text((866,239),'目标速度   3.00 m/s',font=F[19],fill=NAVY)
            d.text((866,274),f'每轮驱动  {row["drive_per_wheel_nm"]:.2f} N·m',font=F[19],fill=NAVY)
            d.text((866,307),f'每轮制动  {row["brake_per_wheel_nm"]:.2f} N·m',font=F[19],fill=NAVY)
            count=np.searchsorted(times,t,side='right')
            points=[(left+v/20*(right-left),bottom-s/5*(bottom-top)) for v,s in zip(times[:count],speeds[:count])]
            if len(points)>1:d.line(points,fill=ORANGE,width=3)
            point=(left+t/20*(right-left),bottom-row['speed_m_s']/5*(bottom-top))
            d.ellipse((point[0]-4,point[1]-4,point[0]+4,point[1]+4),fill=ORANGE)
            encoder.append(image)
        reader.close()
        rmse=math.sqrt(statistics.mean(r['speed_error_m_s']**2 for r in rows))
        manifest.append({'scene':name,'controller':controller,'training_seed':recorded['training_seed'],'duration_sim_s':20.,
           'speed_rmse_m_s':rmse,'peak_speed_m_s':max(r['speed_m_s'] for r in rows),
           'final_speed_m_s':rows[-1]['speed_m_s'],'csv':f'{name}/timeseries.csv',**reader.capture_stats()})
        print('Composed',name,flush=True)
    if any(s.get("comparison_group") == "mass" for s in plan["scenes"]):
        manifest.extend(compose_mass(OUT,plan,encoder))
        print("Composed mass comparison",flush=True)
    encoder.finish()
    (OUT / "summary.json").write_text(json.dumps(
        {"video": "demonstration.webm", "fps": FPS, "resolution": [WIDTH, HEIGHT],
         "duration_s": encoder.count/FPS, "audio": False, "scenarios": manifest},
        ensure_ascii=False, indent=2)+"\n")
    print(f"视频：{OUT / 'demonstration.webm'}", flush=True)


if __name__ == "__main__":
    main()
