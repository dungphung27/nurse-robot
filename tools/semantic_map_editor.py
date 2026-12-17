#!/usr/bin/env python3
"""Offline semantic waypoint editor for ROS 2 trinary occupancy maps.

Requires Python 3.10+, PyYAML, Pillow, tkinter.
No ROS node, network request, or motion command is issued.
"""
import argparse
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import re
import tempfile

import yaml
from PIL import Image

SCHEMA_VERSION = 1
ID_RE = re.compile(r"^[a-z][a-z0-9_-]*$")


class OccupancyMap:
    def __init__(self, path):
        self.path = Path(path).expanduser().resolve()
        raw = self.path.read_bytes()
        cfg = yaml.safe_load(raw)
        if not isinstance(cfg, dict):
            raise ValueError("YAML bản đồ không hợp lệ.")
        if cfg.get("mode", "trinary") != "trinary":
            raise ValueError("Công cụ hiện chỉ hỗ trợ map mode trinary.")
        self.image_path = (self.path.parent / cfg["image"]).resolve()
        self.image = Image.open(self.image_path).convert("L")
        self.w, self.h = self.image.size
        self.res = float(cfg["resolution"])
        self.origin = tuple(float(v) for v in cfg["origin"])
        self.negate = int(cfg.get("negate", 0))
        self.occupied = float(cfg["occupied_thresh"])
        self.free = float(cfg["free_thresh"])
        if (len(self.origin) != 3 or not all(map(math.isfinite, self.origin))
                or not math.isfinite(self.res) or self.res <= 0
                or self.negate not in (0, 1)
                or not 0 <= self.free < self.occupied <= 1):
            raise ValueError("Thông số resolution/origin/threshold/negate không hợp lệ.")
        self.cos = math.cos(self.origin[2])
        self.sin = math.sin(self.origin[2])
        # Bind saved waypoints to the exact map version; no silent reuse after edits.
        config = {
            "resolution": self.res, "origin": self.origin,
            "negate": self.negate, "occupied_thresh": self.occupied,
            "free_thresh": self.free, "mode": "trinary", "size": [self.w, self.h],
        }
        digest = hashlib.sha256(json.dumps(config, sort_keys=True).encode())
        digest.update(self.image.tobytes())
        self.metadata = {
            "map_id": self.path.stem,
            "yaml": self.path.name,
            "frame_id": "map",
            "resolution": self.res,
            "origin": list(self.origin),
            "width": self.w,
            "height": self.h,
            "sha256": digest.hexdigest(),
        }
        self.display = self.image.point([
            {"FREE": 250, "OCCUPIED": 25, "UNKNOWN": 155}[self.classify(v)]
            for v in range(256)
        ]).convert("RGB")

    def classify(self, pixel):
        p = pixel / 255 if self.negate else (255 - pixel) / 255
        if p > self.occupied:
            return "OCCUPIED"
        if p < self.free:
            return "FREE"
        return "UNKNOWN"

    def pixel_to_map(self, u, v):
        # Image origin at top-left; map origin at bottom-left, optionally rotated.
        a = u * self.res
        b = (self.h - v) * self.res
        return (self.origin[0] + self.cos*a - self.sin*b,
                self.origin[1] + self.sin*a + self.cos*b)

    def map_to_pixel(self, x, y):
        dx = x - self.origin[0]
        dy = y - self.origin[1]
        a = self.cos*dx + self.sin*dy
        b = -self.sin*dx + self.cos*dy
        return a/self.res, self.h - b/self.res

    def cell(self, u, v):
        if not (0 <= u < self.w and 0 <= v < self.h):
            return "OUTSIDE"
        return self.classify(self.image.getpixel((int(u), int(v))))

    def pose_cell(self, pose):
        return self.cell(*self.map_to_pixel(pose["x"], pose["y"]))


def make_location(id_, name, aliases, floor, type_, pose, previous=None):
    id_, name, type_ = id_.strip(), name.strip(), type_.strip()
    if not ID_RE.fullmatch(id_):
        raise ValueError("ID chỉ dùng chữ thường, số, _ hoặc -, bắt đầu bằng chữ.")
    if not name:
        raise ValueError("Cần nhập tên địa điểm.")
    if not type_:
        raise ValueError("Cần chọn loại địa điểm.")
    if pose is None or not all(math.isfinite(pose[k]) for k in ("x", "y", "yaw")):
        raise ValueError("Hãy đặt pose trên bản đồ.")
    pose = {k: round(float(pose[k]), 6) for k in ("x", "y", "yaw")}
    p = copy.deepcopy(previous or {})
    verified = bool(p.get("pose_verified", False) and p.get("pose") == pose)
    p.update(id=id_, name=name,
             aliases=list(dict.fromkeys(s.strip() for s in aliases if s.strip())),
             floor=floor.strip(), type=type_, frame_id="map", pose=pose,
             pose_verified=verified)
    return p


def load_locations(path, map_):
    if not path.exists():
        return {}
    doc = json.loads(path.read_text(encoding="utf-8"))
    if doc.get("schema_version") != SCHEMA_VERSION:
        raise ValueError("Không nhận diện phiên bản JSON. Dùng file đầu ra khác.")
    if doc.get("map", {}).get("sha256") != map_.metadata["sha256"]:
        raise ValueError("JSON thuộc bản đồ khác hoặc map đã thay đổi. "
                         "Dùng file đầu ra mới và kiểm tra lại các pose.")
    locs = {}
    for entry in doc["locations"]:
        id_ = entry["id"]
        if id_ in locs or not ID_RE.fullmatch(id_):
            raise ValueError(f"ID không hợp lệ hoặc trùng: {id_}")
        if entry.get("frame_id") != "map":
            raise ValueError(f"Frame của {id_} khác map.")
        if (not isinstance(entry.get("name"), str)
                or not isinstance(entry.get("aliases"), list)
                or not all(isinstance(a, str) for a in entry["aliases"])):
            raise ValueError(f"Tên hoặc aliases không hợp lệ: {id_}")
        pose = entry.get("pose")
        if (not isinstance(pose, dict)
                or not all(isinstance(pose.get(k), (int, float)) and math.isfinite(pose[k])
                           for k in ("x", "y", "yaw"))
                or map_.pose_cell(pose) != "FREE"):
            raise ValueError(f"Pose không hợp lệ hoặc không thuộc ô FREE: {id_}")
        locs[id_] = entry
    return locs


def save_locations(path, map_, locations):
    path.parent.mkdir(parents=True, exist_ok=True)
    doc = {"schema_version": SCHEMA_VERSION,
           "map": map_.metadata, "locations": list(locations.values())}
    # Atomic replacement: an interrupted write cannot leave half a JSON file.
    tmp = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8",
                                         dir=path.parent, delete=False) as f:
            tmp = Path(f.name)
            json.dump(doc, f, ensure_ascii=False, indent=2, allow_nan=False)
            f.write("\n")
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    finally:
        if tmp and tmp.exists():
            tmp.unlink()


class Editor:
    def __init__(self, root, map_, output):
        import tkinter as tk
        from tkinter import ttk, messagebox
        from PIL import ImageTk
        self.tk, self.ttk, self.msg, self.ImageTk = tk, ttk, messagebox, ImageTk
        self.root, self.map, self.output = root, map_, output
        self.locations = load_locations(output, map_)
        self.dirty = False
        self.current = None
        self.pose = None
        self.start = None
        self.pan_start = None
        self.scale = 1.0
        self.ox = self.oy = 0.0
        self.fitted = False
        self.render_job = None
        self.photo = None
        self.suppress_select = False
        self.vars = {k: tk.StringVar() for k in ("id", "name", "aliases", "floor", "type")}
        self.vars["floor"].set("")
        self.vars["type"].set("room")
        self.pose_text = tk.StringVar(value="Chưa đặt pose")
        self.status = tk.StringVar(value="Chọn vị trí trên vùng trắng, kéo theo hướng muốn robot quay.")
        root.title("Nurse Robot V3 — Semantic Map Editor")
        root.geometry("1200x800")
        root.minsize(850, 580)
        root.protocol("WM_DELETE_WINDOW", self.close)

        header = ttk.Frame(root, padding=(10, 8))
        header.pack(fill="x")
        ttk.Label(header, text=f"Bản đồ: {map_.path.name}  |  {map_.w} × {map_.h} ô  |  "
                              f"{map_.res:g} m/ô").pack(side="left")
        ttk.Button(header, text="Toàn bản đồ", command=self.fit).pack(side="right")
        ttk.Button(header, text="Lưu JSON (Ctrl+S)", command=self.save).pack(side="right", padx=8)

        content = ttk.Frame(root)
        content.pack(fill="both", expand=True, padx=10)
        map_frame = ttk.Frame(content)
        map_frame.pack(side="left", fill="both", expand=True)
        self.canvas = tk.Canvas(map_frame, bg="#d7dde4", highlightthickness=0, cursor="crosshair")
        self.canvas.pack(fill="both", expand=True)
        ttk.Label(map_frame, text="Trắng: free   •   Đen: vật cản   •   Xám: unknown   •   "
                                  "Cuộn: zoom   •   Chuột phải: kéo bản đồ",
                  wraplength=800).pack(anchor="w", pady=(5,0))

        side = ttk.Frame(content, width=340, padding=(14, 0, 0, 0))
        side.pack(side="right", fill="y")
        side.pack_propagate(False)
        ttk.Label(side, text="Địa điểm", font=("TkDefaultFont", 12, "bold")).pack(anchor="w")
        list_frame = ttk.Frame(side)
        list_frame.pack(fill="both", expand=True, pady=5)
        self.tree = ttk.Treeview(list_frame, columns=("name",), show="tree headings",
                                 selectmode="browse", height=9)
        self.tree.heading("#0", text="ID")
        self.tree.heading("name", text="Tên")
        self.tree.column("#0", width=125, stretch=True)
        self.tree.column("name", width=160, stretch=True)
        sb = ttk.Scrollbar(list_frame, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=sb.set)
        self.tree.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        self.tree.bind("<<TreeviewSelect>>", self.select)
        actions = ttk.Frame(side)
        actions.pack(fill="x")
        ttk.Button(actions, text="Địa điểm mới", command=self.new).pack(side="left", fill="x", expand=True)
        ttk.Button(actions, text="Xóa", command=self.delete).pack(side="right", padx=(6,0))
        form = ttk.LabelFrame(side, text="Thông tin địa điểm", padding=9)
        form.pack(fill="x", pady=8)
        for key, label in [("id","ID (vd. room_103)"), ("name","Tên"),
                           ("aliases","Tên gọi khác, cách bởi dấu phẩy"), ("floor","Tầng"),
                           ("type","Loại")]:
            ttk.Label(form, text=label).pack(anchor="w")
            if key == "type":
                tk_widget = ttk.Combobox(form, textvariable=self.vars[key],
                    values=("room","nurse_station","storage","dock","corridor","elevator","other"))
            else:
                tk_widget = ttk.Entry(form, textvariable=self.vars[key])
            tk_widget.pack(fill="x", pady=(1,5))
        ttk.Label(form, textvariable=self.pose_text, wraplength=270, justify="left").pack(anchor="w", pady=6)
        ttk.Label(form, text="Nhấn và kéo chuột trái để đặt vị trí và hướng yaw.",
                  wraplength=270).pack(anchor="w")
        ttk.Button(form, text="Thêm / cập nhật địa điểm", command=self.apply).pack(fill="x", pady=8)
        ttk.Label(side, text="Pose là điểm robot đứng khi đến nơi, không phải tâm phòng. "
                             "Ô free chưa đảm bảo đủ khoảng trống cho thân robot. "
                             "Cần kiểm thử trên Nav2.",
                  wraplength=305, justify="left").pack(anchor="w", pady=(0,6))
        ttk.Label(root, textvariable=self.status, padding=8, wraplength=1100).pack(fill="x")
        for event, handler in [
            ("<Configure>", self.resized), ("<ButtonPress-1>", self.place_start),
            ("<B1-Motion>", self.place_drag), ("<ButtonRelease-1>", self.place_end),
            ("<ButtonPress-2>", self.pan_begin), ("<B2-Motion>", self.pan_move),
            ("<ButtonPress-3>", self.pan_begin), ("<B3-Motion>", self.pan_move),
            ("<MouseWheel>", self.wheel), ("<Button-4>", self.wheel), ("<Button-5>", self.wheel)
        ]:
            self.canvas.bind(event, handler)
        root.bind("<Control-s>", lambda e: self.save())
        self.refresh_tree()
        self.snapshot = self.signature()
        root.after_idle(self.fit)
        self.status.set(f"Đã đọc {len(self.locations)} địa điểm. Đặt pose bằng chuột trái; lưu vào {output.name}.")

    def signature(self):
        return (tuple(v.get() for v in self.vars.values()), copy.deepcopy(self.pose))

    def pending(self):
        return self.signature() != self.snapshot

    def can_discard(self):
        return not self.pending() or self.msg.askyesno(
            "Thay đổi chưa cập nhật", "Bỏ thay đổi đang chỉnh sửa?\n"
            "Chọn No để quay lại và bấm Thêm / cập nhật.")

    def refresh_tree(self):
        self.suppress_select = True
        try:
            self.tree.delete(*self.tree.get_children())
            for id_, entry in sorted(self.locations.items()):
                self.tree.insert("", "end", iid=id_, text=id_, values=(entry["name"],))
            if self.current in self.locations:
                self.tree.selection_set(self.current)
        finally:
            self.suppress_select = False

    def reset_form(self, id_=None):
        self.current = id_
        entry = self.locations.get(id_, {})
        for key, var in self.vars.items():
            if key == "aliases":
                var.set(", ".join(entry.get(key, [])))
            else:
                var.set(entry.get(key, {"floor": "", "type": "room"}.get(key, "")))
        self.pose = copy.deepcopy(entry.get("pose"))
        self.update_pose_text()
        self.snapshot = self.signature()
        self.refresh_tree()
        self.request_render()

    def select(self, _event=None):
        if self.suppress_select:
            return
        selected = self.tree.selection()
        id_ = selected[0] if selected else None
        if not id_ or id_ == self.current:
            return
        if self.can_discard():
            self.reset_form(id_)
        else:
            self.refresh_tree()

    def new(self):
        if self.can_discard():
            self.reset_form()

    def apply(self):
        try:
            id_ = self.vars["id"].get().strip()
            if id_ in self.locations and id_ != self.current:
                raise ValueError(f"ID {id_} đã tồn tại. Chọn địa điểm đó để sửa.")
            if self.current and id_ != self.current:
                raise ValueError("Không đổi ID của địa điểm đã tạo. "
                                 "Nếu cần, tạo một địa điểm mới rồi xóa địa điểm cũ.")
            prev = self.locations.get(self.current)
            entry = make_location(id_, self.vars["name"].get(),
                                  self.vars["aliases"].get().split(","),
                                  self.vars["floor"].get(), self.vars["type"].get(),
                                  self.pose, prev)
            if self.map.pose_cell(entry["pose"]) != "FREE":
                raise ValueError("Tâm pose phải nằm trên ô FREE; hãy chọn lại.")
            self.locations[id_] = entry
            self.dirty = True
            self.reset_form(id_)
            self.status.set(f"Đã cập nhật {id_}. Bấm Lưu JSON để ghi xuống đĩa.")
            return True
        except (ValueError, KeyError) as exc:
            self.msg.showerror("Không thể cập nhật", str(exc))
            return False

    def delete(self):
        if self.current is None:
            return
        if self.msg.askyesno("Xóa địa điểm", f"Xóa {self.current}?"):
            del self.locations[self.current]
            self.dirty = True
            self.reset_form()
            self.status.set("Đã xóa. Lưu JSON để ghi thay đổi.")

    def save(self):
        if self.pending():
            if not self.msg.askyesno("Cập nhật trước khi lưu",
                                   "Thông tin trên form đã thay đổi. Cập nhật và lưu?"):
                return False
            if not self.apply():
                return False
        try:
            save_locations(self.output, self.map, self.locations)
            self.dirty = False
            self.status.set(f"Đã lưu {len(self.locations)} địa điểm: {self.output}")
            return True
        except (OSError, ValueError) as exc:
            self.msg.showerror("Lỗi lưu", str(exc))
            return False

    def close(self):
        if self.dirty or self.pending():
            result = self.msg.askyesnocancel("Thoát", "Lưu thay đổi trước khi thoát?")
            if result is None or (result and not self.save()):
                return
        self.root.destroy()

    def update_pose_text(self):
        if not self.pose:
            self.pose_text.set("Pose: chưa đặt")
        else:
            p = self.pose
            self.pose_text.set(f'x = {p["x"]:.3f} m    y = {p["y"]:.3f} m\n'
                               f'yaw = {math.degrees(p["yaw"]):.1f}° ({p["yaw"]:.3f} rad)')

    def event_pixel(self, event):
        return (event.x-self.ox)/self.scale, (event.y-self.oy)/self.scale

    def place_start(self, event):
        u, v = self.event_pixel(event)
        cell = self.map.cell(u, v)
        if cell != "FREE":
            self.start = None
            self.status.set(f"Không đặt pose: {cell}. Chọn ô trắng (FREE).")
            return
        # Snap to pixel center, avoiding floating point around occupancy cell edges.
        x, y = self.map.pixel_to_map(math.floor(u)+0.5, math.floor(v)+0.5)
        yaw = self.pose["yaw"] if self.pose else 0.0
        self.pose = {"x": x, "y": y, "yaw": yaw}
        self.start = (event.x, event.y, x, y)
        self.update_pose_text()
        self.request_render()

    def place_drag(self, event):
        if self.start is None:
            return
        sx, sy, x, y = self.start
        if math.hypot(event.x-sx, event.y-sy) >= 4:
            tx, ty = self.map.pixel_to_map(*self.event_pixel(event))
            self.pose["yaw"] = math.atan2(ty-y, tx-x)
            self.update_pose_text()
            self.request_render()

    def place_end(self, event):
        if self.start is not None:
            self.place_drag(event)
            self.start = None
            self.status.set("Pose đã chọn. Kiểm tra hướng mũi tên rồi bấm Thêm / cập nhật.")

    def pan_begin(self, event):
        self.pan_start = (event.x, event.y, self.ox, self.oy)

    def pan_move(self, event):
        if self.pan_start:
            x, y, ox, oy = self.pan_start
            self.ox = ox + event.x-x
            self.oy = oy + event.y-y
            self.request_render()

    def wheel(self, event):
        direction = 1 if getattr(event, "num", 0) == 4 or getattr(event, "delta", 0) > 0 else -1
        u, v = self.event_pixel(event)
        self.scale = min(40.0, max(0.01, self.scale*1.18**direction))
        self.ox = event.x-u*self.scale
        self.oy = event.y-v*self.scale
        self.request_render()

    def fit(self):
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        if min(w,h) <= 2:
            return
        self.scale = min((w-24)/self.map.w, (h-24)/self.map.h)
        self.ox = (w-self.map.w*self.scale)/2
        self.oy = (h-self.map.h*self.scale)/2
        self.fitted = True
        self.request_render()

    def resized(self, _event):
        if not self.fitted:
            self.fit()
        else:
            self.request_render()

    def request_render(self):
        if self.render_job is None:
            self.render_job = self.root.after(25, self.render)

    def screen(self, x, y):
        u, v = self.map.map_to_pixel(x, y)
        return self.ox+u*self.scale, self.oy+v*self.scale

    def draw_pose(self, pose, label, color, selected=False):
        x, y = pose["x"], pose["y"]
        s, t = self.screen(x, y)
        # Arrow has a minimum on-screen length for visibility when zoomed out.
        length = max(0.6, 18*self.map.res/self.scale)
        e, f = self.screen(x+length*math.cos(pose["yaw"]),
                           y+length*math.sin(pose["yaw"]))
        r = 5 if selected else 4
        self.canvas.create_line(s,t,e,f,fill=color,width=3 if selected else 2,
                                arrow="last", arrowshape=(10,12,5))
        self.canvas.create_oval(s-r,t-r,s+r,t+r,fill=color,outline="white",width=1)
        self.canvas.create_text(s+7,t-12,text=label,anchor="w",
                                fill=color,font=("TkDefaultFont",10,"bold"))

    def render(self):
        self.render_job = None
        w,h = self.canvas.winfo_width(),self.canvas.winfo_height()
        if min(w,h) <= 1:
            return
        # Render only the viewport even when zooming very far into a large map.
        view = self.map.display.transform((w,h), getattr(Image, "Transform", Image).AFFINE,
            (1/self.scale,0,-self.ox/self.scale,0,1/self.scale,-self.oy/self.scale),
            resample=getattr(Image, "Resampling", Image).NEAREST, fillcolor=(215,221,228))
        self.photo = self.ImageTk.PhotoImage(view)
        self.canvas.delete("all")
        self.canvas.create_image(0,0,image=self.photo,anchor="nw")
        for id_, entry in self.locations.items():
            if id_ != self.current:
                self.draw_pose(entry["pose"], entry["name"], "#1261ac")
        if self.pose:
            label = self.vars["name"].get().strip() or "Pose đang chọn"
            self.draw_pose(self.pose, label, "#cc3d0a", True)


def self_test():
    with tempfile.TemporaryDirectory() as d:
        root = Path(d)
        im = Image.new("L", (12,8),255)
        im.putpixel((1,1),0)
        im.putpixel((2,1),205)
        im.save(root/"test.pgm")
        config = {"image":"test.pgm", "resolution":0.05,
                  "origin":[-13.0447,-35.5203,0.37], "negate":0,
                  "occupied_thresh":0.5, "free_thresh":0.196}
        map_path=root/"test.yaml"
        map_path.write_text(yaml.safe_dump(config))
        m=OccupancyMap(map_path)
        for u,v in [(0,8),(12,0),(3.5,6.5),(5.2,1.1)]:
            ur,vr=m.map_to_pixel(*m.pixel_to_map(u,v))
            assert abs(ur-u)<1e-9 and abs(vr-v)<1e-9
        assert m.cell(1.5,1.5)=="OCCUPIED"
        assert m.cell(2.5,1.5)=="UNKNOWN"
        assert m.cell(3.5,1.5)=="FREE"
        assert m.cell(-0.1,1)=="OUTSIDE"
        x,y=m.pixel_to_map(3.5,1.5)
        pose={"x":x,"y":y,"yaw":1.2}
        loc=make_location("room_103","Phòng 103",["103","103"],"1","room",pose)
        assert loc["aliases"]==["103"] and loc["pose_verified"] is False
        loc["pose_verified"]=True
        assert make_location("room_103","Phòng 103",[],"1","room",loc["pose"],loc)["pose_verified"]
        assert not make_location("room_103","Phòng 103",[],"1","room",dict(pose,yaw=0),loc)["pose_verified"]
        out=root/"locations.json"
        save_locations(out,m,{loc["id"]:loc})
        assert load_locations(out,m)=={loc["id"]:loc}
        config["origin"][0]+=1
        map_path.write_text(yaml.safe_dump(config))
        try:
            load_locations(out,OccupancyMap(map_path))
        except ValueError:
            pass
        else:
            raise AssertionError("Map hash mismatch was not rejected")
        config["origin"]=[1,2,0]; config["negate"]=1
        map_path.write_text(yaml.safe_dump(config))
        n=OccupancyMap(map_path)
        assert n.pixel_to_map(0,8)==(1,2)
        assert n.cell(1.5,1.5)=="FREE" and n.cell(3.5,1.5)=="OCCUPIED"
    print("PASS: transforms (including rotated origin), FREE/OCCUPIED/UNKNOWN, "
          "negate, JSON round-trip, pose verification and map identity")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--map", default="maps/rtabmap/hospital_final.yaml")
    p.add_argument("--output", default="maps/semantic/hospital_places.json")
    p.add_argument("--self-test", action="store_true")
    args=p.parse_args()
    if args.self_test:
        self_test()
        return
    try:
        m=OccupancyMap(args.map)
        import tkinter as tk
        root=tk.Tk()
        try:
            Editor(root,m,Path(args.output).expanduser().resolve())
        except Exception:
            root.destroy()
            raise
        root.mainloop()
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
        p.exit(1,f"Lỗi: {exc}\n")


if __name__=="__main__":
    main()
