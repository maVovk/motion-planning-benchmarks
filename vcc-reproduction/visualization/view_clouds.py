#!/usr/bin/env python3
"""Browse point-cloud sequences and compare raw rows or exported filtered IDs."""

import argparse
import csv
import json
from pathlib import Path
import time

import numpy as np


GRAY = (0.53, 0.59, 0.66)
ORANGE = (1.0, 0.40, 0.12)
BLUE = (0.16, 0.73, 1.0)
BACKGROUND = (0.055, 0.075, 0.10, 1.0)
EMPTY = np.empty((0, 3), dtype=np.float32)


def load(path):
    return np.load(path, mmap_mode="r", allow_pickle=False)


def filtered_difference(a, a_ids, b, b_ids):
    left = np.isin(a_ids, b_ids, assume_unique=True)
    right = np.isin(b_ids, a_ids, assume_unique=True)
    return b[right], a[~left], b[~right]


class Dataset:
    def __init__(self, path, artifacts):
        self.entries = json.loads(path.read_text())["baselines"]
        self.root = path.parent
        self.raw = {}
        self.export = {}
        self.stats = {}
        self.artifacts = artifacts
        if artifacts is not None:
            manifest = artifacts / "viewer_manifest.json"
            if not manifest.is_file():
                nested = artifacts / "data" / "viewer_manifest.json"
                if nested.is_file():
                    manifest = nested
            self.artifacts = manifest.parent
            data = json.loads(manifest.read_text())
            self.export = {
                (row["robot"], row["mode"]): row
                for row in data["series"]
                if row["condition"] == "stock"
            }
            with (self.artifacts / data["workload_stats"]).open(newline="") as stream:
                self.stats = {
                    (row["robot"], row["mode"], int(row["s"]), int(row["t"])): row
                    for row in csv.DictReader(stream)
                    if row["condition"] == "stock"
                }

    @staticmethod
    def key(entry):
        return entry["robot"], entry["mode"]

    def cloud(self, entry):
        key = self.key(entry)
        if key not in self.raw:
            self.raw[key] = load(self.root / entry["file"])
        return self.raw[key]

    def filtered(self, entry, frame):
        row = self.export[self.key(entry)]["frames"][frame]
        return load(self.artifacts / row["xyz"]), load(self.artifacts / row["id"])

    def difference(self, entry, s, t, filtered=False):
        if filtered:
            a, ai = self.filtered(entry, s)
            b, bi = self.filtered(entry, t)
            shared, removed, added = filtered_difference(a, ai, b, bi)
            for edit in self.export[self.key(entry)]["transitions"]:
                if edit["s"] == s and edit["t"] == t:
                    removed = load(self.artifacts / edit["deleted"]["xyz"])
                    added = load(self.artifacts / edit["inserted"]["xyz"])
                    break
            return shared, removed, added
        a, b = self.cloud(entry)[[s, t]]
        changed = np.any(a != b, axis=1)
        return b[~changed], a[changed], b[changed]

    def bounds(self, robot):
        # The union across modes makes switching modes preserve the same scale.
        extrema = []
        for entry in self.entries:
            if entry["robot"] != robot:
                continue
            data = self.cloud(entry)
            extrema.extend((data.min(axis=(0, 1)), data.max(axis=(0, 1))))
        return np.min(extrema, axis=0), np.max(extrema, axis=0)

    def verify(self):
        for entry in self.entries:
            name = self.key(entry)
            cloud = self.cloud(entry)
            assert cloud.shape == (21, entry["points_per_cloud"], 3)
            for t in [*range(21), *reversed(range(21))]:
                s = max(t - 1, 0)
                shared, removed, added = self.difference(entry, s, t)
                assert len(shared) + len(removed) == len(cloud[t])
                assert len(removed) == len(added) == entry["frames"][t]["changed_since_previous"]
                assert len(self.difference(entry, 0, t)[1]) == entry["frames"][t]["changed_points"]
                if name in self.export:
                    shared, deleted, inserted = self.difference(entry, s, t, True)
                    stats = self.stats[(*name, s, t)]
                    assert len(deleted) == int(stats["deleted"])
                    assert len(inserted) == int(stats["inserted"])
                    assert len(shared) + len(deleted) == int(stats["ns"])
                    assert len(shared) + len(inserted) == int(stats["nt"])
                    independent = filtered_difference(*self.filtered(entry, s), *self.filtered(entry, t))
                    for layer, actual in zip(independent, (shared, deleted, inserted), strict=True):
                        assert sorted(map(tuple, layer)) == sorted(map(tuple, actual))
            if entry["mode"] == "sweep":
                np.testing.assert_array_equal(cloud[0] + np.float32(entry["translation_m"]), cloud[-1])
            else:
                assert len(self.difference(entry, 0, 20)[0]) == 0
            if entry["robot"] == "panda":
                assert len(self.difference(entry, 0, 10)[1]) == 75_000
                assert len(self.difference(entry, 9, 10)[1]) == 7_500
            print(f"{entry['robot']} {entry['mode']} checked all 21 frames forward and backward")
        p = np.array([[0, 0, 0], [1, 1, 1], [1, 1, 1]], dtype=np.float32)
        _, deleted, inserted = filtered_difference(p, [0, 1, 2], p[[2, 0]], [2, 0])
        np.testing.assert_array_equal(deleted, p[[1]])
        assert not len(inserted)


def choose(points, maximum):
    if maximum and len(points) > maximum:
        return points[np.linspace(0, len(points), maximum, endpoint=False, dtype=int)]
    return points


def add_points(o3d, scene, name, xyz, color, size):
    if not len(xyz):
        return
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.asarray(xyz, dtype=np.float64)))
    cloud.paint_uniform_color(color)
    material = o3d.visualization.rendering.MaterialRecord()
    material.shader = "defaultUnlit"
    material.point_size = size
    scene.add_geometry(name, cloud, material, False)


def markers(o3d, scene, axes, workspace, origin, lo, hi, scale):
    if axes:
        xyz = np.vstack((origin, np.asarray(origin) + np.eye(3) * scale * 0.10))
        lines(o3d, scene, "axes", xyz, [[0, 1], [0, 2], [0, 3]],
              [[1, .30, .30], [.32, .94, .46], [.28, .58, 1]])
    if workspace:
        xyz = np.array([[x, y, z] for x in [lo[0], hi[0]] for y in [lo[1], hi[1]] for z in [lo[2], hi[2]]])
        edges = [(i, i ^ bit) for i in range(8) for bit in (1, 2, 4) if not i & bit]
        lines(o3d, scene, "workspace", xyz, edges, [[.51, .57, .67]] * len(edges))


def lines(o3d, scene, name, xyz, edges, colors):
    geom = o3d.geometry.LineSet(o3d.utility.Vector3dVector(xyz), o3d.utility.Vector2iVector(edges))
    geom.colors = o3d.utility.Vector3dVector(colors)
    material = o3d.visualization.rendering.MaterialRecord()
    material.shader = "unlitLine"
    material.line_width = 1.5
    scene.add_geometry(name, geom, material)


def arrows(o3d, scene, deleted, added):
    start, end = choose(deleted, 200), choose(added, 200)
    if not len(start):
        return
    displacement = end - start
    direction = displacement / np.linalg.norm(displacement, axis=1, keepdims=True)
    side = np.cross(direction, [0, 0, 1])
    head = end - displacement * .16
    xyz = np.column_stack((start, end, head + side * .025, head - side * .025)).reshape(-1, 3)
    edges = [(i + a, i + b) for i in range(0, len(xyz), 4) for a, b in ((0, 1), (1, 2), (1, 3))]
    lines(o3d, scene, "motion", xyz, edges, [[1.0, .85, .45]] * len(edges))


def position(lo, hi, direction):
    center = (lo + hi) / 2
    distance = max(np.linalg.norm(hi - lo), 0.2)
    if direction == "Top":
        offset, up = np.array([0, 0, 1.25]), [0, 1, 0]
    elif direction == "Side":
        offset, up = np.array([0, -1.25, 0]), [0, 0, 1]
    else:
        offset, up = np.array([.78, -1.05, .72]), [0, 0, 1]
    return center, center + offset * distance, up


class Viewer:
    def __init__(self, o3d, data, args):
        from open3d.visualization import gui, rendering

        self.o3d, self.gui, self.data, self.args = o3d, gui, data, args
        self.rendering = rendering
        self.app = gui.Application.instance
        self.app.initialize()
        self.window = self.app.create_window("Point-cloud sequences", 1380, 850)
        self.widgets = [gui.SceneWidget(), gui.SceneWidget()]
        self.active = 0
        self.right_visible = False
        for i, widget in enumerate(self.widgets):
            widget.scene = rendering.Open3DScene(self.window.renderer)
            widget.scene.set_background(BACKGROUND)
            widget.set_on_mouse(lambda event, i=i: self.camera_source(event, i))
            self.window.add_child(widget)
        self.playing = False
        self.next_step = time.monotonic()
        self.scene_bounds = {}
        self.current_robot = None
        self.current_frame = args.frame
        self.pending_capture = False
        self.panel = gui.ScrollableVert(6, gui.Margins(13, 13, 13, 13))
        self.window.add_child(self.panel)
        self.scene_select = self.combo(
            "Scene and mode",
            [f"{e['robot']} / {e['scene']} / {e['mode']}" for e in data.entries],
            next(i for i, e in enumerate(data.entries)
                 if e["robot"] == args.robot and e["mode"] == args.mode),
            self.switch_series,
        )
        self.layout_mode = self.combo("View", ["Current frame", "Side by side", "Changes", "Raw and CenterVox"],
                                      ("current", "pair", "changes", "raw-filtered").index(args.view))
        self.compare = self.combo("Compare with", ["Frame zero", "Previous frame", "Selected frame"],
                                  ["zero", "previous", "arbitrary"].index(args.compare))
        self.representation = self.combo("Representation", ["Raw", "After CenterVox"], int(args.filtered))
        self.frame = self.slider("Frame", 0, 20, args.frame, self.refresh)
        self.reference = self.slider("Reference frame", 0, 20, args.reference, self.refresh)
        self.control = gui.Button("Play / pause")
        self.control.set_on_clicked(self.toggle_play)
        self.panel.add_child(self.control)
        self.speed = self.combo("Playback", ["1 fps", "2 fps", "4 fps", "8 fps"], 1)
        self.maximum = self.combo("Display sample", ["All points", "50,000 points", "10,000 points"], 0)
        self.size = self.slider("Point size", 1, 8, 3, self.refresh)
        self.shared = self.check("Gray · shared positions", True)
        self.deleted = self.check("Orange · removed positions", True)
        self.inserted = self.check("Blue · inserted positions", True)
        self.only_changes = self.check("Changes only", False)
        self.motion = self.check("Sweep arrows (up to 200)", False)
        self.axes = self.check("XYZ axes", True)
        self.workspace = self.check("Workspace", False)
        buttons = gui.Horiz(4)
        for label in ["Reset", "Top", "Side"]:
            button = gui.Button(label)
            button.set_on_clicked(lambda label=label: self.reset_view(label))
            buttons.add_child(button)
        self.panel.add_child(buttons)
        save = gui.Button("Save PNG and view")
        save.set_on_clicked(self.capture)
        self.panel.add_child(save)
        self.status = gui.Label("")
        self.status.text_color = gui.Color(.87, .89, .93)
        self.panel.add_child(self.status)
        self.panel.background_color = gui.Color(.09, .12, .16)
        self.window.set_on_layout(self.layout)
        self.window.set_on_tick_event(self.tick)
        self.window.set_on_key(self.key_press)
        for widget in self.widgets:
            widget.set_on_key(lambda event: gui.Widget.HANDLED if self.key_press(event) else gui.Widget.IGNORED)
        self.refresh()

    def combo(self, title, labels, selected, callback=None):
        self.panel.add_child(self.gui.Label(title))
        widget = self.gui.Combobox()
        for label in labels:
            widget.add_item(label)
        widget.selected_index = selected
        widget.set_on_selection_changed(lambda *_: (callback or self.refresh)())
        self.panel.add_child(widget)
        return widget

    def slider(self, title, lo, hi, initial, callback):
        self.panel.add_child(self.gui.Label(title))
        slider = self.gui.Slider(self.gui.Slider.INT)
        slider.set_limits(lo, hi)
        slider.int_value = initial
        slider.set_on_value_changed(lambda _: callback())
        self.panel.add_child(slider)
        return slider

    def check(self, label, initial):
        box = self.gui.Checkbox(label)
        box.checked = initial
        box.set_on_checked(lambda _: self.refresh())
        self.panel.add_child(box)
        return box

    @property
    def entry(self):
        return self.data.entries[self.scene_select.selected_index]

    def switch_series(self):
        percent = self.current_frame / max(self.frame.get_maximum_value(), 1)
        end = len(self.entry["frames"]) - 1
        self.frame.set_limits(0, end)
        self.reference.set_limits(0, end)
        self.frame.int_value = round(percent * end)
        self.refresh()

    def layout(self, _context):
        r = self.window.content_rect
        panel = min(320, r.width // 3)
        w = r.width - panel
        split = w // 2 if self.right_visible else w
        self.panel.frame = self.gui.Rect(r.x, r.y, panel, r.height)
        self.widgets[0].frame = self.gui.Rect(r.x + panel, r.y, split, r.height)
        self.widgets[1].frame = self.gui.Rect(r.x + panel + split, r.y, max(1, w - split), r.height)

    def camera_source(self, _event, i):
        self.active = i
        return self.gui.Widget.IGNORED

    def reset_view(self, label="Reset"):
        lo, hi = self.scene_bounds[self.entry["robot"]]
        bbox = self.o3d.geometry.AxisAlignedBoundingBox(lo, hi)
        center, eye, up = position(lo, hi, label)
        for widget in self.widgets:
            widget.setup_camera(45, bbox, center)
            widget.look_at(center, eye, up)
            widget.center_of_rotation = center
            widget.force_redraw()
        self.active = 0

    def synchronize(self):
        if not self.right_visible:
            return False
        source = self.widgets[self.active]
        target = self.widgets[1 - self.active]
        if np.array_equal(target.scene.camera.get_model_matrix(), source.scene.camera.get_model_matrix()):
            return False
        target.scene.camera.copy_from(source.scene.camera)
        target.center_of_rotation = source.center_of_rotation
        target.force_redraw()
        return True

    def tick(self):
        changed = self.synchronize()
        if self.playing and time.monotonic() >= self.next_step:
            self.step(1, wrap=True)
            self.next_step = time.monotonic() + 1 / (2 ** self.speed.selected_index)
            return True
        return changed

    def toggle_play(self):
        self.playing = not self.playing
        self.next_step = time.monotonic()

    def step(self, direction, wrap=False):
        n = len(self.entry["frames"])
        t = self.frame.int_value + direction
        self.frame.int_value = t % n if wrap else min(max(t, 0), n - 1)
        self.refresh()

    def key_press(self, event):
        if event.type != self.gui.KeyEvent.DOWN:
            return False
        keys = self.gui.KeyName
        if event.key in (keys.LEFT, keys.RIGHT):
            self.step(-1 if event.key == keys.LEFT else 1)
            return True
        if event.key == keys.SPACE:
            self.toggle_play()
            return True
        return False

    def selection(self):
        t = self.frame.int_value
        s = (0, max(0, t - 1), self.reference.int_value)[self.compare.selected_index]
        return s, t

    def refresh(self):
        key = self.data.key(self.entry)
        s, t = self.selection()
        self.current_frame = t
        new_scene = self.entry["robot"] != self.current_robot
        if key[0] not in self.scene_bounds:
            self.scene_bounds[key[0]] = self.data.bounds(key[0])
        lo, hi = self.scene_bounds[key[0]]
        exported = self.data.export.get(key)
        filtered = bool(exported and self.representation.selected_index == 1)
        mode = self.layout_mode.selected_index
        if mode == 3 and not exported:
            mode = 0
        was_visible = self.right_visible
        self.right_visible = mode in (1, 3)
        self.widgets[1].visible = self.right_visible
        if self.right_visible != was_visible:
            self.active = 0
            self.widgets[1].scene.camera.copy_from(self.widgets[0].scene.camera)
            self.window.set_needs_layout()
        self.representation.enabled = bool(exported)
        self.workspace.enabled = bool(exported)
        self.motion.enabled = self.entry["mode"] == "sweep" and not filtered and mode == 2

        raw = self.data.cloud(self.entry)
        current = self.data.filtered(self.entry, t)[0] if filtered else raw[t]
        reference = self.data.filtered(self.entry, s)[0] if filtered else raw[s]
        shared, removed, added = self.data.difference(self.entry, s, t, filtered)
        budget = (0, 50_000, 10_000)[self.maximum.selected_index]
        size = float(self.size.int_value)
        for widget in self.widgets:
            widget.scene.clear_geometry()
        left, right = (widget.scene for widget in self.widgets)

        if mode == 2:
            layers = (
                ("shared", shared, GRAY, self.shared.checked and not self.only_changes.checked),
                ("removed", removed, ORANGE, self.deleted.checked),
                ("added", added, BLUE, self.inserted.checked),
            )
            visible = []
            for name, points, color, show in layers:
                if show:
                    sampled = choose(points, budget)
                    add_points(self.o3d, left, name, sampled, color, size)
                    visible.append(f"{name} {len(sampled):,}/{len(points):,}")
            if self.motion.enabled and self.motion.checked:
                arrows(self.o3d, left, removed, added)
            counts = "\n".join(visible) if visible else "All layers hidden"
        elif mode == 1:
            a, b = choose(reference, budget), choose(current, budget)
            add_points(self.o3d, left, "reference", a, ORANGE, size)
            add_points(self.o3d, right, "current", b, BLUE, size)
            counts = f"Left · {len(a):,}/{len(reference):,}\nRight · {len(b):,}/{len(current):,}"
        elif mode == 3:
            native = self.data.filtered(self.entry, t)[0]
            a, b = choose(raw[t], budget), choose(native, budget)
            add_points(self.o3d, left, "raw", a, GRAY, size)
            add_points(self.o3d, right, "filtered", b, BLUE, size)
            counts = f"Raw · {len(a):,}/{len(raw[t]):,}\nCenterVox · {len(b):,}/{len(native):,}"
        else:
            sampled = choose(current, budget)
            add_points(self.o3d, left, "current", sampled, GRAY, size)
            counts = f"Current · {len(sampled):,}/{len(current):,}"
        for scene in [left, right] if self.right_visible else [left]:
            markers(self.o3d, scene, self.axes.checked, self.workspace.checked and bool(exported),
                    exported["origin"] if exported else [0, 0, 0],
                    exported["lo"] if exported else lo, exported["hi"] if exported else hi,
                    np.linalg.norm(hi - lo))
        if new_scene:
            self.current_robot = key[0]
            self.reset_view()
        label = "no previous frame" if self.compare.selected_index == 1 and t == 0 else f"{s} → {t}"
        if filtered:
            raw_changes = len(self.data.difference(self.entry, s, t)[1])
        else:
            raw_changes = len(removed)
        status = (
            f"{label} · {100 * raw_changes / len(raw[t]):.2f}% raw changed · m\n"
            f"{counts}\nRaw changed rows · {raw_changes:,}"
        )
        if exported:
            a, b = (len(self.data.filtered(self.entry, j)[0]) for j in (s, t))
            row = self.data.stats.get((*key, s, t))
            reverse = row is None and (reverse_row := self.data.stats.get((*key, t, s))) is not None
            if reverse:
                row = reverse_row
            if row:
                d, i = (row["inserted"], row["deleted"]) if reverse else (row["deleted"], row["inserted"])
                g, lost = (row["lost_voxels"], row["gained_voxels"]) if reverse else (
                    row["gained_voxels"], row["lost_voxels"]
                )
                status += f"\nCenterVox · {a:,} → {b:,}\nD/I · {d}/{i} · voxels · {row['touched_voxels']} (+{g}/−{lost})"
            else:
                _, d, i = self.data.difference(self.entry, s, t, True)
                voxel_status = "0 (+0/−0)" if s == t else "unavailable for pair"
                status += f"\nCenterVox · {a:,} → {b:,}\nD/I · {len(d)}/{len(i)} · voxels · {voxel_status}"
        else:
            status += "\nCenterVox layers unavailable"
        self.status.text = status
        for widget in self.widgets:
            widget.force_redraw()

    def capture(self):
        if self.pending_capture:
            return
        self.pending_capture = True
        s, t = self.selection()
        base = self.args.snapshot_dir / f"{self.entry['robot']}-{self.entry['scene']}-{self.entry['mode']}-{s:02d}-{t:02d}"
        base.parent.mkdir(parents=True, exist_ok=True)
        self.synchronize()
        camera = self.widgets[0].scene.camera
        settings = {
            "robot": self.entry["robot"], "scene": self.entry["scene"], "mode": self.entry["mode"],
            "source": s, "target": t, "view": self.layout_mode.selected_text,
            "representation": self.representation.selected_text, "point_size": self.size.int_value,
            "model_matrix": camera.get_model_matrix().tolist(),
            "projection_matrix": camera.get_projection_matrix().tolist(),
            "center_of_rotation": self.widgets[0].center_of_rotation.tolist(),
            "visible_layers": {"shared": self.shared.checked and not self.only_changes.checked,
                               "removed": self.deleted.checked, "inserted": self.inserted.checked,
                               "arrows": self.motion.checked and self.motion.enabled,
                               "axes": self.axes.checked, "workspace": self.workspace.checked},
            "sample": self.maximum.selected_text,
        }
        imgs = {}
        count = 2 if self.right_visible else 1

        def done(i, img):
            imgs[i] = np.asarray(img).copy()
            if len(imgs) == count:
                data = np.ascontiguousarray(np.concatenate([imgs[j] for j in range(count)], axis=1))
                if not self.o3d.io.write_image(str(base.with_suffix(".png")), self.o3d.geometry.Image(data)):
                    raise RuntimeError(f"Could not write {base}.png")
                base.with_suffix(".json").write_text(json.dumps(settings, indent=2) + "\n")
                self.pending_capture = False
                print(f"Saved {base}.png and view parameters", flush=True)
                if self.args.capture_and_close:
                    self.app.post_to_main_thread(self.window, self.window.close)

        for i, widget in enumerate(self.widgets[:count]):
            widget.scene.scene.render_to_image(lambda img, i=i: done(i, img))

    def verify_view(self):
        self.reset_view("Top")
        before = self.widgets[0].scene.camera.get_model_matrix().copy()
        t = self.frame.int_value
        self.step(1, wrap=True)
        self.step(-1, wrap=True)
        assert self.frame.int_value == t
        np.testing.assert_array_equal(before, self.widgets[0].scene.camera.get_model_matrix())
        mode = self.layout_mode.selected_index
        self.layout_mode.selected_index = 1
        self.refresh()
        self.synchronize()
        np.testing.assert_array_equal(before, self.widgets[1].scene.camera.get_model_matrix())
        self.layout_mode.selected_index = mode
        self.refresh()
        self.toggle_play()
        self.tick()
        self.toggle_play()
        self.frame.int_value = t
        self.refresh()
        np.testing.assert_array_equal(before, self.widgets[0].scene.camera.get_model_matrix())
        self.reset_view()
        print("Verified view retention, playback and paired camera synchronization", flush=True)

    def run(self):
        if self.args.verify_view:
            self.app.post_to_main_thread(self.window, self.verify_view)
        if self.args.capture_and_close:
            self.app.post_to_main_thread(self.window, self.capture)
        self.app.run()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=Path("pointcloud-diversity/manifest.json"))
    parser.add_argument("--artifacts", type=Path)
    parser.add_argument("--robot", default="ur5", choices=["ur5", "panda", "fetch"])
    parser.add_argument("--mode", default="sweep", choices=["sweep", "resample"])
    parser.add_argument("--frame", default=10, type=int, choices=range(21))
    parser.add_argument("--compare", default="zero", choices=["zero", "previous", "arbitrary"])
    parser.add_argument("--reference", default=0, type=int, choices=range(21))
    parser.add_argument("--filtered", action="store_true")
    parser.add_argument("--view", default="changes", choices=["current", "pair", "changes", "raw-filtered"])
    parser.add_argument("--snapshot-dir", type=Path, default=Path("visualization/snapshots"))
    parser.add_argument("--capture-and-close", action="store_true", help="capture the initial view and exit")
    parser.add_argument("--check", action="store_true", help="validate all data and layers with no GUI")
    parser.add_argument("--verify-view", action="store_true", help="check camera state and playback in the GUI")
    args = parser.parse_args()
    data = Dataset(args.manifest, args.artifacts)
    if args.check:
        data.verify()
    else:
        import open3d as o3d

        Viewer(o3d, data, args).run()


if __name__ == "__main__":
    main()
