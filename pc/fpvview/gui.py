"""The window: a control row, the picture (video, or SDR with its side panel), one status line."""

from __future__ import annotations

import tkinter as tk
from tkinter import font as tkfont
from tkinter import ttk

from PIL import Image, ImageTk

from . import bands, proto, theme
from .pipeline import BridgeSource, DemoSource, Pipeline
from .sdr import SdrDemoSource, SdrPipeline
from .sdrview import View, x_to_hz

T = theme.Theme
SOURCES = ["Video (USB)", "Video demo PAL", "Video demo NTSC", "SDR (USB)", "SDR demo"]
# B8 first: measured bridge throughput is 29.5 MB/s (2026-10-23), under A6's 30,
# and the decoder works at 20 MS/s anyway, so B8 loses nothing.
VIDEO_MODES = [("B8  20 MS/s, 20 MB/s", proto.MODE_B8),
               ("C6  20 MS/s, 15 MB/s", proto.MODE_C6),
               ("A6  40 MS/s, 30 MB/s", proto.MODE_A6)]
SDR_MODES = [("S10  10 MS/s, 20 MB/s", proto.MODE_S10),
             ("S5  5 MS/s, 10 MB/s", proto.MODE_S5),
             ("S20  20 MS/s, 25 MB/s", proto.MODE_S20)]
STANDARDS = ["Auto", "PAL", "NTSC"]
STEPS = [("1 kHz", 1_000), ("10 kHz", 10_000), ("100 kHz", 100_000), ("1 MHz", 1_000_000)]
FFT_SIZES = ["512", "1024", "2048", "4096", "8192"]
IDLE_TEXT = ("USB sources need the P4-Pico high speed port plugged into this PC.\n"
             "Demo sources play built-in test signals through the same path.")

# Frequency readout "5 785.000 MHz": the place value of each character, None for separators.
FREQ_PLACES = [1_000_000_000, None, 100_000_000, 10_000_000, 1_000_000, None, 100_000, 10_000, 1_000]
PANEL_W = 214
DRAG_PX = 4                 # movement below this is a click, not a drag


class App(tk.Tk):
    def __init__(self, offscreen_size: str | None = None) -> None:
        super().__init__()
        if offscreen_size:
            # Tests: placed off screen before anything maps the window. Layered
            # (alpha below 1) so Tk still paints it; no taskbar button.
            self.withdraw()
            self.geometry(f"{offscreen_size}+-20000+-20000")
            self.attributes("-toolwindow", True)
            self.attributes("-alpha", 0.99)
        else:
            self.geometry("1100x760")
        theme.apply(self)
        self.title("FPV View")
        self.minsize(760, 540)
        if offscreen_size:
            self.deiconify()
        theme.dark_titlebar(self)
        self.pipe = None
        self.shown = -1
        self.photo = None
        self.view = View()
        self.hz = 2_437_000_000
        self._sent: tuple[int, int] | None = None      # (MHz, kHz) last sent to the C5
        self._drag: int | None = None
        self._debounce: dict[str, str] = {}
        self._build()
        self._on_source()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(15, self.tick)

    # ---- layout ----

    def _build(self) -> None:
        bar = ttk.Frame(self)
        bar.pack(fill="x", padx=10, pady=(8, 4))
        self.source = tk.StringVar(value=SOURCES[0])
        self.mode = tk.StringVar()
        self.std = tk.StringVar(value=STANDARDS[0])
        self.color = tk.BooleanVar(value=True)

        ttk.Label(bar, text="Source").pack(side="left")
        src = ttk.Combobox(bar, textvariable=self.source, values=SOURCES, state="readonly", width=15)
        src.pack(side="left", padx=(6, 14))
        src.bind("<<ComboboxSelected>>", lambda e: self._on_source())

        self.video_opts = ttk.Frame(bar)
        ttk.Label(self.video_opts, text="Stream").pack(side="left")
        cb = ttk.Combobox(self.video_opts, textvariable=self.mode, values=[m[0] for m in VIDEO_MODES],
                          state="readonly", width=21)
        cb.pack(side="left", padx=(6, 14))
        cb.bind("<<ComboboxSelected>>", lambda e: self.on_mode())
        ttk.Label(self.video_opts, text="Standard").pack(side="left")
        sb = ttk.Combobox(self.video_opts, textvariable=self.std, values=STANDARDS, state="readonly", width=6)
        sb.pack(side="left", padx=(6, 14))
        sb.bind("<<ComboboxSelected>>", lambda e: self.on_decode_opts())
        ttk.Checkbutton(self.video_opts, text="Color", variable=self.color,
                        command=self.on_decode_opts).pack(side="left")
        # C5VRX tunes itself in video mode; these inject its console keys (K <key>) via the P4:
        # s = scan (strongest channel), c = next channel, b = next band.
        for label, key in (("Scan", "s"), ("Ch +", "c"), ("Band +", "b")):
            ttk.Button(self.video_opts, text=label, width=7,
                       command=lambda k=key: self._c5_key(k)).pack(side="left", padx=(8 if key == "s" else 2, 0))

        self.sdr_opts = ttk.Frame(bar)
        self._build_freq(self.sdr_opts)

        self.go = ttk.Button(bar, text="Start", style="Go.TButton", width=8, command=self.on_go)
        self.go.pack(side="right")

        body = ttk.Frame(self)
        body.pack(fill="both", expand=True, padx=10, pady=4)
        self.panel = ttk.Frame(body, width=PANEL_W)
        self.panel.pack_propagate(False)
        self._build_panel(self.panel)
        self.canvas = tk.Canvas(body, background=T.BLACK, highlightthickness=0, cursor="crosshair")
        self.canvas.pack(side="right", fill="both", expand=True)
        self.img_id = self.canvas.create_image(0, 0, anchor="center")
        self.msg_id = self.canvas.create_text(0, 0, text=IDLE_TEXT, fill=T.GRAY, font=T.FONT, justify="center")
        self.axis_ids: list[int] = []
        self.canvas.bind("<Configure>", lambda e: self._center())
        self.canvas.bind("<ButtonPress-1>", self._press)
        self.canvas.bind("<B1-Motion>", self._motion)
        self.canvas.bind("<ButtonRelease-1>", self._release)
        self.canvas.bind("<MouseWheel>", lambda e: self._wheel_step(e.delta))

        self.status = tk.StringVar(value="Stopped.")
        self.status_lbl = ttk.Label(self, textvariable=self.status, style="Status.TLabel", font=T.MONO)
        self.status_lbl.pack(fill="x", padx=10, pady=(2, 8))

    def _build_freq(self, parent) -> None:
        """Large readout: scroll a digit, or click its upper or lower half, to step it; double-click to type."""
        self.freq_font = tkfont.Font(family="Consolas", size=20, weight="bold")
        cw = self.freq_font.measure("0")
        self.freq_cv = tk.Canvas(parent, width=cw * len(FREQ_PLACES) + 56, height=34, background=T.BG,
                                 highlightthickness=0, cursor="sb_v_double_arrow")
        self.freq_cv.pack(side="left", padx=(0, 10))
        self.digit_ids = [self.freq_cv.create_text(2 + i * cw, 17, anchor="w", font=self.freq_font, fill=T.GREEN)
                          for i in range(len(FREQ_PLACES))]
        self.freq_cv.create_text(6 + len(FREQ_PLACES) * cw, 21, anchor="w", text="MHz", font=T.FONT, fill=T.GRAY)
        self._hover = None
        self.freq_cv.bind("<Motion>", self._digit_hover)
        self.freq_cv.bind("<Leave>", lambda e: self._digit_hover(None))
        self.freq_cv.bind("<MouseWheel>", lambda e: self._digit_step(e.x, 1 if e.delta > 0 else -1))
        self.freq_cv.bind("<Button-1>", lambda e: self._digit_step(e.x, 1 if e.y < 17 else -1))
        self.freq_cv.bind("<Double-Button-1>", lambda e: self._type_freq())
        self.range_note = tk.StringVar()
        ttk.Label(parent, textvariable=self.range_note, style="Dim.TLabel").pack(side="left")

    def _build_panel(self, p) -> None:
        def head(text):
            ttk.Label(p, text=text, style="Head.TLabel").pack(anchor="w", pady=(8, 2))

        def row(label):
            f = ttk.Frame(p)
            f.pack(fill="x", pady=2)
            ttk.Label(f, text=label, width=8).pack(side="left")
            return f

        head("Radio")
        f = row("Rate")
        cb = ttk.Combobox(f, textvariable=self.mode, values=[m[0] for m in SDR_MODES], state="readonly", width=19)
        cb.pack(side="left", fill="x", expand=True)
        cb.bind("<<ComboboxSelected>>", lambda e: self.on_mode())
        self.step = tk.StringVar(value=STEPS[2][0])
        f = row("Step")
        ttk.Combobox(f, textvariable=self.step, values=[s[0] for s in STEPS], state="readonly",
                     width=19).pack(side="left", fill="x", expand=True)
        self.gain = self._slider(row("Gain"), 2, 83, None, lambda v: self._c5_later("G", f"G {v}"))
        f = row("Lane")
        self.lane = tk.StringVar(value="")
        for v, text in (("0", "coarse"), ("1", "fine"), ("2", "ultra")):
            ttk.Radiobutton(f, text=text, value=v, variable=self.lane,
                            command=lambda: self._c5(f"L {self.lane.get()}")).pack(side="left")
        f = row("Width")
        self.bw = tk.StringVar(value="")
        for v in ("20", "40"):
            ttk.Radiobutton(f, text=f"{v} MHz", value=v, variable=self.bw,
                            command=lambda: self._c5(f"W {self.bw.get()}")).pack(side="left")
        self.dc = tk.BooleanVar(value=True)
        ttk.Checkbutton(p, text="DC hold", variable=self.dc,
                        command=lambda: self._c5(f"D {int(self.dc.get())}")).pack(anchor="w", pady=2)

        head("Display")
        self.fft = tk.StringVar(value="1024")
        f = row("FFT")
        cb = ttk.Combobox(f, textvariable=self.fft, values=FFT_SIZES, state="readonly", width=19)
        cb.pack(side="left", fill="x", expand=True)
        cb.bind("<<ComboboxSelected>>", lambda e: self._set_fft())
        self.avg = self._slider(row("Average"), 1, 25, self.view.avg, lambda v: setattr(self.view, "avg", v))
        self.speed = self._slider(row("Speed"), 5, 60, 25, self._set_speed)
        self.floor = self._slider(row("Floor"), -80, 20, None, self._set_floor)
        self.auto_floor = tk.BooleanVar(value=True)
        ttk.Checkbutton(p, text="Auto floor", variable=self.auto_floor,
                        command=self._set_auto_floor).pack(anchor="w", pady=2)
        self.rng = self._slider(row("Range"), 10, 80, int(self.view.range), lambda v: setattr(self.view, "range", v))
        self.peak = tk.BooleanVar(value=False)
        ttk.Checkbutton(p, text="Peak hold", variable=self.peak, command=self._set_peak).pack(anchor="w", pady=2)

        head("Range")
        self.range_cv = tk.Canvas(p, height=34, background=T.BG, highlightthickness=0)
        self.range_cv.pack(fill="x")
        self.range_cv.bind("<Configure>", lambda e: self._draw_range())

        head("Bookmarks")
        self.group = tk.StringVar(value=list(bands.BOOKMARKS)[0])
        cb = ttk.Combobox(p, textvariable=self.group, values=list(bands.BOOKMARKS), state="readonly")
        cb.pack(fill="x", pady=(0, 4))
        cb.bind("<<ComboboxSelected>>", lambda e: self._fill_marks())
        lf = ttk.Frame(p)
        lf.pack(fill="both", expand=True, pady=(0, 2))
        self.marks = tk.Listbox(lf, activestyle="none", borderwidth=0, highlightthickness=0, font=T.MONO,
                                selectbackground=T.GREEN_DK, selectforeground=T.GREEN_GLOW)
        sc = ttk.Scrollbar(lf, orient="vertical", command=self.marks.yview)
        self.marks.configure(yscrollcommand=sc.set)
        sc.pack(side="right", fill="y")
        self.marks.pack(side="left", fill="both", expand=True)
        self.marks.bind("<<ListboxSelect>>", lambda e: self._pick_mark())
        self._fill_marks()

    def _slider(self, f, lo: int, hi: int, value, on_change) -> tk.StringVar:
        """Scale plus a typeable number box. An empty box means "not set": nothing is sent."""
        box = tk.StringVar(value="" if value is None else str(value))
        sc = ttk.Scale(f, from_=lo, to=hi, orient="horizontal",
                       value=(lo + hi) / 2 if value is None else value)
        sc.pack(side="left", fill="x", expand=True, padx=(0, 4))
        e = ttk.Entry(f, textvariable=box, width=5, justify="right")
        e.pack(side="left")

        def from_scale(_):
            v = int(round(float(sc.get())))
            if box.get() != str(v):
                box.set(str(v))
                on_change(v)

        def from_box(_):
            try:
                v = max(lo, min(hi, int(float(box.get()))))
            except ValueError:
                return
            box.set(str(v))
            sc.set(v)
            on_change(v)

        sc.configure(command=from_scale)
        e.bind("<Return>", from_box)
        e.bind("<FocusOut>", from_box)
        box.scale = sc                      # so code can move the scale with the box
        return box

    def _is_sdr(self) -> bool:
        return self.source.get().startswith("SDR")

    def _modes(self):
        return SDR_MODES if self._is_sdr() else VIDEO_MODES

    def _on_source(self) -> None:
        if self.pipe:
            self.stop()
        modes = self._modes()
        self.mode.set(modes[0][0])
        if self._is_sdr():
            self.video_opts.pack_forget()
            self.sdr_opts.pack(side="left")
            self.panel.pack(side="left", fill="y", padx=(0, 10), before=self.canvas)
            self._show_freq()
        else:
            self.sdr_opts.pack_forget()
            self.panel.pack_forget()
            self.video_opts.pack(side="left")
        self._clear_picture()
        self.canvas.itemconfigure(self.msg_id, text=IDLE_TEXT)

    def _clear_picture(self) -> None:
        """Detach and drop the photo: the next frame must make a new one and attach it,
        or a reused photo with the same size would be drawn into but never shown."""
        self.canvas.itemconfigure(self.img_id, image="")
        self.photo = None

    def _center(self) -> None:
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        self.canvas.coords(self.img_id, w // 2, h // 2)
        self.canvas.coords(self.msg_id, w // 2, h // 2)
        self.shown = -1

    def _mode_value(self) -> int:
        return dict(self._modes())[self.mode.get()]

    def say(self, msg: str, alert: bool = False) -> None:
        self.status.set(msg)
        self.status_lbl.configure(style="Alert.TLabel" if alert else "Status.TLabel")

    # ---- tuning ----

    def tune(self, hz: float) -> bool:
        hz = int(round(hz / 1000)) * 1000
        ok, note = bands.check(hz)
        if not ok:
            self.range_note.set(note)
            return False
        self.hz = hz
        self._show_freq()
        self.view.clear_peak()
        if isinstance(self.pipe, SdrPipeline):
            self._send_freq()
        return True

    def _c5_key(self, key: str) -> None:
        """Inject a C5VRX console key (video mode tuning) through the P4."""
        if not self.pipe or not hasattr(self.pipe, "command"):
            self.status.set("Start first, then Scan / Ch + / Band +.")
            return
        try:
            self.pipe.command(f"K {key}")
            self.status.set(f"Sent C5 key '{key}'.")
        except Exception as e:  # SourceError and friends
            self.status.set(f"C5 key '{key}' failed: {e}")

    def _send_freq(self) -> None:
        mhz, khz = bands.split(self.hz)
        if self._sent is None or self._sent[0] != mhz:
            self.pipe.command(f"F {mhz}")
            self._sent = (mhz, 0)                   # the C5 clears its offset on a retune
        if self._sent[1] != khz:
            self.pipe.command(f"O {khz}")
            self._sent = (mhz, khz)

    def _show_freq(self) -> None:
        s = f"{self.hz // 1000:>7d}"                # kHz, 7 digits: 5785000
        text = f"{s[0]} {s[1:4]}.{s[4:]}"
        for i, c in zip(self.digit_ids, text):
            self.freq_cv.itemconfigure(i, text=c)
        self._digit_hover(self._hover)
        self.range_note.set(bands.check(self.hz)[1])
        self._draw_range()

    def _digit_at(self, x: float | None):
        if x is None:
            return None
        i = int((x - 2) // self.freq_font.measure("0"))
        return i if 0 <= i < len(FREQ_PLACES) and FREQ_PLACES[i] else None

    def _digit_hover(self, e) -> None:
        self._hover = e
        i = self._digit_at(e.x if e is not None else None)
        for k, d in enumerate(self.digit_ids):
            self.freq_cv.itemconfigure(d, fill=T.GREEN_GLOW if k == i else T.GREEN)

    def _digit_step(self, x: float, sign: int) -> None:
        i = self._digit_at(x)
        if i is not None:
            self.tune(self.hz + sign * FREQ_PLACES[i])

    def _type_freq(self) -> None:
        var = tk.StringVar(value=f"{self.hz / 1e6:.3f}")
        e = ttk.Entry(self.sdr_opts, textvariable=var, font=("Consolas", 14), width=11)
        e.place(in_=self.freq_cv, x=0, y=2)
        e.select_range(0, "end")
        e.focus_set()

        def done(apply: bool):
            if apply:
                try:
                    self.tune(float(var.get()) * 1e6)
                except ValueError:
                    self.range_note.set("Type the frequency in MHz, for example 5785.000.")
            e.destroy()

        e.bind("<Return>", lambda ev: done(True))
        e.bind("<Escape>", lambda ev: done(False))
        e.bind("<FocusOut>", lambda ev: done(False))

    def _step_hz(self) -> int:
        return dict(STEPS)[self.step.get()]

    def _wheel_step(self, delta: int) -> None:
        if self._is_sdr():
            s = self._step_hz()
            self.tune((self.hz // s + (1 if delta > 0 else -1)) * s)

    def _x_hz(self, x: float) -> float | None:
        p = self.pipe
        if not isinstance(p, SdrPipeline) or not p.fs:
            return None
        return x_to_hz(x, self.canvas.winfo_width(), p.fft, p.fs, p.center_hz)

    def _press(self, e) -> None:
        self._drag = e.x

    def _motion(self, e) -> None:
        if self._drag is not None and abs(e.x - self._drag) > DRAG_PX:
            self.canvas.configure(cursor="sb_h_double_arrow")

    def _release(self, e) -> None:
        start, self._drag = self._drag, None
        self.canvas.configure(cursor="crosshair")
        a, b = self._x_hz(start if start is not None else e.x), self._x_hz(e.x)
        if a is None:
            return
        s = self._step_hz()
        if start is None or abs(e.x - start) <= DRAG_PX:
            self.tune(round(b / s) * s)                     # click: centre on that frequency
        else:
            self.tune(round((self.hz - (b - a)) / s) * s)   # drag: the picture follows the mouse

    def _fill_marks(self) -> None:
        self.marks.delete(0, "end")
        for name, mhz in bands.BOOKMARKS[self.group.get()]:
            ok, _ = bands.check(mhz * 1_000_000)
            self.marks.insert("end", f"{name:<6}{mhz:>5d}{'' if ok else '  blocked'}")

    def _pick_mark(self) -> None:
        sel = self.marks.curselection()
        if sel:
            self.tune(bands.BOOKMARKS[self.group.get()][sel[0]][1] * 1_000_000)

    def _draw_range(self) -> None:
        """Both allowed spans to scale: filled where a signal has been seen here, outlined
        where untested, with a marker at the tuned frequency."""
        cv = self.range_cv
        cv.delete("all")
        w = cv.winfo_width()
        if w < 20:
            return
        gap = 10
        total = sum(hi - lo for lo, hi in bands.RANGES_MHZ)
        x, mhz = 0.0, self.hz / 1e6
        for lo, hi in bands.RANGES_MHZ:
            span_w = (w - gap * (len(bands.RANGES_MHZ) - 1) - 1) * (hi - lo) / total

            def px(m, x0=x, lo=lo, hi=hi, sw=span_w):
                return x0 + (m - lo) / (hi - lo) * sw

            cv.create_rectangle(x, 6, x + span_w, 16, outline=T.GREEN_DIM, fill=T.BG_HEX)
            for slo, shi in bands.SEEN_MHZ:
                if slo <= hi and shi >= lo:
                    a, b = px(max(slo, lo)), px(min(shi, hi))
                    cv.create_rectangle(a, 6, max(b, a + 2), 16, outline="", fill=T.GREEN)
            cv.create_text(x, 20, text=str(lo), anchor="nw", fill=T.GRAY, font=T.FONT_SMALL)
            cv.create_text(x + span_w, 20, text=str(hi), anchor="ne", fill=T.GRAY, font=T.FONT_SMALL)
            if lo <= mhz <= hi:
                m = px(mhz)
                cv.create_polygon(m - 4, 0, m + 4, 0, m, 6, fill=T.GREEN_GLOW, outline="")
                cv.create_line(m, 6, m, 17, fill=T.GREEN_GLOW, width=2)
            x += span_w + gap

    # ---- radio and display settings ----

    def _c5(self, line: str) -> None:
        if isinstance(self.pipe, SdrPipeline):
            self.pipe.command(line)

    def _c5_later(self, key: str, line: str) -> None:
        """A slider fires on every pixel: send its last value 150 ms after it stops."""
        if key in self._debounce:
            self.after_cancel(self._debounce[key])
        self._debounce[key] = self.after(150, lambda: (self._debounce.pop(key, None), self._c5(line)))

    def _set_fft(self) -> None:
        if isinstance(self.pipe, SdrPipeline):
            self.pipe.set_fft(int(self.fft.get()))
        self.view.reset()

    def _set_speed(self, v: int) -> None:
        if isinstance(self.pipe, SdrPipeline):
            self.pipe.rows_per_s = v

    def _set_floor(self, v: int) -> None:
        self.auto_floor.set(False)
        self.view.auto_floor = False
        self.view.floor = float(v)

    def _set_auto_floor(self) -> None:
        self.view.auto_floor = self.auto_floor.get()

    def _set_peak(self) -> None:
        self.view.peak_hold = self.peak.get()
        self.view.clear_peak()

    # ---- actions ----

    def on_go(self) -> None:
        if self.pipe:
            self.stop()
            return
        src, mode = self.source.get(), self._mode_value()
        if self._is_sdr():
            make = (lambda: SdrDemoSource(mode)) if "demo" in src else (lambda: BridgeSource(mode))
            self.pipe = SdrPipeline(make, fft=int(self.fft.get()), rows_per_s=int(self.speed.get() or 25))
            self._sent = None
            self._send_freq()
            if self.gain.get():
                self.pipe.command(f"G {self.gain.get()}")
            for cmd, var in (("L", self.lane), ("W", self.bw)):
                if var.get():
                    self.pipe.command(f"{cmd} {var.get()}")
            self.pipe.command(f"D {int(self.dc.get())}")
            self.view.reset()
            msg = "Waiting for I/Q."
        else:
            if "USB" in src:
                make = lambda: BridgeSource(mode)                   # noqa: E731
            else:
                name = src.split()[-1]
                make = lambda: DemoSource(name, mode)               # noqa: E731
            std = self.std.get()
            self.pipe = Pipeline(make, "auto" if std == "Auto" else std, self.color.get())
            msg = "Preparing the test signal, about two seconds." if "demo" in src else "Waiting for a picture."
        self.pipe.start()
        self.shown = -1
        self.go.configure(text="Stop")
        self._clear_picture()
        self.canvas.itemconfigure(self.msg_id, text=msg)
        self.say("Starting.")

    def stop(self) -> None:
        if self.pipe:
            self.pipe.stop()
            self.pipe.join(2.0)
            self.pipe = None
        self._clear_axis()
        self.go.configure(text="Start")

    def on_mode(self) -> None:
        if isinstance(self.pipe, Pipeline):
            self.pipe.request_mode(self._mode_value())
        elif self.pipe:                     # SDR: restart at the new rate
            self.stop()
            self.on_go()

    def on_decode_opts(self) -> None:
        if isinstance(self.pipe, Pipeline):
            std = self.std.get()
            self.pipe.decoder.standard = "auto" if std == "Auto" else std
            self.pipe.decoder.color = self.color.get()

    def on_close(self) -> None:
        self.stop()
        self.destroy()

    # ---- display ----

    def tick(self) -> None:
        p = self.pipe
        if isinstance(p, SdrPipeline):
            self._tick_sdr(p)
        elif p is not None:
            st = p.stats
            if st.error:
                self._fail(st.error)
            else:
                if p.frame_no != self.shown and p.latest is not None:
                    self._show(p.latest)
                    self.shown = p.frame_no
                self.say(self._line(st))
        self.after(15, self.tick)

    def _fail(self, error: str) -> None:
        self.stop()
        self._clear_picture()
        self.canvas.itemconfigure(self.msg_id, text=IDLE_TEXT)
        self.say(f"ERROR  {error}. Plug the P4-Pico high speed port, or pick a demo source.", True)

    def _show(self, frame) -> None:
        cw, ch = max(self.canvas.winfo_width(), 2), max(self.canvas.winfo_height(), 2)
        h = min(ch, int(cw * 3 / 4))
        w = int(h * 4 / 3)
        img = Image.fromarray(frame).resize((w, h), Image.BILINEAR)
        self.photo = ImageTk.PhotoImage(img)
        self.canvas.itemconfigure(self.img_id, image=self.photo)
        self.canvas.itemconfigure(self.msg_id, text="")

    def _tick_sdr(self, p: SdrPipeline) -> None:
        if p.error:
            self._fail(p.error)
            return
        if p.row_no != self.shown and p.rows:
            self._show_sdr(p)
            self.shown = p.row_no
        pk = p.peaks(1)
        peak = f"peak {(p.center_hz / 1e6) + pk[0][0]:9.3f} MHz {pk[0][1]:5.1f} dB" if pk else ""
        self.say("   ".join(x for x in [
            "SDR", f"{p.fs / 1e6:5.2f} MS/s", f"{p.mb_s:5.1f} MB/s", f"FFT {p.fft}",
            peak, f"drops {p.drops[0]}/{p.drops[1]}  gaps {p.gaps}"] if x))

    def _show_sdr(self, p: SdrPipeline) -> None:
        cw, ch = max(self.canvas.winfo_width(), 16), max(self.canvas.winfo_height(), 16)
        rows = list(p.rows)                 # one C call, so safe against the pipeline appending
        if not rows:
            return
        img, ticks, grid, sh = self.view.render(rows, cw, ch, p.fs, p.center_hz)
        if self.view.auto_floor:
            self.floor.set(str(int(round(self.view.floor))))
            self.floor.scale.set(self.view.floor)
        pil = Image.fromarray(img)
        if self.photo is not None and (self.photo.width(), self.photo.height()) == (cw, ch):
            self.photo.paste(pil)
        else:
            self.photo = ImageTk.PhotoImage(pil)
            self.canvas.itemconfigure(self.img_id, image=self.photo)
        self.canvas.itemconfigure(self.msg_id, text="")
        self._axis(ticks, sh, grid, cw)

    def _clear_axis(self) -> None:
        for i in self.axis_ids:
            self.canvas.delete(i)
        self.axis_ids = []

    def _axis(self, ticks, sh: int, grid, cw: int) -> None:
        self._clear_axis()
        for x, label in ticks:
            if 24 <= x <= cw - 24:          # a label cut by the edge reads as a different number
                self.axis_ids.append(self.canvas.create_text(x, sh + 4, text=label, anchor="n",
                                                             fill=T.GRAY, font=T.FONT_SMALL))
        for db, y in grid:
            if 10 <= y <= sh - 4:
                self.axis_ids.append(self.canvas.create_text(4, y - 1, text=f"{db} dB", anchor="sw",
                                                             fill=T.GRAY, font=T.FONT_SMALL))

    @staticmethod
    def _line(st) -> str:
        parts = [st.source, st.mode, f"{st.rate_ms:6.2f} MS/s", f"{st.mb_s:5.1f} MB/s"]
        if st.signal == "locked":
            parts += [st.std, f"{st.fields_s:4.1f} fields/s", f"lines {st.lock * 100:3.0f}%",
                      "color" if st.color else "mono"]
        else:
            parts.append(st.signal)
        parts.append(f"drops {st.drops_rx}/{st.drops_usb}  gaps {st.gaps}")
        return "   ".join(p for p in parts if p)


def run_gui(sdr_mhz: int | None = None) -> int:
    app = App()
    if sdr_mhz:                         # opened straight into SDR (USB), already running
        app.source.set("SDR (USB)")
        app._on_source()
        app.tune(sdr_mhz * 1_000_000)
        app.after(300, app.on_go)
    app.mainloop()
    return 0
