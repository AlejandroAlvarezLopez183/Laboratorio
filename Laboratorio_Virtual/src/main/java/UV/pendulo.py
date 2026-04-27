
import tkinter as tk
import math
import collections
import threading
import time
import numpy as np

from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.ticker as ticker
from mpl_toolkits.mplot3d import Axes3D          # noqa: F401
from mpl_toolkits.mplot3d.art3d import Poly3DCollection, Line3DCollection

# ═══════════════════════════════════════════════════════════════════════════════
#  TEMA: "Precision Instrument" — industrial-científico oscuro
#  Paleta: fondos carbón/pizarra, accentos cian eléctrico + ámbar + rojo alerta
# ═══════════════════════════════════════════════════════════════════════════════
C = {
    # Fondos
    "bg_root"    : "#0A0C10",   # negro carbón
    "bg_panel"   : "#0F1117",   # panel principal
    "bg_card"    : "#141720",   # tarjeta / recuadro
    "bg_input"   : "#0A0C10",   # fondo de Entry
    "bg_sep"     : "#1E2230",   # separadores

    # Bordes
    "border"     : "#252A38",
    "border_hi"  : "#00D4FF",   # cian eléctrico — borde activo

    # Texto
    "txt_primary": "#E8EAF0",   # blanco frío
    "txt_muted"  : "#5A6080",   # gris medio
    "txt_dim"    : "#2E3450",   # gris muy oscuro

    # Accentos funcionales
    "cyan"       : "#00D4FF",   # cian — velocidades / primario
    "amber"      : "#FFB020",   # ámbar — advertencia / ángulo
    "red"        : "#FF4466",   # rojo — error / peligro
    "green"      : "#00E5A0",   # verde esmeralda — control OK
    "violet"     : "#9D7FEA",   # violeta — referencia
    "orange"     : "#FF7733",   # naranja — perturbación
    "teal"       : "#00BFA5",   # teal — velocidad carro

    # Matplotlib bg
    "mpl_bg"     : "#0A0C10",
    "mpl_axes"   : "#0F1117",
    "mpl_grid"   : "#1A1E2C",
}

FONT_MONO  = ("Courier New", 9)
FONT_MONO_B= ("Courier New", 9,  "bold")
FONT_MONO_L= ("Courier New", 10, "bold")
FONT_TITLE = ("Courier New", 11, "bold")
FONT_LABEL = ("Courier New", 8)
FONT_VALUE = ("Courier New", 11, "bold")


# ═══════════════════════════════════════════════════════════════════════════════
class PIDController:
    def __init__(self, kp, ki, kd, limit=None):
        self.kp = kp; self.ki = ki; self.kd = kd; self.limit = limit
        self.integral = 0.0; self.prev_error = 0.0
        self.p_out = 0.0; self.i_out = 0.0; self.d_out = 0.0

    def compute(self, setpoint, current, dt):
        err = setpoint - current
        self.p_out = self.kp * err
        self.integral += err * dt
        if self.limit:
            mi = self.limit / (self.ki if self.ki > 0 else 1)
            self.integral = max(-mi, min(mi, self.integral))
        self.i_out = self.ki * self.integral
        deriv = (err - self.prev_error) / dt
        self.d_out = self.kd * deriv
        self.prev_error = err
        out = self.p_out + self.i_out + self.d_out
        if self.limit:
            out = max(-self.limit, min(self.limit, out))
        return out

    def reset(self):
        self.integral = 0.0; self.prev_error = 0.0
        self.p_out = 0.0; self.i_out = 0.0; self.d_out = 0.0


# ═══════════════════════════════════════════════════════════════════════════════
class PenduloApp:
    def __init__(self, root):
        self.root = root
        self.root.title("PID CASCADE CONTROL  ·  Inverted Pendulum Simulator")
        self.root.configure(bg=C["bg_root"])
        self.root.minsize(1100, 720)

        # — Física —
        self.M = 1.0; self.m = 0.1; self.l = 0.5; self.g = 9.81
        self.x = 0.0; self.x_dot = 0.0
        self.theta = 0.05; self.theta_dot = 0.0
        self.dt = 0.016

        # — Controladores —
        self.pid_ang = PIDController(kp=100.0, ki=0.0, kd=20.0, limit=20.0)
        self.pid_pos = PIDController(kp=0.1,   ki=0.0, kd=0.1,  limit=0.2)
        self.F_out   = 0.0
        self.theta_d = 0.0
        self.perturb = 0.0

        # — Datos —
        N = 600
        self.t = 0.0
        self.t_d    = collections.deque(maxlen=N)
        self.th_d   = collections.deque(maxlen=N)
        self.x_d    = collections.deque(maxlen=N)
        self.u_d    = collections.deque(maxlen=N)
        self.ref_d  = collections.deque(maxlen=N)
        self.thd_d  = collections.deque(maxlen=N)
        self.xd_d   = collections.deque(maxlen=N)
        self.err_d  = collections.deque(maxlen=N)
        self.p_d    = collections.deque(maxlen=N)
        self.i_d    = collections.deque(maxlen=N)
        self.d_d    = collections.deque(maxlen=N)

        # — UI state —
        self.canvas_w = 640; self.canvas_h = 280
        self.modos = ["estado","control","referencia","fase",
                      "esfuerzo_pid","velocidades","error"]
        self.modo_idx = -1
        self.modo = "estado"
        self.frame_n = 0
        self.lock = threading.Lock()
        self.running = True

        self._build_ui()

        self.hilo = threading.Thread(target=self._loop_physics, daemon=True)
        self.hilo.start()

        self.root.protocol("WM_DELETE_WINDOW", self._quit)
        self._loop_gui()

    # ───────────────────────────────────────────────────────────────────────
    def _quit(self):
        self.running = False
        self.root.destroy()

    # ═══════════════════════════════════════════════════════════════════════
    #  BUILD UI
    # ═══════════════════════════════════════════════════════════════════════
    def _build_ui(self):
        # ── título ──────────────────────────────────────────────────────────
        header = tk.Frame(self.root, bg=C["bg_root"], pady=0)
        header.pack(fill=tk.X)

        tk.Canvas(header, height=1, bg=C["border"], highlightthickness=0).pack(fill=tk.X)
        h_inner = tk.Frame(header, bg=C["bg_root"], padx=18, pady=8)
        h_inner.pack(fill=tk.X)

        tk.Label(h_inner,
                 text="▶  PID CASCADE CONTROL SIMULATOR  ·  INVERTED PENDULUM",
                 font=("Courier New", 12, "bold"),
                 bg=C["bg_root"], fg=C["cyan"]).pack(side=tk.LEFT)
        self.lbl_time = tk.Label(h_inner, text="T = 0.000 s",
                                  font=FONT_MONO_B, bg=C["bg_root"], fg=C["txt_muted"])
        self.lbl_time.pack(side=tk.RIGHT)
        tk.Canvas(header, height=1, bg=C["border"], highlightthickness=0).pack(fill=tk.X)

        # ── cuerpo principal ────────────────────────────────────────────────
        body = tk.Frame(self.root, bg=C["bg_root"])
        body.pack(fill=tk.BOTH, expand=True, padx=10, pady=(6,10))

        left  = tk.Frame(body, bg=C["bg_root"])
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0,8))

        right = tk.Frame(body, width=270, bg=C["bg_root"])
        right.pack(side=tk.RIGHT, fill=tk.Y)
        right.pack_propagate(False)

        # ── Viewport 3D (matplotlib Axes3D) ────────────────────────────────
        anim_wrap = tk.Frame(left, bg=C["border"], bd=0)
        anim_wrap.pack(fill=tk.BOTH, expand=True)

        anim_inner = tk.Frame(anim_wrap, bg=C["bg_card"], bd=0)
        anim_inner.pack(fill=tk.BOTH, expand=True, padx=1, pady=1)

        anim_header = tk.Frame(anim_inner, bg=C["bg_card"], padx=10, pady=5)
        anim_header.pack(fill=tk.X)
        tk.Label(anim_header, text="3D SIMULATION VIEWPORT",
                 font=FONT_LABEL, bg=C["bg_card"], fg=C["txt_muted"]).pack(side=tk.LEFT)
        self.lbl_status = tk.Label(anim_header, text="● RUNNING",
                                    font=FONT_LABEL, bg=C["bg_card"], fg=C["green"])
        self.lbl_status.pack(side=tk.RIGHT)

        # figura 3D
        self.fig3d = Figure(figsize=(6, 2.8), dpi=96)
        self.fig3d.patch.set_facecolor(C["mpl_bg"])
        self.fig3d.subplots_adjust(left=0, right=1, top=1, bottom=0)
        self.ax3d = self.fig3d.add_subplot(111, projection='3d')
        self._init_3d_scene()

        self.canvas3d = FigureCanvasTkAgg(self.fig3d, master=anim_inner)
        self.canvas3d.get_tk_widget().configure(bg=C["mpl_bg"], highlightthickness=0)
        self.canvas3d.get_tk_widget().pack(fill=tk.BOTH, expand=True, padx=4, pady=(0,4))

        # ── Slider perturbación ─────────────────────────────────────────────
        perturb_wrap = tk.Frame(left, bg=C["border"], bd=0)
        perturb_wrap.pack(fill=tk.X, pady=(6,0))
        perturb_inner = tk.Frame(perturb_wrap, bg=C["bg_card"], padx=12, pady=8)
        perturb_inner.pack(fill=tk.X, padx=1, pady=1)

        tk.Label(perturb_inner, text="EXTERNAL DISTURBANCE FORCE",
                 font=FONT_LABEL, bg=C["bg_card"], fg=C["txt_muted"]).pack(anchor=tk.W)

        row_p = tk.Frame(perturb_inner, bg=C["bg_card"])
        row_p.pack(fill=tk.X, pady=(4,0))

        tk.Label(row_p, text="-15 N", font=FONT_LABEL,
                 bg=C["bg_card"], fg=C["txt_muted"]).pack(side=tk.LEFT)

        self.var_perturb = tk.DoubleVar(value=0.0)
        self.sl_perturb = tk.Scale(
            row_p, variable=self.var_perturb,
            from_=-15.0, to=15.0, resolution=0.1, orient=tk.HORIZONTAL,
            bg=C["bg_card"], fg=C["orange"], troughcolor=C["bg_sep"],
            highlightthickness=0, bd=0, activebackground=C["orange"],
            showvalue=False,
            command=self._on_perturb
        )
        self.sl_perturb.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=6)
        tk.Label(row_p, text="+15 N", font=FONT_LABEL,
                 bg=C["bg_card"], fg=C["txt_muted"]).pack(side=tk.LEFT)

        self.lbl_perturb = tk.Label(row_p, text="  0.0 N",
                                     font=FONT_VALUE, bg=C["bg_card"], fg=C["orange"],
                                     width=8)
        self.lbl_perturb.pack(side=tk.RIGHT)

        # ── Gráfica matplotlib ──────────────────────────────────────────────
        graph_wrap = tk.Frame(left, bg=C["border"], bd=0)
        graph_wrap.pack(fill=tk.BOTH, expand=True, pady=(6,0))
        graph_inner = tk.Frame(graph_wrap, bg=C["bg_card"])
        graph_inner.pack(fill=tk.BOTH, expand=True, padx=1, pady=1)

        graph_header = tk.Frame(graph_inner, bg=C["bg_card"], padx=10, pady=5)
        graph_header.pack(fill=tk.X)
        tk.Label(graph_header, text="SIGNAL MONITOR",
                 font=FONT_LABEL, bg=C["bg_card"], fg=C["txt_muted"]).pack(side=tk.LEFT)

        self.btn_graph = tk.Button(graph_header, text="NEXT VIEW  ▸",
                                    font=FONT_LABEL,
                                    bg=C["bg_sep"], fg=C["cyan"],
                                    activebackground=C["border_hi"],
                                    activeforeground=C["bg_root"],
                                    relief=tk.FLAT, bd=0, padx=10, pady=2,
                                    cursor="hand2",
                                    command=self._next_view)
        self.btn_graph.pack(side=tk.RIGHT)

        self.fig = Figure(figsize=(6, 3.2), dpi=100)
        self.fig.patch.set_facecolor(C["mpl_bg"])
        self.fig.subplots_adjust(left=0.08, right=0.96, top=0.88, bottom=0.14)

        self.ax = self.fig.add_subplot(111)
        self._style_axes(self.ax)

        self.ax2 = self.ax.twinx()
        self._style_axes(self.ax2)
        self.ax2.set_ylabel('r (rad)', color=C["violet"], fontsize=7,
                             fontfamily="Courier New")
        self.ax2.tick_params(axis='y', colors=C["violet"], labelsize=7)
        self.ax2.get_yaxis().set_visible(False)

        ls = {"linewidth": 1.4, "antialiased": True,
              "solid_joinstyle": "round", "solid_capstyle": "round"}

        self.ln_theta,   = self.ax.plot([], [], color=C["amber"],  label='θ real (rad)',      **ls)
        self.ln_x,       = self.ax.plot([], [], color=C["cyan"],   label='x (m)',             **ls)
        self.ln_u,       = self.ax.plot([], [], color=C["green"],  label='F (N)',             **ls)
        self.ln_ref,     = self.ax.plot([], [], color=C["violet"], linestyle='--', label='θ* (rad)', **ls)
        self.ln_thd,     = self.ax.plot([], [], color=C["orange"], label='dθ/dt (rad/s)',     **ls)
        self.ln_xd,      = self.ax.plot([], [], color=C["teal"],   label='dx/dt (m/s)',       **ls)
        self.ln_p,       = self.ax.plot([], [], color=C["cyan"],   label='P',                 **ls)
        self.ln_i,       = self.ax.plot([], [], color=C["green"],  label='I',                 **ls)
        self.ln_d,       = self.ax.plot([], [], color=C["red"],    label='D',                 **ls)
        self.ln_err,     = self.ax.plot([], [], color=C["amber"],  label='e(t)',              **ls)
        self.ln_fase,    = self.ax.plot([], [], color=C["violet"], label='phase traj.',       **ls)
        self.ln_r_ax2,   = self.ax2.plot([], [], color=C["violet"], linestyle=':', label='r', **ls)

        self._hide_lines()

        self.mpl_canvas = FigureCanvasTkAgg(self.fig, master=graph_inner)
        self.mpl_canvas.get_tk_widget().configure(bg=C["mpl_bg"],
                                                   highlightthickness=0)
        self.mpl_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True,
                                              padx=4, pady=(0,4))

        # ── Panel derecho ────────────────────────────────────────────────────
        self._build_right_panel(right)

        # Primer modo
        self._next_view()

    # ───────────────────────────────────────────────────────────────────────
    def _style_axes(self, ax):
        ax.set_facecolor(C["mpl_axes"])
        ax.tick_params(colors=C["txt_muted"], labelsize=7)
        ax.xaxis.label.set_color(C["txt_muted"])
        ax.yaxis.label.set_color(C["txt_muted"])
        ax.title.set_color(C["txt_primary"])
        ax.title.set_fontsize(9)
        ax.title.set_fontfamily("Courier New")
        for sp in ax.spines.values():
            sp.set_color(C["border"])
        ax.grid(True, color=C["mpl_grid"], linestyle='--', linewidth=0.5)

    # ───────────────────────────────────────────────────────────────────────
    def _build_right_panel(self, parent):
        # ─ helper para sección ─────────────────────────────────────────────
        def section(title, color):
            wrap = tk.Frame(parent, bg=C["border"], bd=0)
            wrap.pack(fill=tk.X, pady=(0, 6))
            inner = tk.Frame(wrap, bg=C["bg_card"], padx=12, pady=10)
            inner.pack(fill=tk.X, padx=1, pady=1)
            hdr = tk.Frame(inner, bg=C["bg_card"])
            hdr.pack(fill=tk.X, pady=(0, 8))
            tk.Canvas(hdr, width=3, height=14, bg=color,
                      highlightthickness=0).pack(side=tk.LEFT, padx=(0,8))
            tk.Label(hdr, text=title, font=FONT_TITLE,
                     bg=C["bg_card"], fg=color).pack(side=tk.LEFT)
            return inner

        # — Lazo interno —
        sec_ang = section("INNER LOOP — ANGLE", C["amber"])
        self.e_kp_a = self._entry_row(sec_ang, "Kp", self.pid_ang.kp, C["amber"])
        self.e_ki_a = self._entry_row(sec_ang, "Ki", self.pid_ang.ki, C["amber"])
        self.e_kd_a = self._entry_row(sec_ang, "Kd", self.pid_ang.kd, C["amber"])

        # — Lazo externo —
        sec_pos = section("OUTER LOOP — POSITION", C["cyan"])
        self.e_kp_x = self._entry_row(sec_pos, "Kp", self.pid_pos.kp, C["cyan"])
        self.e_ki_x = self._entry_row(sec_pos, "Ki", self.pid_pos.ki, C["cyan"])
        self.e_kd_x = self._entry_row(sec_pos, "Kd", self.pid_pos.kd, C["cyan"])

        # — Botón aplicar —
        btn_wrap = tk.Frame(parent, bg=C["border"], bd=0)
        btn_wrap.pack(fill=tk.X, pady=(0,6))
        btn_inner = tk.Frame(btn_wrap, bg=C["bg_card"])
        btn_inner.pack(fill=tk.X, padx=1, pady=1)

        tk.Button(btn_inner, text="▶  APPLY GAINS",
                  font=FONT_MONO_L,
                  bg=C["cyan"], fg=C["bg_root"],
                  activebackground=C["border_hi"], activeforeground=C["bg_root"],
                  relief=tk.FLAT, bd=0, pady=8, cursor="hand2",
                  command=self._apply_gains).pack(fill=tk.X, padx=10, pady=8)

        # — Botón reiniciar —
        tk.Button(btn_inner, text="↺  RESET SIMULATION",
                  font=FONT_MONO_B,
                  bg=C["bg_sep"], fg=C["txt_primary"],
                  activebackground=C["border"], activeforeground=C["txt_primary"],
                  relief=tk.FLAT, bd=0, pady=6, cursor="hand2",
                  command=self._reset).pack(fill=tk.X, padx=10, pady=(0,8))

        # — Telemetría —
        tele_wrap = tk.Frame(parent, bg=C["border"], bd=0)
        tele_wrap.pack(fill=tk.X)
        tele_inner = tk.Frame(tele_wrap, bg=C["bg_card"], padx=12, pady=10)
        tele_inner.pack(fill=tk.X, padx=1, pady=1)

        tk.Label(tele_inner, text="TELEMETRY", font=FONT_LABEL,
                 bg=C["bg_card"], fg=C["txt_muted"]).pack(anchor=tk.W, pady=(0,6))

        self.tele = {}
        tele_items = [
            ("x_pos",    "X POSITION",   "0.000 m",  C["cyan"]),
            ("theta",    "ANGLE θ",       "0.000 rad",C["amber"]),
            ("theta_d",  "SETPOINT θ*",  "0.000 rad",C["violet"]),
            ("force",    "FORCE OUT",    "0.000 N",  C["green"]),
            ("perturb",  "DISTURBANCE",  "0.000 N",  C["orange"]),
        ]
        for key, label, init, color in tele_items:
            row = tk.Frame(tele_inner, bg=C["bg_card"])
            row.pack(fill=tk.X, pady=2)
            tk.Label(row, text=label, font=FONT_LABEL,
                     bg=C["bg_card"], fg=C["txt_muted"],
                     width=12, anchor=tk.W).pack(side=tk.LEFT)
            lbl = tk.Label(row, text=init, font=FONT_MONO_B,
                           bg=C["bg_card"], fg=color, anchor=tk.E)
            lbl.pack(side=tk.RIGHT)
            self.tele[key] = lbl

    # ───────────────────────────────────────────────────────────────────────
    def _entry_row(self, parent, label, default, accent):
        row = tk.Frame(parent, bg=C["bg_card"])
        row.pack(fill=tk.X, pady=3)

        tk.Label(row, text=label, font=FONT_MONO_B,
                 bg=C["bg_card"], fg=accent,
                 width=3, anchor=tk.W).pack(side=tk.LEFT)

        var = tk.StringVar(value=f"{default}")
        e = tk.Entry(row, textvariable=var,
                     bg=C["bg_input"], fg=accent,
                     insertbackground=accent,
                     relief=tk.FLAT, font=("Courier New", 10),
                     highlightthickness=1,
                     highlightcolor=accent,
                     highlightbackground=C["border"],
                     justify=tk.RIGHT)
        e.pack(side=tk.RIGHT, fill=tk.X, expand=True, ipady=5, padx=(6,0))
        return var

    # ═══════════════════════════════════════════════════════════════════════
    #  ESCENA 3D
    # ═══════════════════════════════════════════════════════════════════════
    def _init_3d_scene(self):
        ax = self.ax3d
        ax.set_facecolor(C["mpl_axes"])

        ax.set_xlim(-2.2, 2.2)
        ax.set_ylim(-1.0, 1.0)
        ax.set_zlim(-0.15, 1.35)
        ax.set_xlabel("X (m)", color=C["txt_muted"], fontsize=7)
        ax.set_ylabel("", color=C["txt_muted"], fontsize=7)
        ax.set_zlabel("Z (m)", color=C["txt_muted"], fontsize=7)
        ax.tick_params(colors=C["txt_muted"], labelsize=6)
        ax.view_init(elev=22, azim=-55)

        for pane in (ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane):
            pane.fill = True
            pane.set_facecolor(C["bg_card"])
            pane.set_edgecolor(C["border"])

        ax.grid(True, color=C["mpl_grid"], linewidth=0.4)

        # rail
        rail = self._box_verts(0, 0, -0.08, 4.3, 0.22, 0.06)
        self._rail_col = Poly3DCollection(
            rail, facecolor=C["bg_sep"], edgecolor=C["border"], alpha=0.85, linewidth=0.5)
        ax.add_collection3d(self._rail_col)

        # límites laterales
        for lx in (-2.0, 2.0):
            ax.plot([lx, lx], [-0.12, 0.12], [-0.05, 0.9],
                    color=C["red"], linewidth=1, linestyle='--', alpha=0.6)

        # carro
        cart_verts = self._box_verts(0, 0, 0, 0.38, 0.28, 0.17)
        self._cart_col = Poly3DCollection(
            cart_verts,
            facecolor=C["bg_sep"], edgecolor=C["cyan"], linewidth=1.5, alpha=0.95)
        ax.add_collection3d(self._cart_col)

        # ruedas
        self._wheel_lines = []
        for (wx_off, wy) in ((-0.13, -0.14), (0.13, -0.14),
                              (-0.13,  0.14), (0.13,  0.14)):
            phi = np.linspace(0, 2*np.pi, 30)
            r = 0.055
            ln, = ax.plot(
                wx_off + r*np.cos(phi),
                np.full(30, wy),
                r*np.sin(phi) - 0.085,
                color=C["txt_muted"], linewidth=1.2)
            self._wheel_lines.append((ln, wx_off, wy))

        # varilla
        self._rod_line, = ax.plot([0, 0], [0, 0], [0.085, 1.085],
                                   color=C["amber"], linewidth=3,
                                   solid_capstyle='round')

        # masa (bob)
        self._bob_pt = ax.scatter([0], [0], [1.085],
                                   s=220, c=C["amber"], depthshade=True, zorder=5)

        # pivote
        self._pivot_pt = ax.scatter([0], [0], [0.085],
                                     s=60, c=C["cyan"], depthshade=False, zorder=6)

        # flecha de fuerza
        self._force_quiver = ax.quiver(
            0, 0, 0.085, 0.3, 0, 0,
            color=C["green"], linewidth=2, arrow_length_ratio=0.35)

        # HUD
        self._hud_x  = ax.text2D(0.02, 0.95, "", transform=ax.transAxes,
                                  color=C["cyan"],  fontsize=7, fontfamily="Courier New")
        self._hud_th = ax.text2D(0.02, 0.88, "", transform=ax.transAxes,
                                  color=C["amber"], fontsize=7, fontfamily="Courier New")
        self._hud_f  = ax.text2D(0.02, 0.81, "", transform=ax.transAxes,
                                  color=C["green"], fontsize=7, fontfamily="Courier New")

    @staticmethod
    def _box_verts(cx, cy, cz, W, D, H):
        """6 caras de una caja centrada en (cx,cy,cz) con dimensiones W×D×H."""
        dx, dy, dz = W/2, D/2, H/2
        x0, x1 = cx-dx, cx+dx
        y0, y1 = cy-dy, cy+dy
        z0, z1 = cz-dz, cz+dz
        return [
            [[x0,y0,z0],[x1,y0,z0],[x1,y1,z0],[x0,y1,z0]],  # bottom
            [[x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1]],  # top
            [[x0,y0,z0],[x1,y0,z0],[x1,y0,z1],[x0,y0,z1]],  # front
            [[x0,y1,z0],[x1,y1,z0],[x1,y1,z1],[x0,y1,z1]],  # back
            [[x0,y0,z0],[x0,y1,z0],[x0,y1,z1],[x0,y0,z1]],  # left
            [[x1,y0,z0],[x1,y1,z0],[x1,y1,z1],[x1,y0,z1]],  # right
        ]

    def _draw_3d(self):
        x     = self.x
        theta = self.theta
        F     = self.F_out
        L     = self.l * 2          # longitud visual

        bx =  x + L * math.sin(theta)
        bz = 0.085 + L * math.cos(theta)

        # carro
        self._cart_col.set_verts(self._box_verts(x, 0, 0, 0.38, 0.28, 0.17))

        # ruedas
        phi = np.linspace(0, 2*np.pi, 30)
        r = 0.055
        for (ln, wx_off, wy) in self._wheel_lines:
            ln.set_data_3d(
                x + wx_off + r*np.cos(phi),
                np.full(30, wy),
                r*np.sin(phi) - 0.085)

        # varilla
        self._rod_line.set_data_3d([x, bx], [0, 0], [0.085, bz])

        # bob
        self._bob_pt._offsets3d = ([bx], [0.0], [bz])

        # pivote
        self._pivot_pt._offsets3d = ([x], [0.0], [0.085])

        # flecha de fuerza
        self._force_quiver.remove()
        fmag = max(0.05, abs(F) / 25.0) * 0.55
        fdir = 1.0 if F >= 0 else -1.0
        self._force_quiver = self.ax3d.quiver(
            x, 0, 0.085, fdir*fmag, 0, 0,
            color=C["green"] if F >= 0 else C["red"],
            linewidth=2.5, arrow_length_ratio=0.4)

        # HUD
        self._hud_x.set_text(f"X  = {x:+.3f} m")
        self._hud_th.set_text(f"θ  = {math.degrees(theta):+.2f}°")
        self._hud_f.set_text( f"F  = {F:+.2f} N")

        self.canvas3d.draw_idle()

    # ═══════════════════════════════════════════════════════════════════════
    #  CALLBACKS
    # ═══════════════════════════════════════════════════════════════════════

    def _on_perturb(self, val):
        v = float(val)
        with self.lock:
            self.perturb = v
        self.lbl_perturb.config(text=f"{v:+.1f} N")

    def _apply_gains(self):
        def p(v, fb):
            try: return float(v.get())
            except: return fb
        with self.lock:
            self.pid_ang.kp = p(self.e_kp_a, self.pid_ang.kp)
            self.pid_ang.ki = p(self.e_ki_a, self.pid_ang.ki)
            self.pid_ang.kd = p(self.e_kd_a, self.pid_ang.kd)
            self.pid_pos.kp = p(self.e_kp_x, self.pid_pos.kp)
            self.pid_pos.ki = p(self.e_ki_x, self.pid_pos.ki)
            self.pid_pos.kd = p(self.e_kd_x, self.pid_pos.kd)

    def _reset(self):
        with self.lock:
            self.x = 0.0; self.x_dot = 0.0
            self.theta = 0.05; self.theta_dot = 0.0
            self.pid_ang.reset(); self.pid_pos.reset()
            self.t = 0.0
            for d in [self.t_d, self.th_d, self.x_d, self.u_d, self.ref_d,
                      self.thd_d, self.xd_d, self.err_d,
                      self.p_d, self.i_d, self.d_d]:
                d.clear()

    # ═══════════════════════════════════════════════════════════════════════
    #  GRÁFICA
    # ═══════════════════════════════════════════════════════════════════════
    def _hide_lines(self):
        for ln in [self.ln_theta, self.ln_x, self.ln_u, self.ln_ref,
                   self.ln_thd, self.ln_xd, self.ln_p, self.ln_i,
                   self.ln_d, self.ln_err, self.ln_fase, self.ln_r_ax2]:
            ln.set_visible(False)
        self.ax2.get_yaxis().set_visible(False)

    def _next_view(self):
        self.modo_idx = (self.modo_idx + 1) % len(self.modos)
        self.modo     = self.modos[self.modo_idx]
        _next = self.modos[(self.modo_idx + 1) % len(self.modos)]
        self.btn_graph.config(text=f"NEXT: {_next.upper()}  ▸")

        self._hide_lines()
        self.ax.set_xlabel("time (s)", fontsize=7, fontfamily="Courier New",
                           color=C["txt_muted"])

        VIEW_TITLES = {
            "estado"      : "STATES  ·  position & angle",
            "control"     : "CONTROL OUTPUT  ·  force F(t)",
            "referencia"  : "OUTER LOOP  ·  θ* vs θ real",
            "fase"        : "PHASE PLANE  ·  θ vs dθ/dt",
            "esfuerzo_pid": "PID EFFORT  ·  P / I / D  +  reference r",
            "velocidades" : "VELOCITIES  ·  dθ/dt  &  dx/dt",
            "error"       : "TRACKING ERROR  ·  e(t) = θ* − θ",
        }
        self.ax.set_title(VIEW_TITLES[self.modo], pad=6,
                          fontsize=8, fontfamily="Courier New",
                          color=C["txt_primary"])

        if self.modo == "estado":
            self.ln_theta.set_visible(True); self.ln_x.set_visible(True)
        elif self.modo == "control":
            self.ln_u.set_visible(True)
        elif self.modo == "referencia":
            self.ln_theta.set_visible(True); self.ln_ref.set_visible(True)
        elif self.modo == "fase":
            self.ax.set_xlabel("θ (rad)", fontsize=7, fontfamily="Courier New",
                               color=C["txt_muted"])
            self.ln_fase.set_visible(True)
        elif self.modo == "esfuerzo_pid":
            self.ln_p.set_visible(True); self.ln_i.set_visible(True)
            self.ln_d.set_visible(True)
            self.ax2.get_yaxis().set_visible(True)
            self.ln_r_ax2.set_visible(True)
        elif self.modo == "velocidades":
            self.ln_thd.set_visible(True); self.ln_xd.set_visible(True)
        elif self.modo == "error":
            self.ln_err.set_visible(True)
            self.ax.axhline(0, color=C["txt_dim"], linestyle='--', linewidth=0.8)

        # leyenda
        leg_kw = dict(facecolor=C["bg_card"], edgecolor=C["border"],
                      labelcolor=C["txt_primary"],
                      fontsize=7, prop={"family": "Courier New", "size": 7})
        if self.modo == "esfuerzo_pid":
            lns = [self.ln_p, self.ln_i, self.ln_d, self.ln_r_ax2]
            self.ax.legend(lns, [l.get_label() for l in lns],
                           loc='upper right', **leg_kw)
        else:
            self.ax.legend(loc='upper right', **leg_kw)

    # ═══════════════════════════════════════════════════════════════════════
    #  FÍSICA (hilo separado)
    # ═══════════════════════════════════════════════════════════════════════
    def _derivs(self, x, xd, th, thd, F):
        s = math.sin(th); c = math.cos(th)
        den = self.l * (4/3 - self.m*c*c/(self.M+self.m))
        nt  = (F + self.m*self.l*thd*thd*s) / (self.M+self.m)
        th_a = (self.g*s - c*nt) / den
        x_a  = nt - self.m*self.l*th_a*c/(self.M+self.m)
        return xd, x_a, thd, th_a

    def _step(self):
        self.theta_d = self.pid_pos.compute(0.0, self.x, self.dt)
        u = self.pid_ang.compute(self.theta_d, self.theta, self.dt)
        F = -u + self.perturb
        self.F_out = F

        x0,v0,th0,om0 = self.x, self.x_dot, self.theta, self.theta_dot
        k1 = self._derivs(x0,v0,th0,om0,F)
        k2 = self._derivs(x0+.5*self.dt*k1[0], v0+.5*self.dt*k1[1],
                          th0+.5*self.dt*k1[2], om0+.5*self.dt*k1[3],F)
        k3 = self._derivs(x0+.5*self.dt*k2[0], v0+.5*self.dt*k2[1],
                          th0+.5*self.dt*k2[2], om0+.5*self.dt*k2[3],F)
        k4 = self._derivs(x0+self.dt*k3[0], v0+self.dt*k3[1],
                          th0+self.dt*k3[2], om0+self.dt*k3[3],F)

        h = self.dt/6.0
        nx     = self.x     + h*(k1[0]+2*k2[0]+2*k3[0]+k4[0])
        nx_dot = self.x_dot + h*(k1[1]+2*k2[1]+2*k3[1]+k4[1])

        # límite dinámico
        escala = 100.0; cw = 44
        lim = (self.canvas_w/2.0 - cw - 5) / escala
        if   nx >  lim: nx =  lim; nx_dot = 0.0
        elif nx < -lim: nx = -lim; nx_dot = 0.0

        self.x        = nx
        self.x_dot    = nx_dot
        self.theta     += h*(k1[2]+2*k2[2]+2*k3[2]+k4[2])
        self.theta_dot += h*(k1[3]+2*k2[3]+2*k3[3]+k4[3])

    def _loop_physics(self):
        while self.running:
            t0 = time.time()
            with self.lock:
                for _ in range(5):
                    self.dt = 0.016/5.0
                    self._step()
                    self.t += self.dt
                self.t_d.append(self.t); self.th_d.append(self.theta)
                self.x_d.append(self.x);  self.u_d.append(self.F_out)
                self.ref_d.append(self.theta_d)
                self.thd_d.append(self.theta_dot); self.xd_d.append(self.x_dot)
                self.err_d.append(self.theta_d - self.theta)
                self.p_d.append(self.pid_ang.p_out)
                self.i_d.append(self.pid_ang.i_out)
                self.d_d.append(self.pid_ang.d_out)
            wait = 0.016-(time.time()-t0)
            if wait > 0: time.sleep(wait)

    # ═══════════════════════════════════════════════════════════════════════
    #  DIBUJO ANIMACIÓN
    # ═══════════════════════════════════════════════════════════════════════
    def _draw(self):
        cv = self.canvas
        cv.delete("all")
        W, H = self.canvas_w, self.canvas_h
        cx, cy = W/2.0, H*0.52
        escala = 100.0

        # — fondo con grilla sutil —
        step = 30
        for gx in range(0, int(W)+step, step):
            cv.create_line(gx, 0, gx, H, fill=C["bg_sep"], width=1)
        for gy in range(0, int(H)+step, step):
            cv.create_line(0, gy, W, gy, fill=C["bg_sep"], width=1)

        # — línea central de referencia —
        cv.create_line(0, cy+16, W, cy+16, fill=C["border"], width=2, dash=(6,4))

        # — marcadores de límite —
        escala2 = 100.0; cw = 44
        lim_px = (W/2.0 - cw - 5)
        for sign in (-1, 1):
            lx = cx + sign*lim_px
            cv.create_line(lx, 0, lx, H, fill=C["red"], width=1,
                           dash=(3,6), stipple="gray50")
            cv.create_text(lx, H-12, text="LIMIT",
                           fill=C["red"], font=FONT_LABEL, anchor=tk.CENTER)

        car_x = cx + self.x * escala
        cw2, ch2 = 44, 18

        # sombra del carro
        cv.create_rectangle(car_x-cw2+3, cy-ch2+3, car_x+cw2+3, cy+ch2+3,
                             fill="#000000", outline="", stipple="gray50")

        # carro — cuerpo con borde brillante
        cv.create_rectangle(car_x-cw2, cy-ch2, car_x+cw2, cy+ch2,
                             fill=C["bg_sep"], outline=C["cyan"], width=2)
        # detalle interior
        cv.create_rectangle(car_x-cw2+4, cy-ch2+4, car_x+cw2-4, cy+ch2-4,
                             fill=C["bg_card"], outline=C["border"], width=1)
        # etiqueta del carro
        cv.create_text(car_x, cy, text="CART", fill=C["cyan"],
                       font=FONT_LABEL, anchor=tk.CENTER)

        # ruedas
        for wx in (car_x-cw2+10, car_x+cw2-10):
            cv.create_oval(wx-6, cy+ch2-4, wx+6, cy+ch2+8,
                           fill=C["bg_root"], outline=C["txt_muted"], width=1)
            cv.create_oval(wx-2, cy+ch2, wx+2, cy+ch2+4,
                           fill=C["txt_muted"], outline="")

        # péndulo
        plen = self.l * 2 * escala
        px = car_x + math.sin(self.theta) * plen
        py = cy    - math.cos(self.theta) * plen

        # sombra péndulo
        cv.create_line(car_x+2, cy+2, px+2, py+2, width=4,
                       fill="#000000", capstyle=tk.ROUND, stipple="gray50")
        # barra
        cv.create_line(car_x, cy, px, py, width=3,
                       fill=C["amber"], capstyle=tk.ROUND)
        # nodo superior — glow
        cv.create_oval(px-14, py-14, px+14, py+14,
                       fill=C["bg_root"], outline=C["amber"], width=2)
        cv.create_oval(px-8, py-8, px+8, py+8,
                       fill=C["amber"], outline="")
        # pivote carro
        cv.create_oval(car_x-5, cy-5, car_x+5, cy+5,
                       fill=C["bg_card"], outline=C["cyan"], width=2)

        # — HUD: telemetría directa en canvas —
        hud_x = 12
        def hud(y, label, val, color):
            cv.create_text(hud_x, y, anchor=tk.NW, text=label,
                           fill=C["txt_muted"], font=FONT_LABEL)
            cv.create_text(hud_x+86, y, anchor=tk.NW, text=val,
                           fill=color, font=FONT_MONO_B)

        hud(10,  "X POS :", f"{self.x:+.3f} m",       C["cyan"])
        hud(26,  "THETA :", f"{math.degrees(self.theta):+.2f}°",C["amber"])
        hud(42,  "THETA*:", f"{math.degrees(self.theta_d):+.2f}°",C["violet"])
        hud(58,  "FORCE :", f"{self.F_out:+.2f} N",   C["green"])
        hud(74,  "DIST  :", f"{self.perturb:+.2f} N", C["orange"])

    # ═══════════════════════════════════════════════════════════════════════
    #  ACTUALIZAR GRÁFICA
    # ═══════════════════════════════════════════════════════════════════════
    def _update_graph(self):
        self.frame_n += 1
        if self.frame_n % 2 or len(self.t_d) < 2:
            return

        if self.modo == "fase":
            mn = min(self.th_d); mx = max(self.th_d)
            mg = max(0.05, abs(mx-mn)*0.1)
            self.ax.set_xlim(mn-mg, mx+mg)
        else:
            tc = self.t_d[-1]
            self.ax.set_xlim(max(0, tc-4.0), tc+0.1)

        def ylim(ax, data_list, margin_min=0.1):
            mn = min(min(d) for d in data_list)
            mx = max(max(d) for d in data_list)
            mg = max(margin_min, abs(mx-mn)*0.12)
            ax.set_ylim(mn-mg, mx+mg)

        if self.modo == "estado":
            self.ln_theta.set_data(self.t_d, self.th_d)
            self.ln_x.set_data(self.t_d, self.x_d)
            ylim(self.ax, [self.th_d, self.x_d], 0.2)
        elif self.modo == "control":
            self.ln_u.set_data(self.t_d, self.u_d)
            ylim(self.ax, [self.u_d], 5.0)
        elif self.modo == "referencia":
            self.ln_theta.set_data(self.t_d, self.th_d)
            self.ln_ref.set_data(self.t_d, self.ref_d)
            ylim(self.ax, [self.th_d, self.ref_d], 0.2)
        elif self.modo == "fase":
            self.ln_fase.set_data(self.th_d, self.thd_d)
            ylim(self.ax, [self.thd_d], 0.5)
        elif self.modo == "esfuerzo_pid":
            self.ln_p.set_data(self.t_d, self.p_d)
            self.ln_i.set_data(self.t_d, self.i_d)
            self.ln_d.set_data(self.t_d, self.d_d)
            self.ln_r_ax2.set_data(self.t_d, self.ref_d)
            ylim(self.ax, [self.p_d, self.i_d, self.d_d], 1.0)
            mn = min(self.ref_d); mx = max(self.ref_d)
            mg = max(0.01, abs(mx-mn)*0.2)
            self.ax2.set_ylim(mn-mg, mx+mg)
        elif self.modo == "velocidades":
            self.ln_thd.set_data(self.t_d, self.thd_d)
            self.ln_xd.set_data(self.t_d, self.xd_d)
            ylim(self.ax, [self.thd_d, self.xd_d], 0.5)
        elif self.modo == "error":
            self.ln_err.set_data(self.t_d, self.err_d)
            ylim(self.ax, [self.err_d], 0.1)

        self.mpl_canvas.draw_idle()

    # ═══════════════════════════════════════════════════════════════════════
    #  LOOP GUI
    # ═══════════════════════════════════════════════════════════════════════
    def _loop_gui(self):
        with self.lock:
            self._draw_3d()
            self._update_graph()
            # telemetría lateral
            self.tele["x_pos"].config( text=f"{self.x:+.3f} m")
            self.tele["theta"].config( text=f"{math.degrees(self.theta):+.2f}°")
            self.tele["theta_d"].config(text=f"{math.degrees(self.theta_d):+.2f}°")
            self.tele["force"].config(  text=f"{self.F_out:+.2f} N")
            self.tele["perturb"].config(text=f"{self.perturb:+.2f} N")
            self.lbl_time.config(text=f"T = {self.t:7.3f} s")
        self.root.after(16, self._loop_gui)


# ═══════════════════════════════════════════════════════════════════════════════
if __name__ == "__main__":
    root = tk.Tk()
    app  = PenduloApp(root)
    root.mainloop()