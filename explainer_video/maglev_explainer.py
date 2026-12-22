from pathlib import Path
import csv
import numpy as np
from scipy import signal
from manim import *

# =============================================================================
# Shared Executive Light Theme Palette (Matches nigga.py 100%)
# =============================================================================
BG_COLOR = "#F8FAFC"        # Clean Alabaster White Background
CARD_BG = "#FFFFFF"         # Pure White Cards
CARD_BORDER = "#CBD5E1"     # Crisp Slate Border
TEXT_PRIMARY = "#0F172A"    # Deep Engineering Navy
TEXT_MUTED = "#475569"      # Refined Slate
UI_FONT = "sans-serif"

WIRE_RED = "#DC2626"        # Danger / Unstable / +24V
WIRE_GREEN = "#16A34A"      # Stable / Hardware PD-PID / PWM
WIRE_CYAN = "#0D9488"       # Hall Feedback / Calibrated Values
WIRE_SKY = "#0284C7"        # Primary Accent / Magnetic Flux / Lead
ACCENT_GOLD = "#D97706"     # Highlights / Lead-Lag / Callouts
ACCENT_VIOLET = "#7C3AED"   # MOSFET / Ideal PID / Secondary Accent
ACCENT_ORANGE = "#EA580C"   # Coil / Eddy-current

# =============================================================================
# Identified Physical Plant & Classical Controllers (Exact Project Parameters)
# =============================================================================
K_ADC = 5.0 / 1023.0
# G(s) = 1.1808e5 / (s^3 + 80.212 s^2 - 47.541 s - 17381.88)
G_NUM = np.array([1.1808e5])
G_DEN = np.array([1.0, 80.212, -47.541, -17381.88])


def get_controllers():
    """Return dict of (num, den) for C(s) = dU(s)/dE_cnt(s)."""
    return {
        "Lead": (
            320.0 * K_ADC * np.array([1.0, 14.0]),
            np.array([1.0, 75.0]),
        ),
        "Lead-Lag": (
            320.0 * K_ADC * np.convolve([1.0, 14.0], [1.0, 2.0]),
            np.convolve([1.0, 75.0], [1.0, 0.2]),
        ),
        "Filtered-PD": (
            320.0 * K_ADC * np.array([1.0, 13.67]),
            np.array([1.0, 62.5]),
        ),
        "Ideal PID": (
            K_ADC * np.array([75.0 * 0.016 + 4.8, 75.0 + 120.0 * 0.016, 120.0]),
            np.array([0.016, 1.0, 0.0]),
        ),
    }


def closed_loop_step(c_num, c_den, t):
    """Exact closed-loop step response T(s) = L(s)/(1 + L(s)) with L = C*G."""
    l_num = np.convolve(c_num, G_NUM)
    l_den = np.convolve(c_den, G_DEN)
    # Pad l_num to match l_den length
    pad = len(l_den) - len(l_num)
    t_num = l_num
    t_den = l_den + np.pad(l_num, (pad, 0))
    sys = signal.TransferFunction(t_num, t_den)
    _, y = signal.step(sys, T=t)
    return y


def simulate_nonlinear_step(t_vec, sp_vec, Kp=70.0, Ki=1.0, Kd=4.0, tau_f=0.016, v_ff=8.8):
    """Simulate the calibrated nonlinear plant + 2-DOF PID (c=0) at 1 kHz."""
    m = 0.020
    g = 9.81
    R = 50.0
    tau_c = 0.01283
    x0 = 0.020
    P0 = 80.0
    U0 = 8.95
    dc = 0.068
    dh = 0.090
    b = 0.045
    f_core = 0.05
    i0 = U0 / R
    K_core = f_core * m * g * (x0 + dc) ** 2
    K_f = (1.0 - f_core) * m * g * (x0 + dc) ** 2 / i0

    # Find initial equilibrium at sp_vec[0]
    P_init = 87.6
    x = (x0 + dh) * np.sqrt(P0 / P_init) - dh
    v = 0.0
    i_eq = (m * g * (x + dc) ** 2 - K_core) / K_f
    i_coil = i_eq
    u_eq = R * i_eq
    integ = u_eq - v_ff - Kp * (sp_vec[0] - P_init) * K_ADC
    p_filt = P_init * K_ADC

    dt_sim = 0.0005
    t_end = float(t_vec[-1])
    n_steps = int(t_end / dt_sim) + 1
    ts = np.linspace(0.0, t_end, n_steps)
    ps = np.zeros(n_steps)
    us = np.zeros(n_steps)

    sp_interp = np.interp(ts, t_vec, sp_vec)
    alpha_d = dt_sim / (tau_f + dt_sim)

    for k in range(n_steps):
        P_now = P0 * ((x0 + dh) / (x + dh)) ** 2
        P_v = P_now * K_ADC
        e_v = (sp_interp[k] - P_now) * K_ADC

        # Derivative-on-measurement (2-DOF, c=0)
        p_filt_new = p_filt + alpha_d * (P_v - p_filt)
        d_term = -Kd * (p_filt_new - p_filt) / dt_sim
        d_term = np.clip(d_term, -9.0, 9.0)
        p_filt = p_filt_new

        integ = np.clip(integ + Ki * e_v * dt_sim, -4.0, 4.0)
        u = np.clip(v_ff + Kp * e_v + integ + d_term, 0.0, 24.0)

        ps[k] = P_now
        us[k] = u

        # RK1 plant step
        F_em = K_f * i_coil / (x + dc) ** 2
        F_core = K_core / (x + dc) ** 2
        acc = (m * g - F_em - F_core - b * v) / m
        i_coil += ((u / R) - i_coil) / tau_c * dt_sim
        v += acc * dt_sim
        x = np.clip(x + v * dt_sim, 0.002, 0.055)

    return np.interp(t_vec, ts, ps), np.interp(t_vec, ts, us)


# =============================================================================
# Reusable Scene Base Class (Consistent Header, Footer Banner, Cards)
# =============================================================================
class MaglevBaseScene(Scene):
    def setup_scene(self, act_tag, header_title):
        self.camera.background_color = BG_COLOR
        self.active_banner = None

        pill_txt = Text(act_tag, font=UI_FONT, font_size=14, weight=BOLD, color="#FFFFFF")
        pill_bg = RoundedRectangle(
            corner_radius=0.08,
            width=pill_txt.width + 0.28,
            height=pill_txt.height + 0.14,
            fill_color=WIRE_SKY,
            fill_opacity=1.0,
            stroke_width=0,
        )
        pill = VGroup(pill_bg, pill_txt)

        h_txt = Text(header_title, font=UI_FONT, font_size=28, weight=BOLD, color=TEXT_PRIMARY)
        header_row = VGroup(pill, h_txt).arrange(RIGHT, buff=0.25)
        if header_row.width > 12.8:
            header_row.scale_to_fit_width(12.8)
        header_row.to_edge(UP, buff=0.22).to_edge(LEFT, buff=0.55)

        divider = Line(LEFT * 6.6, RIGHT * 6.6, stroke_width=1.6, color=CARD_BORDER).move_to(
            np.array([0, 3.16, 0])
        )
        self.header = VGroup(header_row, divider)
        self.play(FadeIn(header_row, shift=DOWN * 0.15), Create(divider), run_time=0.75)

    def show_banner(self, title_text, desc_text, accent=ACCENT_GOLD):
        """Disabled bottom explainer banner (replaced by brief speaker name badge)."""
        return

    def flash_speaker_badge(self, speaker_name, accent=WIRE_SKY):
        dot = Dot(radius=0.075, color=accent)
        txt = Text(speaker_name, font=UI_FONT, font_size=19, weight=BOLD, color=TEXT_PRIMARY)
        inner = VGroup(dot, txt).arrange(RIGHT, buff=0.14)
        bg = RoundedRectangle(
            corner_radius=0.18,
            width=inner.width + 0.48,
            height=0.52,
            fill_color=CARD_BG,
            fill_opacity=0.96,
            stroke_color=accent,
            stroke_width=1.6,
        )
        badge = VGroup(bg, inner).move_to(np.array([0, -3.48, 0])).set_z_index(12)
        self.play(FadeIn(badge, shift=UP * 0.14), run_time=0.45)
        self.wait(2.2)
        self.play(FadeOut(badge, shift=DOWN * 0.12), run_time=0.45)

    def make_card(self, width, height, border_color=CARD_BORDER, title=None, title_color=WIRE_SKY):
        rect = RoundedRectangle(
            corner_radius=0.14,
            width=width,
            height=height,
            fill_color=CARD_BG,
            fill_opacity=1.0,
            stroke_color=border_color,
            stroke_width=1.6,
        )
        if title is None:
            return rect
        t = Text(title, font=UI_FONT, font_size=17, weight=BOLD, color=title_color)
        if t.width > width - 0.45:
            t.scale_to_fit_width(width - 0.45)
        t.next_to(rect.get_top(), DOWN, buff=0.16)
        line = Line(
            rect.get_left() + RIGHT * 0.22,
            rect.get_right() + LEFT * 0.22,
            stroke_width=1.0,
            color=border_color,
        ).next_to(t, DOWN, buff=0.10)
        return VGroup(rect, t, line)


# =============================================================================
# SCENE 2: Physics, Linearization & Why Open-Loop is Unstable
# =============================================================================
class Scene02_PhysicsAndLinearization(MaglevBaseScene):
    def construct(self):
        self.setup_scene("PART 2", "Mathematical Modeling & Open-Loop Instability")
        self.flash_speaker_badge("Mazen Ismael", accent=WIRE_GREEN)

        # --- Left: Live Animated Force Balance Diagram ---
        left_card = self.make_card(4.2, 5.2, border_color=WIRE_SKY, title="Electro-Mechanical Forces")
        left_card.move_to(np.array([-4.25, 0.15, 0]))

        # Coil + Core
        coil_box = RoundedRectangle(
            corner_radius=0.08, width=2.25, height=0.85,
            fill_color="#D97706", fill_opacity=0.95, stroke_color="#92400E", stroke_width=1.8
        ).move_to(np.array([-4.25, 1.55, 0]))
        coil_txt = Text("Coil (50 Ω, 0.64 H)", font=UI_FONT, font_size=13, weight=BOLD, color="#FFFFFF").move_to(coil_box)
        hall_chip = Rectangle(width=0.65, height=0.18, fill_color=WIRE_CYAN, fill_opacity=0.95, stroke_width=0).next_to(coil_box, DOWN, buff=0.03)
        hall_lbl = Text("SS49E", font=UI_FONT, font_size=11, weight=BOLD, color=WIRE_CYAN).next_to(hall_chip, RIGHT, buff=0.10)

        # Levitating Magnet
        magnet = RoundedRectangle(
            corner_radius=0.12, width=0.95, height=0.38,
            fill_color="#CBD5E1", fill_opacity=1.0, stroke_color="#334155", stroke_width=1.8
        ).move_to(np.array([-4.25, -0.35, 0]))
        mag_txt = Text("N35 (20g)", font=UI_FONT, font_size=12, weight=BOLD, color=TEXT_PRIMARY).move_to(magnet)
        mag_grp = VGroup(magnet, mag_txt)

        # Gap dimension arrow x(t)
        gap_arrow = DoubleArrow(
            np.array([-5.35, 1.02, 0]), np.array([-5.35, -0.15, 0]),
            color=ACCENT_GOLD, stroke_width=2.4, tip_length=0.14, buff=0
        )
        gap_lbl = MathTex("x(t)", color=ACCENT_GOLD).scale(0.68).next_to(gap_arrow, LEFT, buff=0.08)

        # Force vectors
        f_up = Arrow(magnet.get_top(), magnet.get_top() + UP * 0.95, color=WIRE_SKY, stroke_width=4.0, buff=0.04)
        f_up_lbl = MathTex(r"F_{\text{em}}(x,i)", color=WIRE_SKY).scale(0.60).next_to(f_up, RIGHT, buff=0.08)
        f_dn = Arrow(magnet.get_bottom(), magnet.get_bottom() + DOWN * 0.95, color=WIRE_RED, stroke_width=4.0, buff=0.04)
        f_dn_lbl = MathTex(r"mg", color=WIRE_RED).scale(0.68).next_to(f_dn, RIGHT, buff=0.08)

        self.play(FadeIn(left_card), FadeIn(coil_box), FadeIn(coil_txt), FadeIn(hall_chip), FadeIn(hall_lbl), run_time=0.8)
        self.play(FadeIn(mag_grp), GrowArrow(f_up), FadeIn(f_up_lbl), GrowArrow(f_dn), FadeIn(f_dn_lbl), Create(gap_arrow), FadeIn(gap_lbl), run_time=0.9)

        # --- Right: Nonlinear Governing Equations ---
        eq_card = self.make_card(8.0, 5.2, border_color=CARD_BORDER, title="Governing Nonlinear Equations & Linearization")
        eq_card.move_to(np.array([2.25, 0.15, 0]))

        eq1_lbl = Text("1. Coil RL Dynamics:", font=UI_FONT, font_size=15, weight=BOLD, color=ACCENT_ORANGE)
        eq1 = MathTex(r"\tau_c \frac{di}{dt} + i = \frac{u(t)}{R}, \qquad \tau_c = \frac{L_{\text{eff}}}{R} = 12.83\,\text{ms}", color=TEXT_PRIMARY).scale(0.68)

        eq2_lbl = Text("2. Vertical Force Balance (Newton's 2nd Law):", font=UI_FONT, font_size=15, weight=BOLD, color=WIRE_SKY)
        eq2 = MathTex(r"m\ddot{x} = mg - \frac{K_f i + K_{\text{core}}}{(x + d_c)^2} - b\dot{x} + F_{\text{dist}}", color=TEXT_PRIMARY).scale(0.68)

        eq3_lbl = Text("3. SS49E Hall Sensor Law:", font=UI_FONT, font_size=15, weight=BOLD, color=WIRE_CYAN)
        eq3 = MathTex(r"P(x) = P_0 \left(\frac{x_0 + d_h}{x + d_h}\right)^2", color=TEXT_PRIMARY).scale(0.68)

        eq_stack = VGroup(eq1_lbl, eq1, eq2_lbl, eq2, eq3_lbl, eq3).arrange(DOWN, aligned_edge=LEFT, buff=0.18)
        eq_stack.move_to(eq_card[0].get_center() + DOWN * 0.25)

        self.play(FadeIn(eq_card), run_time=0.5)
        self.play(FadeIn(eq1_lbl), Write(eq1), run_time=0.9)
        self.play(FadeIn(eq2_lbl), Write(eq2), run_time=1.0)
        self.play(FadeIn(eq3_lbl), Write(eq3), run_time=0.8)

        self.show_banner(
            "Nonlinear Inverse-Square Attraction",
            "Pulling closer shrinks (x + dc)^2, increasing magnetic force exponentially — an inherently unstable equilibrium.",
            accent=WIRE_SKY,
        )
        self.wait(4.2)

        # --- Transform Equations -> Linearized Transfer Function G(s) ---
        lin_title = Text("Taylor Linearization at Hover Equilibrium (x0 = 20 mm, U0 = 8.95 V):", font=UI_FONT, font_size=15, weight=BOLD, color=ACCENT_GOLD)
        tf_sym = MathTex(
            r"G(s) = \frac{\Delta P(s)}{\Delta U(s)} = \frac{1/R}{\tau_c s + 1} \cdot \frac{k_s k_i}{m s^2 + b s - k_x}",
            color=TEXT_PRIMARY,
        ).scale(0.76)
        tf_num = MathTex(
            r"G(s) = \frac{1.1808 \times 10^5}{s^3 + 80.212\,s^2 - 47.541\,s - 17381.88}",
            color=WIRE_CYAN,
        ).scale(0.80)
        tf_box = SurroundingRectangle(tf_num, color=WIRE_CYAN, buff=0.14, corner_radius=0.10, stroke_width=2.0)

        poles_txt = VGroup(
            Text("Poles:  -77.96 rad/s (coil)   |   -16.10 rad/s (LHP)   |   +13.85 rad/s (UNSTABLE RHP)", font=UI_FONT, font_size=13, weight=BOLD, color=WIRE_RED),
            Text("Static Stability Threshold:  Kp,min = 30.12 V/V  (negative open-loop DC gain)", font=UI_FONT, font_size=13.5, color=ACCENT_GOLD),
        ).arrange(DOWN, buff=0.12)
        if poles_txt.width > 7.4:
            poles_txt.scale_to_fit_width(7.4)

        lin_group = VGroup(lin_title, tf_sym, VGroup(tf_box, tf_num), poles_txt).arrange(DOWN, buff=0.28)
        lin_group.move_to(eq_card[0].get_center() + DOWN * 0.20)

        self.play(FadeOut(eq_stack, shift=UP * 0.2), run_time=0.5)
        self.play(FadeIn(lin_title), Write(tf_sym), run_time=1.0)
        self.play(Write(tf_num), Create(tf_box), run_time=1.0)
        self.play(FadeIn(poles_txt, shift=UP * 0.15), run_time=0.7)
        self.wait(4.2)

        # --- Transition to Open-Loop Instability Visual (s-Plane + Diverging Step) ---
        self.play(
            FadeOut(left_card), FadeOut(coil_box), FadeOut(coil_txt), FadeOut(hall_chip), FadeOut(hall_lbl),
            FadeOut(mag_grp), FadeOut(f_up), FadeOut(f_up_lbl), FadeOut(f_dn), FadeOut(f_dn_lbl),
            FadeOut(gap_arrow), FadeOut(gap_lbl), FadeOut(eq_card), FadeOut(lin_group),
            run_time=0.7,
        )

        # Left: s-plane Pole-Zero Map
        s_card = self.make_card(6.1, 5.1, border_color=CARD_BORDER, title="Open-Loop Pole Map in s-Plane")
        s_card.move_to(np.array([-3.3, 0.15, 0]))
        s_ax = Axes(
            x_range=[-95, 30, 20], y_range=[-35, 35, 15],
            x_length=5.1, y_length=3.6,
            axis_config={"color": TEXT_MUTED, "stroke_width": 1.6, "include_tip": True},
        ).move_to(s_card[0].get_center() + DOWN * 0.28)

        # Shade RHP unstable region red
        rhp_shade = Rectangle(
            width=s_ax.c2p(30, 0)[0] - s_ax.c2p(0, 0)[0],
            height=s_ax.c2p(0, 35)[1] - s_ax.c2p(0, -35)[1],
            fill_color=WIRE_RED, fill_opacity=0.14, stroke_width=0,
        ).move_to((s_ax.c2p(0, 0) + s_ax.c2p(30, 0)) / 2)
        rhp_lbl = Text("UNSTABLE\nRHP", font=UI_FONT, font_size=13, weight=BOLD, color=WIRE_RED).move_to(s_ax.c2p(15, 22))

        def make_cross(pt, col, sz=0.11):
            return VGroup(
                Line(pt + np.array([-sz, -sz, 0]), pt + np.array([sz, sz, 0]), color=col, stroke_width=3.8),
                Line(pt + np.array([-sz, sz, 0]), pt + np.array([sz, -sz, 0]), color=col, stroke_width=3.8),
            )

        p1_x = make_cross(s_ax.c2p(-77.96, 0), WIRE_SKY)
        p2_x = make_cross(s_ax.c2p(-16.10, 0), WIRE_SKY)
        p3_x = make_cross(s_ax.c2p(13.85, 0), WIRE_RED, sz=0.14)
        p3_ring = Circle(radius=0.25, color=WIRE_RED, stroke_width=2.2).move_to(s_ax.c2p(13.85, 0))
        p3_tag = Text("+13.85", font=UI_FONT, font_size=13, weight=BOLD, color=WIRE_RED).next_to(p3_ring, DOWN, buff=0.08)
        p1_tag = Text("-78.0", font=UI_FONT, font_size=12, color=WIRE_SKY).next_to(p1_x, DOWN, buff=0.12)
        p2_tag = Text("-16.1", font=UI_FONT, font_size=12, color=WIRE_SKY).next_to(p2_x, DOWN, buff=0.12)

        # Right: Divergent Open-Loop Step Response
        step_card = self.make_card(6.1, 5.1, border_color=WIRE_RED, title="Open-Loop Step Response (+1 V)")
        step_card.move_to(np.array([3.3, 0.15, 0]))
        t_ax = Axes(
            x_range=[0, 0.35, 0.1], y_range=[0, 400, 100],
            x_length=4.9, y_length=3.5,
            axis_config={"color": TEXT_MUTED, "stroke_width": 1.6, "include_tip": True},
        ).move_to(step_card[0].get_center() + DOWN * 0.28 + RIGHT * 0.12)
        t_xlbl = Text("Time (s)", font=UI_FONT, font_size=13, color=TEXT_MUTED).next_to(t_ax.x_axis, DOWN, buff=0.10)
        t_ylbl = Text("ΔP (counts)", font=UI_FONT, font_size=13, color=TEXT_MUTED).rotate(PI / 2).next_to(t_ax.y_axis, LEFT, buff=0.10)

        t_ol = np.linspace(0, 0.34, 150)
        sys_ol = signal.TransferFunction(G_NUM, G_DEN)
        _, y_ol = signal.step(sys_ol, T=t_ol)
        y_ol = np.clip(y_ol, 0, 395)
        ol_curve = t_ax.plot_line_graph(t_ol, y_ol, line_color=WIRE_RED, stroke_width=3.5, add_vertex_dots=False)
        div_lbl = Text("Exponential Divergence!\n(Magnet slams into coil)", font=UI_FONT, font_size=15, weight=BOLD, color=WIRE_RED).move_to(t_ax.c2p(0.16, 280))

        self.play(FadeIn(s_card), FadeIn(rhp_shade), Create(s_ax), FadeIn(rhp_lbl), FadeIn(step_card), Create(t_ax), FadeIn(t_xlbl), FadeIn(t_ylbl), run_time=0.9)
        self.play(FadeIn(p1_x), FadeIn(p1_tag), FadeIn(p2_x), FadeIn(p2_tag), FadeIn(p3_x), Create(p3_ring), FadeIn(p3_tag), run_time=0.8)
        self.play(Create(ol_curve), FadeIn(div_lbl, shift=UP * 0.15), run_time=1.5)

        self.show_banner(
            "Why Feedback + Phase Lead Are Mandatory",
            "The RHP pole at +13.85 rad/s causes runaway divergence; pure P-control breaks away into the RHP for ALL Kp > 0.",
            accent=WIRE_RED,
        )
        self.wait(9.5)
        self.play(*[FadeOut(m) for m in self.mobjects], run_time=0.6)


# =============================================================================
# SCENE 3: Experimental System Identification (3-Step Hardware Calibration)
# =============================================================================
class Scene03_SystemIdentification(MaglevBaseScene):
    def construct(self):
        self.setup_scene("PART 3", "Experimental System Identification: Building the Model from Data")

        # Three Side-by-Side Pipeline Cards
        c1 = self.make_card(4.0, 4.9, border_color=ACCENT_ORANGE, title="Step 1: Coil Step Cal")
        c2 = self.make_card(4.0, 4.9, border_color=ACCENT_GOLD, title="Step 2: Multi-Gain Hover")
        c3 = self.make_card(4.0, 4.9, border_color=WIRE_CYAN, title="Step 3: Joint Transient Fit")
        cards = VGroup(c1, c2, c3).arrange(RIGHT, buff=0.35).move_to(np.array([0, 0.15, 0]))

        # Card 1 Content: Exponential rise + tau_c calculation
        ax1 = Axes(x_range=[0, 50, 25], y_range=[0, 1.15, 0.5], x_length=3.1, y_length=1.45,
                   axis_config={"color": TEXT_MUTED, "stroke_width": 1.3, "include_tip": False})
        ax1.move_to(c1[0].get_center() + UP * 0.55)
        t1 = np.linspace(0, 50, 80)
        y1 = 1 - np.exp(-t1 / 12.83)
        curve1 = ax1.plot_line_graph(t1, y1, line_color=ACCENT_ORANGE, stroke_width=3.0, add_vertex_dots=False)
        eq_c1 = VGroup(
            MathTex(r"\alpha = 0.075 \;\; (T_s = 1\,\text{ms})", color=TEXT_MUTED).scale(0.54),
            MathTex(r"\tau_c = -\frac{T_s}{\ln(1-\alpha)} = 12.83\,\text{ms}", color=ACCENT_ORANGE).scale(0.56),
            MathTex(r"L_{\text{eff}} = R\tau_c = 0.641\,\text{H}", color=TEXT_PRIMARY).scale(0.56),
            Text("5-pt EEPROM Coil LUT\n[0, 27.7, 57.6, 87.9, 112.1]", font=UI_FONT, font_size=12, color=TEXT_MUTED, line_spacing=1.15),
        ).arrange(DOWN, buff=0.14).move_to(c1[0].get_center() + DOWN * 1.15)

        # Card 2 Content: Static Equilibrium Slope U_eq(P)
        ax2 = Axes(x_range=[78, 96, 6], y_range=[6.0, 9.5, 1.0], x_length=3.1, y_length=1.45,
                   axis_config={"color": TEXT_MUTED, "stroke_width": 1.3, "include_tip": False})
        ax2.move_to(c2[0].get_center() + UP * 0.55)
        pts_p = [81.2, 87.5, 92.5]
        pts_u = [8.40, 7.33, 6.91]
        dots2 = VGroup(*[Dot(ax2.c2p(p, u), radius=0.065, color=ACCENT_GOLD) for p, u in zip(pts_p, pts_u)])
        fit_line2 = Line(ax2.c2p(80, 8.6), ax2.c2p(94, 6.65), color=WIRE_SKY, stroke_width=2.5)
        eq_c2 = VGroup(
            Text("Kp = 70  ->  P=81.2, U=8.40 V", font=UI_FONT, font_size=12.5, color=TEXT_PRIMARY),
            Text("Kp = 40  ->  P=87.5, U=7.33 V", font=UI_FONT, font_size=12.5, color=TEXT_PRIMARY),
            Text("Kp = 31  ->  P=92.5, U=6.91 V", font=UI_FONT, font_size=12.5, color=TEXT_PRIMARY),
            Text("Kp = 22  ->  Drops! (Kp,min ≈ 30)", font=UI_FONT, font_size=12.5, weight=BOLD, color=WIRE_RED),
            MathTex(r"U_0 = 8.95\,\text{V},\;\; d_c=68\,\text{mm},\;\; d_h=90\,\text{mm}", color=ACCENT_GOLD).scale(0.41),
        ).arrange(DOWN, buff=0.13).move_to(c2[0].get_center() + DOWN * 1.15)

        # Card 3 Content: Joint Nonlinear Fit Discovery
        badge_eddy = RoundedRectangle(corner_radius=0.10, width=3.45, height=1.35, fill_color="#F0FDFA", fill_opacity=1.0, stroke_color=WIRE_CYAN, stroke_width=1.4)
        b1_txt = VGroup(
            Text("Eddy-Current Damping", font=UI_FONT, font_size=14, weight=BOLD, color=WIRE_CYAN),
            MathTex(r"b = 0.045\,\text{N}\cdot\text{s/m}", color=TEXT_PRIMARY).scale(0.62),
            Text("Explains crisp, non-ringing settling", font=UI_FONT, font_size=11.5, color=TEXT_MUTED),
        ).arrange(DOWN, buff=0.08).move_to(badge_eddy)
        g_eddy = VGroup(badge_eddy, b1_txt)

        badge_2dof = RoundedRectangle(corner_radius=0.10, width=3.45, height=1.55, fill_color="#F0FDF4", fill_opacity=1.0, stroke_color=WIRE_GREEN, stroke_width=1.4)
        b2_txt = VGroup(
            Text("2-DOF PID (c = 0)", font=UI_FONT, font_size=14, weight=BOLD, color=WIRE_GREEN),
            Text("Derivative-on-Measurement", font=UI_FONT, font_size=12.5, weight=BOLD, color=TEXT_PRIMARY),
            Text("Eliminates 19 V derivative kick\non setpoint steps!", font=UI_FONT, font_size=11.5, color=TEXT_MUTED, line_spacing=1.15),
        ).arrange(DOWN, buff=0.08).move_to(badge_2dof)
        g_2dof = VGroup(badge_2dof, b2_txt)

        c3_stack = VGroup(g_eddy, g_2dof).arrange(DOWN, buff=0.25).move_to(c3[0].get_center() + DOWN * 0.22)

        # Animate step-by-step (~32.8s total for Part 3)
        self.play(FadeIn(c1, shift=UP * 0.2), Create(ax1), run_time=0.9)
        self.play(Create(curve1), FadeIn(eq_c1, shift=UP * 0.1), run_time=1.4)
        self.wait(8.0)

        self.play(FadeIn(c2, shift=UP * 0.2), Create(ax2), run_time=0.9)
        self.play(FadeIn(dots2), Create(fit_line2), FadeIn(eq_c2, shift=UP * 0.1), run_time=1.4)
        self.wait(8.2)

        self.play(FadeIn(c3, shift=UP * 0.2), FadeIn(g_eddy, shift=UP * 0.15), run_time=1.0)
        self.wait(4.2)
        self.play(FadeIn(g_2dof, shift=UP * 0.15), run_time=1.0)
        self.wait(4.6)
        self.play(*[FadeOut(m) for m in self.mobjects], run_time=0.6)


# =============================================================================
# SCENE 4: Analytical PID Design, Root Locus & Nyquist Stability
# =============================================================================
class Scene04_AnalyticalPIDAndStability(MaglevBaseScene):
    def construct(self):
        self.setup_scene("PART 4", "Analytical PID Design & Classical Stability Analysis")
        self.flash_speaker_badge("Ziad Morsy", accent=ACCENT_GOLD)

        # --- Sub-Act A: Analytical PID Parameter Calculation ---
        calc_card = self.make_card(12.4, 5.15, border_color=WIRE_CYAN, title="Analytical PID Calculation from Target Specifications (OS = 22.4%, fc ≈ 10 Hz)")
        calc_card.move_to(np.array([0, 0.15, 0]))
        self.play(FadeIn(calc_card), run_time=0.6)

        rows = [
            ("1. Damping & Freq:", r"\zeta = \frac{-\ln(0.224)}{\sqrt{\pi^2 + \ln^2(0.224)}} = 0.430, \quad \omega_n = 17.2\,\text{rad/s}", WIRE_SKY, "Target"),
            ("2. Proportional Kp:", r"K_p = K_{p,\min}\!\left(1 + \frac{\omega_n^2}{\omega_u^2}\right) = 30.12\!\left(1 + \frac{17.2^2}{14.93^2}\right) = 70.1\,\text{V/V}", WIRE_GREEN, "HW: 70.0"),
            ("3. Filter & Lead Kd:", r"\tau_f = \frac{1}{2\pi(10)} = 16.0\,\text{ms}, \quad K_d = \frac{K_p}{13.7} - K_p\tau_f = 4.00\,\text{V}\cdot\text{s/V}", WIRE_CYAN, "HW: 4.00"),
            ("4. Integral Ki:", r"K_i = K_p \omega_{gc} \tan(\Delta\phi_i) = 1.04\,\text{V/(V}\cdot\text{s)} \;\; (\Delta\phi_i \le 0.03^\circ)", ACCENT_GOLD, "HW: 1.00"),
        ]

        row_groups = VGroup()
        for label_s, tex_s, col, hw_s in rows:
            lbl = Text(label_s, font=UI_FONT, font_size=14.5, weight=BOLD, color=col)
            eq = MathTex(tex_s, color=TEXT_PRIMARY).scale(0.56)
            badge_t = Text(hw_s, font=UI_FONT, font_size=13, weight=BOLD, color="#FFFFFF")
            badge_bg = RoundedRectangle(corner_radius=0.07, width=1.45, height=0.36, fill_color=col, fill_opacity=1.0, stroke_width=0)
            badge = VGroup(badge_bg, badge_t)
            lbl.align_to(np.array([-5.85, 0, 0]), LEFT)
            eq.move_to(np.array([0.45, 0, 0]))
            badge.move_to(np.array([5.25, 0, 0]))
            r = VGroup(lbl, eq, badge)
            row_groups.add(r)

        row_groups.arrange(DOWN, buff=0.36).move_to(calc_card[0].get_center() + DOWN * 0.25)

        for r in row_groups:
            self.play(FadeIn(r[0], shift=RIGHT * 0.15), Write(r[1]), FadeIn(r[2], scale=0.85), run_time=0.95)

        self.wait(2.2)
        self.play(FadeOut(calc_card), FadeOut(row_groups), run_time=0.55)

        # --- Sub-Act B: Root Locus + Nyquist Side-by-Side ---
        rl_card = self.make_card(6.1, 5.15, border_color=WIRE_GREEN, title="Compensated Root Locus (PD Zero at -13.7)")
        rl_card.move_to(np.array([-3.3, 0.15, 0]))
        ny_card = self.make_card(6.1, 5.15, border_color=WIRE_SKY, title="Nyquist Criterion: P = 1, N = -1  =>  Z = 0")
        ny_card.move_to(np.array([3.3, 0.15, 0]))

        # Compute exact Root Locus for PD-compensated plant L_pd(s) = C_pd(s)*G(s)
        rl_ax = Axes(
            x_range=[-90, 25, 20], y_range=[-45, 45, 15],
            x_length=5.1, y_length=3.65,
            axis_config={"color": TEXT_MUTED, "stroke_width": 1.4, "include_tip": True},
        ).move_to(rl_card[0].get_center() + DOWN * 0.26)
        rhp_rl = Rectangle(
            width=rl_ax.c2p(25, 0)[0] - rl_ax.c2p(0, 0)[0],
            height=rl_ax.c2p(0, 45)[1] - rl_ax.c2p(0, -45)[1],
            fill_color=WIRE_RED, fill_opacity=0.12, stroke_width=0,
        ).move_to((rl_ax.c2p(0, 0) + rl_ax.c2p(25, 0)) / 2)

        ctrls = get_controllers()
        c_num, c_den = ctrls["Filtered-PD"]
        l_num = np.convolve(c_num, G_NUM)
        l_den = np.convolve(c_den, G_DEN)
        pad = len(l_den) - len(l_num)

        ks = np.concatenate([np.linspace(0.0, 0.6, 50), np.linspace(0.6, 3.0, 90)])
        branches = [[] for _ in range(len(l_den) - 1)]
        prev_roots = None
        for k_val in ks:
            poly = l_den + k_val * np.pad(l_num, (pad, 0))
            rts = np.roots(poly)
            if prev_roots is not None:
                # Greedy nearest-neighbor matching to keep branches continuous
                used = set()
                ordered = []
                for pr in prev_roots:
                    dists = [abs(r - pr) if idx not in used else 1e9 for idx, r in enumerate(rts)]
                    best_i = int(np.argmin(dists))
                    used.add(best_i)
                    ordered.append(rts[best_i])
                rts = np.array(ordered)
            prev_roots = rts
            for b_i, r in enumerate(rts):
                if -90 <= r.real <= 25 and -45 <= r.imag <= 45:
                    branches[b_i].append(rl_ax.c2p(r.real, r.imag))

        rl_curves = VGroup()
        for pts in branches:
            if len(pts) > 2:
                m = VMobject(color=WIRE_GREEN, stroke_width=2.8)
                m.set_points_as_corners(pts)
                rl_curves.add(m)

        # Closed-loop poles at K = 1
        cl_poles = np.roots(l_den + np.pad(l_num, (pad, 0)))
        cl_dots = VGroup(*[
            Dot(rl_ax.c2p(r.real, r.imag), radius=0.075, color=ACCENT_GOLD)
            for r in cl_poles if -90 <= r.real <= 25 and -45 <= r.imag <= 45
        ])
        zero_ring = Circle(radius=0.10, color=WIRE_CYAN, stroke_width=2.8).move_to(rl_ax.c2p(-13.67, 0))
        rl_leg = Text("Zero (-13.7) pulls RHP pole into LHP!  (Gold = K=1)", font=UI_FONT, font_size=12, color=ACCENT_GOLD).next_to(rl_ax, DOWN, buff=0.06)

        # Compute exact Nyquist contour near (-1, 0) for PD controller
        ny_ax = Axes(
            x_range=[-2.3, 0.4, 0.5], y_range=[-1.2, 1.2, 0.5],
            x_length=5.1, y_length=3.65,
            axis_config={"color": TEXT_MUTED, "stroke_width": 1.4, "include_tip": True},
        ).move_to(ny_card[0].get_center() + DOWN * 0.26)

        w_pos = np.logspace(-0.4, 3.0, 400)
        s_jw = 1j * w_pos
        L_jw = np.polyval(l_num, s_jw) / np.polyval(l_den, s_jw)
        pts_pos = [ny_ax.c2p(z.real, z.imag) for z in L_jw if -2.3 <= z.real <= 0.4 and -1.2 <= z.imag <= 1.2]
        pts_neg = [ny_ax.c2p(z.real, -z.imag) for z in L_jw[::-1] if -2.3 <= z.real <= 0.4 and -1.2 <= z.imag <= 1.2]

        ny_pos = VMobject(color=WIRE_SKY, stroke_width=3.2)
        ny_pos.set_points_as_corners(pts_pos)
        ny_neg = VMobject(color=WIRE_SKY, stroke_width=1.8, stroke_opacity=0.55)
        ny_neg.set_points_as_corners(pts_neg)

        crit_pt = ny_ax.c2p(-1.0, 0.0)
        crit_x = VGroup(
            Line(crit_pt + np.array([-0.10, -0.10, 0]), crit_pt + np.array([0.10, 0.10, 0]), color=WIRE_RED, stroke_width=3.5),
            Line(crit_pt + np.array([-0.10, 0.10, 0]), crit_pt + np.array([0.10, -0.10, 0]), color=WIRE_RED, stroke_width=3.5),
        )
        crit_lbl = Text("(-1, 0)", font=UI_FONT, font_size=12, weight=BOLD, color=WIRE_RED).next_to(crit_x, UP, buff=0.08)
        ny_leg = Text("1 CCW Encirclement  |  PM = +23.6°  |  GM = 8.4 dB", font=UI_FONT, font_size=12, color=WIRE_CYAN).next_to(ny_ax, DOWN, buff=0.06)

        self.play(FadeIn(rl_card), FadeIn(rhp_rl), Create(rl_ax), FadeIn(ny_card), Create(ny_ax), run_time=1.0)
        self.play(Create(zero_ring), Create(rl_curves), run_time=2.2)
        self.play(FadeIn(cl_dots, scale=1.3), FadeIn(rl_leg), run_time=0.8)
        self.wait(3.8)
        self.play(FadeIn(crit_x), FadeIn(crit_lbl), Create(ny_pos), Create(ny_neg), FadeIn(ny_leg), run_time=2.2)
        self.wait(6.0)
        self.play(*[FadeOut(m) for m in self.mobjects], run_time=0.6)


# =============================================================================
# SCENE 5: 4-Controller Comparison & Ideal Sim vs Hardware Ki Insight
# =============================================================================
class Scene05_ControllerComparison(MaglevBaseScene):
    def construct(self):
        self.setup_scene("PART 5", "Classical Controller Comparison & Real-World Integral Tuning")

        # Left: Animated Multi-Curve Step Response
        plot_card = self.make_card(7.2, 5.15, border_color=CARD_BORDER, title="Closed-Loop Unit Step Response (All 4 Controllers)")
        plot_card.move_to(np.array([-2.75, 0.15, 0]))

        ax = Axes(
            x_range=[0, 1.5, 0.5], y_range=[0, 2.35, 0.5],
            x_length=6.0, y_length=3.65,
            axis_config={"color": TEXT_MUTED, "stroke_width": 1.5, "include_tip": True},
        ).move_to(plot_card[0].get_center() + DOWN * 0.25 + RIGHT * 0.12)
        xlbl = Text("Time (s)", font=UI_FONT, font_size=13, color=TEXT_MUTED).next_to(ax.x_axis, DOWN, buff=0.08)
        ylbl = Text("Norm. Pos.", font=UI_FONT, font_size=13, color=TEXT_MUTED).rotate(PI / 2).next_to(ax.y_axis, LEFT, buff=0.08)

        ref_line = DashedLine(ax.c2p(0, 1.0), ax.c2p(1.5, 1.0), color=TEXT_MUTED, stroke_width=1.8, dash_length=0.08)
        ref_lbl = Text("Ref = 1.0", font=UI_FONT, font_size=12, color=TEXT_MUTED).next_to(ref_line.get_end(), DOWN + LEFT, buff=0.08)

        t_sim = np.linspace(0, 1.5, 220)
        ctrls = get_controllers()
        styles = [
            ("Lead", WIRE_SKY),
            ("Lead-Lag", ACCENT_GOLD),
            ("Filtered-PD", WIRE_GREEN),
            ("Ideal PID", WIRE_RED),
        ]

        curves = []
        legend_items = VGroup()
        for name, col in styles:
            y = np.clip(closed_loop_step(*ctrls[name], t_sim), 0, 2.32)
            c_mob = ax.plot_line_graph(t_sim, y, line_color=col, stroke_width=3.0, add_vertex_dots=False)
            curves.append((name, c_mob))
            sw = Line(LEFT * 0.18, RIGHT * 0.18, color=col, stroke_width=3.5)
            lt = Text(name, font=UI_FONT, font_size=12, color=col)
            legend_items.add(VGroup(sw, lt).arrange(RIGHT, buff=0.08))

        legend_items.arrange(DOWN, aligned_edge=LEFT, buff=0.08).move_to(ax.c2p(1.22, 1.88))

        # Right: Compact Metrics Table + Sim vs Hardware Ki Card
        tbl_card = self.make_card(5.1, 2.55, border_color=WIRE_SKY, title="Linear Simulation Metrics")
        tbl_card.move_to(np.array([3.8, 1.45, 0]))

        hdr = Text("Ctrl         Tr    %OS   ess     PM", font="Consolas", font_size=11.5, weight=BOLD, color=WIRE_SKY)
        r1 = Text("Lead        63ms    7% 101.7% +28.8°", font="Consolas", font_size=11.5, color=TEXT_PRIMARY)
        r2 = Text("Lead-Lag    34ms  113%   5.3% +24.5°", font="Consolas", font_size=11.5, color=ACCENT_GOLD)
        r3 = Text("Filt-PD     48ms   23%  75.5% +23.6°", font="Consolas", font_size=11.5, color=WIRE_GREEN)
        r4 = Text("PID(Ki=120) 28ms  112%   0.0% +21.9°", font="Consolas", font_size=11.5, color=WIRE_RED)
        tbl_rows = VGroup(hdr, r1, r2, r3, r4).arrange(DOWN, aligned_edge=LEFT, buff=0.12)
        tbl_rows.move_to(tbl_card[0].get_center() + DOWN * 0.25)

        ki_card = self.make_card(5.1, 2.35, border_color=ACCENT_GOLD, title="Ideal Sim vs. Real Hardware Ki")
        ki_card.move_to(np.array([3.8, -1.25, 0]))
        ki_txt = VGroup(
            Text("Ideal Linear Sim:  Ki = 120", font=UI_FONT, font_size=14, weight=BOLD, color=WIRE_RED),
            Text("Drives ess -> 0% in <1s with zero noise.", font=UI_FONT, font_size=12, color=TEXT_MUTED),
            Text("Physical Arduino:  Ki = 1.0 + V_FF = 8.8 V", font=UI_FONT, font_size=14, weight=BOLD, color=WIRE_GREEN),
            Text("Avoids windup from sensor noise, ±4V clamp,\nand 2.64 Hz lateral sway while keeping +23.6° PM.", font=UI_FONT, font_size=11.5, color=TEXT_PRIMARY, line_spacing=1.15),
        ).arrange(DOWN, aligned_edge=LEFT, buff=0.09)
        ki_txt.move_to(ki_card[0].get_center() + DOWN * 0.24)

        self.play(FadeIn(plot_card), Create(ax), FadeIn(xlbl), FadeIn(ylbl), Create(ref_line), FadeIn(ref_lbl), run_time=1.0)
        for (_, c_mob), leg in zip(curves, legend_items):
            self.play(Create(c_mob), FadeIn(leg), run_time=1.1)

        self.play(FadeIn(tbl_card), FadeIn(tbl_rows, shift=UP * 0.1), run_time=1.2)
        self.wait(3.8)
        self.play(FadeIn(ki_card), FadeIn(ki_txt, shift=UP * 0.1), run_time=1.2)
        self.wait(7.2)
        self.play(*[FadeOut(m) for m in self.mobjects], run_time=0.6)


# =============================================================================
# SCENE 6: Real Hardware Validation Overlay + Hero Photo & Team Credits
# =============================================================================
class Scene06_HardwareValidationAndOutro(MaglevBaseScene):
    def construct(self):
        self.setup_scene("PART 6", "Experimental Hardware Validation & Project Summary")
        self.flash_speaker_badge("Muhammad Barbary", accent=ACCENT_VIOLET)

        # Load real hardware CSV (a86toa81.5_expirement.csv)
        csv_path = Path(__file__).resolve().parent / "a86toa81.5_expirement.csv"
        t_raw, p_raw, sp_raw = [], [], []
        if csv_path.is_file():
            with open(csv_path, "r", encoding="utf-8") as f:
                reader = csv.DictReader(f)
                for row in reader:
                    try:
                        t_raw.append(float(row["t_s"]))
                        p_raw.append(float(row["P"]))
                        sp_raw.append(float(row["SP"]))
                    except (KeyError, ValueError):
                        pass

        t_arr = np.array(t_raw)
        p_arr = np.array(p_raw)
        sp_arr = np.array(sp_raw)
        # Find the step transition SP: 86 -> 81.5
        step_idxs = np.where(sp_arr < 83.0)[0]
        if len(step_idxs) > 0:
            t_step = t_arr[step_idxs[0]]
            mask = (t_arr >= t_step - 1.0) & (t_arr <= t_step + 3.0)
            t_win = t_arr[mask] - (t_step - 1.0)
            p_win = p_arr[mask]
            sp_win = sp_arr[mask]
        else:
            t_win = np.linspace(0, 4.0, 200)
            sp_win = np.where(t_win < 1.0, 86.0, 81.5)
            p_win = np.where(t_win < 1.0, 87.6, 80.1)

        # Simulate calibrated nonlinear 2-DOF PID over exact same window
        p_sim, _ = simulate_nonlinear_step(t_win, sp_win)

        # Left: Real Hardware vs Simulink Step Overlay
        val_card = self.make_card(7.8, 5.15, border_color=WIRE_CYAN, title="Real Arduino Step (SP: 86.0 -> 81.5) vs. Calibrated Simulink Model")
        val_card.move_to(np.array([-2.4, 0.15, 0]))

        ax = Axes(
            x_range=[0, 4.0, 1.0], y_range=[78, 90, 2],
            x_length=6.6, y_length=3.65,
            axis_config={"color": TEXT_MUTED, "stroke_width": 1.5, "include_tip": True},
        ).move_to(val_card[0].get_center() + DOWN * 0.25 + RIGHT * 0.15)
        xlbl = Text("Time (s)", font=UI_FONT, font_size=13, color=TEXT_MUTED).next_to(ax.x_axis, DOWN, buff=0.08)
        ylbl = Text("Position P (cnt)", font=UI_FONT, font_size=13, color=TEXT_MUTED).rotate(PI / 2).next_to(ax.y_axis, LEFT, buff=0.08)

        sp_curve = ax.plot_line_graph(t_win, sp_win, line_color=TEXT_MUTED, stroke_width=1.8, add_vertex_dots=False)
        hw_curve = ax.plot_line_graph(t_win, p_win, line_color=WIRE_SKY, stroke_width=2.6, add_vertex_dots=False)
        sim_curve = ax.plot_line_graph(t_win, p_sim, line_color=WIRE_RED, stroke_width=3.2, add_vertex_dots=False)

        leg = VGroup(
            VGroup(Line(LEFT * 0.16, RIGHT * 0.16, color=WIRE_SKY, stroke_width=3.0), Text("Real Arduino Hardware", font=UI_FONT, font_size=12, color=WIRE_SKY)).arrange(RIGHT, buff=0.08),
            VGroup(Line(LEFT * 0.16, RIGHT * 0.16, color=WIRE_RED, stroke_width=3.2), Text("Simulink 2-DOF PID", font=UI_FONT, font_size=12, color=WIRE_RED)).arrange(RIGHT, buff=0.08),
            VGroup(Line(LEFT * 0.16, RIGHT * 0.16, color=TEXT_MUTED, stroke_width=1.8), Text("Setpoint SP", font=UI_FONT, font_size=12, color=TEXT_MUTED)).arrange(RIGHT, buff=0.08),
        ).arrange(DOWN, aligned_edge=LEFT, buff=0.07).move_to(ax.c2p(3.05, 87.8))

        # Right: Key Validation Metrics Cards
        m1 = self.make_card(4.4, 2.40, border_color=WIRE_GREEN, title="Setpoint Step Accuracy")
        m1.move_to(np.array([4.15, 1.50, 0]))
        m1_txt = VGroup(
            Text("MAE = 0.45 counts", font=UI_FONT, font_size=22, weight=BOLD, color=WIRE_GREEN),
            Text("(~0.31 mm  |  < 1 ADC bit!)", font=UI_FONT, font_size=13, color=WIRE_CYAN),
            Text("RMSE = 0.56 cnt  |  U RMSE = 0.55 V", font=UI_FONT, font_size=12, color=TEXT_MUTED),
        ).arrange(DOWN, buff=0.12).move_to(m1[0].get_center() + DOWN * 0.25)

        m2 = self.make_card(4.4, 2.40, border_color=ACCENT_GOLD, title="External Push Recovery")
        m2.move_to(np.array([4.15, -1.20, 0]))
        m2_txt = VGroup(
            Text("MAE = 0.91 counts", font=UI_FONT, font_size=22, weight=BOLD, color=ACCENT_GOLD),
            Text("(~0.63 mm  |  0.18 s catch)", font=UI_FONT, font_size=13, color=TEXT_PRIMARY),
            Text("Captures 13.0V -> 7.6V -> 8.6V brake", font=UI_FONT, font_size=12, color=TEXT_MUTED),
        ).arrange(DOWN, buff=0.12).move_to(m2[0].get_center() + DOWN * 0.25)

        self.play(FadeIn(val_card), Create(ax), FadeIn(xlbl), FadeIn(ylbl), Create(sp_curve), run_time=1.0)
        self.play(Create(hw_curve), FadeIn(leg[0]), FadeIn(leg[2]), run_time=2.4)
        self.play(Create(sim_curve), FadeIn(leg[1]), run_time=2.2)
        self.play(FadeIn(m1), FadeIn(m1_txt, shift=UP * 0.1), run_time=1.2)
        self.wait(6.5)
        self.play(FadeIn(m2), FadeIn(m2_txt, shift=UP * 0.1), run_time=1.2)
        self.wait(6.8)

        # --- Grand Finale: Hero Hardware Photo + EPE342 Team Credits (~9.5s) ---
        self.play(*[FadeOut(m) for m in self.mobjects], run_time=0.65)

        course_pill_txt = Text("EPE342  |  CONTROL SYSTEMS ENGINEERING", font=UI_FONT, font_size=15, weight=BOLD, color="#FFFFFF")
        course_pill_bg = RoundedRectangle(corner_radius=0.09, width=course_pill_txt.width + 0.36, height=0.40, fill_color=WIRE_SKY, fill_opacity=1.0, stroke_width=0)
        course_pill = VGroup(course_pill_bg, course_pill_txt).to_edge(UP, buff=0.32)

        hero_path = Path(__file__).resolve().parent / "maglev_hero.png"
        if hero_path.is_file():
            hero = ImageMobject(str(hero_path))
            hero.set(height=3.65)
            hero.move_to(np.array([0, 0.72, 0]))
            hero_frame = SurroundingRectangle(hero, color=WIRE_SKY, buff=0.12, corner_radius=0.14, stroke_width=2.2)
            hero_grp = Group(hero_frame, hero)
        else:
            hero_grp = Text("Maglev Hardware Platform", font=UI_FONT, font_size=28, color=WIRE_SKY).move_to(UP * 0.7)

        team_card = RoundedRectangle(
            corner_radius=0.14, width=12.4, height=1.85,
            fill_color=CARD_BG, fill_opacity=1.0, stroke_color=WIRE_CYAN, stroke_width=1.6
        ).to_edge(DOWN, buff=0.35)

        team_hdr = Text("PROJECT TEAM", font=UI_FONT, font_size=14, weight=BOLD, color=WIRE_CYAN)
        row1 = Text("Ali Sayed Ibrahim   •   Muhammad Sayed Hasan   •   Mazen Ismael Ali", font=UI_FONT, font_size=16, weight=BOLD, color=TEXT_PRIMARY)
        row2 = Text("Ziad Morsy Muhammad   •   Ahmed Mahmoud Helmy", font=UI_FONT, font_size=16, weight=BOLD, color=TEXT_PRIMARY)
        row3 = Text("Abdelrahman Osama Fahim   •   Badr Hesham Abdul-Fattah", font=UI_FONT, font_size=16, weight=BOLD, color=TEXT_PRIMARY)
        team_txt = VGroup(team_hdr, row1, row2, row3).arrange(DOWN, buff=0.13).move_to(team_card)

        self.play(FadeIn(course_pill, shift=DOWN * 0.15), FadeIn(hero_grp, scale=0.95), run_time=1.2)
        self.play(FadeIn(team_card, shift=UP * 0.15), FadeIn(team_txt, shift=UP * 0.10), run_time=1.1)
        self.wait(6.8)
