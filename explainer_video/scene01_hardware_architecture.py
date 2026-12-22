from pathlib import Path
import numpy as np
from manim import *


# =============================================================================
# High-Contrast Executive Light Theme Palette
# =============================================================================
BG_COLOR = "#F8FAFC"       # Clean Soft White Background
CARD_BG = "#FFFFFF"        # Crisp White Card Fill
TEXT_PRIMARY = "#0F172A"   # Deep Engineering Navy
TEXT_MUTED = "#475569"     # Refined Slate
UI_FONT = "sans-serif"

WIRE_12V = "#DC2626"       # +24V Power (Engineering Crimson)
WIRE_GND = "#334155"       # Common GND / COM (Dark Charcoal Slate)
WIRE_PWM = "#16A34A"       # Arduino PWM Drive (Vibrant Emerald)
WIRE_5V = "#E11D48"        # Arduino 5V to Sensor (Rich Rose)
WIRE_SIG = "#0D9488"       # Hall Analog Feedback (Rich Teal)
ACCENT_GOLD = "#D97706"    # Warm Amber Highlights & Labels
ACCENT_VIOLET = "#7C3AED"  # MOSFET Accent
FLUX_COLOR = "#0284C7"     # Magnetic Field Lines (Royal Sky Blue)


class MaglevSystemScene(Scene):
    def construct(self):
        self.camera.background_color = BG_COLOR
        self.active_callout = None
        self.active_banner = None

        # =====================================================================
        # ACT 1: Title Intro ("Maglev System")
        # =====================================================================
        title = Text("Maglev System", font=UI_FONT, font_size=62, weight=BOLD)
        title.set_fill(TEXT_PRIMARY, opacity=1.0)

        subtitle = Text(
            "EPE342  |  PID Controlled Closed-Loop Electromagnetic Levitation Architecture",
            font=UI_FONT,
            font_size=21,
            color=TEXT_MUTED,
        ).next_to(title, DOWN, buff=0.35)

        title_underline = Line(
            LEFT * 3.2, RIGHT * 3.2, stroke_width=3.5, color="#0284C7"
        ).next_to(title, DOWN, buff=0.14)

        self.play(
            Write(title, run_time=1.2),
            Create(title_underline, run_time=0.9),
        )
        self.play(FadeIn(subtitle, shift=UP * 0.2), run_time=0.7)
        self.wait(0.9)

        header_divider = Line(
            LEFT * 6.6, RIGHT * 6.6, stroke_width=1.5, color="#CBD5E1"
        ).shift(UP * 3.18)

        self.play(
            FadeOut(subtitle, shift=DOWN * 0.15),
            FadeOut(title_underline),
            title.animate.scale(0.55).to_edge(UP, buff=0.22),
            Create(header_divider),
            run_time=0.95,
        )

        # Speaker 1 Name Badge (Abdulrahman Osama)
        self.flash_speaker_badge("Abdulrahman Osama", accent=FLUX_COLOR)

        # =====================================================================
        # ACT 2: Arduino Uno (Loaded from ArduinoUno.svg)
        # =====================================================================
        arduino_board, pin_dots, pin_labels, pins = self.build_arduino(
            center=np.array([-4.15, -0.35, 0])
        )

        self.play(FadeIn(arduino_board, shift=RIGHT * 0.45), run_time=1.2)
        self.play(FadeIn(pin_dots), run_time=0.45)

        board_glow = SurroundingRectangle(
            arduino_board, color=WIRE_PWM, buff=0.06, corner_radius=0.12, stroke_width=4
        )
        self.show_role(
            title_text="1. Arduino Uno (PID Controller)",
            desc_text="",
            accent=WIRE_PWM,
            arrow_start=np.array([-0.65, -0.35, 0]),
            arrow_end=np.array([-2.22, -0.35, 0]),
            tag_text="Controller",
        )
        self.play(ShowPassingFlash(board_glow, time_width=0.55), run_time=1.0)
        self.wait(2.8)
        self.clear_callout()

        # =====================================================================
        # ACT 3: 24V DC Power Supply + Common Ground (COM -> Arduino GND)
        # =====================================================================
        psu_group, psu_plus, psu_com = self.build_power_supply(
            center=np.array([-4.15, 2.30, 0])
        )

        self.play(FadeIn(psu_group, shift=DOWN * 0.3), run_time=1.0)

        com_to_ard_gnd = self.make_wire(
            [
                psu_com,
                np.array([-1.55, psu_com[1], 0]),
                np.array([-1.55, -2.72, 0]),
                np.array([pins["GND"][0], -2.72, 0]),
                pins["GND"],
            ],
            color=WIRE_GND,
        )
        self.play(Create(com_to_ard_gnd), FadeIn(pin_labels["GND"]), run_time=1.25)
        self.pulse_wire(com_to_ard_gnd, "#0284C7", run_time=0.85)

        self.show_role(
            title_text="2. 24V DC Power Supply",
            desc_text="",
            accent=WIRE_12V,
            arrow_start=np.array([-0.85, 2.38, 0]),
            arrow_end=np.array([-2.68, 2.38, 0]),
            tag_text="Main Power",
        )
        self.wait(3.2)
        self.clear_callout()

        # =====================================================================
        # ACT 4: Electromagnet Coil + +24V Supply Rail
        # =====================================================================
        coil_group, coil_top, coil_bot = self.build_coil(
            center=np.array([3.10, 1.75, 0])
        )
        coil_label = Text(
            "Electromagnet\nCoil",
            font=UI_FONT,
            font_size=19,
            color=TEXT_PRIMARY,
            line_spacing=1.1,
        ).move_to(np.array([1.52, 1.75, 0]))

        wire_12v_coil = self.make_wire(
            [
                psu_plus,
                np.array([3.10, psu_plus[1], 0]),
                coil_top,
            ],
            color=WIRE_12V,
        )

        self.play(
            LaggedStart(*[FadeIn(part, shift=UP * 0.08) for part in coil_group], lag_ratio=0.05),
            FadeIn(coil_label, shift=LEFT * 0.15),
            run_time=1.15,
        )
        self.play(Create(wire_12v_coil), run_time=1.0)
        self.pulse_wire(wire_12v_coil, "#F87171", run_time=0.85)

        self.show_role(
            title_text="3. Electromagnet Coil",
            desc_text="",
            accent="#F59E0B",
            arrow_start=np.array([4.95, 1.75, 0]),
            arrow_end=np.array([3.70, 1.75, 0]),
            tag_text="Actuator",
        )
        self.wait(2.8)
        self.clear_callout()

        # =====================================================================
        # ACT 5: 1N5408 Flyback Diode (Parallel Protection)
        # =====================================================================
        diode_group, diode_cat, diode_ano = self.build_diode(
            center=np.array([4.85, 1.75, 0])
        )
        diode_label = Text(
            "1N5408\nDiode",
            font=UI_FONT,
            font_size=19,
            color=TEXT_PRIMARY,
            line_spacing=1.1,
        ).move_to(np.array([5.98, 1.75, 0]))

        junc_top = Dot(np.array([3.10, psu_plus[1], 0]), radius=0.06, color=WIRE_12V, z_index=3)
        junc_bot = Dot(np.array([3.10, 0.92, 0]), radius=0.06, color=WIRE_12V, z_index=3)

        wire_diode_top = self.make_wire(
            [
                np.array([3.10, psu_plus[1], 0]),
                np.array([4.85, psu_plus[1], 0]),
                diode_cat,
            ],
            color=WIRE_12V,
        )
        wire_coil_bot_stub = self.make_wire(
            [coil_bot, np.array([3.10, 0.92, 0])],
            color=WIRE_12V,
        )
        wire_diode_bot = self.make_wire(
            [
                np.array([3.10, 0.92, 0]),
                np.array([4.85, 0.92, 0]),
                diode_ano,
            ],
            color=WIRE_12V,
        )

        self.play(Create(diode_group), FadeIn(diode_label, shift=RIGHT * 0.15), run_time=1.0)
        self.play(
            FadeIn(junc_top),
            Create(wire_diode_top),
            Create(wire_coil_bot_stub),
            FadeIn(junc_bot),
            Create(wire_diode_bot),
            run_time=1.1,
        )

        self.show_role(
            title_text="4. 1N5408 Flyback Diode",
            desc_text="",
            accent=WIRE_12V,
            arrow_start=np.array([4.85, 0.08, 0]),
            arrow_end=np.array([4.85, 0.82, 0]),
            tag_text="Spike Guard",
        )

        flyback_loop = self.make_wire(
            [
                np.array([3.10, 0.92, 0]),
                np.array([4.85, 0.92, 0]),
                np.array([4.85, psu_plus[1], 0]),
                np.array([3.10, psu_plus[1], 0]),
                np.array([3.10, 0.92, 0]),
            ],
            color=ACCENT_GOLD,
            stroke_width=4.5,
        )
        self.play(ShowPassingFlash(flyback_loop, time_width=0.55), run_time=1.2)
        self.wait(3.8)
        self.clear_callout()

        # Log exact handover time for Speaker 2 (Ali Sayed)
        print(f"=== SPEAKER2_START_TIME: {self.renderer.time:.3f} ===")
        self.flash_speaker_badge("Ali Sayed", accent=WIRE_SIG)

        # =====================================================================
        # ACT 6: IRLZ44Z Logic-Level MOSFET + Drain/Source Interconnects (~13.9s)
        # =====================================================================
        mosfet_group, mos_d, mos_g, mos_s = self.build_mosfet(
            center=np.array([3.10, -0.08, 0])
        )
        mosfet_label = Text(
            "IRLZ44Z\nMOSFET",
            font=UI_FONT,
            font_size=19,
            color=TEXT_PRIMARY,
            line_spacing=1.1,
        ).move_to(np.array([4.78, -0.08, 0]))

        wire_drain = self.make_wire(
            [np.array([3.10, 0.92, 0]), mos_d],
            color=WIRE_12V,
        )
        wire_source_gnd = self.make_wire(
            [
                mos_s,
                np.array([3.10, -1.10, 0]),
                np.array([1.35, -1.10, 0]),
                np.array([1.35, -2.72, 0]),
                np.array([-1.55, -2.72, 0]),
            ],
            color=WIRE_GND,
        )
        junc_gnd_com = Dot(np.array([-1.55, -2.72, 0]), radius=0.06, color=WIRE_GND, z_index=3)

        self.play(Create(mosfet_group), FadeIn(mosfet_label, shift=RIGHT * 0.15), run_time=1.3)
        self.play(
            Create(wire_drain),
            Create(wire_source_gnd),
            FadeIn(junc_gnd_com),
            run_time=1.4,
        )
        self.pulse_wire(wire_drain, "#F87171", run_time=0.8)
        self.pulse_wire(wire_source_gnd, "#0284C7", run_time=0.9)

        self.show_role(
            title_text="5. IRLZ44Z Logic-Level MOSFET",
            desc_text="",
            accent=ACCENT_VIOLET,
            arrow_start=np.array([0.85, -0.08, 0]),
            arrow_end=np.array([2.20, -0.08, 0]),
            tag_text="PWM Switch",
        )
        self.wait(4.8)
        self.clear_callout()

        # =====================================================================
        # ACT 7: 220 Ω & 10k Ω Gate Drive Resistors + PWM Interconnect (~13.3s)
        # =====================================================================
        r220_zig, r220_lbl, r220_l, r220_r = self.build_resistor(
            center=np.array([0.15, -0.08, 0]),
            length=1.04,
            vertical=False,
            label_text="220 Ω",
            label_dir=UP,
        )
        r10k_zig, r10k_lbl, r10k_t, r10k_b = self.build_resistor(
            center=np.array([1.35, -0.59, 0]),
            length=0.62,
            vertical=True,
            label_text="10k Ω",
            label_dir=LEFT,
        )

        wire_pwm_in = self.make_wire(
            [
                pins["PWM"],
                np.array([pins["PWM"][0], 1.28, 0]),
                np.array([-0.85, 1.28, 0]),
                np.array([-0.85, -0.08, 0]),
                r220_l,
            ],
            color=WIRE_PWM,
        )
        wire_gate = self.make_wire(
            [r220_r, np.array([1.35, -0.08, 0]), mos_g],
            color=WIRE_GND,
        )
        wire_r10k_top = self.make_wire(
            [np.array([1.35, -0.08, 0]), r10k_t],
            color=WIRE_GND,
        )
        wire_r10k_bot = self.make_wire(
            [r10k_b, np.array([1.35, -1.10, 0])],
            color=WIRE_GND,
        )
        junc_gate = Dot(np.array([1.35, -0.08, 0]), radius=0.06, color=WIRE_GND, z_index=3)
        junc_r10k_gnd = Dot(np.array([1.35, -1.10, 0]), radius=0.06, color=WIRE_GND, z_index=3)

        self.play(
            Create(wire_pwm_in),
            FadeIn(pin_labels["PWM"]),
            Create(r220_zig),
            FadeIn(r220_lbl, shift=UP * 0.1),
            run_time=1.4,
        )
        self.play(
            Create(wire_gate),
            FadeIn(junc_gate),
            Create(wire_r10k_top),
            Create(r10k_zig),
            FadeIn(r10k_lbl, shift=LEFT * 0.1),
            Create(wire_r10k_bot),
            FadeIn(junc_r10k_gnd),
            run_time=1.4,
        )

        pwm_full_pulse = self.make_wire(
            [
                pins["PWM"],
                np.array([pins["PWM"][0], 1.28, 0]),
                np.array([-0.85, 1.28, 0]),
                np.array([-0.85, -0.08, 0]),
                r220_l,
                r220_r,
                mos_g,
            ],
            color="#22C55E",
            stroke_width=6,
        )
        self.play(ShowPassingFlash(pwm_full_pulse, time_width=0.45), run_time=1.2)

        self.show_role(
            title_text="6. 220 Ω & 10k Ω Gate Resistors",
            desc_text="",
            accent=WIRE_PWM,
            arrow_start=np.array([0.05, 1.15, 0]),
            arrow_end=np.array([0.05, 0.52, 0]),
            tag_text="Gate Drive",
        )
        self.wait(8.3)
        self.clear_callout()

        # =====================================================================
        # ACT 8 & 9: SS49E Linear Hall Sensor + N35 Magnet (~16.0s)
        # =====================================================================
        hall_group, hall_vcc, hall_gnd, hall_out = self.build_hall_sensor(
            center=np.array([3.55, -1.72, 0])
        )
        hall_label = Text(
            "SS49E\nHall Sensor",
            font=UI_FONT,
            font_size=18,
            color=TEXT_PRIMARY,
            line_spacing=1.1,
        ).move_to(np.array([5.22, -1.72, 0]))

        wire_5v = self.make_wire(
            [
                pins["5V"],
                np.array([pins["5V"][0], -2.44, 0]),
                np.array([0.85, -2.44, 0]),
                np.array([0.85, hall_vcc[1], 0]),
                hall_vcc,
            ],
            color=WIRE_5V,
        )
        wire_hall_gnd = self.make_wire(
            [np.array([1.35, hall_gnd[1], 0]), hall_gnd],
            color=WIRE_GND,
        )
        junc_hall_gnd = Dot(
            np.array([1.35, hall_gnd[1], 0]), radius=0.06, color=WIRE_GND, z_index=3
        )
        wire_sig = self.make_wire(
            [
                hall_out,
                np.array([2.15, hall_out[1], 0]),
                np.array([2.15, -2.16, 0]),
                np.array([pins["A0"][0], -2.16, 0]),
                pins["A0"],
            ],
            color=WIRE_SIG,
        )

        self.play(
            FadeIn(hall_group, shift=LEFT * 0.3),
            FadeIn(hall_label, shift=RIGHT * 0.15),
            run_time=1.2,
        )
        self.play(
            Create(wire_5v),
            FadeIn(pin_labels["5V"]),
            FadeIn(junc_hall_gnd),
            Create(wire_hall_gnd),
            run_time=1.3,
        )
        self.play(
            Create(wire_sig),
            FadeIn(pin_labels["A0"]),
            run_time=1.2,
        )
        self.pulse_wire(wire_sig, "#14B8A6", run_time=1.0)

        self.show_role(
            title_text="7. SS49E Linear Hall-Effect Sensor",
            desc_text="",
            accent=WIRE_SIG,
            arrow_start=np.array([3.55, -2.56, 0]),
            arrow_end=np.array([3.55, -2.18, 0]),
            tag_text="Feedback",
        )
        self.wait(3.8)
        self.clear_callout()

        magnet_group = self.build_magnet(center=np.array([3.55, -2.74, 0]))
        magnet_label = Text(
            "N35 Neodymium\nMagnet",
            font=UI_FONT,
            font_size=18,
            color=TEXT_PRIMARY,
            line_spacing=1.1,
        ).move_to(np.array([5.38, -2.62, 0]))

        field_lines = self.build_magnetic_field_lines(
            coil_center=np.array([3.10, 1.75, 0]),
            gap_top=np.array([3.55, -2.12, 0]),
            gap_bot=np.array([3.55, -2.42, 0]),
        )

        self.play(
            FadeIn(magnet_group, shift=UP * 0.12),
            FadeIn(magnet_label, shift=RIGHT * 0.15),
            run_time=1.1,
        )
        self.play(
            magnet_group.animate.shift(UP * 0.12),
            FadeIn(field_lines),
            run_time=1.2,
            rate_func=smooth,
        )

        self.show_role(
            title_text="8. N35 Neodymium Magnet",
            desc_text="",
            accent=FLUX_COLOR,
            arrow_start=np.array([2.45, -2.62, 0]),
            arrow_end=np.array([3.00, -2.62, 0]),
            tag_text="Payload",
        )
        self.wait(3.6)
        self.clear_callout()

        # =====================================================================
        # ACT 10: Grand Finale — Live Closed-Loop Control Demo (~9.8s)
        # =====================================================================
        power_path_pulse = self.make_wire(
            [
                psu_plus,
                np.array([3.10, psu_plus[1], 0]),
                coil_top,
                coil_bot,
                mos_d,
                mos_s,
                np.array([3.10, -1.10, 0]),
                np.array([1.35, -1.10, 0]),
                np.array([1.35, -2.72, 0]),
                np.array([-1.55, -2.72, 0]),
                np.array([-1.55, psu_com[1], 0]),
                psu_com,
            ],
            color="#EF4444",
            stroke_width=5.5,
        )

        for _ in range(5):
            self.play(
                magnet_group.animate.shift(UP * 0.06),
                field_lines.animate.set_stroke(opacity=0.90),
                ShowPassingFlash(
                    wire_sig.copy().set_color("#14B8A6").set_stroke(width=6),
                    time_width=0.45,
                ),
                run_time=0.9,
                rate_func=smooth,
            )
            self.play(
                ShowPassingFlash(pwm_full_pulse.copy(), time_width=0.45),
                ShowPassingFlash(power_path_pulse.copy(), time_width=0.35),
                magnet_group.animate.shift(DOWN * 0.06),
                field_lines.animate.set_stroke(opacity=0.40),
                run_time=0.95,
                rate_func=smooth,
            )

        self.wait(0.8)

    # =========================================================================
    # Helper: Minimal Speaker Name Pill (Fades In & Out Briefly at Bottom)
    # =========================================================================
    def flash_speaker_badge(self, speaker_name, accent=FLUX_COLOR):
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

    # =========================================================================
    # Helper: Callout Arrow & Component Tag Pill (No Bottom Explainer Banner)
    # =========================================================================
    def show_role(
        self,
        title_text,
        desc_text,
        accent=ACCENT_GOLD,
        arrow_start=None,
        arrow_end=None,
        tag_text=None,
    ):
        anims = []
        if self.active_callout is not None:
            anims.append(FadeOut(self.active_callout))
            self.active_callout = None

        new_callout = None
        if arrow_start is not None and arrow_end is not None:
            arrow = Arrow(
                arrow_start,
                arrow_end,
                buff=0.03,
                color=accent,
                stroke_width=3.8,
                max_tip_length_to_length_ratio=0.28,
            ).set_z_index(10)
            if tag_text:
                pill_text = Text(
                    tag_text, font=UI_FONT, font_size=13, weight=BOLD, color="#FFFFFF"
                )
                pill_bg = RoundedRectangle(
                    corner_radius=0.09,
                    width=pill_text.width + 0.22,
                    height=pill_text.height + 0.13,
                    fill_color=accent,
                    fill_opacity=1.0,
                    stroke_width=0,
                )
                pill = VGroup(pill_bg, pill_text).set_z_index(10)
                direction = arrow_start - arrow_end
                if abs(direction[0]) >= abs(direction[1]):
                    pill.next_to(
                        arrow_start,
                        RIGHT if direction[0] > 0 else LEFT,
                        buff=0.06,
                    )
                else:
                    pill.next_to(
                        arrow_start,
                        UP if direction[1] > 0 else DOWN,
                        buff=0.06,
                    )
                new_callout = VGroup(arrow, pill)
            else:
                new_callout = arrow

            anims.append(GrowArrow(arrow))
            if tag_text:
                anims.append(FadeIn(pill, scale=0.85))

        if anims:
            self.play(*anims, run_time=0.55)
        self.active_callout = new_callout

    def clear_callout(self):
        if self.active_callout is not None:
            self.play(FadeOut(self.active_callout), run_time=0.35)
            self.active_callout = None

    # =========================================================================
    # Helper: Wire & Signal Pulse Utilities
    # =========================================================================
    def make_wire(self, points, color=WHITE, stroke_width=3.2):
        wire = VMobject(color=color, stroke_width=stroke_width, z_index=1)
        wire.set_points_as_corners(points)
        return wire

    def pulse_wire(self, wire, flash_color=WHITE, run_time=0.75):
        self.play(
            ShowPassingFlash(
                wire.copy().set_color(flash_color).set_stroke(width=6.0).set_z_index(4),
                time_width=0.45,
            ),
            run_time=run_time,
        )

    # =========================================================================
    # Component Builders
    # =========================================================================
    def build_arduino(self, center):
        script_dir = Path(__file__).resolve().parent
        candidates = [
            script_dir / "ArduinoUno.svg",
            Path.cwd() / "ArduinoUno.svg",
        ]
        svg_path = next((p for p in candidates if p.is_file()), None)
        if svg_path is None:
            raise FileNotFoundError(
                "Could not find 'ArduinoUno.svg'. Place 'ArduinoUno.svg' next to "
                f"this script ({script_dir}) or in your working directory ({Path.cwd()})."
            )

        board = SVGMobject(str(svg_path))
        board.set(width=3.50)
        board.move_to(center)
        board.set_z_index(2)

        x_min = board.get_left()[0]
        y_min = board.get_bottom()[1]
        y_max = board.get_top()[1]
        w = board.width
        h = board.height

        pins = {
            "PWM": np.array([x_min + 0.805 * w, y_min + 0.915 * h, 0]),
            "5V": np.array([x_min + 0.575 * w, y_min + 0.085 * h, 0]),
            "GND": np.array([x_min + 0.640 * w, y_min + 0.085 * h, 0]),
            "A0": np.array([x_min + 0.748 * w, y_min + 0.085 * h, 0]),
        }

        pin_dots = VGroup(
            Dot(pins["PWM"], radius=0.042, color=WIRE_PWM),
            Dot(pins["5V"], radius=0.042, color=WIRE_5V),
            Dot(pins["GND"], radius=0.042, color=WIRE_GND),
            Dot(pins["A0"], radius=0.042, color=WIRE_SIG),
        ).set_z_index(3)

        def make_tag(text_str, col, pos):
            txt = Text(text_str, font=UI_FONT, font_size=12, weight=BOLD, color=col)
            bg = RoundedRectangle(
                corner_radius=0.04,
                width=txt.width + 0.10,
                height=txt.height + 0.06,
                fill_color=BG_COLOR,
                fill_opacity=0.95,
                stroke_color=col,
                stroke_width=1.1,
            )
            return VGroup(bg, txt).move_to(pos).set_z_index(3)

        pin_labels = {
            "PWM": make_tag("PWM", WIRE_PWM, np.array([pins["PWM"][0] - 0.44, y_max + 0.18, 0])),
            "5V": make_tag("5V", WIRE_5V, np.array([pins["5V"][0] - 0.34, y_min - 0.24, 0])),
            "GND": make_tag("GND", WIRE_GND, np.array([pins["GND"][0] - 0.52, -2.72, 0])),
            "A0": make_tag("A0", WIRE_SIG, np.array([pins["A0"][0] + 0.34, y_min - 0.24, 0])),
        }

        return board, pin_dots, pin_labels, pins

    def build_power_supply(self, center):
        box = RoundedRectangle(
            corner_radius=0.08,
            width=2.60,
            height=1.00,
            fill_color=CARD_BG,
            fill_opacity=1.0,
            stroke_color=TEXT_PRIMARY,
            stroke_width=2.2,
        ).move_to(center)

        title = Text(
            "24V DC\nPower Supply",
            font=UI_FONT,
            font_size=18,
            weight=BOLD,
            color=TEXT_PRIMARY,
            line_spacing=1.1,
        ).move_to(center + LEFT * 0.34)

        plus_pos = np.array([box.get_right()[0], center[1] + 0.25, 0])
        com_pos = np.array([box.get_right()[0], center[1] - 0.25, 0])

        t_plus = Text("+V", font=UI_FONT, font_size=16, weight=BOLD, color=WIRE_12V).next_to(
            plus_pos, LEFT, buff=0.11
        )
        t_com = Text("COM", font=UI_FONT, font_size=15, weight=BOLD, color=WIRE_GND).next_to(
            com_pos, LEFT, buff=0.09
        )

        pad_plus = Dot(plus_pos, radius=0.052, color=WIRE_12V)
        pad_com = Dot(com_pos, radius=0.052, color=WIRE_GND)

        group = VGroup(box, title, t_plus, t_com, pad_plus, pad_com).set_z_index(2)
        return group, plus_pos, com_pos

    def build_coil(self, center):
        core = Rectangle(
            width=0.58,
            height=0.92,
            fill_color="#334155",
            fill_opacity=1.0,
            stroke_color="#94A3B8",
            stroke_width=1.4,
        ).move_to(center)

        top_flange = RoundedRectangle(
            corner_radius=0.03,
            width=0.84,
            height=0.10,
            fill_color="#94A3B8",
            fill_opacity=1.0,
            stroke_color="#E2E8F0",
            stroke_width=1.2,
        ).move_to(center + UP * 0.49)

        bot_flange = top_flange.copy().move_to(center + DOWN * 0.49)

        windings = VGroup()
        n_turns = 9
        for i in range(n_turns):
            y_off = np.linspace(0.38, -0.38, n_turns)[i]
            turn = RoundedRectangle(
                corner_radius=0.04,
                width=0.68,
                height=0.088,
                fill_color="#D97706",
                fill_opacity=1.0,
                stroke_color="#92400E",
                stroke_width=1.2,
            ).move_to(center + UP * y_off)
            turn.rotate(-0.07)
            highlight = Line(
                LEFT * 0.22, RIGHT * 0.22, color="#FDE68A", stroke_width=1.4
            ).move_to(turn.get_center() + UP * 0.015).rotate(-0.07)
            windings.add(VGroup(turn, highlight))

        coil_top = center + UP * 0.54
        coil_bot = center + DOWN * 0.54

        group = VGroup(core, *windings, top_flange, bot_flange).set_z_index(2)
        return group, coil_top, coil_bot

    def build_diode(self, center):
        tri = Polygon(
            center + UP * 0.18,
            center + DOWN * 0.16 + LEFT * 0.20,
            center + DOWN * 0.16 + RIGHT * 0.20,
            fill_color=TEXT_PRIMARY,
            fill_opacity=1.0,
            stroke_color=TEXT_PRIMARY,
            stroke_width=2,
        )
        bar = Line(
            center + UP * 0.18 + LEFT * 0.21,
            center + UP * 0.18 + RIGHT * 0.21,
            color=TEXT_PRIMARY,
            stroke_width=4.2,
        )
        lead_top = Line(center + UP * 0.18, center + UP * 0.34, color=WIRE_12V, stroke_width=3.2)
        lead_bot = Line(center + DOWN * 0.16, center + DOWN * 0.34, color=WIRE_12V, stroke_width=3.2)

        group = VGroup(lead_top, lead_bot, tri, bar).set_z_index(2)
        return group, center + UP * 0.34, center + DOWN * 0.34

    def build_mosfet(self, center):
        cx, cy, _ = center
        sym_col = TEXT_PRIMARY
        sw = 3.0

        gate_pt = np.array([cx - 0.75, cy, 0])
        gate_lead = Line(gate_pt, np.array([cx - 0.38, cy, 0]), color=sym_col, stroke_width=sw)
        gate_plate = Line(
            np.array([cx - 0.38, cy + 0.30, 0]),
            np.array([cx - 0.38, cy - 0.30, 0]),
            color=sym_col,
            stroke_width=sw + 0.8,
        )

        ch_x = cx - 0.25
        ch_top = Line(np.array([ch_x, cy + 0.32, 0]), np.array([ch_x, cy + 0.16, 0]), color=sym_col, stroke_width=sw + 0.8)
        ch_mid = Line(np.array([ch_x, cy + 0.08, 0]), np.array([ch_x, cy - 0.08, 0]), color=sym_col, stroke_width=sw + 0.8)
        ch_bot = Line(np.array([ch_x, cy - 0.16, 0]), np.array([ch_x, cy - 0.32, 0]), color=sym_col, stroke_width=sw + 0.8)

        drain_pt = np.array([cx, cy + 0.50, 0])
        drain_line = self.make_wire(
            [np.array([ch_x, cy + 0.24, 0]), np.array([cx, cy + 0.24, 0]), drain_pt],
            color=sym_col,
            stroke_width=sw,
        )

        source_pt = np.array([cx, cy - 0.50, 0])
        source_line = self.make_wire(
            [np.array([ch_x, cy - 0.24, 0]), np.array([cx, cy - 0.24, 0]), source_pt],
            color=sym_col,
            stroke_width=sw,
        )

        body_line = self.make_wire(
            [np.array([ch_x, cy, 0]), np.array([cx, cy, 0]), np.array([cx, cy - 0.24, 0])],
            color=sym_col,
            stroke_width=sw,
        )
        arrow_head = Polygon(
            np.array([ch_x + 0.02, cy, 0]),
            np.array([ch_x + 0.15, cy + 0.07, 0]),
            np.array([ch_x + 0.15, cy - 0.07, 0]),
            fill_color=sym_col,
            fill_opacity=1.0,
            stroke_width=0,
        )

        bd_x = cx + 0.24
        bd_wires = self.make_wire(
            [
                np.array([cx, cy - 0.24, 0]),
                np.array([bd_x, cy - 0.24, 0]),
                np.array([bd_x, cy + 0.24, 0]),
                np.array([cx, cy + 0.24, 0]),
            ],
            color=TEXT_MUTED,
            stroke_width=1.9,
        )
        bd_tri = Polygon(
            np.array([bd_x, cy + 0.07, 0]),
            np.array([bd_x - 0.08, cy - 0.07, 0]),
            np.array([bd_x + 0.08, cy - 0.07, 0]),
            fill_color=TEXT_MUTED,
            fill_opacity=1.0,
            stroke_width=0,
        )
        bd_bar = Line(
            np.array([bd_x - 0.09, cy + 0.07, 0]),
            np.array([bd_x + 0.09, cy + 0.07, 0]),
            color=TEXT_MUTED,
            stroke_width=2.0,
        )

        lbl_d = Text("D", font=UI_FONT, font_size=16, weight=BOLD, color=WIRE_12V).move_to(np.array([cx + 0.22, cy + 0.44, 0]))
        lbl_g = Text("G", font=UI_FONT, font_size=16, weight=BOLD, color=WIRE_PWM).move_to(np.array([cx - 0.60, cy + 0.22, 0]))
        lbl_s = Text("S", font=UI_FONT, font_size=16, weight=BOLD, color=WIRE_GND).move_to(np.array([cx + 0.22, cy - 0.44, 0]))

        group = VGroup(
            gate_lead, gate_plate, ch_top, ch_mid, ch_bot,
            drain_line, source_line, body_line, arrow_head,
            bd_wires, bd_tri, bd_bar, lbl_d, lbl_g, lbl_s,
        ).set_z_index(2)
        return group, drain_pt, gate_pt, source_pt

    def build_resistor(self, center, length=1.04, vertical=False, label_text="220 Ω", label_dir=UP):
        n_peaks = 6
        stub = length * 0.16
        zig_len = length - 2 * stub
        amp = 0.12 if not vertical else 0.10

        pts = [np.array([-length / 2, 0, 0]), np.array([-length / 2 + stub, 0, 0])]
        step = zig_len / n_peaks
        for i in range(n_peaks):
            x_mid = -length / 2 + stub + (i + 0.5) * step
            y_mid = amp if i % 2 == 0 else -amp
            pts.append(np.array([x_mid, y_mid, 0]))
        pts.append(np.array([length / 2 - stub, 0, 0]))
        pts.append(np.array([length / 2, 0, 0]))

        zigzag = VMobject(color=TEXT_PRIMARY, stroke_width=3.0, z_index=2)
        zigzag.set_points_as_corners(pts)
        if vertical:
            zigzag.rotate(PI / 2)
        zigzag.move_to(center)

        label = Text(label_text, font=UI_FONT, font_size=18, weight=BOLD, color=ACCENT_GOLD)
        label.next_to(zigzag, label_dir, buff=0.14).set_z_index(2)

        if vertical:
            p1 = center + UP * (length / 2)
            p2 = center + DOWN * (length / 2)
        else:
            p1 = center + LEFT * (length / 2)
            p2 = center + RIGHT * (length / 2)

        return zigzag, label, p1, p2

    def build_hall_sensor(self, center):
        body = RoundedRectangle(
            corner_radius=0.06,
            width=1.16,
            height=0.76,
            fill_color=CARD_BG,
            fill_opacity=1.0,
            stroke_color="#9CA3AF",
            stroke_width=2.0,
        ).move_to(center)

        ic_x = center[0] + 0.30
        ic_y = center[1]
        icon_line = Line(np.array([ic_x, ic_y + 0.24, 0]), np.array([ic_x, ic_y - 0.24, 0]), color="#6B7280", stroke_width=1.8)
        icon_tri = Polygon(
            np.array([ic_x, ic_y + 0.08, 0]),
            np.array([ic_x - 0.10, ic_y - 0.09, 0]),
            np.array([ic_x + 0.10, ic_y - 0.09, 0]),
            stroke_color="#9CA3AF",
            stroke_width=1.6,
            fill_opacity=0,
        )
        icon_bar = Line(np.array([ic_x - 0.10, ic_y + 0.09, 0]), np.array([ic_x + 0.10, ic_y + 0.09, 0]), color="#9CA3AF", stroke_width=1.8)

        left_x = body.get_left()[0]
        vcc_pt = np.array([left_x, center[1] + 0.24, 0])
        gnd_pt = np.array([left_x, center[1], 0])
        out_pt = np.array([left_x, center[1] - 0.24, 0])

        t_vcc = Text("VCC", font=UI_FONT, font_size=12, weight=BOLD, color=WIRE_5V).next_to(vcc_pt, RIGHT, buff=0.09)
        t_gnd = Text("GND", font=UI_FONT, font_size=12, weight=BOLD, color=WIRE_GND).next_to(gnd_pt, RIGHT, buff=0.09)
        t_out = Text("OUT", font=UI_FONT, font_size=12, weight=BOLD, color=WIRE_SIG).next_to(out_pt, RIGHT, buff=0.09)

        pads = VGroup(
            Dot(vcc_pt, radius=0.044, color=WIRE_5V),
            Dot(gnd_pt, radius=0.044, color=WIRE_GND),
            Dot(out_pt, radius=0.044, color=WIRE_SIG),
        )

        group = VGroup(body, icon_line, icon_tri, icon_bar, t_vcc, t_gnd, t_out, pads).set_z_index(2)
        return group, vcc_pt, gnd_pt, out_pt

    def build_magnet(self, center):
        w, h = 0.94, 0.26
        thickness = 0.16

        bottom_ellipse = Ellipse(
            width=w,
            height=h,
            fill_color="#64748B",
            fill_opacity=1.0,
            stroke_color="#CBD5E1",
            stroke_width=1.8,
        ).move_to(center + DOWN * (thickness / 2))

        side_rect = Rectangle(
            width=w,
            height=thickness,
            fill_color="#64748B",
            fill_opacity=1.0,
            stroke_width=0,
        ).move_to(center)

        left_edge = Line(
            center + LEFT * (w / 2) + UP * (thickness / 2),
            center + LEFT * (w / 2) + DOWN * (thickness / 2),
            color="#CBD5E1",
            stroke_width=1.8,
        )
        right_edge = Line(
            center + RIGHT * (w / 2) + UP * (thickness / 2),
            center + RIGHT * (w / 2) + DOWN * (thickness / 2),
            color="#CBD5E1",
            stroke_width=1.8,
        )

        top_ellipse = Ellipse(
            width=w,
            height=h,
            fill_color="#E2E8F0",
            fill_opacity=1.0,
            stroke_color="#475569",
            stroke_width=1.8,
        ).move_to(center + UP * (thickness / 2))

        inner_hole = Ellipse(
            width=w * 0.45,
            height=h * 0.45,
            fill_color="#1E293B",
            fill_opacity=1.0,
            stroke_color="#94A3B8",
            stroke_width=1.4,
        ).move_to(center + UP * (thickness / 2))

        return VGroup(bottom_ellipse, side_rect, left_edge, right_edge, top_ellipse, inner_hole).set_z_index(2)

    def build_magnetic_field_lines(self, coil_center, gap_top, gap_bot):
        lines = VGroup()

        for side in [-1, 1]:
            for spread in [0.46, 0.62]:
                curve = CubicBezier(
                    coil_center + UP * 0.56 + RIGHT * (side * 0.14),
                    coil_center + UP * 0.68 + RIGHT * (side * spread),
                    coil_center + DOWN * 0.68 + RIGHT * (side * spread),
                    coil_center + DOWN * 0.56 + RIGHT * (side * 0.14),
                    color=FLUX_COLOR,
                    stroke_width=1.8,
                    stroke_opacity=0.55,
                )
                lines.add(DashedVMobject(curve, num_dashes=12))

        for dx in [-0.22, 0.0, 0.22]:
            seg = DashedLine(
                gap_top + RIGHT * dx,
                gap_bot + RIGHT * dx,
                dash_length=0.05,
                color=FLUX_COLOR,
                stroke_width=1.8,
                stroke_opacity=0.60,
            )
            lines.add(seg)

        return lines.set_z_index(1)