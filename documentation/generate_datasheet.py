from pathlib import Path
import base64
import math
import subprocess

OUT_DIR = Path(r"c:\Users\top\Desktop\MagLev_Henkesh_finall\Maglev_Simulink\Report")
FIG_DIR = Path(r"c:\Users\top\Desktop\MagLev_Henkesh_finall\Maglev_Simulink\report_figures")
HTML_PATH = OUT_DIR / "Maglev_System_Datasheet.html"
PDF_PATH = OUT_DIR / "Maglev_System_Datasheet.pdf"

COS30 = math.cos(math.radians(30))
SIN30 = math.sin(math.radians(30))


def img_to_data_uri(path: Path) -> str:
    ext = path.suffix.lower().lstrip(".")
    mime = "image/jpeg" if ext in ("jpg", "jpeg") else "image/png"
    b64 = base64.b64encode(path.read_bytes()).decode("ascii")
    return f"data:{mime};base64,{b64}"


def iso(x, y, z, ox=0.0, oy=0.0, s=1.0):
    px = ox + (x - y) * COS30 * s
    py = oy + ((x + y) * SIN30 - z) * s
    return px, py


def iso_poly(pts3d, ox, oy, s, fill="#FFFFFF", stroke="#0B1F4B", sw=0.95):
    pts_str = " ".join(f"{iso(x,y,z,ox,oy,s)[0]:.1f},{iso(x,y,z,ox,oy,s)[1]:.1f}" for x, y, z in pts3d)
    return f'<polygon points="{pts_str}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}" stroke-linejoin="round"/>'


def iso_box(x0, y0, z0, dx, dy, dz, ox, oy, s, f_top="#F8FAFC", f_left="#E2E8F0", f_right="#CBD5E1", stroke="#0B1F4B", sw=0.95):
    x1, y1, z1 = x0 + dx, y0 + dy, z0 + dz
    top = [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    right = [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)]
    left = [(x0, y1, z0), (x1, y1, z0), (x1, y1, z1), (x0, y1, z1)]
    return (
        iso_poly(left, ox, oy, s, fill=f_left, stroke=stroke, sw=sw)
        + iso_poly(right, ox, oy, s, fill=f_right, stroke=stroke, sw=sw)
        + iso_poly(top, ox, oy, s, fill=f_top, stroke=stroke, sw=sw)
    )


def iso_prism(poly_xz, y0, dy, ox, oy, s, f_front="#CBD5E1", f_top="#E2E8F0", stroke="#0B1F4B", sw=0.95):
    y1 = y0 + dy
    front = [(x, y1, z) for (x, z) in poly_xz]
    out = []
    n = len(poly_xz)
    for i in range(n):
        xA, zA = poly_xz[i]
        xB, zB = poly_xz[(i + 1) % n]
        quad = [(xA, y0, zA), (xB, y0, zB), (xB, y1, zB), (xA, y1, zA)]
        out.append(iso_poly(quad, ox, oy, s, fill=f_top, stroke=stroke, sw=sw))
    out.append(iso_poly(front, ox, oy, s, fill=f_front, stroke=stroke, sw=sw))
    return "".join(out)


def iso_cylinder(cx, cy, z0, dz, r, ox, oy, s, fill_side="#E2E8F0", fill_top="#F8FAFC", stroke="#0B1F4B", sw=0.95):
    n = 32
    top_pts, bot_pts = [], []
    for k in range(n):
        ang = 2 * math.pi * k / n
        top_pts.append(iso(cx + r * math.cos(ang), cy + r * math.sin(ang), z0 + dz, ox, oy, s))
        bot_pts.append(iso(cx + r * math.cos(ang), cy + r * math.sin(ang), z0, ox, oy, s))
    i_min = min(range(n), key=lambda i: top_pts[i][0])
    i_max = max(range(n), key=lambda i: top_pts[i][0])
    arc_a, arc_b = [], []
    i = i_min
    while True:
        arc_a.append(bot_pts[i])
        if i == i_max:
            break
        i = (i + 1) % n
    i = i_min
    while True:
        arc_b.append(bot_pts[i])
        if i == i_max:
            break
        i = (i - 1) % n
    front_bot = arc_a if sum(p[1] for p in arc_a) / len(arc_a) > sum(p[1] for p in arc_b) / len(arc_b) else arc_b
    body_str = " ".join(f"{x:.1f},{y:.1f}" for x, y in ([top_pts[i_min]] + front_bot + [top_pts[i_max]]))
    top_str = " ".join(f"{x:.1f},{y:.1f}" for x, y in top_pts)
    return (
        f'<polygon points="{body_str}" fill="{fill_side}" stroke="{stroke}" stroke-width="{sw}" stroke-linejoin="round"/>'
        f'<polygon points="{top_str}" fill="{fill_top}" stroke="{stroke}" stroke-width="{sw}" stroke-linejoin="round"/>'
    )


def build_mini_block_diagram_svg():
    return """
    <svg viewBox="0 0 540 105" width="100%" xmlns="http://www.w3.org/2000/svg" style="font-family: Segoe UI, Arial, sans-serif; display:block;">
      <defs>
        <marker id="ba" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="5.5" markerHeight="5.5" orient="auto">
          <path d="M 0 1.5 L 10 5 L 0 8.5 z" fill="#0B1F4B"/>
        </marker>
      </defs>
      <rect x="2" y="2" width="536" height="101" rx="5" fill="#F8FAFC" stroke="#CBD5E1" stroke-width="1.0"/>
      <!-- Setpoint -->
      <rect x="10" y="16" width="60" height="34" rx="4" fill="#EFF6FF" stroke="#1D4ED8" stroke-width="1.2"/>
      <text x="40" y="30" font-size="8.2" font-weight="800" fill="#0B1F4B" text-anchor="middle">SETPOINT</text>
      <text x="40" y="42" font-size="7.5" fill="#1D4ED8" font-weight="700" text-anchor="middle">81.5 cnt</text>
      <!-- Sum -->
      <circle cx="94" cy="33" r="10.5" fill="#FFFFFF" stroke="#0B1F4B" stroke-width="1.3"/>
      <text x="94" y="36.5" font-size="11" font-weight="800" fill="#0B1F4B" text-anchor="middle">Σ</text>
      <text x="79" y="28" font-size="8.5" font-weight="800" fill="#16A34A">+</text>
      <text x="87" y="54" font-size="10" font-weight="800" fill="#C81E1E">−</text>
      <!-- Arduino 2-DOF PID -->
      <rect x="122" y="11" width="104" height="44" rx="5" fill="#0B1F4B"/>
      <text x="174" y="26" font-size="8.5" font-weight="800" fill="#FFFFFF" text-anchor="middle">Arduino Uno (1 kHz)</text>
      <text x="174" y="38" font-size="7.3" fill="#93C5FD" text-anchor="middle">2-DOF PID + V_FF 8.8V</text>
      <text x="174" y="49" font-size="7.0" fill="#CBD5E1" text-anchor="middle">Kp=70 Ki=1 Kd=4 τf=16ms</text>
      <!-- MOSFET -->
      <rect x="246" y="11" width="90" height="44" rx="5" fill="#1D4ED8"/>
      <text x="291" y="26" font-size="8.5" font-weight="800" fill="#FFFFFF" text-anchor="middle">IRLZ44Z PWM</text>
      <text x="291" y="38" font-size="7.3" fill="#DBEAFE" text-anchor="middle">31.25 kHz Fast PWM</text>
      <text x="291" y="49" font-size="7.0" fill="#DBEAFE" text-anchor="middle">24V + 1N5408 Diode</text>
      <!-- Coil & Ball -->
      <rect x="356" y="11" width="102" height="44" rx="5" fill="#FFF7ED" stroke="#EA580C" stroke-width="1.4"/>
      <text x="407" y="26" font-size="8.5" font-weight="800" fill="#C2410C" text-anchor="middle">Coil &amp; N35 Sphere</text>
      <text x="407" y="38" font-size="7.3" fill="#0F172A" text-anchor="middle">50 Ω, τc=12.83 ms</text>
      <text x="407" y="49" font-size="7.0" fill="#475569" text-anchor="middle">20 g, b=0.045 N·s/m</text>
      <!-- Output -->
      <rect x="476" y="16" width="54" height="34" rx="4" fill="#F0FDF4" stroke="#15803D" stroke-width="1.2"/>
      <text x="503" y="30" font-size="8" font-weight="800" fill="#15803D" text-anchor="middle">GAP x(t)</text>
      <text x="503" y="42" font-size="7.5" fill="#0F172A" font-weight="700" text-anchor="middle">20 mm</text>
      <!-- Feedback -->
      <rect x="200" y="68" width="188" height="27" rx="4" fill="#EFF6FF" stroke="#1D4ED8" stroke-width="1.1"/>
      <text x="294" y="80" font-size="8" font-weight="800" fill="#0B1F4B" text-anchor="middle">SS49E Hall Sensor + 5-Pt Coil LUT</text>
      <text x="294" y="90" font-size="7" fill="#475569" text-anchor="middle">4× Synced ADC (A0) | Median-3 | coilScale=0.43</text>
      <!-- Arrows -->
      <line x1="70" y1="33" x2="82" y2="33" stroke="#0B1F4B" stroke-width="1.3" marker-end="url(#ba)"/>
      <line x1="105" y1="33" x2="120" y2="33" stroke="#0B1F4B" stroke-width="1.3" marker-end="url(#ba)"/>
      <line x1="226" y1="33" x2="244" y2="33" stroke="#0B1F4B" stroke-width="1.3" marker-end="url(#ba)"/>
      <line x1="336" y1="33" x2="354" y2="33" stroke="#0B1F4B" stroke-width="1.3" marker-end="url(#ba)"/>
      <line x1="458" y1="33" x2="474" y2="33" stroke="#0B1F4B" stroke-width="1.3" marker-end="url(#ba)"/>
      <polyline points="467,33 467,82 390,82" fill="none" stroke="#0B1F4B" stroke-width="1.2" marker-end="url(#ba)"/>
      <polyline points="200,82 94,82 94,45" fill="none" stroke="#0B1F4B" stroke-width="1.2" marker-end="url(#ba)"/>
    </svg>
    """


def build_compact_4view_svg():
    """High-precision 4-view engineering drawing styled in Suez University Engineering colors."""
    parts = []
    parts.append('<svg viewBox="0 0 540 770" width="100%" xmlns="http://www.w3.org/2000/svg" style="background:#FFFFFF; font-family: Segoe UI, Arial, sans-serif; display:block;">')
    parts.append("""
    <defs>
      <marker id="arr" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse">
        <path d="M 0 1.5 L 10 5 L 0 8.5 z" fill="#1D4ED8"/>
      </marker>
      <radialGradient id="spGrad" cx="35%" cy="30%" r="65%">
        <stop offset="0%" stop-color="#E2E8F0"/>
        <stop offset="55%" stop-color="#64748B"/>
        <stop offset="100%" stop-color="#0B1F4B"/>
      </radialGradient>
      <pattern id="bpGrid" width="20" height="20" patternUnits="userSpaceOnUse">
        <path d="M 20 0 L 0 0 0 20" fill="none" stroke="#EFF6FF" stroke-width="0.6"/>
      </pattern>
    </defs>
    """)

    # Subtle engineering blueprint grid background inside frame
    parts.append('<rect x="3" y="3" width="534" height="764" fill="url(#bpGrid)" stroke="#0B1F4B" stroke-width="1.8" rx="4"/>')
    parts.append('<rect x="3" y="3" width="534" height="25" fill="#0B1F4B" rx="3"/>')
    parts.append('<rect x="3" y="25" width="534" height="2.5" fill="#EA580C"/>')
    parts.append('<text x="14" y="19.5" font-size="10.2" font-weight="800" fill="#FFFFFF">MECHANICAL ASSEMBLY DRAWING (THIRD-ANGLE — mm)</text>')
    parts.append('<text x="526" y="19.5" font-size="8.8" font-weight="700" fill="#93C5FD" text-anchor="end">EPE342-DWG-001</text>')

    def dim_h(x1, x2, y, label, ey1=None, ey2=None):
        s = []
        if ey1 is not None:
            s.append(f'<line x1="{x1}" y1="{ey1}" x2="{x1}" y2="{y - 4 if ey1 > y else y + 4}" stroke="#64748B" stroke-width="0.65"/>')
        if ey2 is not None:
            s.append(f'<line x1="{x2}" y1="{ey2}" x2="{x2}" y2="{y - 4 if ey2 > y else y + 4}" stroke="#64748B" stroke-width="0.65"/>')
        s.append(f'<line x1="{x1+2}" y1="{y}" x2="{x2-2}" y2="{y}" stroke="#1D4ED8" stroke-width="0.9" marker-start="url(#arr)" marker-end="url(#arr)"/>')
        mx = (x1 + x2) / 2
        s.append(f'<rect x="{mx-17}" y="{y-5.5}" width="34" height="11" fill="#FFFFFF" rx="2"/>')
        s.append(f'<text x="{mx}" y="{y+3}" font-size="9" font-weight="800" fill="#1D4ED8" text-anchor="middle">{label}</text>')
        return "".join(s)

    def dim_v(x, y1, y2, label, ex1=None, ex2=None):
        s = []
        if ex1 is not None:
            s.append(f'<line x1="{ex1}" y1="{y1}" x2="{x - 4 if ex1 > x else x + 4}" y2="{y1}" stroke="#64748B" stroke-width="0.65"/>')
        if ex2 is not None:
            s.append(f'<line x1="{ex2}" y1="{y2}" x2="{x - 4 if ex2 > x else x + 4}" y2="{y2}" stroke="#64748B" stroke-width="0.65"/>')
        s.append(f'<line x1="{x}" y1="{y1+2}" x2="{x}" y2="{y2-2}" stroke="#1D4ED8" stroke-width="0.9" marker-start="url(#arr)" marker-end="url(#arr)"/>')
        my = (y1 + y2) / 2
        s.append(f'<rect x="{x-17}" y="{my-5.5}" width="34" height="11" fill="#FFFFFF" rx="2"/>')
        s.append(f'<text x="{x}" y="{my+3}" font-size="9" font-weight="800" fill="#1D4ED8" text-anchor="middle">{label}</text>')
        return "".join(s)

    sc = 0.89

    # --- 1. TOP PLAN VIEW ---
    fx0, ty0 = 56.0, 72.0
    parts.append(f'<text x="{fx0+120*sc:.1f}" y="49" font-size="10" font-weight="800" fill="#0B1F4B" text-anchor="middle">TOP VIEW (PLAN)</text>')
    parts.append(f'<rect x="{fx0}" y="{ty0}" width="{240*sc:.1f}" height="{150*sc:.1f}" fill="#FFFFFF" stroke="#0B1F4B" stroke-width="1.35"/>')
    cy_t = ty0 + 75 * sc
    parts.append(f'<line x1="{fx0-10}" y1="{cy_t:.1f}" x2="{fx0+240*sc+10:.1f}" y2="{cy_t:.1f}" stroke="#1D4ED8" stroke-width="0.65" stroke-dasharray="8,3,1.5,3"/>')
    parts.append(f'<rect x="{fx0+30*sc:.1f}" y="{ty0+42.5*sc:.1f}" width="{65*sc:.1f}" height="{15*sc:.1f}" fill="#E2E8F0" stroke="#0B1F4B" stroke-width="0.9"/>')
    parts.append(f'<rect x="{fx0+30*sc:.1f}" y="{ty0+92.5*sc:.1f}" width="{65*sc:.1f}" height="{15*sc:.1f}" fill="#E2E8F0" stroke="#0B1F4B" stroke-width="0.9"/>')
    cx_c = fx0 + 180 * sc
    parts.append(f'<circle cx="{cx_c:.1f}" cy="{cy_t:.1f}" r="{30*sc:.1f}" fill="none" stroke="#64748B" stroke-width="0.85" stroke-dasharray="4,2"/>')
    parts.append(f'<circle cx="{cx_c:.1f}" cy="{cy_t:.1f}" r="{26*sc:.1f}" fill="none" stroke="#64748B" stroke-width="0.75" stroke-dasharray="3,2"/>')
    parts.append(f'<circle cx="{cx_c:.1f}" cy="{cy_t:.1f}" r="{7*sc:.1f}" fill="none" stroke="#C81E1E" stroke-width="0.9" stroke-dasharray="2.5,2"/>')
    parts.append(f'<rect x="{fx0+45*sc:.1f}" y="{ty0+57.5*sc:.1f}" width="{170*sc:.1f}" height="{35*sc:.1f}" fill="#F8FAFC" stroke="#0B1F4B" stroke-width="1.35"/>')
    parts.append(f'<line x1="{fx0+80*sc:.1f}" y1="{ty0+57.5*sc:.1f}" x2="{fx0+80*sc:.1f}" y2="{ty0+92.5*sc:.1f}" stroke="#64748B" stroke-width="0.85" stroke-dasharray="3,2"/>')
    parts.append(dim_h(fx0, fx0 + 240 * sc, ty0 - 12, "240", ty0, ty0))
    parts.append(dim_v(fx0 - 20, ty0, ty0 + 150 * sc, "150", fx0, fx0))

    # --- 2. FRONT ELEVATION VIEW ---
    fy_base = 562.0
    def fz(z): return fy_base - z * sc
    parts.append(f'<text x="{fx0+120*sc:.1f}" y="598" font-size="10" font-weight="800" fill="#0B1F4B" text-anchor="middle">FRONT ELEVATION</text>')
    parts.append(f'<rect x="{fx0}" y="{fz(22):.1f}" width="{240*sc:.1f}" height="{22*sc:.1f}" fill="#DBEAFE" stroke="#0B1F4B" stroke-width="1.35"/>')
    parts.append(f'<rect x="{fx0+30*sc:.1f}" y="{fz(47):.1f}" width="{65*sc:.1f}" height="{25*sc:.1f}" fill="#CBD5E1" stroke="#0B1F4B" stroke-width="1.0"/>')
    g_pts = [(80, 175), (80, 212), (138, 267), (168, 267)]
    parts.append(f'<polygon points="{" ".join(f"{fx0+x*sc:.1f},{fz(z):.1f}" for x,z in g_pts)}" fill="#E2E8F0" stroke="#0B1F4B" stroke-width="1.2"/>')
    parts.append(f'<rect x="{fx0+45*sc:.1f}" y="{fz(302):.1f}" width="{35*sc:.1f}" height="{280*sc:.1f}" fill="#F8FAFC" stroke="#0B1F4B" stroke-width="1.35"/>')
    parts.append(f'<rect x="{fx0+45*sc:.1f}" y="{fz(302):.1f}" width="{170*sc:.1f}" height="{35*sc:.1f}" fill="#FFFFFF" stroke="#0B1F4B" stroke-width="1.35"/>')
    parts.append(f'<rect x="{fx0+150*sc:.1f}" y="{fz(265):.1f}" width="{60*sc:.1f}" height="{5*sc:.1f}" fill="#CBD5E1" stroke="#0B1F4B" stroke-width="1.0"/>')
    parts.append(f'<rect x="{fx0+154*sc:.1f}" y="{fz(260):.1f}" width="{52*sc:.1f}" height="{60*sc:.1f}" fill="#FFEDD5" stroke="#0B1F4B" stroke-width="1.1"/>')
    for kz in range(208, 256, 8):
        parts.append(f'<line x1="{fx0+154*sc:.1f}" y1="{fz(kz):.1f}" x2="{fx0+206*sc:.1f}" y2="{fz(kz):.1f}" stroke="#EA580C" stroke-width="0.65" opacity="0.7"/>')
    parts.append(f'<rect x="{fx0+150*sc:.1f}" y="{fz(200):.1f}" width="{60*sc:.1f}" height="{5*sc:.1f}" fill="#CBD5E1" stroke="#0B1F4B" stroke-width="1.0"/>')
    parts.append(f'<rect x="{fx0+171*sc:.1f}" y="{fz(195):.1f}" width="{18*sc:.1f}" height="{14*sc:.1f}" fill="#94A3B8" stroke="#0B1F4B" stroke-width="0.9"/>')
    parts.append(f'<rect x="{fx0+158*sc:.1f}" y="{fz(181):.1f}" width="{44*sc:.1f}" height="{3*sc:.1f}" fill="#1D4ED8" stroke="#0B1F4B" stroke-width="0.8"/>')
    parts.append(f'<line x1="{cx_c:.1f}" y1="{fz(310):.1f}" x2="{cx_c:.1f}" y2="{fz(132):.1f}" stroke="#1D4ED8" stroke-width="0.65" stroke-dasharray="8,3,1.5,3"/>')
    parts.append(f'<circle cx="{cx_c:.1f}" cy="{fz(151):.1f}" r="{7*sc:.1f}" fill="url(#spGrad)" stroke="#0B1F4B" stroke-width="1.0"/>')
    parts.append(dim_v(fx0 - 20, fz(302), fz(0), "302", fx0 + 45 * sc, fx0))
    parts.append(dim_h(fx0 + 45 * sc, fx0 + 215 * sc, fz(302) - 14, "170", fz(302), fz(302)))
    parts.append(dim_h(fx0, fx0 + 240 * sc, fy_base + 16, "240", fy_base, fy_base))
    parts.append(dim_v(fx0 + 240 * sc + 18, fz(178), fz(158), "x₀≈20", fx0 + 202 * sc, cx_c + 7 * sc))
    parts.append(dim_v(fx0 + 240 * sc + 18, fz(265), fz(195), "70", fx0 + 210 * sc, fx0 + 210 * sc))

    # --- 3. RIGHT SIDE VIEW ---
    rx0 = 365.0
    rcx = rx0 + 75 * sc
    parts.append(f'<text x="{rcx:.1f}" y="598" font-size="10" font-weight="800" fill="#0B1F4B" text-anchor="middle">RIGHT SIDE VIEW</text>')
    parts.append(f'<rect x="{rx0}" y="{fz(22):.1f}" width="{150*sc:.1f}" height="{22*sc:.1f}" fill="#DBEAFE" stroke="#0B1F4B" stroke-width="1.35"/>')
    parts.append(f'<rect x="{rx0+42.5*sc:.1f}" y="{fz(47):.1f}" width="{15*sc:.1f}" height="{25*sc:.1f}" fill="#CBD5E1" stroke="#0B1F4B" stroke-width="0.9"/>')
    parts.append(f'<rect x="{rx0+92.5*sc:.1f}" y="{fz(47):.1f}" width="{15*sc:.1f}" height="{25*sc:.1f}" fill="#CBD5E1" stroke="#0B1F4B" stroke-width="0.9"/>')
    parts.append(f'<rect x="{rx0+57.5*sc:.1f}" y="{fz(302):.1f}" width="{35*sc:.1f}" height="{280*sc:.1f}" fill="#F8FAFC" stroke="#0B1F4B" stroke-width="1.2"/>')
    parts.append(f'<rect x="{rx0+57.5*sc:.1f}" y="{fz(302):.1f}" width="{35*sc:.1f}" height="{35*sc:.1f}" fill="#FFFFFF" stroke="#0B1F4B" stroke-width="1.35"/>')
    parts.append(f'<rect x="{rx0+45*sc:.1f}" y="{fz(265):.1f}" width="{60*sc:.1f}" height="{5*sc:.1f}" fill="#CBD5E1" stroke="#0B1F4B" stroke-width="1.0"/>')
    parts.append(f'<rect x="{rx0+49*sc:.1f}" y="{fz(260):.1f}" width="{52*sc:.1f}" height="{60*sc:.1f}" fill="#FFEDD5" stroke="#0B1F4B" stroke-width="1.1"/>')
    for kz in range(208, 256, 8):
        parts.append(f'<line x1="{rx0+49*sc:.1f}" y1="{fz(kz):.1f}" x2="{rx0+101*sc:.1f}" y2="{fz(kz):.1f}" stroke="#EA580C" stroke-width="0.65" opacity="0.7"/>')
    parts.append(f'<rect x="{rx0+45*sc:.1f}" y="{fz(200):.1f}" width="{60*sc:.1f}" height="{5*sc:.1f}" fill="#CBD5E1" stroke="#0B1F4B" stroke-width="1.0"/>')
    parts.append(f'<rect x="{rx0+66*sc:.1f}" y="{fz(195):.1f}" width="{18*sc:.1f}" height="{14*sc:.1f}" fill="#94A3B8" stroke="#0B1F4B" stroke-width="0.9"/>')
    parts.append(f'<rect x="{rx0+53*sc:.1f}" y="{fz(181):.1f}" width="{44*sc:.1f}" height="{3*sc:.1f}" fill="#1D4ED8" stroke="#0B1F4B" stroke-width="0.8"/>')
    parts.append(f'<circle cx="{rcx:.1f}" cy="{fz(151):.1f}" r="{7*sc:.1f}" fill="url(#spGrad)" stroke="#0B1F4B" stroke-width="1.0"/>')
    parts.append(f'<line x1="{rcx:.1f}" y1="{fz(310):.1f}" x2="{rcx:.1f}" y2="{fz(0)+8:.1f}" stroke="#1D4ED8" stroke-width="0.65" stroke-dasharray="8,3,1.5,3"/>')
    parts.append(dim_h(rx0, rx0 + 150 * sc, fy_base + 16, "150", fy_base, fy_base))
    parts.append(dim_h(rx0 + 49 * sc, rx0 + 101 * sc, fz(302) - 14, "Ø52", fz(260), fz(260)))

    # --- 4. TRUE 30-DEG ISOMETRIC VIEW ---
    iox, ioy, isc = 408.0, 206.0, 0.49
    parts.append('<text x="415" y="49" font-size="10" font-weight="800" fill="#0B1F4B" text-anchor="middle">ISOMETRIC VIEW (30°)</text>')
    parts.append(iso_box(0, 0, 0, 240, 150, 22, iox, ioy, isc, f_top="#EFF6FF", f_left="#BFDBFE", f_right="#93C5FD", sw=0.85))
    parts.append(iso_box(30, 42.5, 22, 65, 15, 25, iox, ioy, isc, sw=0.75))
    parts.append(iso_box(45, 57.5, 22, 35, 35, 245, iox, ioy, isc, f_top="#E2E8F0", f_left="#CBD5E1", f_right="#94A3B8", sw=0.85))
    parts.append(iso_box(30, 92.5, 22, 65, 15, 25, iox, ioy, isc, sw=0.75))
    parts.append(iso_prism([(80, 175), (80, 212), (138, 267), (168, 267)], 60, 30, iox, ioy, isc, sw=0.85))
    sx, sy = iso(180, 75, 151, iox, ioy, isc)
    parts.append(f'<circle cx="{sx:.1f}" cy="{sy:.1f}" r="{7*isc:.1f}" fill="url(#spGrad)" stroke="#0B1F4B" stroke-width="0.9"/>')
    parts.append(iso_box(158, 53, 178, 44, 44, 3, iox, ioy, isc, f_top="#1D4ED8", f_left="#1D4ED8", f_right="#1E40AF", sw=0.7))
    parts.append(iso_cylinder(180, 75, 181, 14, 9, iox, ioy, isc, fill_side="#94A3B8", fill_top="#CBD5E1", sw=0.7))
    parts.append(iso_cylinder(180, 75, 195, 5, 30, iox, ioy, isc, fill_side="#CBD5E1", fill_top="#E2E8F0", sw=0.8))
    parts.append(iso_cylinder(180, 75, 200, 60, 26, iox, ioy, isc, fill_side="#FDBA74", fill_top="#FFEDD5", stroke="#C2410C", sw=0.85))
    parts.append(iso_cylinder(180, 75, 260, 5, 30, iox, ioy, isc, fill_side="#CBD5E1", fill_top="#E2E8F0", sw=0.8))
    parts.append(iso_box(45, 57.5, 267, 170, 35, 35, iox, ioy, isc, f_top="#FFFFFF", f_left="#E2E8F0", f_right="#CBD5E1", sw=0.85))

    balloons = [
        ("1", iso(120, 145, 12, iox, ioy, isc), (318, 245)),
        ("2", iso(62, 92, 150, iox, ioy, isc), (318, 170)),
        ("3", iso(115, 92, 230, iox, ioy, isc), (334, 125)),
        ("4", iso(115, 57, 302, iox, ioy, isc), (362, 72)),
        ("5", iso(204, 75, 235, iox, ioy, isc), (512, 126)),
        ("6", iso(202, 75, 180, iox, ioy, isc), (512, 162)),
        ("7", iso(187, 75, 151, iox, ioy, isc), (512, 198)),
    ]
    for num, (px, py), (bx, by) in balloons:
        parts.append(f'<line x1="{px:.1f}" y1="{py:.1f}" x2="{bx:.1f}" y2="{by:.1f}" stroke="#C81E1E" stroke-width="0.85"/>')
        parts.append(f'<circle cx="{bx:.1f}" cy="{by:.1f}" r="8" fill="#0B1F4B" stroke="#C81E1E" stroke-width="1.0"/>')
        parts.append(f'<text x="{bx:.1f}" y="{by+3:.1f}" font-size="8.5" font-weight="800" fill="#FFFFFF" text-anchor="middle">{num}</text>')

    # Callout key + Mini Title Block
    parts.append('<rect x="10" y="612" width="520" height="106" fill="#FFFFFF" stroke="#CBD5E1" stroke-width="0.9" rx="3"/>')
    key_items = [
        ("1", "Weighted Base Plate (240×150×22 mm MDF)"),
        ("2", "Vertical Column (35×35×280 mm) + Cleats"),
        ("3", "45° Diagonal Gusset Structural Brace"),
        ("4", "Top Cantilever Arm (170×35×35 mm)"),
        ("5", "Electromagnet Solenoid (Ø52×65 mm, 50 Ω)"),
        ("6", "SS49E Linear Hall IC + Non-Mag Plate"),
        ("7", "Levitated N35 Sphere (Ø14 mm, 20 g, x₀≈20)"),
    ]
    for idx, (num, txt) in enumerate(key_items):
        col = idx // 4
        row = idx % 4
        kx = 24 + col * 256
        ky = 632 + row * 24
        parts.append(f'<circle cx="{kx}" cy="{ky-3}" r="7.5" fill="#1D4ED8"/>')
        parts.append(f'<text x="{kx}" y="{ky+0.5}" font-size="8" font-weight="800" fill="#FFFFFF" text-anchor="middle">{num}</text>')
        parts.append(f'<text x="{kx+13}" y="{ky+0.5}" font-size="9" font-weight="600" fill="#0F172A">{txt}</text>')

    parts.append('<rect x="10" y="726" width="520" height="30" fill="#0B1F4B" rx="3"/>')
    parts.append('<text x="22" y="745" font-size="8.8" font-weight="800" fill="#FFFFFF">THIRD-ANGLE PROJECTION</text>')
    parts.append('<circle cx="164" cy="741" r="6" fill="none" stroke="#93C5FD" stroke-width="1.0"/>')
    parts.append('<circle cx="164" cy="741" r="3" fill="none" stroke="#93C5FD" stroke-width="1.0"/>')
    parts.append('<polygon points="176,738 190,735 190,747 176,744" fill="none" stroke="#93C5FD" stroke-width="1.0"/>')
    parts.append('<text x="518" y="745" font-size="8.8" font-weight="700" fill="#CBD5E1" text-anchor="end">TOL: ±1.0 mm  |  SCALE 1:5  |  REV 1.0</text>')

    parts.append("</svg>")
    return "\n".join(parts)


def main():
    uni_logo = img_to_data_uri(FIG_DIR / "logo_suez_uni.jpg")
    eng_logo = img_to_data_uri(FIG_DIR / "logo_suez_eng.png")
    qr_gh = img_to_data_uri(FIG_DIR / "qr_github.png")
    qr_gd = img_to_data_uri(FIG_DIR / "qr_drive.png")
    blk_svg = build_mini_block_diagram_svg()
    dwg_svg = build_compact_4view_svg()

    html = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>EPE342-MAGLEV-24V — Suez University Product Datasheet</title>
<style>
  @page {{
    size: A4;
    margin: 0;
  }}
  * {{ box-sizing: border-box; }}
  html, body {{
    width: 210mm;
    height: 297mm;
    margin: 0;
    padding: 0;
    overflow: hidden;
    font-family: "Segoe UI", Arial, sans-serif;
    color: #0F172A;
    background: #FFFFFF;
    -webkit-print-color-adjust: exact;
    print-color-adjust: exact;
  }}
  .page {{
    width: 210mm;
    height: 297mm;
    display: flex;
    flex-direction: column;
    justify-content: space-between;
  }}

  /* Full-Bleed University Branded Header */
  .hero-header {{
    background: linear-gradient(125deg, #071535 0%, #0B1F4B 55%, #163A7A 100%);
    color: #FFFFFF;
    padding: 9px 14px;
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    position: relative;
  }}
  .hero-accent {{
    height: 4px;
    background: linear-gradient(90deg, #1D4ED8 0%, #C81E1E 50%, #EA580C 100%);
  }}
  .logo-ring {{
    width: 58px;
    height: 58px;
    border-radius: 50%;
    background: #FFFFFF;
    padding: 3px;
    display: flex;
    align-items: center;
    justify-content: center;
    box-shadow: 0 2px 6px rgba(0,0,0,0.35);
    flex-shrink: 0;
    border: 2px solid #93C5FD;
  }}
  .logo-ring img {{
    width: 100%;
    height: 100%;
    object-fit: contain;
    border-radius: 50%;
  }}
  .hero-center {{
    flex: 1;
    text-align: center;
  }}
  .uni-line {{
    font-size: 8.5px;
    font-weight: 800;
    letter-spacing: 1.3px;
    color: #93C5FD;
    text-transform: uppercase;
  }}
  .prod-title {{
    font-size: 18px;
    font-weight: 900;
    letter-spacing: 0.6px;
    color: #FFFFFF;
    margin: 1px 0;
  }}
  .prod-sub {{
    font-size: 9.2px;
    color: #E2E8F0;
    font-weight: 500;
  }}
  .doc-pill {{
    display: inline-block;
    margin-top: 3px;
    background: rgba(234, 88, 12, 0.92);
    color: #FFFFFF;
    font-size: 7.8px;
    font-weight: 800;
    padding: 1.5px 9px;
    border-radius: 10px;
    letter-spacing: 0.5px;
  }}

  /* Inner Content Padding */
  .content {{
    flex: 1;
    padding: 8px 11px 6px 11px;
    display: flex;
    flex-direction: column;
    justify-content: space-between;
  }}

  /* KPI Ribbon */
  .kpis {{
    display: grid;
    grid-template-columns: repeat(5, 1fr);
    gap: 6px;
    margin-bottom: 7px;
  }}
  .kpi {{
    background: #F8FAFC;
    border: 1px solid #CBD5E1;
    border-top: 3px solid #1D4ED8;
    border-radius: 5px;
    padding: 4.5px 6px;
    text-align: center;
  }}
  .kpi.red {{ border-top-color: #C81E1E; }}
  .kpi.amb {{ border-top-color: #EA580C; }}
  .kpi.grn {{ border-top-color: #15803D; }}
  .kpi-v {{ font-size: 11px; font-weight: 900; color: #0B1F4B; }}
  .kpi-l {{ font-size: 7.2px; color: #475569; font-weight: 700; text-transform: uppercase; letter-spacing: 0.25px; }}

  /* Main 2-Column Layout filling full remaining height */
  .main-grid {{
    flex: 1;
    display: grid;
    grid-template-columns: 47% 51.6%;
    gap: 1.4%;
    align-items: stretch;
  }}
  .col-left, .col-right {{
    display: flex;
    flex-direction: column;
    gap: 6px;
  }}
  .col-left {{ justify-content: space-between; }}
  .col-right {{ justify-content: space-between; }}
  .qr-strip {{
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 6px;
  }}
  .qr-card {{
    display: flex;
    align-items: center;
    gap: 7px;
    background: #F8FAFC;
    border: 1px solid #CBD5E1;
    border-left: 3.5px solid #0B1F4B;
    border-radius: 5px;
    padding: 5px 7px;
  }}
  .qr-card.drive {{ border-left-color: #1D4ED8; }}
  .qr-card img {{
    width: 54px;
    height: 54px;
    flex-shrink: 0;
    border: 1px solid #E2E8F0;
    border-radius: 3px;
    background: #FFFFFF;
    padding: 2px;
  }}
  .qr-meta {{ font-size: 7.7px; line-height: 1.32; color: #334155; }}
  .qr-title {{ font-size: 8.6px; font-weight: 800; color: #0B1F4B; margin-bottom: 1.5px; }}
  .dwg-wrap {{
    flex: 1;
    display: flex;
    align-items: stretch;
  }}
  .dwg-wrap svg {{
    width: 100%;
    height: 100%;
  }}

  .overview-card {{
    background: linear-gradient(180deg, #EFF6FF 0%, #F8FAFC 100%);
    border: 1px solid #BFDBFE;
    border-left: 3.5px solid #1D4ED8;
    border-radius: 5px;
    padding: 6px 8px;
    font-size: 8.3px;
    line-height: 1.38;
  }}

  h2 {{
    font-size: 8.8px;
    font-weight: 800;
    color: #0B1F4B;
    text-transform: uppercase;
    letter-spacing: 0.45px;
    border-bottom: 1.5px solid #1D4ED8;
    padding-bottom: 2px;
    margin: 5px 0 3.5px 0;
    display: flex;
    align-items: center;
    gap: 5px;
  }}
  .sec-num {{
    display: inline-block;
    background: #0B1F4B;
    color: #FFFFFF;
    font-size: 7.5px;
    font-weight: 800;
    padding: 0.5px 4.5px;
    border-radius: 2.5px;
  }}

  table.spec {{
    width: 100%;
    border-collapse: collapse;
    font-size: 8.1px;
    border: 1px solid #CBD5E1;
    border-radius: 4px;
    overflow: hidden;
  }}
  table.spec th {{
    background: #0B1F4B;
    color: #FFFFFF;
    padding: 3.2px 5.5px;
    text-align: left;
    font-weight: 700;
    font-size: 7.8px;
  }}
  table.spec td {{
    padding: 2.8px 5.5px;
    border-bottom: 1px solid #E2E8F0;
    vertical-align: middle;
  }}
  table.spec tr:nth-child(even) td {{ background: #F8FAFC; }}
  .mono {{ font-family: "Consolas", monospace; font-weight: 700; color: #1D4ED8; }}
  .val {{ font-weight: 700; color: #0B1F4B; }}
  .good {{ font-weight: 800; color: #15803D; }}
  .warn {{ font-weight: 800; color: #C81E1E; }}

  .tf-strip {{
    background: #0B1F4B;
    color: #FFFFFF;
    border-radius: 4px;
    padding: 4.5px 8px;
    margin-top: 3px;
    text-align: center;
    font-family: "Consolas", monospace;
    font-size: 8.2px;
    border-left: 3.5px solid #EA580C;
  }}
  .tf-strip span {{ color: #93C5FD; font-weight: 700; }}

  .mini-note {{
    background: #FFF7ED;
    border: 1px solid #FDBA74;
    border-left: 3.5px solid #EA580C;
    border-radius: 4px;
    padding: 5px 7px;
    font-size: 7.9px;
    line-height: 1.35;
  }}

  /* Full-Bleed University Branded Footer */
  .hero-footer {{
    background: #0B1F4B;
    color: #CBD5E1;
    padding: 6.5px 14px;
    border-top: 3px solid #1D4ED8;
    display: flex;
    justify-content: space-between;
    align-items: center;
    font-size: 7.8px;
  }}
  .hero-footer strong {{ color: #FFFFFF; }}
  .footer-tag {{
    background: #1D4ED8;
    color: #FFFFFF;
    font-weight: 800;
    padding: 2px 8px;
    border-radius: 3px;
    font-size: 7.6px;
    white-space: nowrap;
  }}
</style>
</head>
<body>
<div class="page">

  <!-- TOP BRANDED HEADER -->
  <div>
    <div class="hero-header">
      <div class="logo-ring"><img src="{uni_logo}" alt="Suez University"></div>
      <div class="hero-center">
        <div class="uni-line">Suez University &nbsp;&bull;&nbsp; Faculty of Engineering &nbsp;&bull;&nbsp; Course EPE342</div>
        <div class="prod-title">EPE342-MAGLEV-24V</div>
        <div class="prod-sub">Closed-Loop 2-DOF PID Electromagnetic Levitation Platform — Technical Product Datasheet</div>
        <div class="doc-pill">DOC: EPE342-DS-001 &nbsp;|&nbsp; REV 1.0 &nbsp;|&nbsp; DECEMBER 2026</div>
      </div>
      <div class="logo-ring"><img src="{eng_logo}" alt="Faculty of Engineering"></div>
    </div>
    <div class="hero-accent"></div>
  </div>

  <!-- MAIN PAGE CONTENT -->
  <div class="content">

    <!-- KPI RIBBON -->
    <div class="kpis">
      <div class="kpi"><div class="kpi-v">24 V DC / 1 kHz</div><div class="kpi-l">Supply &amp; Loop Rate</div></div>
      <div class="kpi grn"><div class="kpi-v">+23.6° / 8.4 dB</div><div class="kpi-l">Phase &amp; Gain Margin</div></div>
      <div class="kpi grn"><div class="kpi-v">0.31 mm (0.45 cnt)</div><div class="kpi-l">Step Tracking MAE</div></div>
      <div class="kpi amb"><div class="kpi-v">0.63 mm / 0.18 s</div><div class="kpi-l">Push Recovery</div></div>
      <div class="kpi red"><div class="kpi-v">20 mm / 20 g</div><div class="kpi-l">Nominal Gap &amp; Mass</div></div>
    </div>

    <!-- 2-COLUMN BODY -->
    <div class="main-grid">

      <!-- LEFT COLUMN -->
      <div class="col-left">
        <div class="overview-card">
          <strong>Product Overview:</strong> Desktop closed-loop magnetic levitation rig suspending a 20 g N35 neodymium sphere at nominal air gap x₀ ≈ 20 mm beneath a 50 Ω solenoid. An Arduino Uno runs a deterministic 1 kHz 2-DOF PID loop with 31.25 kHz IRLZ44Z PWM, 5-point EEPROM coil feedthrough cancellation, 4× synced ADC oversampling, and hardware safety hysteresis to stabilize the unstable +13.85 rad/s RHP plant.
        </div>

        <div>
          <h2><span class="sec-num">1</span> Operating Conditions &amp; Absolute Max Ratings</h2>
          <table class="spec">
            <thead><tr><th>Parameter</th><th>Operating (Typ)</th><th>Abs. Max</th></tr></thead>
            <tbody>
              <tr><td>Coil Supply Rail (<span class="mono">V_sup</span>)</td><td class="val">24.0 V (22–24.5 V)</td><td class="warn">26.0 V DC</td></tr>
              <tr><td>Hover Voltage / Current / Power</td><td class="val">8.95 V / 0.179 A / 1.6 W</td><td class="warn">0.52 A / 11.5 W</td></tr>
              <tr><td>Air Gap / Payload Mass</td><td class="val">20 mm (14–26 mm) / 20 g</td><td>28 g max</td></tr>
              <tr><td>Control Loop / Fast PWM</td><td class="val">1.0 kHz / 31.25 kHz</td><td>Timer1 TOP=511</td></tr>
              <tr><td>Ambient / Coil Winding Temp</td><td class="val">5 – 45 °C</td><td class="warn">75 °C max</td></tr>
              <tr><td>MOSFET V_DSS / Hall ADC (A0)</td><td class="val">IRLZ44Z / 0–5 V</td><td>55 V / +5.3 V</td></tr>
            </tbody>
          </table>
        </div>

        <div>
          <h2><span class="sec-num">2</span> Identified Electro-Mechanical Plant Model</h2>
          <table class="spec">
            <thead><tr><th>Parameter</th><th>Symbol</th><th>Identified Value</th></tr></thead>
            <tbody>
              <tr><td>Coil Resistance / Inductance</td><td class="mono">R / L_eff</td><td class="val">50.0 Ω / 0.641 H (τ_c = 12.83 ms)</td></tr>
              <tr><td>Eddy-Current + Air Damping</td><td class="mono">b</td><td class="val">0.045 N·s/m (critically damped)</td></tr>
              <tr><td>Geometric Offsets &amp; Core Frac.</td><td class="mono">d_c, d_h, f_c</td><td class="val">68 mm, 90 mm, 5%</td></tr>
              <tr><td>SS49E Hall Sensitivity (at x₀)</td><td class="mono">k_s / K_adc</td><td class="val">1.45 cnt/mm (4.888 mV/cnt)</td></tr>
              <tr><td>Open-Loop Poles &amp; Min Gain</td><td class="mono">p₁,₂,₃ / Kp,min</td><td class="val">-78.0, -16.1, +13.85 rad/s | 30.12 V/V</td></tr>
            </tbody>
          </table>
          <div class="tf-strip">
            <span>G(s) = ΔP(s)/ΔU(s) =</span> 1.1808×10⁵ / (s³ + 80.21s² − 47.54s − 17382)
          </div>
        </div>

        <div>
          <h2><span class="sec-num">3</span> Deployed 2-DOF PID Controller (<span class="mono">best_3_ki1</span>)</h2>
          <table class="spec">
            <thead><tr><th>Parameter</th><th>Value</th><th>Role / Purpose</th></tr></thead>
            <tbody>
              <tr><td>Proportional / Integral</td><td class="val">Kp=70, Ki=1.0</td><td>Pole placement + gentle drift trim</td></tr>
              <tr><td>Derivative (c=0) / LPF</td><td class="val">Kd=4.0, τf=16 ms</td><td>Lead zero -13.7 rad/s; fc=9.95 Hz</td></tr>
              <tr><td>Feedforward / Coil Cancel</td><td class="val">V_FF=8.8 V, k=0.43</td><td>Hover bias + 5-pt EEPROM coil LUT</td></tr>
              <tr><td>Clamps / Safety Hysteresis</td><td class="val">D±9V, I±4V | 8/55/+35</td><td>Auto-cutoff: 150 ms drop, 2 ms stick</td></tr>
            </tbody>
          </table>
        </div>

        <div>
          <h2><span class="sec-num">4</span> Verified Performance &amp; Validation Metrics</h2>
          <table class="spec">
            <thead><tr><th>Metric</th><th>Model / Sim</th><th>Measured Hardware</th></tr></thead>
            <tbody>
              <tr><td>Phase Margin / Gain Margin</td><td class="good">+23.6° / 8.4 dB</td><td>Stable (Nyquist N=-1, Z=0)</td></tr>
              <tr><td>Crossover / Step Overshoot</td><td class="val">4.46 Hz / 22.7%</td><td class="good">22.4% (ζ = 0.43)</td></tr>
              <tr><td>Rise Time / Settling Time</td><td class="val">47.5 ms / 334 ms</td><td class="val">84 ms / ~180 ms</td></tr>
              <tr><td>Setpoint Step (86 → 81.5)</td><td class="val">2-DOF Simulink</td><td class="good">MAE 0.45 cnt (0.31 mm)</td></tr>
              <tr><td>External Push Recovery</td><td class="val">P: 64.3 → 81.5</td><td class="good">MAE 0.91 cnt (0.63 mm, 0.18 s)</td></tr>
              <tr><td>3D Lateral Pendulum Sway</td><td>1-DOF vertical</td><td class="val">2.64 Hz (±0.88 cnt RMS)</td></tr>
            </tbody>
          </table>
        </div>

        <div>
          <h2><span class="sec-num">5</span> Pinout, Electronics BOM &amp; Safeguards</h2>
          <table class="spec">
            <thead><tr><th>Subsystem</th><th>Key Parts &amp; Interfaces</th></tr></thead>
            <tbody>
              <tr><td class="val">Controller &amp; GUI</td><td>Arduino Uno (D9 PWM, A0 ADC, 5V, GND) | 115200 baud CFG2</td></tr>
              <tr><td class="val">Power Stage</td><td>24 V / 2 A PSU, IRLZ44Z MOSFET, 1N5408 Flyback, 220 Ω + 10 kΩ</td></tr>
              <tr><td class="val">Signal &amp; Safety</td><td>PWM-synced 4× ADC, Median-3 EMI filter, auto-cutoff state machine</td></tr>
            </tbody>
          </table>
        </div>

        <div class="mini-note">
          <strong>Engineering Note — Integral Tuning:</strong> Ideal linear simulation supports <span class="mono">Ki=120</span> (<span class="mono">ess=0%</span> in &lt;1 s), whereas physical hardware runs <span class="mono">Ki=1.0</span> + <span class="mono">V_FF=8.8 V</span> to avoid windup from sensor noise and 2.64 Hz lateral sway while keeping full +23.6° phase margin.
        </div>
      </div>

      <!-- RIGHT COLUMN: BLOCK DIAGRAM + OPERATING HIGHLIGHTS + QR CARDS + 4-VIEW DRAWING -->
      <div class="col-right">
        <div>
          <h2 style="margin-top:0;"><span class="sec-num">A</span> Closed-Loop Control Architecture</h2>
          {blk_svg}
        </div>
        <div style="display:grid; grid-template-columns:1fr 1fr; gap:6px;">
          <div class="overview-card" style="border-left-color:#15803D; background:#F0FDF4; border-color:#BBF7D0; padding:5px 7px;">
            <strong style="color:#15803D;">Startup &amp; Calibration:</strong> Common-ground 24 V COM &amp; Arduino GND → run <span class="mono">c</span> (5-pt EEPROM LUT) → press <span class="mono">r</span> to arm → raise N35 sphere until <span class="mono">P ≥ 55</span> locks hover.
          </div>
          <div class="overview-card" style="border-left-color:#C81E1E; background:#FEF2F2; border-color:#FECACA; padding:5px 7px;">
            <strong style="color:#C81E1E;">Hardware Safeguards:</strong> Auto-cutoff on drop (<span class="mono">OFF_L=8</span>, 150 ms) or stick (<span class="mono">OFF_H=SP+35</span>, 2 ms); 10 kΩ pull-down prevents boot-up coil latch; <span class="mono">Esc</span> emergency stop.
          </div>
        </div>
        <div class="qr-strip">
          <div class="qr-card">
            <img src="{qr_gh}" alt="GitHub Repository QR">
            <div class="qr-meta">
              <div class="qr-title">GitHub Repository</div>
              Firmware, Simulink <span class="mono">.slx</span> models, MATLAB scripts, Python GUI &amp; source code.
            </div>
          </div>
          <div class="qr-card drive">
            <img src="{qr_gd}" alt="Google Drive Deliverables QR">
            <div class="qr-meta">
              <div class="qr-title">Google Drive Deliverables</div>
              Full 1080p narrated explainer video, technical report, datasheet &amp; voiceover script.
            </div>
          </div>
        </div>
        <div class="dwg-wrap">
          {dwg_svg}
        </div>
      </div>

    </div>
  </div>

  <!-- BOTTOM BRANDED FOOTER -->
  <div class="hero-footer">
    <div>
      <strong>Project Team:</strong>
      Ali Sayed Ibrahim &bull; Muhammad Sayed Hasan &bull; Mazen Ismael Ali &bull; Ziad Morsy Muhammad &bull; Ahmed Mahmoud Helmy &bull; Abdelrahman Osama Fahim &bull; Badr Hesham Abdul-Fattah
    </div>
    <div class="footer-tag">EPE342 &nbsp;|&nbsp; REV 1.0</div>
  </div>

</div>
</body>
</html>
"""

    HTML_PATH.write_text(html, encoding="utf-8")
    edge = next(
        (p for p in [
            r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
            r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
            r"C:\Program Files\Google\Chrome\Application\chrome.exe",
        ] if Path(p).is_file()),
        None,
    )
    subprocess.run(
        [edge, "--headless", "--disable-gpu", "--no-pdf-header-footer", f"--print-to-pdf={PDF_PATH}", HTML_PATH.as_uri()],
        check=True,
    )
    HTML_PATH.unlink(missing_ok=True)
    print("Wrote full-page branded 1-page PDF:", PDF_PATH, f"({PDF_PATH.stat().st_size / 1024:.1f} KB)")


if __name__ == "__main__":
    main()
