from pathlib import Path
import subprocess
import sys

ROOT = Path(r"C:\Users\top\nigga")
AUD = ROOT / "audio_processed"
V1 = ROOT / "media/videos/nigga/1080p30/MaglevSystemScene.mp4"
V2 = ROOT / "media/videos/maglev_explainer/1080p30/Scene02_PhysicsAndLinearization.mp4"
V3 = ROOT / "media/videos/maglev_explainer/1080p30/Scene03_SystemIdentification.mp4"
V4 = ROOT / "media/videos/maglev_explainer/1080p30/Scene04_AnalyticalPIDAndStability.mp4"
V5 = ROOT / "media/videos/maglev_explainer/1080p30/Scene05_ControllerComparison.mp4"
V6 = ROOT / "media/videos/maglev_explainer/1080p30/Scene06_HardwareValidationAndOutro.mp4"
WORK = ROOT / "sync_work"
WORK.mkdir(parents=True, exist_ok=True)


def run(cmd):
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"Command failed: {' '.join(cmd)}\n{res.stderr}")


def dur(p: Path) -> float:
    res = subprocess.run(
        ["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "default=noprint_wrappers=1:nokey=1", str(p)],
        capture_output=True, text=True, check=True,
    )
    return float(res.stdout.strip())


def retimed_clip(src: Path, dst: Path, target_dur: float, start: float = None, end: float = None):
    in_dur = (end if end is not None else dur(src)) - (start if start is not None else 0.0)
    scale = target_dur / in_dur
    print(f"  {dst.name}: {in_dur:.2f}s -> {target_dur:.2f}s (speed {1.0/scale:.3f}x)")
    vf_parts = []
    if start is not None or end is not None:
        t_expr = []
        if start is not None:
            t_expr.append(f"start={start:.4f}")
        if end is not None:
            t_expr.append(f"end={end:.4f}")
        vf_parts.append(f"trim={':'.join(t_expr)},setpts=PTS-STARTPTS")
    vf_parts.append(f"setpts={scale:.6f}*PTS")
    vf_parts.append("fps=30")
    vf = ",".join(vf_parts)
    run([
        "ffmpeg", "-y", "-hide_banner", "-loglevel", "error",
        "-i", str(src), "-vf", vf, "-an",
        "-c:v", "libx264", "-preset", "medium", "-crf", "18", "-pix_fmt", "yuv420p",
        str(dst),
    ])


def main():
    s2_split = float(sys.argv[1]) if len(sys.argv) > 1 else 36.0
    print(f"Splitting Part 1 at Speaker 2 handover t = {s2_split:.3f}s")

    # Audio durations (with 0.30s breathing room between speakers)
    pad = 0.30
    d_s1 = dur(AUD / "s1_clean.wav") + pad
    d_s2 = dur(AUD / "s2_clean.wav") + pad
    d_s3 = dur(AUD / "s3_clean.wav") + pad
    d_s4_p12 = dur(AUD / "s4_p1.wav") + 0.25 + dur(AUD / "s4_p2.wav") + 0.25
    d_s4_p3 = dur(AUD / "s4_p3.wav") + pad
    d_s5 = dur(AUD / "s5_clean.wav") + 0.60

    # Split Speaker 3 across Scene 2 (Part 2) and Scene 3 (Part 3) proportionally to natural pause at ~34.0s
    d_v2 = dur(V2)
    d_v3 = dur(V3)
    d_s3_part2 = d_s3 * (d_v2 / (d_v2 + d_v3))
    d_s3_part3 = d_s3 - d_s3_part2

    c1 = WORK / "seg1_s1.mp4"
    c2 = WORK / "seg2_s2.mp4"
    c3 = WORK / "seg3_s3a.mp4"
    c4 = WORK / "seg4_s3b.mp4"
    c5 = WORK / "seg5_s4a.mp4"
    c6 = WORK / "seg6_s4b.mp4"
    c7 = WORK / "seg7_s5.mp4"

    retimed_clip(V1, c1, d_s1, start=0.0, end=s2_split)
    retimed_clip(V1, c2, d_s2, start=s2_split, end=dur(V1))
    retimed_clip(V2, c3, d_s3_part2)
    retimed_clip(V3, c4, d_s3_part3)
    retimed_clip(V4, c5, d_s4_p12)
    retimed_clip(V5, c6, d_s4_p3)
    retimed_clip(V6, c7, d_s5)

    # Concatenate synced video clips
    vlist = WORK / "vlist.txt"
    vlist.write_text("\n".join(f"file '{p.name}'" for p in [c1, c2, c3, c4, c5, c6, c7]), encoding="ascii")
    merged_v = WORK / "merged_video.mp4"
    run(["ffmpeg", "-y", "-hide_banner", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", str(vlist), "-c", "copy", str(merged_v)])

    # Build master audio track matching exact pads
    master_a = WORK / "master_audio.wav"
    fc = (
        f"[0:a]apad=pad_dur={pad}[a0];"
        f"[1:a]apad=pad_dur={pad}[a1];"
        f"[2:a]apad=pad_dur={pad}[a2];"
        f"[3:a]apad=pad_dur={pad}[a3];"
        f"[4:a]apad=pad_dur=0.60[a4];"
        f"[a0][a1][a2][a3][a4]concat=n=5:v=0:a=1[out]"
    )
    run([
        "ffmpeg", "-y", "-hide_banner", "-loglevel", "error",
        "-i", str(AUD / "s1_clean.wav"),
        "-i", str(AUD / "s2_clean.wav"),
        "-i", str(AUD / "s3_clean.wav"),
        "-i", str(AUD / "s4_clean.wav"),
        "-i", str(AUD / "s5_clean.wav"),
        "-filter_complex", fc, "-map", "[out]",
        "-ar", "48000", "-ac", "2", "-c:a", "pcm_s16le", str(master_a),
    ])

    # Mux final 1080p30 narrated MP4
    final_mp4 = ROOT / "Maglev_Final_Narrated_1080p.mp4"
    run([
        "ffmpeg", "-y", "-hide_banner", "-loglevel", "error",
        "-i", str(merged_v), "-i", str(master_a),
        "-c:v", "copy", "-c:a", "aac", "-b:a", "192k",
        "-movflags", "+faststart", "-shortest",
        str(final_mp4),
    ])

    print(f"=== FINAL NARRATED VIDEO READY: {final_mp4} ({dur(final_mp4):.2f}s, {final_mp4.stat().st_size / 1e6:.2f} MB) ===")


if __name__ == "__main__":
    main()
