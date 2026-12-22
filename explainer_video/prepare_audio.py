from pathlib import Path
import subprocess
import re
import numpy as np
from scipy.io import wavfile

AUDIO_SRC = Path(r"C:\Users\top\Desktop\MagLev_Henkesh_finall\audio")
OUT_DIR = Path(r"C:\Users\top\nigga\audio_processed")
OUT_DIR.mkdir(parents=True, exist_ok=True)


def run_ffmpeg(args):
    res = subprocess.run(["ffmpeg", "-y", "-hide_banner", "-loglevel", "error", *args], capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"ffmpeg failed: {res.stderr}")


def to_std_wav(src: Path, dst: Path, extra_af: str = ""):
    af = "loudnorm=I=-16:TP=-1.5:LRA=11"
    if extra_af:
        af = f"{extra_af},{af}"
    run_ffmpeg(["-i", str(src), "-af", af, "-ar", "48000", "-ac", "2", "-c:a", "pcm_s16le", str(dst)])


def trim_silences_smooth(src_wav: Path, dst_wav: Path, thresh_db=-35.0, min_sil=0.45, keep_sil=0.25):
    """Trim silent gaps longer than min_sil down to keep_sil with 15ms cosine crossfades."""
    tmp_raw = OUT_DIR / "_tmp_raw.wav"
    run_ffmpeg(["-i", str(src_wav), "-ar", "48000", "-ac", "1", "-c:a", "pcm_s16le", str(tmp_raw)])
    sr, data = wavfile.read(tmp_raw)
    audio = data.astype(np.float32) / 32768.0

    # Short-time RMS in 20ms windows
    win = int(0.020 * sr)
    n_win = len(audio) // win
    rms = np.sqrt(np.mean(audio[: n_win * win].reshape(n_win, win) ** 2, axis=1) + 1e-12)
    db = 20.0 * np.log10(rms)
    is_silent = db < thresh_db

    # Find contiguous silent runs
    segments = []
    i = 0
    while i < n_win:
        j = i
        while j < n_win and is_silent[j] == is_silent[i]:
            j += 1
        s_samp = i * win
        e_samp = j * win
        dur = (e_samp - s_samp) / sr
        if is_silent[i]:
            if i == 0:
                # Leading silence: keep tiny 0.15s
                k = min(e_samp - s_samp, int(0.15 * sr))
                segments.append(audio[e_samp - k : e_samp])
            elif j == n_win:
                # Trailing silence: keep tiny 0.20s
                k = min(e_samp - s_samp, int(0.20 * sr))
                segments.append(audio[s_samp : s_samp + k])
            elif dur > min_sil:
                # Middle silence: keep keep_sil total (half from start, half from end)
                half = int((keep_sil / 2.0) * sr)
                segments.append(audio[s_samp : s_samp + half])
                segments.append(audio[e_samp - half : e_samp])
            else:
                segments.append(audio[s_samp:e_samp])
        else:
            segments.append(audio[s_samp:e_samp])
        i = j

    # Concatenate with 15ms crossfade at joins
    fade = int(0.015 * sr)
    out = segments[0]
    for seg in segments[1:]:
        if len(seg) == 0:
            continue
        if len(out) > fade and len(seg) > fade:
            w_out = np.linspace(1.0, 0.0, fade, dtype=np.float32)
            w_in = np.linspace(0.0, 1.0, fade, dtype=np.float32)
            overlap = out[-fade:] * w_out + seg[:fade] * w_in
            out = np.concatenate([out[:-fade], overlap, seg[fade:]])
        else:
            out = np.concatenate([out, seg])

    tmp_trimmed = OUT_DIR / "_tmp_trimmed.wav"
    wavfile.write(tmp_trimmed, sr, np.clip(out * 32767.0, -32768, 32767).astype(np.int16))
    to_std_wav(tmp_trimmed, dst_wav)
    tmp_raw.unlink(missing_ok=True)
    tmp_trimmed.unlink(missing_ok=True)


def get_dur(p: Path) -> float:
    res = subprocess.run(
        ["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "default=noprint_wrappers=1:nokey=1", str(p)],
        capture_output=True, text=True, check=True,
    )
    return float(res.stdout.strip())


def main():
    # 1. Speaker 1: Trim silent gaps cleanly + normalize
    s1 = OUT_DIR / "s1_clean.wav"
    trim_silences_smooth(AUDIO_SRC / "speaker1.wav", s1, thresh_db=-34.0, min_sil=0.45, keep_sil=0.25)

    # 2. Speaker 2: 4 parts normalized + concatenated with 0.25s silence between parts
    s2_parts = []
    for k in range(1, 5):
        p = OUT_DIR / f"s2_p{k}.wav"
        to_std_wav(AUDIO_SRC / f"specker_2_part_{k}-enhanced-v2.wav", p)
        s2_parts.append(p)
    s2 = OUT_DIR / "s2_clean.wav"
    # Concat with 0.2s pause between parts
    fc = "[0:a]apad=pad_dur=0.2[a0];[1:a]apad=pad_dur=0.2[a1];[2:a]apad=pad_dur=0.2[a2];[a0][a1][a2][3:a]concat=n=4:v=0:a=1[out]"
    run_ffmpeg(["-i", str(s2_parts[0]), "-i", str(s2_parts[1]), "-i", str(s2_parts[2]), "-i", str(s2_parts[3]),
                "-filter_complex", fc, "-map", "[out]", "-ar", "48000", "-ac", "2", "-c:a", "pcm_s16le", str(s2)])

    # 3. Speaker 3: Trim leading 1.0s silence + normalize
    s3 = OUT_DIR / "s3_clean.wav"
    to_std_wav(AUDIO_SRC / "speaker3.wav", s3, extra_af="atrim=start=1.0,asetpts=PTS-STARTPTS")

    # 4. Speaker 4: 3 parts normalized
    s4_parts = []
    for k in range(1, 4):
        p = OUT_DIR / f"s4_p{k}.wav"
        to_std_wav(AUDIO_SRC / f"speaker4_[part{k}].mp3", p)
        s4_parts.append(p)
    s4 = OUT_DIR / "s4_clean.wav"
    fc4 = "[0:a]apad=pad_dur=0.25[a0];[1:a]apad=pad_dur=0.25[a1];[a0][a1][2:a]concat=n=3:v=0:a=1[out]"
    run_ffmpeg(["-i", str(s4_parts[0]), "-i", str(s4_parts[1]), "-i", str(s4_parts[2]),
                "-filter_complex", fc4, "-map", "[out]", "-ar", "48000", "-ac", "2", "-c:a", "pcm_s16le", str(s4)])

    # 5. Speaker 5: Trim leading 0.85s & trailing 0.7s silence + normalize
    s5 = OUT_DIR / "s5_clean.wav"
    to_std_wav(AUDIO_SRC / "speaker5.wav", s5, extra_af="atrim=start=0.85:end=35.6,asetpts=PTS-STARTPTS")

    print("=== CLEANED AUDIO DURATIONS ===")
    print(f"Speaker 1 (Abdulrahman Osama): {get_dur(s1):.2f}s")
    print(f"Speaker 2 (Ali Sayed):         {get_dur(s2):.2f}s  (parts: {[round(get_dur(p),2) for p in s2_parts]})")
    print(f"Speaker 3 (Mazen Ismael):      {get_dur(s3):.2f}s")
    print(f"Speaker 4 (Ziad Morsy):        {get_dur(s4):.2f}s  (parts: {[round(get_dur(p),2) for p in s4_parts]})")
    print(f"Speaker 5 (Muhammad Barbary):  {get_dur(s5):.2f}s")
    tot = sum(get_dur(x) for x in [s1, s2, s3, s4, s5])
    print(f"TOTAL NARRATION:               {tot:.2f}s ({int(tot//60)}m {tot%60:04.1f}s)")


if __name__ == "__main__":
    main()
