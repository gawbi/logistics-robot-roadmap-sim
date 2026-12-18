"""Voice-over + subtitles for the roadmap reel (local TTS: Supertonic, CPU/ONNX; no cloud).

    ~/tts_venv/bin/python narrate_reel.py [ko|en|all]
      -> out_reel/roadmap_reel_phase1-4{_ko}_narr.mp4   (voice + burned subtitles)
         out_reel/roadmap_reel_phase1-4{_ko}.srt         (soft subtitles, same timing)
         out_reel/narr_{lang}.wav                         (voice track only)

Times are reel seconds, written as (segment, offset) so a re-cut reel only needs SEG updated.
Each line: (segment, offset, subtitle text, tts text or None). The TTS text spells out
model names / numbers the way a Korean speaker would read them.
"""
import os
import re
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out_reel")
REEL = {"ko": "roadmap_reel_phase1-4_ko.mp4", "en": "roadmap_reel_phase1-4.mp4"}
VOICE = {"ko": "F1", "en": "F1"}
SPEED = {"ko": 1.0, "en": 1.0}

# reel layout (make_reel.py): card 3.0 s, spec cards 4.8 s, clips at native length
SEG = {"c0": 0.0, "c1": 3.0, "p1": 7.8, "c2": 53.867, "p2": 58.667,
       "c3": 125.70, "p3": 130.50, "c4": 207.30, "p4": 212.10}
END = 301.9
P4_PANEL = ("p4", 0.0, 89.8)          # fleet status panel bottom-right -> keep subtitles left of it

LINES = {
    "ko": [
        ("c0", 0.3, "물류 피킹 로봇 로드맵, 네 단계로 소개합니다.", None),
        ("c1", 0.9, "Phase 1. 책상 위 양팔 로봇입니다.", "페이즈 원. 책상 위 양팔 로봇입니다."),
        ("p1", 3.6, "SO-ARM101 양팔과 reBot B601 양팔이|같은 주문을 처리합니다.",
         "에스오 암 양팔과, 리봇 비 육공일 양팔이 같은 주문을 처리합니다."),
        ("p1", 10.5, "상품을 집어 SKU 태그를 스캐너에 비추고,", "상품을 집어 에스케이유 태그를 스캐너에 비추고,"),
        ("p1", 17.6, "태그가 확인되면 주문 품목으로 인정됩니다.", None),
        ("p1", 25.8, "오른팔에서 왼팔로 상품을 넘긴 뒤,", None),
        ("p1", 37.6, "빈에 내려놓으면 주문 완료.", None),
        ("p1", 40.8, "다만 벤치가 고정이라, 상품을 사람이 가져다줘야 합니다.", None),

        ("c2", 0.4, "Phase 2. 같은 팔을 바퀴 달린 카트에 올렸습니다.", "페이즈 투. 같은 팔을 바퀴 달린 카트에 올렸습니다."),
        ("p2", 2.8, "로봇이 직접 스테이션으로 이동해 자리를 잡고,", None),
        ("p2", 10.0, "이동형 베이스 위에서 피킹과 스캔을 그대로 반복합니다.", None),
        ("p2", 26.8, "SKU가 확인되면 양팔 사이로 넘기고,", "에스케이유가 확인되면 양팔 사이로 넘기고,"),
        ("p2", 44.8, "놓기가 감지되면 팔이 멈추고, 주문이 완료됩니다.", None),
        ("p2", 52.0, "이동은 되지만, 팔의 힘과 작업 범위가 작은 것이 한계입니다.", None),

        ("c3", 0.3, "Phase 3. 컨베이어 스테이션에서 일하는 바퀴 달린 양팔 로봇입니다.", "페이즈 쓰리. 컨베이어 스테이션에서 일하는, 바퀴 달린 양팔 로봇입니다."),
        ("p3", 5.6, "입고 토트를 스캔해 주문 내용을 받고,", None),
        ("p3", 9.6, "인형은 그리퍼, 박스는 흡착으로 툴을 정합니다.", None),
        ("p3", 14.0, "베이스에 실린 캐디에서 퀵 체인저로 툴을 바꾸고,", None),
        ("p3", 31.5, "진공을 켜서 두 상품을 주문 토트로 옮깁니다.", None),
        ("p3", 45.2, "팔이 컨베이어에서 빠지면,", None),
        ("p3", 49.0, "PLC가 스토퍼를 내려 주문 토트를 포장 라인으로 보냅니다.", "피엘씨가 스토퍼를 내려, 주문 토트를 포장 라인으로 보냅니다."),
        ("p3", 55.5, "흡착 툴은 다시 캐디에 반납합니다.", None),
        ("p3", 65.6, "상품은 컨베이어가 나르고, 로봇은 집어서 옮기기만 합니다.", None),

        ("c4", 0.3, "Phase 4. 새로운 손 대신, 툴과 로봇 대수를 늘립니다.", "페이즈 포. 새로운 손 대신, 툴과 로봇 대수를 늘립니다."),
        ("p4", 0.6, "로봇 세 대, 스테이션 두 곳에서 주문을 처리합니다.", None),
        ("p4", 4.6, "플릿 매니저가 주문마다 맞는 툴의 로봇을 배정하고,", None),
        ("p4", 11.8, "R2는 소프트 핑거를 4컵 흡착 패드로, R1은 그리퍼를 흡착 툴로 바꿉니다.",
         "알 투는 소프트 핑거를 네 컵 흡착 패드로, 알 원은 그리퍼를 흡착 툴로 바꿉니다."),
        ("p4", 32.2, "B 스테이션은 큰 박스를 4컵 흡착 패드로, A 스테이션은 흡착과 그리퍼로 집습니다.",
         "비 스테이션은 큰 박스를 네 컵 흡착 패드로, 에이 스테이션은 흡착과 그리퍼로 집습니다."),
        ("p4", 48.0, "쓴 툴은 반납하고, 주문 토트는 포장 라인으로 나갑니다.", None),
        ("p4", 62.6, "툴 라이브러리에는 여섯 가지 툴이 있어, 새 상품은 툴만 추가하면 됩니다.", None),
        ("p4", 71.8, "R1 배터리가 24%로 떨어지자 충전기로 가고, R3가 A 스테이션을 이어받습니다.",
         "알 원 배터리가 이십사 퍼센트로 떨어지자 충전기로 가고, 알 쓰리가 에이 스테이션을 이어받습니다."),
        ("p4", 83.4, "같은 하드웨어로 대수를 늘려 처리량을 키우는 것. 이것이 Phase 4입니다.",
         "같은 하드웨어로 대수를 늘려 처리량을 키우는 것. 이것이 페이즈 포입니다."),
    ],
    "en": [
        ("c0", 0.3, "A logistics picking robot roadmap, in four phases.", None),
        ("c1", 0.9, "Phase 1: dual-arm robots on a desk.", None),
        ("p1", 3.6, "A pair of SO-ARM101 arms|and a pair of reBot B601 arms work the same order.",
         "A pair of S O arm arms, and a pair of re-bot B six oh one arms, work the same order."),
        ("p1", 10.5, "Each arm picks the item and shows its SKU tag to the scanner,", "Each arm picks the item and shows its S K U tag to the scanner,"),
        ("p1", 17.6, "and once the tag is verified, the item counts for the order.", None),
        ("p1", 25.8, "The right arm hands the item to the left arm,", None),
        ("p1", 37.6, "and placing it in the bin completes the order.", None),
        ("p1", 40.8, "But the bench is fixed, so a person has to bring the items.", None),

        ("c2", 0.4, "Phase 2 puts the same arms on a wheeled cart.", None),
        ("p2", 2.8, "The robot drives itself to the station,", None),
        ("p2", 10.0, "and repeats the same pick and scan from a mobile base.", None),
        ("p2", 26.8, "Once the SKU is verified, the arms hand it over,", "Once the S K U is verified, the arms hand it over,"),
        ("p2", 44.8, "the release is detected, the arms stop, and the order is done.", None),
        ("p2", 52.0, "It can move now, but the arms are small and weak.", None),

        ("c3", 0.3, "Phase 3: a wheeled dual-arm robot at a conveyor station.", None),
        ("p3", 5.6, "Scanning the inbound tote gives it the order,", None),
        ("p3", 9.6, "and it picks a gripper for the plush toy, suction for the box.", None),
        ("p3", 14.0, "It swaps tools from the caddy on its base with a quick changer,", None),
        ("p3", 31.5, "turns on the vacuum, and moves both items into the order tote.", None),
        ("p3", 45.2, "Once the arms are clear of the conveyor,", None),
        ("p3", 49.0, "the PLC drops the stopper and sends the tote to packing.", "the P L C drops the stopper, and sends the tote to packing."),
        ("p3", 55.5, "The suction tool goes back to the caddy.", None),
        ("p3", 65.6, "The conveyor carries the goods; the robot only picks and places.", None),

        ("c4", 0.3, "Phase 4 adds tools and robots, not a new hand.", None),
        ("p4", 0.6, "Three robots, two stations, one order wave.", None),
        ("p4", 4.6, "The fleet manager sends each order to a robot with the right tools,", None),
        ("p4", 11.8, "R2 swaps its soft fingers for a 4-cup pad; R1 swaps a gripper for suction.",
         "R two swaps its soft fingers for a four cup pad. R one swaps a gripper for suction."),
        ("p4", 32.2, "Station B lifts the big box with the 4-cup pad; station A uses suction and the gripper.",
         "Station B lifts the big box with the four cup pad. Station A uses suction and the gripper."),
        ("p4", 48.0, "Tools go back, and the order totes leave for packing.", None),
        ("p4", 62.6, "The tool wall holds six tools; a new product just needs a new tool.", None),
        ("p4", 71.8, "R1 drops to 24% battery and docks, and R3 takes over station A.",
         "R one drops to twenty-four percent battery and docks, and R three takes over station A."),
        ("p4", 83.4, "Same hardware, more robots, more throughput. That's Phase 4.", None),
    ],
}


def synth(lang):
    from supertonic import TTS
    tts = TTS()
    style = tts.get_voice_style(VOICE[lang])
    sr = tts.sample_rate
    clips = []
    for seg, off, sub, say in LINES[lang]:
        wav, dur = tts.synthesize(say or sub.replace("|", " "), voice_style=style, lang=lang, speed=SPEED[lang])
        w = np.asarray(wav, dtype=np.float32).reshape(-1)
        nz = np.nonzero(np.abs(w) > 0.01)[0]                     # trim leading/trailing silence
        if len(nz):
            w = w[max(0, nz[0] - int(0.03 * sr)): nz[-1] + int(0.08 * sr)]
        clips.append((SEG[seg] + off, w, sub, seg))
    return clips, sr


def check(clips, sr):
    ok = True
    for i, (t, w, sub, seg) in enumerate(clips):
        d = len(w) / sr
        nxt = clips[i + 1][0] if i + 1 < len(clips) else END
        slack = nxt - (t + d)
        flag = "" if slack >= 0.25 else "  <-- OVERLAP"
        ok &= slack >= 0.25
        print(f"{t:7.2f} +{d:5.2f}s  slack {slack:5.2f}{flag}  {sub}")
    return ok


def mix(clips, sr, path):
    n = int(END * sr) + 1
    track = np.zeros(n, np.float32)
    for t, w, _, _ in clips:
        a = int(t * sr)
        b = min(n, a + len(w))
        track[a:b] += w[: b - a]
    peak = np.abs(track).max()
    track *= 0.89 / max(peak, 1e-6)                                 # -1 dBFS peak
    import soundfile as sf
    sf.write(path, track, sr, subtype="PCM_16")


def chunks(text, maxw, width):
    """Split a line into subtitle cards no wider than maxw px: hard breaks at '|', then punctuation,
    then the space nearest the middle."""
    res = []
    for piece in [x.strip() for x in text.split("|") if x.strip()]:
        parts = [x for x in re.split(r"(?<=[,;.])\s+", piece) if x]
        cur = ""
        for x in parts:
            if cur and width(cur + " " + x) > maxw:
                res.append(cur)
                cur = x
            else:
                cur = (cur + " " + x).strip()
        stack = [cur]
        while stack:
            c = stack.pop(0)
            if width(c) <= maxw or " " not in c:
                res.append(c)
                continue
            sp = [m.start() for m in re.finditer(" ", c)]
            k = min(sp, key=lambda q: abs(q - len(c) / 2))
            stack[:0] = [c[:k], c[k + 1:]]
    return res


def ts_ass(t):
    h, r = divmod(t, 3600)
    m, s = divmod(r, 60)
    return f"{int(h)}:{int(m):02d}:{s:05.2f}"


def ts_srt(t):
    ms = int(round(t * 1000))
    h, ms = divmod(ms, 3600000)
    m, ms = divmod(ms, 60000)
    s, ms = divmod(ms, 1000)
    return f"{h:02d}:{m:02d}:{s:02d},{ms:03d}"


def subtitles(clips, sr, lang, ass_path, srt_path):
    from PIL import ImageFont
    fnt = (ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc", 30, index=1) if lang == "ko"
           else ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 26))
    width = fnt.getlength
    events = []
    for i, (t, w, sub, seg) in enumerate(clips):
        d = len(w) / sr
        nxt = clips[i + 1][0] if i + 1 < len(clips) else END
        end_all = min(nxt - 0.05, t + d + 0.6)
        cs = chunks(sub, 740 if seg == P4_PANEL[0] else 980, width)
        tot = sum(len(c) for c in cs)
        tt = t
        for k, c in enumerate(cs):
            te = end_all if k == len(cs) - 1 else tt + d * len(c) / tot
            events.append((tt, te, c, seg))
            tt = te
    font = "Noto Sans CJK KR" if lang == "ko" else "DejaVu Sans"
    hdr = f"""[Script Info]
ScriptType: v4.00+
PlayResX: 1280
PlayResY: 720
WrapStyle: 0

[V4+ Styles]
Format: Name, Fontname, Fontsize, PrimaryColour, SecondaryColour, OutlineColour, BackColour, Bold, Italic, Underline, StrikeOut, ScaleX, ScaleY, Spacing, Angle, BorderStyle, Outline, Shadow, Alignment, MarginL, MarginR, MarginV, Encoding
Style: Sub,{font},{30 if lang == "ko" else 26},&H00FFFFFF,&H00FFFFFF,&H50101418,&H00000000,1,0,0,0,100,100,0,0,3,9,0,2,40,40,52,1

[Events]
Format: Layer, Start, End, Style, Name, MarginL, MarginR, MarginV, Effect, Text
"""
    with open(ass_path, "w", encoding="utf-8") as fh:
        fh.write(hdr)
        for a, b, c, seg in events:
            mr = 455 if seg == P4_PANEL[0] else 40                   # stay left of the Phase 4 fleet panel
            fh.write(f"Dialogue: 0,{ts_ass(a)},{ts_ass(b)},Sub,,40,{mr},52,,{c}\n")
    with open(srt_path, "w", encoding="utf-8") as fh:
        for k, (a, b, c, _) in enumerate(events, 1):
            fh.write(f"{k}\n{ts_srt(a)} --> {ts_srt(b)}\n{c}\n\n")
    return events


def main(langs):
    for lang in langs:
        clips, sr = synth(lang)
        print(f"[{lang}] sample rate {sr}")
        if not check(clips, sr):
            print(f"[{lang}] timing overlaps - fix LINES before muxing")
            sys.exit(1)
        base = REEL[lang].replace(".mp4", "")
        wav = os.path.join(OUT, f"narr_{lang}.wav")
        ass = os.path.join(OUT, f"{base}.ass")
        srt = os.path.join(OUT, f"{base}.srt")
        mix(clips, sr, wav)
        subtitles(clips, sr, lang, ass, srt)
        out = os.path.join(OUT, f"{base}_narr.mp4")
        subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-i", os.path.join(OUT, REEL[lang]), "-i", wav,
                        "-vf", f"ass={ass}", "-c:v", "libx264", "-crf", "18", "-preset", "medium",
                        "-c:a", "aac", "-b:a", "160k", "-ar", "48000", "-shortest", "-movflags", "+faststart", out],
                       check=True)
        print(out)


if __name__ == "__main__":
    arg = sys.argv[1] if len(sys.argv) > 1 else "all"
    main(["ko", "en"] if arg == "all" else [arg])
