"""Roadmap reel: Phase 1 duo -> Phase 2 XLeRobot -> Phase 3 RB-Y1 cinematics with title cards (ffmpeg, CPU only).

    python3 make_reel.py   ->  out_reel/roadmap_reel_phase1-3.mp4
"""
import os
import subprocess

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out_reel")
W, H, FPS, CARD_S = 1280, 720, 30, 3.0
F = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FB = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
KO_F = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
KO_FB = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"

SEGMENTS = [
    ("card", "Logistics picking robot · roadmap", ["Concept videos – Isaac Sim", "Phase 1 → Phase 2 → Phase 3",
                                                    "scripted trajectories (not learned policies)"]),
    ("card", "Phase 1 · desk dual-arm", ["SO-ARM101 ×2  |  reBot Arm B601 ×2", "two benches, same order, top + wrist cameras"],
     [("Arms", "2× SO-ARM101 (purple)  ·  2× reBot Arm B601-DM"), ("Sensing", "top camera on a truss mast · wrist cameras"),
      ("Station", "fixed bench · tray · bin · E-stop · controller"), ("Task", "pick → scan SKU tag → handover → place")]),
    ("clip", "out_duo/phase1_duo_cinematic.mp4"),
    ("card", "Phase 2 · mobile dual-arm", ["XLeRobot-style cart · dual SO-ARM101", "drive to station → pick → scan → handover → place"],
     [("Base", "3-tier mesh cart on casters (XLeRobot-style)"), ("Arms", "2× SO-ARM101 on the top tier"),
      ("Sensing", "USB camera on a truss mast · wrist cameras"), ("Task", "drive in → pick → scan → handover → place → drive off")]),
    ("clip", "out_phase2/phase2_xlerobot_cinematic.mp4"),
    ("card", "Phase 3 · wheeled dual-arm at a conveyor station", ["RB-Y1 model · quick tool changer (gripper ↔ suction)",
                                                                 "inbound tote → scan → pick → order tote → outbound"],
     [("Robot", "RB-Y1 model · wheeled base · 6-DoF torso · 2× 7-DoF arms"), ("Tooling", "quick changer · gripper ↔ suction · caddy on the base"),
      ("Station", "inbound / outbound roller lanes · scanner · stoppers · photo-eyes"), ("Task", "scan → pick → order tote → PLC release")]),
    ("clip", "out_phase3_conveyor/phase3_conveyor_cinematic.mp4"),
]
SEGMENTS_KO = [
    ("card", "물류 피킹 로봇 · 로드맵", ["컨셉 영상 – Isaac Sim", "Phase 1 → Phase 2 → Phase 3", "스크립트 궤적 (학습 정책 아님)"]),
    ("card", "Phase 1 · 데스크 양팔", ["SO-ARM101 ×2  |  reBot Arm B601 ×2", "벤치 2개 · 같은 주문 · 상단 + 손목 카메라"],
     [("팔", "SO-ARM101 ×2 (보라)  ·  reBot Arm B601-DM ×2"), ("센싱", "트러스 마스트 상단 카메라 · 손목 카메라"),
      ("스테이션", "고정 벤치 · 트레이 · 빈 · 비상정지 · 컨트롤러"), ("작업", "피킹 → SKU 태그 스캔 → 핸드오버 → 적재")]),
    ("clip", "out_duo/phase1_duo_cinematic.mp4"),
    ("card", "Phase 2 · 모바일 양팔", ["XLeRobot 스타일 카트 · SO-ARM101 양팔", "스테이션 이동 → 피킹 → 스캔 → 핸드오버 → 적재"],
     [("베이스", "3단 메시 카트 + 캐스터 (XLeRobot 스타일)"), ("팔", "SO-ARM101 ×2 (최상단)"),
      ("센싱", "트러스 마스트 USB 카메라 · 손목 카메라"), ("작업", "진입 → 피킹 → 스캔 → 핸드오버 → 적재 → 이탈")]),
    ("clip", "out_phase2/phase2_xlerobot_cinematic.mp4"),
    ("card", "Phase 3 · 컨베이어 스테이션의 바퀴형 양팔", ["RB-Y1 모델 · 퀵 툴 체인저 (그리퍼 ↔ 흡착)", "입고 토트 → 스캔 → 피킹 → 주문 토트 → 출고"],
     [("로봇", "RB-Y1 모델 · 바퀴 베이스 · 6자유도 토르소 · 7자유도 팔 ×2"), ("툴링", "퀵 체인저 · 그리퍼 ↔ 흡착 · 베이스 캐디"),
      ("스테이션", "입고/출고 롤러 라인 · 스캐너 · 스토퍼 · 포토아이"), ("작업", "스캔 → 피킹 → 주문 토트 → PLC 배출")]),
    ("clip", "out_phase3_conveyor/phase3_conveyor_cinematic.mp4"),
]
P4_CLIP = "out_phase4/phase4_fleet_cinematic.mp4"
if os.path.exists(os.path.join(HERE, P4_CLIP)):
    SEGMENTS[0] = ("card", SEGMENTS[0][1], [SEGMENTS[0][2][0], "Phase 1 → Phase 2 → Phase 3 → Phase 4", SEGMENTS[0][2][2]])
    SEGMENTS += [
        ("card", "Phase 4 · scale out, not up: tool library + fleet", ["same RB-Y1-model hardware as Phase 3 · no new hand",
                                                                     "more tools per SKU class · 3 robots · 2 stations"],
         [("Robots", "3× Phase 3 robot (RB-Y1 model + quick changer)"), ("Tooling", "6-tool library · 2-finger · suction · 4-cup pad · soft · needle · bag"),
          ("Station", "2 pick stations on shared lanes · 2 auto-dock chargers"), ("Task", "wave dispatch by tool match · battery-aware hand-over")]),
        ("clip", P4_CLIP),
    ]
    SEGMENTS_KO[0] = ("card", SEGMENTS_KO[0][1], [SEGMENTS_KO[0][2][0], "Phase 1 → Phase 2 → Phase 3 → Phase 4", SEGMENTS_KO[0][2][2]])
    SEGMENTS_KO += [
        ("card", "Phase 4 · 업그레이드 대신 확장: 툴 라이브러리 + 플릿", ["Phase 3와 같은 RB-Y1 모델 하드웨어 · 새 핸드 없음",
                                                               "SKU 종류별 툴 추가 · 로봇 3대 · 스테이션 2곳"],
         [("로봇", "Phase 3 로봇 ×3 (RB-Y1 모델 + 퀵 체인저)"), ("툴링", "툴 6종 · 2지 · 흡착 · 4컵 패드 · 소프트 · 니들 · 백 클램프"),
          ("스테이션", "공유 라인의 피킹 스테이션 2곳 · 자동 도킹 충전기 2대"), ("작업", "툴 매칭 기반 웨이브 배차 · 배터리 기반 로봇 교대")]),
        ("clip", P4_CLIP),
    ]
REEL_NAME = "roadmap_reel_phase1-4.mp4" if SEGMENTS[-1][1] == P4_CLIP else "roadmap_reel_phase1-3.mp4"


def card(path, title, lines, specs=(), ko=False):
    if ko:
        fnt = lambda bold, size: ImageFont.truetype(KO_FB if bold else KO_F, size, index=1)
    else:
        fnt = lambda bold, size: ImageFont.truetype(FB if bold else F, size)
    im = Image.new("RGB", (W, H), (12, 16, 24))
    d = ImageDraw.Draw(im)
    y0 = H // 2 - (90 if specs else 0)
    d.rectangle([0, y0 - 4, W, y0 - 2], fill=(60, 120, 220))
    fs = 46
    while d.textlength(title, font=fnt(True, fs)) > W - 120:      # fit long titles
        fs -= 2
    d.text((W // 2, y0 - 40), title, font=fnt(True, fs), fill=(240, 244, 250), anchor="mm")
    for k, l in enumerate(lines):
        d.text((W // 2, y0 + 40 + 40 * k), l, font=fnt(False, 24), fill=(170, 182, 200), anchor="mm")
    if specs:                                     # hardware spec table
        ys = y0 + 40 + 40 * len(lines) + 20
        fv = fnt(False, 20)
        tw = 140 + max(d.textlength(v, font=fv) for _, v in specs)
        x0 = int((W - tw) / 2)
        x1 = x0 + 140
        d.rectangle([x0 - 24, ys - 14, x0 + tw + 24, ys + 38 * len(specs) - 4], fill=(20, 26, 38))
        for k, (lab, val) in enumerate(specs):
            yy = ys + 38 * k
            d.text((x0, yy), lab.upper(), font=fnt(True, 17), fill=(110, 160, 235))
            d.text((x1, yy), val, font=fv, fill=(215, 222, 232))
    d.text((W - 20, H - 20), ("컨셉 영상 – Isaac Sim" if ko else "Concept video – Isaac Sim"), font=fnt(False, 16), fill=(110, 120, 135), anchor="rd")
    im.save(path)


def build(segments, ko, name):
    parts = []
    tag = "ko" if ko else "en"
    for i, seg in enumerate(segments):
        p = os.path.join(OUT, f"part_{tag}{i:02d}.mp4")
        if seg[0] == "card":
            png = os.path.join(OUT, f"card_{tag}{i:02d}.png")
            card(png, seg[1], seg[2], seg[3] if len(seg) > 3 else (), ko=ko)
            cs = CARD_S + (1.8 if len(seg) > 3 else 0.0)      # time to read the spec table
            cmd = ["ffmpeg", "-loglevel", "error", "-y", "-loop", "1", "-t", str(cs), "-i", png,
                   "-vf", f"fps={FPS},fade=t=in:st=0:d=0.4,fade=t=out:st={cs - 0.4}:d=0.4,format=yuv420p"]
        else:
            clip = seg[1]
            if ko:
                k = clip.replace(".mp4", "_ko.mp4")
                if os.path.exists(os.path.join(HERE, k)):
                    clip = k
                else:
                    print(f"  [reel] no Korean clip yet for {clip} - using the English one")
            cmd = ["ffmpeg", "-loglevel", "error", "-y", "-i", os.path.join(HERE, clip),
                   "-vf", f"scale={W}:{H},fps={FPS},format=yuv420p"]
        subprocess.run(cmd + ["-c:v", "libx264", "-crf", "18", "-preset", "medium", "-an", p], check=True)
        parts.append(p)
    lst = os.path.join(OUT, f"list_{tag}.txt")
    with open(lst, "w") as fh:
        fh.writelines(f"file '{p}'\n" for p in parts)
    out = os.path.join(OUT, name)
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-f", "concat", "-safe", "0", "-i", lst, "-c", "copy", out], check=True)
    for p in parts:
        os.remove(p)
    os.remove(lst)
    print(out)


def main():
    os.makedirs(OUT, exist_ok=True)
    build(SEGMENTS, False, REEL_NAME)
    build(SEGMENTS_KO, True, REEL_NAME.replace(".mp4", "_ko.mp4"))


if __name__ == "__main__":
    main()
