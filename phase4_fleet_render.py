"""Isaac Sim renderer for phase4_fleet: two conveyor pick stations, three RB-Y1-model robots, tool library wall, chargers."""
import math
import os

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from urdf_kin import tf as TF
from phase3_conveyor_render import quat_wxyz, patched_urdf, mesh_prim

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOTS = ("R1", "R2", "R3")
TOOL_INFO = {   # kind: (label, accent, SKU class)
    "gripper": ("2-FINGER", (0.95, 0.45, 0.08), "rigid boxes · bottles"),
    "suction": ("SUCTION", (0.10, 0.45, 0.95), "small flat cartons"),
    "pad4": ("4-CUP PAD", (0.08, 0.72, 0.66), "large / heavy cartons"),
    "soft": ("SOFT FINGER", (0.92, 0.28, 0.55), "fragile · irregular"),
    "needle": ("NEEDLE", (0.58, 0.36, 0.88), "textiles · foam"),
    "bagclamp": ("BAG CLAMP", (0.95, 0.80, 0.12), "polybags · sacks"),
}
USE_KO = {"gripper": "2지 · 견고한 박스/병", "suction": "흡착 · 소형 평면 박스", "pad4": "4컵 패드 · 대형/중량 박스",
          "soft": "소프트 핑거 · 깨지기 쉬운 물품", "needle": "니들 · 원단/폼", "bagclamp": "백 클램프 · 폴리백/포대"}
WALL_ORDER = ("gripper", "suction", "pad4", "soft", "needle", "bagclamp")
VIS = {"R1": {"gripper": "gripper", "suction": "suction"}, "R2": {"gripper": "soft", "suction": "pad4"},
       "R3": {"gripper": "gripper", "suction": "suction"}}
STATION = {"R1": "A", "R2": "B"}
FOCUS = ((0.0, "fleet"), (14.0, "B"), (21.0, "A"), (28.5, "B"), (35.5, "A"), (42.5, "both"), (49.5, "B"), (56.5, "A"),
         (63.0, "wall"), (69.0, "swap"))


KO_FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
KO_FONT_B = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
TOOL_KO = {"gripper": "2지 그리퍼", "suction": "흡착", "pad4": "4컵 패드", "soft": "소프트 핑거", "needle": "니들", "bagclamp": "백 클램프"}
ACT_KO = {"Drive to pick station": "{st} 스테이션으로 이동", "Docked · station B": "도킹 · {st} 스테이션", "Tool plan": "툴 계획",
          "Tool change · gripper → suction": "툴 교체 · {a} → {b}", "Tool change · suction → gripper": "툴 교체 · {b} → {a}",
          "Dual-arm pick": "양팔 피킹", "Place into tote": "토트에 적재", "Drive to outbound": "{out}"}


class FleetOverlay:
    def __init__(self, plan, lang="en"):
        from PIL import ImageFont
        import phase4_fleet as p4
        self.plan, self.cfg, self.off, self.ko = plan, plan.cfg, p4.OFF_R1, lang == "ko"
        v = self.cfg["video"]
        self._F = {}
        if self.ko:
            self.font = lambda s, b=False: self._F.setdefault((s, b), ImageFont.truetype(KO_FONT_B if b else KO_FONT, s, index=1))
        else:
            self.font = lambda s, b=False: self._F.setdefault((s, b), ImageFont.truetype(v["font_bold"] if b else v["font"], s))
        eA, eB = plan.planA.ev, plan.planB.ev
        o = self.off
        self.tc = {"R1": [(o + eA["tc1_start"], o + eA["lock_suction"]), (o + eA["tc2_start"], o + eA["lock_gripper"])],
                   "R2": [(eB["tc1_start"], eB["lock_suction"]), (eB["tc2_start"], eB["lock_gripper"])]}
        self.dock = {"R1": o + eA["drive_in_t1"], "R2": eB["drive_in_t1"]}

    def L(self, en, ko):
        return ko if self.ko else en

    def box(self, d, xy, text, font, fg=(255, 255, 255), bg=(0, 0, 0, 150), pad=8, anchor="la"):
        bb = d.textbbox(xy, text, font=font, anchor=anchor)
        d.rounded_rectangle([bb[0] - pad, bb[1] - pad, bb[2] + pad, bb[3] + pad], radius=6, fill=bg)
        d.text(xy, text, font=font, fill=fg, anchor=anchor)
        return bb

    def pct(self, d, xy, b, chg, size, col):
        """battery % + charging bolt (bolt drawn with DejaVu: the CJK font has no U+26A1)."""
        from PIL import ImageFont
        f = self.font(size, True)
        d.text(xy, f"{b:.0f}%", font=f, fill=col)
        if chg:
            x = xy[0] + d.textlength(f"{b:.0f}% ", font=f)
            fb = self._F.setdefault(("bolt", size), ImageFont.truetype(self.cfg["video"]["font_bold"], size))
            d.text((x, xy[1]), "⚡", font=fb, fill=col)

    def tool(self, n, mounted):
        if mounted not in VIS[n]:
            return self.L("— (changing)", "— (교체 중)")
        k = VIS[n][mounted]
        return TOOL_KO[k] if self.ko else TOOL_INFO[k][0]

    # ------------------------------------------------------------------ fleet state
    def battery(self, n, t):
        ev = self.plan.ev
        b0, b1 = self.cfg["robots"][n]["battery"]
        if n == "R1":
            if t >= ev["R1_out1"]:
                return b1 + 0.15 * (t - ev["R1_out1"]), True
            return b0 + (b1 - b0) * min(1.0, t / ev["R1_out0"]), False
        if n == "R3":
            if t < ev["R3_go"]:
                return b0 + (b1 - b0) * t / ev["R3_go"], True
            return b1 - 0.6 * (t - ev["R3_go"]) / 12.0, False
        return b0 + (b1 - b0) * t / self.plan.T_total, False

    def location(self, n, t):
        ev = self.plan.ev
        S = self.L("STN ", "")
        A, B = (S + "A", S + "B") if not self.ko else ("A 스테이션", "B 스테이션")
        if n == "R1":
            return ("→ " + A if t < self.dock["R1"] else A if t < ev["R1_out0"] else "→ C2" if t < ev["R1_out1"] else "C2")
        if n == "R2":
            return "→ " + B if t < self.dock["R2"] else B
        return "C1" if t < ev["R3_go"] else "→ " + A if t < ev["R3_docked"] else A

    def state(self, n, f):
        ev, t = self.plan.ev, f["t"]
        if n == "R3":
            return (self.L("standby · charging", "대기 · 충전 중") if t < ev["R3_go"] else
                    self.L("hand-over → station A", "교대 → A 스테이션") if t < ev["R3_docked"] else self.L("docked · ready", "도킹 · 준비 완료"))
        if n == "R1" and t >= ev["R1_out0"]:
            return self.L("low battery → charger C2", "배터리 부족 → 충전기 C2") if t < ev["R1_out1"] else self.L("charging", "충전 중")
        if n == "R1" and t < self.off:
            return self.L("waiting for dispatch", "배차 대기")
        if n == "R2" and t >= ev["R2_back"] + 0.5:
            return self.L("ready · next totes", "준비 · 다음 토트 대기")
        return self.act(n, f["robots"][n]["act"])

    def act(self, n, a):
        st = STATION.get(n, "A")
        if self.ko:
            ta, tb = ("소프트 핑거", "4컵 패드") if n == "R2" else ("2지", "흡착")
            fmt = ACT_KO.get(a)
            return fmt.format(st=st, a=ta, b=tb, out="충전기 C2로 이동" if n == "R1" else "출고로 이동") if fmt else a
        a = a.replace("station B", f"station {st}").replace("Drive to pick station", f"Drive to station {st}")
        if n == "R1":
            a = a.replace("Drive to outbound", "Drive to charger C2")
        if n in ("R1", "R3"):
            a = a.replace("gripper → suction", "2-finger → suction").replace("suction → gripper", "suction → 2-finger")
        if n == "R2":
            a = a.replace("gripper → suction", "soft finger → 4-cup pad").replace("suction → gripper", "4-cup → soft finger")
        return a

    def banners(self, t):
        ev = self.plan.ev
        out = []
        tc = self.tc
        L = self.L

        def add(cond, text, col):
            if cond:
                out.append((text, col))
        add(ev["R1_out0"] <= t < ev["R3_go"] + 3.0, L("R1 BATTERY 24% → CHARGER C2  ·  R3 DISPATCHED TO STATION A",
                                                      "R1 배터리 24% → 충전기 C2  ·  R3 A 스테이션 투입"), (235, 150, 30))
        add(ev["R3_docked"] <= t, L("R3 DOCKED AT STATION A · NEXT TOTES INDEXED ✓", "R3 A 스테이션 도킹 · 다음 토트 투입 ✓"), (40, 200, 90))
        add(63.5 <= t < 69.5, L("TOOL LIBRARY · fleet manager matches SKU → tool → robot",
                                "툴 라이브러리 · 플릿 매니저가 SKU → 툴 → 로봇 매칭"), (30, 110, 200))
        add(3.2 <= t < 9.0, L("WAVE W-12 · ORDER #1031 → STATION B · R2 (soft finger + 4-cup pad)",
                              "웨이브 W-12 · 주문 #1031 → B 스테이션 · R2 (소프트 핑거 + 4컵 패드)"), (30, 110, 200))
        add(4.0 <= t < 10.5, L("ORDER #1026 → STATION A · R1 (2-finger + suction)", "주문 #1026 → A 스테이션 · R1 (2지 그리퍼 + 흡착)"), (30, 110, 200))
        add(tc["R2"][0][0] <= t < tc["R2"][0][1] + 1.2, L("R2 TOOL CHANGE · soft finger → 4-CUP PAD", "R2 툴 교체 · 소프트 핑거 → 4컵 패드"), (235, 150, 30))
        add(tc["R1"][0][0] <= t < tc["R1"][0][1] + 1.2, L("R1 TOOL CHANGE · 2-finger → SUCTION", "R1 툴 교체 · 2지 그리퍼 → 흡착"), (235, 150, 30))
        add(ev["R2_attach"] <= t < ev["R2_rel_c"], L("R2 VACUUM ON · 4-cup pad · SKU-21 large carton", "R2 진공 ON · 4컵 패드 · SKU-21 대형 박스"), (20, 120, 220))
        add(ev["R1_attach"] <= t < ev["R1_rel_c"], L("R1 VACUUM ON · suction · SKU-07 carton", "R1 진공 ON · 흡착 · SKU-07 박스"), (20, 120, 220))
        add(ev["R2_done"] <= t < ev["B_rel"] + 3.2, L("STATION B CLEAR → ORDER #1031 TO PACKING ✓", "B 스테이션 완료 → 주문 #1031 포장 라인으로 ✓"), (40, 200, 90))
        add(ev["R1_done"] <= t < ev["A_rel"] + 3.2, L("STATION A CLEAR → ORDER #1026 TO PACKING ✓", "A 스테이션 완료 → 주문 #1026 포장 라인으로 ✓"), (40, 200, 90))
        add(tc["R2"][1][0] + 3.5 <= t < tc["R2"][1][1], L("R2 TOOL CHANGE · returning 4-cup pad", "R2 툴 교체 · 4컵 패드 반납"), (235, 150, 30))
        add(tc["R1"][1][0] + 3.5 <= t < min(tc["R1"][1][1], 63.5), L("R1 TOOL CHANGE · returning suction tool", "R1 툴 교체 · 흡착 툴 반납"), (235, 150, 30))
        return out[:2]

    def focus(self, t):
        k = "fleet"
        for t0, name in FOCUS:
            if t >= t0:
                k = name
        return k

    # ------------------------------------------------------------------ drawing
    def fleet_box(self, d, x1, y1, sc, f, alpha=170):
        """Compact fleet table anchored at its bottom-right corner (x1, y1)."""
        t = f["t"]
        fs = int(15 * sc)
        rh = int(23 * sc)
        cx_loc, cx_tool, cx_bat = (44, 140, 282) if self.ko else (44, 122, 272)
        w, h = int((410 if self.ko else 400) * sc), int(24 * sc) + 3 * rh + int(10 * sc)
        x0, y0 = x1 - w, y1 - h
        d.rounded_rectangle([x0, y0, x1, y1], radius=int(7 * sc), fill=(10, 14, 22, alpha))
        d.text((x0 + int(10 * sc), y0 + int(5 * sc)), self.L("FLEET · wave W-12", "플릿 · 웨이브 W-12"), font=self.font(int(13 * sc), True), fill=(150, 175, 210))
        for k, n in enumerate(ROBOTS):
            yy = y0 + int(26 * sc) + k * rh
            r = f["robots"][n]
            m = r["mounted"]
            acc = TOOL_INFO[VIS[n][m]][1] if m in VIS[n] else (0.5, 0.5, 0.5)
            d.text((x0 + int(10 * sc), yy), n, font=self.font(fs, True), fill=(240, 244, 250))
            d.text((x0 + int(cx_loc * sc), yy), self.location(n, t), font=self.font(int(fs * (0.9 if self.ko else 1))), fill=(200, 208, 220))
            d.rounded_rectangle([x0 + int(cx_tool * sc), yy + int(2 * sc), x0 + int((cx_tool + 8) * sc), yy + int(15 * sc)], radius=2,
                                fill=tuple(int(255 * c) for c in acc))
            d.text((x0 + int((cx_tool + 14) * sc), yy), self.tool(n, m).replace("— (changing)", "changing").replace("— (교체 중)", "교체 중"),
                   font=self.font(int(fs * (0.9 if self.ko else 1)), True), fill=(235, 238, 244))
            b, chg = self.battery(n, t)
            bx = x0 + int(cx_bat * sc)
            bw, bh = int(50 * sc), int(14 * sc)
            col = (230, 70, 50) if b < 25.5 else (240, 180, 40) if b < 40 else (60, 200, 100)
            d.rectangle([bx, yy + int(2 * sc), bx + bw, yy + int(2 * sc) + bh], outline=(170, 175, 185), width=max(1, int(sc)))
            d.rectangle([bx + bw + 1, yy + int(6 * sc), bx + bw + int(4 * sc), yy + int(12 * sc)], fill=(170, 175, 185))
            d.rectangle([bx + 2, yy + int(2 * sc) + 2, bx + 2 + int((bw - 4) * b / 100), yy + int(2 * sc) + bh - 2], fill=col)
            self.pct(d, (bx + bw + int(10 * sc), yy), b, chg, fs, col)

    def draw(self, img, f):
        from PIL import Image, ImageDraw
        W, H = img.size
        sc = W / 1280.0
        t = f["t"]
        L = self.L
        base = img.convert("RGBA")
        lay = Image.new("RGBA", img.size, (0, 0, 0, 0))
        d = ImageDraw.Draw(lay)
        if t < 3.2:
            a = 1.0 if t < 2.6 else max(0.0, (3.2 - t) / 0.6)
            d.rectangle([0, int(H * 0.36), W, int(H * 0.62)], fill=(10, 14, 22, int(185 * a)))
            d.text((W // 2, int(H * 0.46)), L(self.cfg["text"]["title"], "오더 웨이브 W-12 – 스테이션 2곳 · 로봇 3대"),
                   font=self.font(int(44 * sc), True), fill=(255, 255, 255, int(255 * a)), anchor="mm")
            d.text((W // 2, int(H * 0.545)), L(self.cfg["text"]["title_sub"], "Phase 4 · 툴 라이브러리 확장 + 다중 로봇 운용 (Phase 3 하드웨어 그대로)"),
                   font=self.font(int(22 * sc)), fill=(210, 220, 235, int(255 * a)), anchor="mm")
        else:
            fo = self.focus(t)
            if fo in ("A", "B"):
                n = "R1" if fo == "A" else "R2"
                label = L(f"Station {fo} · {n} · ", f"{fo} 스테이션 · {n} · ") + self.act(n, f["robots"][n]["act"])
                m = f["robots"][n]["mounted"]
                acc = TOOL_INFO[VIS[n][m]][1] if m in VIS[n] else (0.47, 0.47, 0.47)
                self.box(d, (W - int(18 * sc), int(18 * sc)), L(f"{n} tool: ", f"{n} 툴: ") + self.tool(n, m), self.font(int(20 * sc), True),
                         bg=tuple(int(225 * c) for c in acc) + (215,), anchor="ra")
            else:
                label = {"fleet": L("Fleet · 2 stations · 3 robots", "플릿 · 스테이션 2곳 · 로봇 3대"),
                         "both": L("Both stations · dual-arm pick & place", "두 스테이션 동시 · 양팔 피킹 & 적재"),
                         "wall": L("Tool library · 6 quick-change tools", "툴 라이브러리 · 퀵체인지 툴 6종"),
                         "swap": L("Fleet · battery-aware hand-over", "플릿 · 배터리 기반 로봇 교대")}[fo]
            self.box(d, (int(18 * sc), int(18 * sc)), label, self.font(int(24 * sc), True))
            self.fleet_box(d, W - int(14 * sc), H - int(52 * sc), sc, f)
        y = int(70 * sc)
        for text, col in self.banners(t):
            self.box(d, (W // 2, y), text, self.font(int(24 * sc), True), bg=col + (215,), pad=int(10 * sc), anchor="ma")
            y += int(50 * sc)
        v = self.cfg["video"]
        self.box(d, (W - int(14 * sc), H - int(14 * sc)), L(v["caption"], "컨셉 영상 – Isaac Sim"), self.font(int(16 * sc)), anchor="rd",
                 bg=(0, 0, 0, 140), pad=int(6 * sc))
        self.box(d, (int(14 * sc), H - int(14 * sc)),
                 L(v["phase_tag"], "Phase 4 · Phase 3와 같은 RB-Y1 모델 하드웨어: 툴 라이브러리 확장 + 로봇 3대 · 컨베이어 스테이션 2곳 · "
                                   "스크립트 경로/관절 궤적 (학습 정책 아님)"),
                 self.font(max(10, int(12 * sc))), anchor="ld", bg=(0, 0, 0, 120), pad=int(6 * sc), fg=(220, 225, 230))
        return Image.alpha_composite(base, lay).convert("RGB")

    def order_state(self, st, t):
        ev = self.plan.ev
        L = self.L
        n = "R1" if st == "A" else "R2"
        disp = ev["dispA"] if st == "A" else ev["dispB"]
        if t < disp:
            return L("queued", "대기")
        if t < self.dock[n] + 1.0:
            return L(f"→ station {st} · totes indexing", f"→ {st} 스테이션 · 토트 투입 중")
        if t < self.tc[n][0][1]:
            return L(f"{n} tool change", f"{n} 툴 교체")
        if t < ev[f"{n}_rel_p"]:
            return L(f"{n} picking", f"{n} 피킹 중")
        if t < ev[f"{n}_rel_c"]:
            return L("filling", "적재 중")
        if t < ev[f"{n}_done"]:
            return L("filled ✓", "적재 완료 ✓")
        return L("→ packing ✓", "→ 포장 ✓")

    def status(self, size, f):
        from PIL import Image, ImageDraw
        W, H = size
        L = self.L
        im = Image.new("RGB", size, (14, 18, 26))
        d = ImageDraw.Draw(im)
        ev, t = self.plan.ev, f["t"]
        d.text((16, 8), L("Fleet manager · wave W-12", "플릿 매니저 · 웨이브 W-12"), font=self.font(19, True), fill=(235, 240, 248))
        d.text((16, 36), L("Phase 4 · Phase 3 hardware ×3 + tool library", "Phase 4 · Phase 3 하드웨어 ×3 + 툴 라이브러리"), font=self.font(13), fill=(160, 170, 185))
        d.rectangle([16, 58, W - 16, 63], fill=(40, 46, 58))
        d.rectangle([16, 58, 16 + int((W - 32) * t / self.plan.T_total), 63], fill=(80, 160, 240))
        yy = 70
        for lab, st in ((L("#1026 · SKU-01 plush + SKU-07 carton", "#1026 · SKU-01 인형 + SKU-07 박스"), "A"),
                        (L("#1031 · SKU-14 polybag + SKU-21 carton", "#1031 · SKU-14 폴리백 + SKU-21 대형 박스"), "B")):
            d.text((16, yy), lab, font=self.font(13), fill=(150, 160, 175))
            d.text((W - 16, yy), self.order_state(st, t), font=self.font(13, True), fill=(230, 235, 242), anchor="ra")
            yy += 21
        yy += 6
        d.line([16, yy, W - 16, yy], fill=(40, 46, 58), width=1)
        yy += 8
        cols = (16, 62, 140, 262, 352) if not self.ko else (16, 56, 150, 262, 340)
        for k, hdr in zip(cols, L(("robot", "where", "tool", "battery", "state"), ("로봇", "위치", "툴", "배터리", "상태"))):
            d.text((k, yy), hdr, font=self.font(11), fill=(110, 120, 135))
        yy += 17
        for n in ROBOTS:
            r = f["robots"][n]
            b, chg = self.battery(n, t)
            col = (230, 90, 70) if b < 25.5 else (230, 235, 242)
            d.text((cols[0], yy), n, font=self.font(14, True), fill=(240, 244, 250))
            d.text((cols[1], yy), self.location(n, t), font=self.font(13), fill=(200, 208, 220))
            d.text((cols[2], yy), self.tool(n, r["mounted"]), font=self.font(13, True), fill=(230, 235, 242))
            self.pct(d, (cols[3], yy), b, chg, 13, col)
            d.text((cols[4], yy), self.state(n, f)[:38], font=self.font(12), fill=(200, 208, 220))
            yy += 22
        yy += 6
        d.line([16, yy, W - 16, yy], fill=(40, 46, 58), width=1)
        yy += 8
        c1 = L("R3 charging", "R3 충전 중") if t < ev["R3_go"] else L("free", "비어 있음")
        c2 = L("free", "비어 있음") if t < ev["R1_out1"] else L("R1 charging", "R1 충전 중")
        d.text((16, yy), L(f"Charger C1: {c1}     Charger C2: {c2}", f"충전기 C1: {c1}     충전기 C2: {c2}"), font=self.font(13), fill=(200, 208, 220))
        yy += 21
        d.text((16, yy), L("Tool library: 2-finger · suction · 4-cup pad · soft finger · needle · bag clamp",
                           "툴 라이브러리: 2지 · 흡착 · 4컵 패드 · 소프트 핑거 · 니들 · 백 클램프"), font=self.font(12), fill=(150, 160, 175))
        d.text((16, H - 22), L("Scripted keyframes · per-robot policy slot = base vel + 2×7 arm + torso",
                               "스크립트 키프레임 · 로봇별 정책 슬롯 = 베이스 속도 + 2×7 팔 + 토르소"), font=self.font(11), fill=(120, 130, 145))
        return im


def compose(ovl, rgb, f):
    """rgb: dict hero (W×H), head_R1, head_R2 (cw×chh) uint8 arrays -> (cinematic, grid) PIL images with overlays."""
    from PIL import Image, ImageDraw
    vc = ovl.cfg["video"]
    cw, chh = vc["cam_res"]
    L = ovl.L
    hero = ovl.draw(Image.fromarray(rgb["hero"]), f)
    grid = Image.new("RGB", (2 * cw, 2 * chh), (8, 10, 14))
    grid.paste(Image.fromarray(rgb["head_R1"]), (0, 0))
    grid.paste(Image.fromarray(rgb["head_R2"]), (cw, 0))
    grid.paste(Image.fromarray(rgb["hero"]).resize((cw, chh), Image.LANCZOS), (0, chh))
    grid.paste(ovl.status((cw, chh), f), (cw, chh))
    d = ImageDraw.Draw(grid, "RGBA")
    ev, t = ovl.plan.ev, f["t"]
    r1 = (L("station A", "A 스테이션") if t < ev["R1_out0"] else L("→ charger C2", "→ 충전기 C2") if t < ev["R1_out1"] else L("charger C2", "충전기 C2"))
    for (x, y, lab) in ((0, 0, L("R1 HEAD CAMERA · ", "R1 헤드 카메라 · ") + r1), (cw, 0, L("R2 HEAD CAMERA · station B", "R2 헤드 카메라 · B 스테이션")),
                        (0, chh, L("CINEMATIC", "시네마틱"))):
        ovl.box(d, (x + 10, y + 10), lab, ovl.font(13), bg=(0, 0, 0, 150), pad=5)
    for x, nm in ((0, "R1"), (cw, "R2")):
        m = f["robots"][nm]["mounted"]
        acc = TOOL_INFO[VIS[nm][m]][1] if m in VIS[nm] else (0.47, 0.47, 0.47)
        ovl.box(d, (x + cw - 10, 10), ovl.tool(nm, m), ovl.font(13, True), bg=tuple(int(225 * c) for c in acc) + (215,), pad=5, anchor="ra")
    ovl.box(d, (2 * cw - 10, chh - 10), L(vc["caption"], "컨셉 영상 – Isaac Sim"), ovl.font(12), anchor="rd", bg=(0, 0, 0, 150), pad=5)
    return hero, grid


def overlay_videos(plan, langs=("ko", "en")):
    """CPU pass: raw GPU renders (out_phase4/raw/*.mp4) -> cinematic + grid videos per language."""
    import imageio.v2 as imageio
    from phase3_rby1 import P
    cfg = plan.cfg
    out = P(cfg["paths"]["out_dir"])
    raw = os.path.join(out, "raw")
    rd = {k: imageio.get_reader(os.path.join(raw, f"{k}.mp4")) for k in ("hero", "head_R1", "head_R2")}
    ovls = {lg: FleetOverlay(plan, lg) for lg in langs}
    sfx = {"en": "", "ko": "_ko"}
    vc = cfg["video"]
    wr = {}
    for lg in langs:
        for k in ("hero", "grid"):
            fn = cfg["paths"][f"video_{k}"].replace(".mp4", f"{sfx[lg]}.mp4")
            wr[(lg, k)] = imageio.get_writer(os.path.join(out, fn), fps=vc["fps"], codec="libx264", quality=vc["crf_quality"],
                                             pixelformat="yuv420p", macro_block_size=8)
    its = {k: r.iter_data() for k, r in rd.items()}
    n = 0
    for i, f in enumerate(plan.frames):
        try:
            rgb = {k: next(it) for k, it in its.items()}
        except StopIteration:
            break
        for lg in langs:
            hero, grid = compose(ovls[lg], rgb, f)
            wr[(lg, "hero")].append_data(np.asarray(hero))
            wr[(lg, "grid")].append_data(np.asarray(grid))
        n += 1
        if i % 300 == 0:
            print(f"[overlay] {i}/{len(plan.frames)}", flush=True)
    for w in wr.values():
        w.close()
    print(f"[overlay] wrote {n} frames × {len(langs)} languages", flush=True)



def render(plan, args):
    cfg = plan.cfg
    import phase4_fleet as p4
    from isaaclab.app import AppLauncher
    app = AppLauncher(headless=True, enable_cameras=True).app
    import torch
    import imageio.v2 as imageio
    from PIL import Image, ImageDraw
    import isaaclab.sim as sim_utils
    from isaaclab.sim.converters import UrdfConverterCfg
    from isaaclab.assets import Articulation, ArticulationCfg
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.sensors import Camera, CameraCfg
    from pxr import Gf, UsdGeom, Vt, UsdShade, Usd
    import omni.usd
    import warehouse_env
    import hw_details as hw
    from phase3_rby1 import caddy_obstacles, P
    from phase3_conveyor import rail_top

    rc, vc = cfg["render"], cfg["video"]
    fps = vc["fps"]
    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=rc["physics_dt"], device="cuda:0",
                                                              render=sim_utils.RenderCfg(rendering_mode=rc["rendering_mode"])))
    stage = omni.usd.get_context().get_stage()

    def mat(c, rough=0.6, metal=0.0):
        return sim_utils.PreviewSurfaceCfg(diffuse_color=tuple(float(x) for x in c), roughness=rough, metallic=metal)

    def cube(path, size, pos, color, rough=0.6, metal=0.0, rot=(1, 0, 0, 0)):
        c = sim_utils.CuboidCfg(size=tuple(float(v) for v in size), visual_material=mat(color, rough, metal))
        c.func(path, c, translation=tuple(float(v) for v in pos), orientation=tuple(float(v) for v in rot))

    def cyl(path, r, h, pos, color, rough=0.5, metal=0.0, axis="Z", rot=(1, 0, 0, 0)):
        c = sim_utils.CylinderCfg(radius=float(r), height=float(h), axis=axis, visual_material=mat(color, rough, metal))
        c.func(path, c, translation=tuple(float(v) for v in pos), orientation=tuple(float(v) for v in rot))

    def emis(path, size, pos, color, k=6.0):
        c = sim_utils.CuboidCfg(size=tuple(float(v) for v in size),
                                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=color, emissive_color=tuple(k * c_ for c_ in color), roughness=0.4))
        c.func(path, c, translation=tuple(float(v) for v in pos))
    mats = {}

    def mkmat(path, color, rough=0.5, metal=0.1):
        key = (tuple(round(c, 3) for c in color), rough, metal)
        if key not in mats:
            mp = f"/World/Looks/m{len(mats)}"
            m = mat(color, rough, metal)
            m.func(mp, m)
            mats[key] = UsdShade.Material(stage.GetPrimAtPath(mp))
        UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(path)).Bind(mats[key])

    def xform(path):
        prim = stage.DefinePrim(path, "Xform")
        x = UsdGeom.Xformable(prim)
        return x.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble), x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)

    def set_pose(ops, T):
        ops[0].Set(Gf.Vec3d(*map(float, T[:3, 3])))
        w, x, y, z = quat_wxyz(T[:3, :3])
        ops[1].Set(Gf.Quatd(w, Gf.Vec3d(x, y, z)))

    def vis(prim_path):
        return UsdGeom.Imageable(stage.GetPrimAtPath(prim_path))

    def show(im, on):
        (im.MakeVisible if on else im.MakeInvisible)()

    sdir = os.path.join(HERE, "build", "signs_p4")
    os.makedirs(sdir, exist_ok=True)
    Rface = {"+x": np.eye(3), "-x": Rot.from_euler("z", 180, degrees=True).as_matrix(),
             "-y": Rot.from_euler("z", -90, degrees=True).as_matrix(), "+y": Rot.from_euler("z", 90, degrees=True).as_matrix()}

    # ---------------------------------------------------------------- environment + shared conveyor lanes
    envh = warehouse_env.build(stage, sim_utils, cfg["environment"], None, mat)
    fz = envh["env"]["floor_z"]
    cv = cfg["conveyor"]
    y0, y1 = cv["y_range"]
    Lc, yc = y1 - y0, (y0 + y1) / 2
    fw, fh = cv["frame"]
    fcol, rcol = cv["frame_color"], cv["roller_color"]
    inner, rr = cv["inner"], cv["roller_r"]
    leg_col, dark = (0.62, 0.64, 0.67), (0.10, 0.10, 0.11)
    for lane, xc in cv["lanes"].items():
        root = f"/World/Conveyor/{lane}"
        for s in (-1, 1):
            top = rail_top(cv, lane, s)
            xm = xc + s * (inner / 2 + fw / 2)
            cube(f"{root}/Frame{s + 1}", (fw, Lc, fh), (xm, yc, top - fh / 2), fcol, 0.45, 0.25)
            cube(f"{root}/FrameLip{s + 1}", (fw + 0.002, Lc, 0.006), (xm, yc, top - 0.003), (0.07, 0.20, 0.45), 0.4, 0.3)
            if (lane == "in" and s < 0) or (lane == "out" and s > 0):
                for k, yz in enumerate(np.arange(y0 + 0.45, y1, 0.9)):
                    xo = xm + s * (fw / 2 + 0.012)
                    cube(f"{root}/Zone{k}", (0.024, 0.11, 0.05), (xo, yz, top - fh / 2), dark, 0.5, 0.2)
                    emis(f"{root}/ZoneLed{k}", (0.004, 0.008, 0.008), (xo + s * 0.013, yz + 0.035, top - fh / 2 + 0.012), (0.1, 0.9, 0.3))
        n = int(Lc / cv["pitch"])
        for k in range(n):
            cyl(f"{root}/Roller{k:03d}", rr, inner - 0.006, (xc, y0 + cv["pitch"] * (k + 0.5), -rr), rcol, 0.28, 0.85, axis="X")
        for k, yl in enumerate(np.arange(y0 + 0.2, y1, cv["leg_every"])):
            for s in (-1, 1):
                xl = xc + s * (inner / 2 + fw / 2)
                top = rail_top(cv, lane, s)
                lh = (top - fh) - fz
                cube(f"{root}/Leg{k}_{s + 1}", (0.04, 0.04, lh), (xl, yl, fz + lh / 2), leg_col, 0.35, 0.6)
                cube(f"{root}/Foot{k}_{s + 1}", (0.08, 0.08, 0.012), (xl, yl, fz + 0.006), dark, 0.5)
            cube(f"{root}/Brace{k}", (inner + 2 * fw, 0.03, 0.03), (xc, yl, fz + 0.22), leg_col, 0.35, 0.6)
        for e, ye in (("A", y0 + 0.015), ("B", y1 - 0.015)):
            cube(f"{root}/EndCap{e}", (inner + 2 * fw, 0.03, fh), (xc, ye, cv["frame_top"] - fh / 2), fcol, 0.45, 0.25)
    xm_gap = (cv["lanes"]["in"] + cv["lanes"]["out"]) / 2
    cube("/World/Conveyor/CableTray", (0.05, Lc - 0.1, 0.03), (xm_gap, yc, -0.22), (0.55, 0.57, 0.6), 0.5, 0.6)

    # stoppers + photo-eyes at both stations
    st_cfg, to = cfg["src_tote"], cfg["tote"]
    tote_len = {"in": st_cfg["inner"][1] + 2 * st_cfg["wall"], "out": to["inner"][1] + 2 * to["wall"]}
    ops_stop, led = {}, {}
    for stn, ys0 in cfg["stations"].items():
        for lane, xc in cv["lanes"].items():
            ys = ys0 + tote_len[lane] / 2 + 0.022
            r = f"/World/Stopper{stn}/{lane}"
            cube(f"{r}/Housing", (0.12, 0.07, 0.08), (xc, ys, -0.10), (0.30, 0.31, 0.33), 0.4, 0.6)
            o = xform(f"{r}/Blade")
            cube(f"{r}/Blade/b", (0.16, 0.012, 0.06), (0, 0, 0), (0.95, 0.75, 0.08), 0.45, 0.2)
            cube(f"{r}/Blade/stripe", (0.161, 0.013, 0.012), (0, 0, 0.012), (0.08, 0.08, 0.08), 0.5)
            ops_stop[(stn, lane)] = (o, np.array([xc, ys, 0.0]))
            s = -1 if lane == "in" else 1
            xs = xc + s * (inner / 2 + fw + 0.016)
            ye = ys0 - 0.12
            r = f"/World/PhotoEye{stn}/{lane}"
            cube(f"{r}/Bracket", (0.034, 0.03, 0.07), (xs, ye, rail_top(cv, lane, s) + 0.005), (0.55, 0.57, 0.6), 0.4, 0.6)
            cube(f"{r}/Body", (0.026, 0.022, 0.042), (xs, ye, 0.055), (0.14, 0.15, 0.17), 0.5, 0.2)
            cyl(f"{r}/Lens", 0.006, 0.004, (xs - s * 0.014, ye, 0.058), (0.35, 0.05, 0.05), 0.15, 0.3, axis="X")
            for state, col in (("on", (1.0, 0.55, 0.05)), ("off", (0.1, 0.9, 0.3))):
                emis(f"{r}/Led_{state}", (0.006, 0.006, 0.004), (xs, ye, 0.0785), col)
                led[(stn, lane, state)] = vis(f"{r}/Led_{state}")
            xr = xc - s * (inner / 2 + fw + 0.006)
            cube(f"{r}/Reflector", (0.004, 0.03, 0.03), (xr, ye, 0.055), (0.85, 0.12, 0.10), 0.2, 0.3)
            cube(f"{r}/ReflBracket", (0.012, 0.03, 0.06), (xr - s * 0.008, ye, rail_top(cv, lane, -s) + 0.01), (0.55, 0.57, 0.6), 0.4, 0.6)
    # inbound scanner (shared, upstream of both stations)
    xi = cv["lanes"]["in"]
    xsc = xi - inner / 2 - fw - 0.055
    cube("/World/Scanner/Arm", (0.06, 0.03, 0.02), (xsc + 0.03, cv["scan_y"], -0.01), (0.55, 0.57, 0.6), 0.4, 0.6)
    cube("/World/Scanner/Post", (0.025, 0.025, 0.09), (xsc, cv["scan_y"], 0.03), (0.55, 0.57, 0.6), 0.4, 0.6)
    cube("/World/Scanner/Body", (0.05, 0.07, 0.045), (xsc, cv["scan_y"], 0.075), (0.12, 0.12, 0.13), 0.45, 0.2)
    cube("/World/Scanner/Window", (0.002, 0.05, 0.025), (xsc + 0.026, cv["scan_y"], 0.075), (0.25, 0.05, 0.05), 0.1, 0.2)
    cube("/World/Scanner/Cable", (0.012, 0.012, 0.09), (xsc - 0.02, cv["scan_y"], 0.01), dark, 0.6)
    x_label = xi - st_cfg["inner"][0] / 2 - st_cfg["wall"] - 0.0025
    emis("/World/Scanner/Beam", (0.002, 0.11, 0.0025), (x_label, cv["scan_y"], 0.062), (1.0, 0.08, 0.05), 8.0)
    beam = vis("/World/Scanner/Beam")
    for stn, ys0 in cfg["stations"].items():
        png = hw.sign_png(os.path.join(sdir, f"station_{stn}.png"), [f"PICK STATION {stn}", f"{stn} 피킹 스테이션 · 입고 토트"])
        hw.text_panel(stage, f"/World/Signs/Station{stn}", png, (0.30, 0.112), TF(Rface["-x"], [xi - inner / 2 - fw - 0.0015, ys0 - 0.62, -0.07]))
    out_png = hw.sign_png(os.path.join(sdir, "outbound_lane.png"), ["OUTBOUND → PACKING", "출고 → 포장 · A/B 스테이션 주문 토트"],
                          bg=(245, 245, 240), fg=(20, 24, 30), stripe=(40, 170, 80))
    xo_face = cv["lanes"]["out"] + inner / 2 + fw + 0.0015
    for k, ysg in enumerate((-2.6, 0.0, 2.6)):
        hw.text_panel(stage, f"/World/Signs/Outbound{k}", out_png, (0.30, 0.112), TF(np.eye(3), [xo_face, ysg, -0.04]))

    # ---------------------------------------------------------------- totes + items
    tote_defs = {
        "srcA": ("in", st_cfg, ["TOTE T-07", "SKU-01 / SKU-07 · STN A"], (120, 120, 130)),
        "ordA": ("out", to, ["ORDER #1026", "STATION A → PACKING"], (30, 110, 220)),
        "srcB": ("in", st_cfg, ["TOTE T-11", "SKU-14 / SKU-21 · STN B"], (120, 120, 130)),
        "ordB": ("out", to, ["ORDER #1031", "STATION B → PACKING"], (30, 110, 220)),
        "nxt_srcA": ("in", st_cfg, ["TOTE T-08", "SKU-12 · STN A"], (120, 120, 130)),
        "nxt_ordA": ("out", to, ["ORDER #1027", "STATION A → PACKING"], (30, 110, 220)),
    }
    ops_tote, vis_tote = {}, {}
    for key, (lane, tc_, lines, stripe) in tote_defs.items():
        root = f"/World/Totes/{key}"
        ops_tote[key] = (xform(root), cv["lanes"][lane])
        vis_tote[key] = [vis(root), None]
        bi, w = np.array(tc_["inner"], float), tc_["wall"]
        col = tc_["color"]
        cube(f"{root}/Floor", (bi[0] + 2 * w, bi[1] + 2 * w, w), (0, 0, w / 2), col, 0.55)
        for nm, size, pos in (("Wx0", (w, bi[1] + 2 * w, bi[2]), (-bi[0] / 2 - w / 2, 0, w + bi[2] / 2)),
                              ("Wx1", (w, bi[1] + 2 * w, bi[2]), (bi[0] / 2 + w / 2, 0, w + bi[2] / 2)),
                              ("Wy0", (bi[0], w, bi[2]), (0, -bi[1] / 2 - w / 2, w + bi[2] / 2)),
                              ("Wy1", (bi[0], w, bi[2]), (0, bi[1] / 2 + w / 2, w + bi[2] / 2))):
            cube(f"{root}/{nm}", size, pos, col, 0.55)
        for nm, size, pos in (("Lx0", (0.012, bi[1] + 2 * w + 0.012, 0.012), (-bi[0] / 2 - w / 2, 0, w + bi[2] - 0.006)),
                              ("Lx1", (0.012, bi[1] + 2 * w + 0.012, 0.012), (bi[0] / 2 + w / 2, 0, w + bi[2] - 0.006)),
                              ("Ly0", (bi[0] + 2 * w, 0.012, 0.012), (0, -bi[1] / 2 - w / 2, w + bi[2] - 0.006)),
                              ("Ly1", (bi[0] + 2 * w, 0.012, 0.012), (0, bi[1] / 2 + w / 2, w + bi[2] - 0.006))):
            cube(f"{root}/{nm}", size, pos, tuple(c * 0.8 for c in col), 0.5)
        png = hw.sign_png(os.path.join(sdir, f"tote_{key}.png"), lines, (768, 320), bg=(245, 245, 240), fg=(20, 24, 30), stripe=stripe)
        hx = bi[0] / 2 + w + 0.0072
        for k, sgn in enumerate((-1, 1)):
            hw.text_panel(stage, f"{root}/Label{k}", png, (0.14, 0.058), TF(Rface["+x" if sgn > 0 else "-x"], [sgn * hx, 0, w + bi[2] * 0.5]))
    for k, (dx, dy, sz) in enumerate(((0.0, -0.09, (0.16, 0.12, 0.07)), (0.0, 0.10, (0.14, 0.14, 0.05)))):
        cube(f"/World/Totes/nxt_srcA/Item{k}", sz, (dx, dy, st_cfg["wall"] + sz[2] / 2), (0.70, 0.54, 0.36), 0.85)

    pl = cfg["plush"]
    Lp, rp = pl["length"], pl["radius"]
    ops_item = {}
    ops_item["plushA"] = xform("/World/Items/plushA")
    b = sim_utils.CapsuleCfg(radius=rp, height=Lp - 2 * rp, axis="X", visual_material=mat(pl["color"], 0.95))
    b.func("/World/Items/plushA/Body", b)
    ear = sim_utils.ConeCfg(radius=rp * 0.4, height=rp * 1.0, axis="Z", visual_material=mat(pl["ear_color"], 0.95))
    for side in (-1, 1):
        ear.func(f"/World/Items/plushA/Ear{side + 1}", ear, translation=(Lp / 2 - rp * 1.2, side * rp * 0.5, rp * 1.2),
                 orientation=quat_wxyz(Rot.from_euler("xy", [side * -18, 14], degrees=True).as_matrix()))
    tag = sim_utils.CuboidCfg(size=(0.002, pl["tag_size"], pl["tag_size"]), visual_material=mat(pl["tag_color"], 0.55))
    tag.func("/World/Items/plushA/Tag", tag, translation=(Lp / 2 + 0.0015, 0, 0))
    eye = sim_utils.SphereCfg(radius=0.004, visual_material=mat((0.08, 0.06, 0.05), 0.3))
    for side in (-1, 1):
        eye.func(f"/World/Items/plushA/Eye{side + 1}", eye, translation=(Lp / 2 - 0.014, side * 0.011, rp * 0.7))
    # SKU-14: soft item in a polybag (glossy film over a capsule, heat-sealed flat ends, barcode label)
    ops_item["plushB"] = xform("/World/Items/plushB")
    b = sim_utils.CapsuleCfg(radius=rp + 0.002, height=Lp - 2 * rp, axis="X", visual_material=mat((0.80, 0.86, 0.92), 0.12, 0.0))
    b.func("/World/Items/plushB/Film", b)
    for side in (-1, 1):
        cube(f"/World/Items/plushB/Seal{side + 1}", (0.018, 2 * rp + 0.012, 0.004), (side * (Lp / 2 + 0.006), 0, 0), (0.86, 0.90, 0.94), 0.15)
    cube("/World/Items/plushB/Label", (0.07, 0.034, 0.002), (0.0, 0.0, rp + 0.002), (0.97, 0.97, 0.95), 0.6)
    for k in range(9):
        cube(f"/World/Items/plushB/Bar{k}", (0.0015 + 0.001 * (k % 3), 0.016, 0.0005), (-0.022 + k * 0.0055, 0.004, rp + 0.0032), (0.05, 0.05, 0.05))

    def carton(root, size, color):
        sx, sy, sz = size
        cube(f"{root}/Body", (sx, sy, sz), (0, 0, 0), color, 0.85)
        cube(f"{root}/Tape", (sx + 0.001, 0.045, sz + 0.001), (0, 0, 0), (0.80, 0.68, 0.48), 0.4)
        cube(f"{root}/Label", (0.07, 0.05, 0.001), (sx / 2 - 0.06, -sy / 2 + 0.04, sz / 2 + 0.0008), (0.97, 0.97, 0.95), 0.6)
        for k in range(9):
            cube(f"{root}/Bar{k}", (0.0015 + 0.001 * (k % 3), 0.022, 0.0005), (sx / 2 - 0.085 + k * 0.0055, -sy / 2 + 0.038, sz / 2 + 0.0015), (0.05, 0.05, 0.05))
    ops_item["cartonA"] = xform("/World/Items/cartonA")
    carton("/World/Items/cartonA", cfg["carton"]["size"], cfg["carton"]["color"])
    cB = p4.CFG_B["carton"]
    ops_item["cartonB"] = xform("/World/Items/cartonB")
    carton("/World/Items/cartonB", cB["size"], cB["color"])

    # ---------------------------------------------------------------- tool geometry (flange frame: tool hangs along -z)
    ch = cfg["changer"]
    off = ch["master_t"] + ch["plate_t"]
    glb = lambda n: os.path.join(HERE, "assets", "rby1a", "meshes_glb", f"{n}.glb")

    def build_tool(root, kind):
        acc = TOOL_INFO[kind][1]
        cyl(f"{root}/Plate", ch["plate_r"], ch["plate_t"], (0, 0, -ch["master_t"] - ch["plate_t"] / 2), (0.62, 0.64, 0.67), 0.3, 0.8)
        cyl(f"{root}/IdRing", ch["plate_r"] + 0.001, 0.003, (0, 0, -ch["master_t"] - ch["plate_t"] / 2), acc, 0.4)
        cube(f"{root}/Coupling", (0.016, 0.024, ch["plate_t"] + 0.004), (-(ch["plate_r"] - 0.004), 0, -ch["master_t"] - ch["plate_t"] / 2),
             (0.85, 0.75, 0.15), 0.4, 0.6)
        if kind == "gripper":
            mesh_prim(stage, f"{root}/Body", glb("EE_BODY"), TF(t=[0, 0, -off]), (0.27, 0.27, 0.28), mats, lambda p_, c: mkmat(p_, c, 0.45, 0.2), UsdGeom, Gf, Vt)
            for k, (x0, rz) in enumerate(((0.003, 0.0), (-0.003, math.pi))):
                o = xform(f"{root}/F{k}")
                set_pose(o, TF(Rot.from_euler("z", rz).as_matrix(), [x0, 0, -0.075 - off]))
                mesh_prim(stage, f"{root}/F{k}/m", glb("EE_FINGER"), np.eye(4), (0.75, 0.75, 0.76), mats, lambda p_, c: mkmat(p_, c, 0.4, 0.3), UsdGeom, Gf, Vt)
        elif kind == "suction":
            zs = -off
            for name, r, h, col, rough, metal in (("Adapter", 0.020, 0.023, (0.15, 0.16, 0.18), 0.4, 0.5), ("Body", 0.016, 0.060, (0.78, 0.80, 0.83), 0.25, 0.9),
                                                 ("Bellow0", 0.017, 0.010, (0.06, 0.06, 0.07), 0.85, 0.0), ("Bellow1", 0.022, 0.008, (0.06, 0.06, 0.07), 0.85, 0.0),
                                                 ("Bellow2", 0.019, 0.006, (0.06, 0.06, 0.07), 0.85, 0.0), ("Lip", 0.024, 0.006, (0.06, 0.06, 0.07), 0.85, 0.0)):
                cyl(f"{root}/{name}", r, h, (0, 0, zs - h / 2), col, rough, metal)
                zs -= h
            cube(f"{root}/Ejector", (0.032, 0.022, 0.026), (0.028, 0, -off - 0.035), (0.10, 0.40, 0.95), 0.35, 0.3)
            cyl(f"{root}/Fitting", 0.0045, 0.014, (0.050, 0, -off - 0.035), (0.75, 0.6, 0.2), 0.3, 0.8, axis="X")
            cyl(f"{root}/SupplyHose", 0.0042, 0.024, (0.030, 0, -off - 0.011), (0.10, 0.40, 0.95), 0.6)
            cyl(f"{root}/Silencer", 0.005, 0.016, (0.058, 0, -off - 0.035), (0.35, 0.36, 0.38), 0.7, axis="X")
        elif kind == "pad4":
            cyl(f"{root}/Adapter", 0.020, 0.023, (0, 0, -off - 0.0115), (0.15, 0.16, 0.18), 0.4, 0.5)
            cyl(f"{root}/Body", 0.016, 0.045, (0, 0, -off - 0.0455), (0.78, 0.80, 0.83), 0.25, 0.9)
            cube(f"{root}/Plate4", (0.11, 0.09, 0.012), (0, 0, -off - 0.074), (0.70, 0.72, 0.75), 0.3, 0.8)
            cube(f"{root}/Manifold", (0.07, 0.016, 0.014), (0, 0, -off - 0.061), acc, 0.4, 0.2)
            for k, (dx, dy) in enumerate(((-0.035, -0.028), (-0.035, 0.028), (0.035, -0.028), (0.035, 0.028))):
                cyl(f"{root}/Stem{k}", 0.005, 0.010, (dx, dy, -off - 0.085), (0.75, 0.6, 0.2), 0.3, 0.8)
                cyl(f"{root}/Bellow{k}", 0.013, 0.014, (dx, dy, -off - 0.097), (0.06, 0.06, 0.07), 0.85)
                cyl(f"{root}/Lip{k}", 0.016, 0.009, (dx, dy, -off - 0.1085), (0.06, 0.06, 0.07), 0.85)
            cube(f"{root}/Ejector", (0.030, 0.022, 0.024), (0.030, 0, -off - 0.030), (0.08, 0.60, 0.55), 0.35, 0.3)
            cyl(f"{root}/SupplyHose", 0.0042, 0.024, (0.030, 0, -off - 0.008), (0.08, 0.60, 0.55), 0.6)
        elif kind == "soft":
            cyl(f"{root}/Adapter", 0.020, 0.020, (0, 0, -off - 0.010), (0.15, 0.16, 0.18), 0.4, 0.5)
            cyl(f"{root}/Hub", 0.032, 0.026, (0, 0, -off - 0.033), (0.20, 0.21, 0.23), 0.45, 0.4)
            cyl(f"{root}/AirPort", 0.0045, 0.020, (0.036, 0, -off - 0.030), (0.75, 0.6, 0.2), 0.3, 0.8, axis="X")
            sil = (0.98, 0.52, 0.18)
            for k in range(3):
                a = math.radians(90 + 120 * k)
                u = np.array([math.cos(a), math.sin(a), 0.0])
                Rz = Rot.from_euler("z", a).as_matrix()
                for j in range(4):                      # 4 bellows segments, curling slightly inward toward the tip
                    tilt = math.radians(6 + 7 * j)
                    zc = -off - 0.052 - j * 0.017
                    rc_ = 0.026 - 0.0035 * j * j * 0.5
                    Rm = Rz @ Rot.from_euler("y", -tilt).as_matrix()
                    cube(f"{root}/Finger{k}_{j}", (0.014, 0.020 - 0.0015 * j, 0.016), tuple(u * rc_ + [0, 0, zc]), sil, 0.55, 0.0,
                         rot=quat_wxyz(Rm))
                    cube(f"{root}/Rib{k}_{j}", (0.004, 0.022 - 0.0015 * j, 0.004), tuple(u * (rc_ + 0.008) + [0, 0, zc + 0.006]),
                         (0.85, 0.42, 0.12), 0.6, 0.0, rot=quat_wxyz(Rm))
        elif kind == "needle":
            cyl(f"{root}/Adapter", 0.020, 0.020, (0, 0, -off - 0.010), (0.15, 0.16, 0.18), 0.4, 0.5)
            cyl(f"{root}/Cylinder", 0.022, 0.050, (0, 0, -off - 0.045), (0.78, 0.80, 0.83), 0.25, 0.9)
            cube(f"{root}/Head", (0.060, 0.060, 0.012), (0, 0, -off - 0.076), (0.25, 0.26, 0.28), 0.4, 0.6)
            for i in range(3):
                for j in range(3):
                    cyl(f"{root}/Needle{i}{j}", 0.0013, 0.008, ((i - 1) * 0.018, (j - 1) * 0.018, -off - 0.086), (0.85, 0.86, 0.88), 0.2, 0.9)
            cyl(f"{root}/AirPort", 0.0045, 0.014, (0.028, 0, -off - 0.040), (0.75, 0.6, 0.2), 0.3, 0.8, axis="X")
        elif kind == "bagclamp":
            cyl(f"{root}/Adapter", 0.020, 0.020, (0, 0, -off - 0.010), (0.15, 0.16, 0.18), 0.4, 0.5)
            cube(f"{root}/Actuator", (0.060, 0.040, 0.040), (0, 0, -off - 0.040), (0.78, 0.80, 0.83), 0.25, 0.9)
            for k, s in enumerate((-1, 1)):
                cube(f"{root}/Jaw{k}", (0.070, 0.006, 0.070), (0, s * 0.011, -off - 0.095), (0.30, 0.31, 0.33), 0.4, 0.6)
                cube(f"{root}/Pad{k}", (0.066, 0.003, 0.030), (0, s * 0.0065, -off - 0.112), (0.06, 0.06, 0.07), 0.85)
            cyl(f"{root}/AirPort", 0.0045, 0.014, (0.036, 0, -off - 0.040), (0.75, 0.6, 0.2), 0.3, 0.8, axis="X")

    # ---------------------------------------------------------------- tool library wall (faces -y toward the stations)
    wc = cfg["tool_wall"]["center"]
    wx, wy = wc
    yf = wy - 0.015                                    # board front face
    cube("/World/ToolWall/Board", (1.75, 0.03, 0.95), (wx, wy, 0.22), (0.78, 0.79, 0.78), 0.7)
    for i in range(14):                                # pegboard hole rows (dark dots as thin strips)
        cube(f"/World/ToolWall/Holes{i}", (1.70, 0.002, 0.004), (wx, yf - 0.001, -0.21 + i * 0.065), (0.55, 0.56, 0.56), 0.8)
    for s in (-1, 1):
        cube(f"/World/ToolWall/Post{s + 1}", (0.05, 0.05, 0.75 + 0.72), (wx + s * 0.90, wy + 0.01, fz + (0.75 + 0.72) / 2), (0.25, 0.27, 0.30), 0.4, 0.6)
        cube(f"/World/ToolWall/Foot{s + 1}", (0.08, 0.50, 0.03), (wx + s * 0.90, wy - 0.10, fz + 0.015), (0.25, 0.27, 0.30), 0.4, 0.6)
    png = hw.sign_png(os.path.join(sdir, "tool_wall.png"), ["TOOL LIBRARY · 툴 라이브러리", "퀵체인지 툴 · ISO 9409 플레이트"], (1280, 256))
    hw.text_panel(stage, "/World/ToolWall/Header", png, (1.10, 0.22), TF(Rface["-y"], [wx, yf - 0.003, 0.56]))
    zf = 0.30
    for k, kind in enumerate(WALL_ORDER):
        xk = wx + (k - 2.5) * 0.27
        r = f"/World/ToolWall/Slot{k}"
        cube(f"{r}/Back", (0.12, 0.012, 0.05), (xk, yf - 0.006, zf), (0.40, 0.42, 0.45), 0.4, 0.6)
        for s in (-1, 1):
            cube(f"{r}/Prong{s + 1}", (0.012, 0.11, 0.008), (xk + s * 0.042, yf - 0.06, zf), (0.30, 0.31, 0.33), 0.35, 0.7)
        o = xform(f"{r}/Tool")
        set_pose(o, TF(np.eye(3), [xk, yf - 0.07, zf + 0.004 + off]))
        build_tool(f"{r}/Tool", kind)
        lab, acc, use = TOOL_INFO[kind]
        png = hw.sign_png(os.path.join(sdir, f"tool_{kind}.png"), [lab, USE_KO[kind]], (640, 256), bg=(245, 245, 240), fg=(20, 24, 30),
                          stripe=tuple(int(255 * c) for c in acc))
        hw.text_panel(stage, f"{r}/Label", png, (0.23, 0.092), TF(Rface["-y"], [xk, yf - 0.003, 0.02]))
    # fleet-manager screen on the wall post
    png = hw.sign_png(os.path.join(sdir, "fleet_screen.png"), ["FLEET · WAVE W-12", "R1 A 스테이션 · R2 B 스테이션 · R3 대기"], (1024, 384),
                      bg=(14, 22, 36), fg=(180, 220, 255), stripe=(40, 170, 80))
    cube("/World/ToolWall/Screen", (0.40, 0.03, 0.24), (wx + 1.20, wy + 0.0, 0.40), (0.05, 0.05, 0.06), 0.4)
    hw.text_panel(stage, "/World/ToolWall/ScreenFace", png, (0.37, 0.14), TF(Rface["-y"], [wx + 1.20, wy - 0.0165, 0.40]), emissive=1.2)
    cube("/World/ToolWall/ScreenPost", (0.05, 0.05, 1.12), (wx + 1.20, wy + 0.04, fz + 0.56), (0.25, 0.27, 0.30), 0.4, 0.6)
    cube("/World/ToolWall/ScreenFoot", (0.30, 0.30, 0.02), (wx + 1.20, wy + 0.04, fz + 0.01), (0.25, 0.27, 0.30), 0.4, 0.6)

    # ---------------------------------------------------------------- chargers (robots dock nose-in, yaw pi)
    chg_led = {}
    for name, (cx, cy) in cfg["chargers"].items():
        r = f"/World/Charger/{name}"
        cube(f"{r}/Plate", (0.66, 0.62, 0.008), (cx + 0.38, cy, fz + 0.004), (0.20, 0.21, 0.22), 0.7)
        for k, (sx_, sy_, px_, py_) in enumerate(((0.66, 0.04, cx + 0.38, cy - 0.29), (0.66, 0.04, cx + 0.38, cy + 0.29), (0.04, 0.62, cx + 0.69, cy))):
            cube(f"{r}/Tape{k}", (sx_, sy_, 0.0012), (px_, py_, fz + 0.0085), (0.95, 0.78, 0.10), 0.6)
        cube(f"{r}/Tower", (0.12, 0.34, 0.56), (cx + 0.025, cy, fz + 0.28), (0.22, 0.23, 0.25), 0.45, 0.4)
        cube(f"{r}/Face", (0.004, 0.30, 0.20), (cx + 0.087, cy, fz + 0.20), (0.06, 0.06, 0.07), 0.5)
        for k, s in enumerate((-1, 1)):
            cube(f"{r}/Contact{k}", (0.010, 0.05, 0.03), (cx + 0.092, cy + s * 0.08, fz + 0.17), (0.85, 0.55, 0.25), 0.25, 0.9)
        for state, col in (("on", (0.1, 1.0, 0.3)), ("off", (0.15, 0.45, 1.0))):
            emis(f"{r}/Led_{state}", (0.004, 0.22, 0.014), (cx + 0.089, cy, fz + 0.33), col)
            chg_led[(name, state)] = vis(f"{r}/Led_{state}")
        png = hw.sign_png(os.path.join(sdir, f"charger_{name}.png"), [f"CHARGER {name}", f"충전기 {name} · 자동 도킹 48 V"], (640, 256))
        hw.text_panel(stage, f"{r}/Sign", png, (0.24, 0.096), TF(np.eye(3), [cx + 0.0875, cy, fz + 0.45]))
        cube(f"{r}/Conduit", (0.04, 0.04, 0.008), (cx - 0.25, cy, fz + 0.004), dark, 0.6)

    # ---------------------------------------------------------------- robots
    urdf = patched_urdf(P(cfg["paths"]["urdf"]), os.path.join(HERE, "build", "rby1"))
    gains = UrdfConverterCfg.JointDriveCfg(gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=5000.0, damping=300.0))
    robots = {}
    for nm in ROBOTS:
        T0 = plan.frames[0]["robots"][nm]["Tb"]
        rcfg = ArticulationCfg(
            prim_path=f"/World/{nm}",
            spawn=sim_utils.UrdfFileCfg(asset_path=urdf, usd_dir=os.path.join(HERE, "build", "usd_rby1"), usd_file_name="rby1a.usd",
                                        fix_base=True, merge_fixed_joints=False, joint_drive=gains, self_collision=False,
                                        rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=True),
                                        articulation_props=sim_utils.ArticulationRootPropertiesCfg(enabled_self_collisions=False)),
            init_state=ArticulationCfg.InitialStateCfg(pos=tuple(float(v) for v in T0[:3, 3])),
            actuators={"all": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=5000.0, damping=300.0)})
        robots[nm] = Articulation(rcfg)
    ops_tool, ops_caddy = {}, {}
    cd = cfg["caddy"]
    ap = 20.955

    def pinhole(hfov, w, h, near=0.01):
        return sim_utils.PinholeCameraCfg(focal_length=ap / (2 * math.tan(math.radians(hfov) / 2)), horizontal_aperture=ap,
                                          vertical_aperture=ap * h / w, clipping_range=(near, 40.0))
    W, H = vc["res"]
    cw, chh = vc["cam_res"]
    cams = {}
    ph = np.array([0.050, 0.0, 0.085])
    dirw = np.array([0.0, -0.24, -1.0])
    Rw = hw._frame_from_axis(dirw / np.linalg.norm(dirw), up=(0.0, 1.0, 0))
    pw = np.array([0.0, 0.070, -0.100])
    Tw = np.eye(4)
    Tw[:3, :3], Tw[:3, 3] = Rw, pw
    for nm in ROBOTS:
        R_ = f"/World/{nm}"
        for p in (f"{R_}/ee_right", f"{R_}/ee_finger_r1", f"{R_}/ee_finger_r2"):
            root = stage.GetPrimAtPath(p)
            if not root:
                continue
            for _ in range(3):
                for q in Usd.PrimRange(root):
                    if q.IsInstance():
                        q.SetInstanceable(False)
            for q in Usd.PrimRange(root):
                if q.GetName() == "visuals":
                    UsdGeom.Imageable(q).MakeInvisible()
        cyl(f"{R_}/ee_right/changer_master", ch["plate_r"] - 0.004, ch["master_t"], (0, 0, -ch["master_t"] / 2), (0.25, 0.26, 0.28), 0.35, 0.7)
        cyl(f"{R_}/ee_right/changer_led", ch["plate_r"] - 0.003, 0.003, (0, 0, -ch["master_t"] * 0.5), (0.1, 0.9, 0.3), 0.3, 0.0)
        cube(f"{R_}/ee_right/changer_port", (0.016, 0.022, 0.010), (-(ch["plate_r"] - 0.006), 0, -ch["master_t"] / 2), (0.85, 0.75, 0.15), 0.4, 0.6)
        # head stereo camera + bracket, wrist camera (bodies on every robot; only R1/R2 head feeds are recorded)
        hw.camera_body(sim_utils, mat, f"{R_}/link_head_2/head_cam_body", TF(np.eye(3), ph), kind="depth")
        cube(f"{R_}/link_head_2/head_bracket", (0.05, 0.05, 0.05), (0.018, 0.0, 0.06), (0.10, 0.10, 0.11), 0.5, 0.3)
        cube(f"{R_}/link_head_2/head_bracket_plate", (0.07, 0.11, 0.006), (0.030, 0.0, 0.069), (0.20, 0.21, 0.23), 0.4, 0.5)
        hw.camera_body(sim_utils, mat, f"{R_}/link_right_arm_6/wrist_cam_body", Tw, kind="mini")
        cube(f"{R_}/link_right_arm_6/wrist_cam_clamp", (0.030, 0.026, 0.012), (0.0, 0.050, -0.094), (0.10, 0.10, 0.11), 0.5, 0.2)
        if nm in ("R1", "R2"):
            cams[f"head_{nm}"] = Camera(CameraCfg(prim_path=f"{R_}/link_head_2/head_cam", width=cw, height=chh, data_types=["rgb"],
                                                  spawn=pinhole(78, cw, chh, 0.03),
                                                  offset=CameraCfg.OffsetCfg(pos=tuple(ph), rot=(1, 0, 0, 0), convention="world")))
        # tools carried by this robot (two kinds), caddy on the base
        for slot, kind in VIS[nm].items():
            ops_tool[(nm, slot)] = xform(f"/World/{nm}_Tools/{slot}")
            build_tool(f"/World/{nm}_Tools/{slot}", kind)
        ops_caddy[nm] = xform(f"/World/{nm}_Caddy")
        for name, lo, hi in caddy_obstacles(cfg):
            col = (0.55, 0.57, 0.60) if not name.startswith("prong") else (0.30, 0.31, 0.33)
            cube(f"/World/{nm}_Caddy/{name}", hi - lo, (lo + hi) / 2, col, 0.35, 0.7)
        for slot, (sx_, sy_) in cd["slots"].items():
            cube(f"/World/{nm}_Caddy/tag_{slot}", (0.004, cd["fork_gap"] + 0.024, 0.02), (sx_ + cd["prong"][0] / 2 + 0.002, sy_, cd["height"] - 0.012),
                 TOOL_INFO[VIS[nm][slot]][1], 0.5)
        px, py = cd["post_xy"]
        cube(f"/World/{nm}_Caddy/VacPump", (0.12, 0.09, 0.08), (px - 0.05, py + 0.10, cd["deck_z"] + 0.04), (0.12, 0.13, 0.15), 0.5, 0.2)
        cube(f"/World/{nm}_Caddy/VacPumpLabel", (0.002, 0.06, 0.03), (px + 0.011, py + 0.10, cd["deck_z"] + 0.045), (0.10, 0.40, 0.95), 0.5)
        cyl(f"/World/{nm}_Caddy/Hose", 0.005, cd["height"] - cd["deck_z"], (px + 0.03, py, (cd["height"] + cd["deck_z"]) / 2), (0.15, 0.35, 0.85), 0.6)
        # fleet ID plates on the base front and back
        png = hw.sign_png(os.path.join(sdir, f"id_{nm}.png"), [nm, "RB-Y1 모델 · 플릿"], (512, 256), bg=(245, 245, 240), fg=(20, 24, 30),
                          stripe=(30, 110, 220))
        hw.text_panel(stage, f"/World/{nm}_Caddy/IdFront", png, (0.13, 0.065), TF(np.eye(3), [0.309, 0.12, 0.27]))
        hw.text_panel(stage, f"/World/{nm}_Caddy/IdBack", png, (0.13, 0.065), TF(Rface["-x"], [-0.339, 0.0, 0.27]))
    cams["hero"] = Camera(CameraCfg(prim_path="/World/HeroCam", width=W, height=H, data_types=["rgb"], spawn=pinhole(55, W, H, 0.02),
                                    offset=CameraCfg.OffsetCfg(pos=(0, 0, 1), rot=(1, 0, 0, 0), convention="world")))

    sim.reset()
    for r in robots.values():
        r.update(0.0)
    names = robots["R1"].joint_names
    dev = robots["R1"].device
    ovl = FleetOverlay(plan)
    ovl_ko = FleetOverlay(plan, "ko")
    eA, eB, OFF = plan.planA.ev, plan.planB.ev, p4.OFF_R1
    tcw = [(OFF + eA["tc1_start"], OFF + eA["lock_suction"]), (OFF + eA["tc2_start"], OFF + eA["lock_gripper"]),
           (eB["tc1_start"], eB["lock_suction"]), (eB["tc2_start"], eB["lock_gripper"])]
    lane_of = p4.TOTE_LANE

    def apply(i):
        f = plan.frames[i]
        t = f["t"]
        for nm, r in robots.items():
            rf = f["robots"][nm]
            Tb = rf["Tb"]
            pose = torch.tensor([[*map(float, Tb[:3, 3]), *quat_wxyz(Tb[:3, :3])]], dtype=torch.float32, device=dev)
            r.write_root_pose_to_sim(pose)
            q = r.data.default_joint_pos.clone()
            for j, n in enumerate(names):
                q[0, j] = float(rf["q"].get(n, 0.0))
            r.write_joint_state_to_sim(q, torch.zeros_like(q))
            r.set_joint_position_target(q)
            r.write_data_to_sim()
            for slot, T_ in rf["tools"].items():
                set_pose(ops_tool[(nm, slot)], T_)
            set_pose(ops_caddy[nm], Tb)
        for k, o in ops_item.items():
            set_pose(o, f["items"][k])
        for key, (ops_t, xc) in ops_tote.items():
            y = f["totes"][key]
            v = y is not None
            if v != vis_tote[key][1]:
                show(vis_tote[key][0], v)
                vis_tote[key][1] = v
            set_pose(ops_t, TF(np.eye(3), [xc, y if v else -40.0, 0.0]))
        for (stn, lane), (o, p0) in ops_stop.items():
            set_pose(o, TF(np.eye(3), p0 + [0, 0, 0.0 if f["stopper"][stn] else -0.055]))
        for stn, ys0 in cfg["stations"].items():
            for lane in ("in", "out"):
                present = any(y is not None and lane_of[k] == lane and abs(y - ys0) < 0.06 for k, y in f["totes"].items())
                show(led[(stn, lane, "on")], present)
                show(led[(stn, lane, "off")], not present)
        scanning = any(y is not None and lane_of[k] == "in" and abs(y - cv["scan_y"]) < 0.10 for k, y in f["totes"].items())
        show(beam, scanning)
        ev = plan.ev
        occ = {"C1": t < ev["R3_go"], "C2": t >= ev["R1_out1"]}
        for name in cfg["chargers"]:
            show(chg_led[(name, "on")], occ[name])
            show(chg_led[(name, "off")], not occ[name])
        pos, tgt = warehouse_env.hero_pose(envh["env"], t)
        cams["hero"].set_world_poses_from_view(torch.tensor([pos], dtype=torch.float32, device=dev),
                                               torch.tensor([tgt], dtype=torch.float32, device=dev))
        if any(a <= t < b for a, b in tcw):
            envh["stack_light"].set({"amber": 1.0 if int(t * 2) % 2 == 0 else 0.2})
        elif t < ovl.dock["R1"]:
            envh["stack_light"].set({"amber": 1.0})
        else:
            envh["stack_light"].set({"green": 1.0})

    spf = max(1, int(round(1.0 / (fps * rc["physics_dt"]))))

    def advance():
        for k in range(spf):
            sim.step(render=(k == spf - 1))
        for r in robots.values():
            r.update(rc["physics_dt"] * spf)
        for c in cams.values():
            c.update(rc["physics_dt"] * spf)

    def grab():
        return {k: c.data.output["rgb"][0, ..., :3].cpu().numpy().astype(np.uint8) for k, c in cams.items()}

    out = P(cfg["paths"]["out_dir"])
    os.makedirs(out, exist_ok=True)
    if args.probe_frames:
        for i in [int(x) for x in args.probe_frames.split(",")]:
            for k in range(14 if i else vc["warmup_frames"]):
                apply(i)
                advance()
            rgb = grab()
            for lg, o_ in (("", ovl), ("_ko", ovl_ko)):
                hero, grid = compose(o_, rgb, plan.frames[i])
                hero.save(os.path.join(out, f"probe_hero{lg}_{i:04d}.jpg"), quality=88)
                grid.save(os.path.join(out, f"probe_grid{lg}_{i:04d}.jpg"), quality=88)
            print(f"[fleet] probe frame {i} saved", flush=True)
        os._exit(0)
    raw = os.path.join(out, "raw")
    os.makedirs(raw, exist_ok=True)
    wr = {k: imageio.get_writer(os.path.join(raw, f"{k}.mp4"), fps=fps, codec="libx264", quality=9,
                                pixelformat="yuv420p", macro_block_size=8) for k in ("hero", "head_R1", "head_R2")}
    for _ in range(vc["warmup_frames"]):
        apply(0)
        advance()
    n = len(plan.frames) if args.max_frames is None else min(args.max_frames, len(plan.frames))
    for i in range(n):
        apply(i)
        advance()
        rgb = grab()
        for k in wr:
            wr[k].append_data(rgb[k])
        if i % 90 == 0:
            print(f"[fleet] frame {i}/{n} t={plan.frames[i]['t']:.1f}s", flush=True)
    for w in wr.values():
        w.close()
    print(f"[fleet] wrote {n} raw frames", flush=True)
    overlay_videos(plan)
    os._exit(0)
