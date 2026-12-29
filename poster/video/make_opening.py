"""오프닝 영상 편집: 원본을 자르고 느리게 한 뒤 자막을 얹는다. 실행: python3 make_opening.py"""
import subprocess
from pathlib import Path

from PIL import Image

HERE = Path(__file__).parent
# 이름: (원본 번호, 시작 초, 끝 초, 느리게 하는 배수)
# 1.40~2.42초는 고양이를 같은 상자에 도로 넣는 장면, 로봇팔 앞 0.7초는 집게 모양이 변하는 장면이라 뺀다.
CUTS = {
    "wrong": (0, 0.0, 1.40, 1.9), "seal": (0, 2.42, 2.92, 1.8), "home": (0, 3.0, 5.54, 2.0),
    "shoes": (0, 5.63, 6.71, 1.3), "aisle": (0, 6.79, 8.38, 2.0),
    "empty": (0, 8.46, 10.33, 2.4), "end": (0, 10.42, 13.0, 1.0), "arm": (1, 0.7, 6.0, 1.0),
}
HOLD = 1.5  # 마지막 화면을 멈춰 두는 시간
# 갈색으로 나온 인형을 노란색으로 바꿀 자리: 중심 x, y, 반지름 x, y
TOY = {"wrong": (457, 407, 150, 130), "end": (640, 455, 160, 130)}
start, t = {}, 0.0
frames = {k: round((b - a) * s * 30) for k, (_, a, b, s) in CUTS.items()}
frames["arm"] += round(HOLD * 30)
for k in CUTS:
    start[k] = t
    t += frames[k] / 30
total = t

ts = lambda s: f"0:{int(s // 60):02d}:{s % 60:05.2f}"


def line(style, a, b, text):
    return f"Dialogue: 0,{ts(a)},{ts(b)},{style},,0,0,0,,{{\\fad(200,150)}}{text}"


def caption(a, b, head, body, src=""):
    return [line("Head", a, b, head), line("Body", a, b, body)] + ([line("Src", a, b, src)] if src else [])


num = lambda s: f"{{\\c&H4DD2FF&}}{s}{{\\c&HFFFFFF&}}"
events = [
    line("Tag", 0, total, "AI로 만든 영상"),
    *caption(0.1, start["home"] - 0.02, "노란 인형 주문이 들어왔습니다",
             "그런데 바쁜 작업자가 옆에 있던 회색 고양이를 담았습니다"),
    *caption(start["home"], start["shoes"] - 0.02, "손님은 상자를 열고 나서야 압니다",
             f"창고 책임자 {num('41.5%')}가 주문대로 정확히 담는 일이 큰 고민이라고 답했습니다",
             "출처: 물류 설비 회사 Kardex Remstar, 2025년 북미 고객사 설문"),
    *caption(start["shoes"], start["empty"] - 0.02, "작업자는 하루 종일 걷습니다",
             f"물건을 찾아 담느라 하루에 {num('2만 보')} 가까이 걷기도 합니다",
             "출처: 전자신문 2025년 11월 14일 기사, 파주 물류센터 취재"),
    *caption(start["empty"], start["end"] - 0.02, "일할 사람을 구하기도 어렵습니다",
             f"뭐가 가장 힘든지 물었더니 물류 책임자 {num('39%')}가 인력 부족을 꼽았습니다",
             "출처: 물류 자동화 회사 AutoStore, 2025년 여러 나라 물류 책임자 조사"),
    line("End", start["end"] + 0.3, start["arm"] - 0.02, "그래서 로봇팔에게 맡겨 봤습니다"),
    line("Last", start["arm"] + 2.9, total, "주문한 물건을 대신 담아 주는 로봇팔"),
    line("Last2", start["arm"] + 3.4, total, "물건을 집고, 주문한 게 맞는지 확인한 다음 상자에 담습니다"),
]
st = "Style: {},Pretendard,{},&H00FFFFFF,&H00FFFFFF,&H00000000,&H90000000,{},0,0,0,100,100,0,0,1,{},1,{},48,48,{},1"
(HERE / "오프닝.ass").write_text("\n".join([
    "[Script Info]", "ScriptType: v4.00+", "PlayResX: 1280", "PlayResY: 720", "", "[V4+ Styles]",
    "Format: Name,Fontname,Fontsize,PrimaryColour,SecondaryColour,OutlineColour,BackColour,Bold,Italic,Underline,"
    "StrikeOut,ScaleX,ScaleY,Spacing,Angle,BorderStyle,Outline,Shadow,Alignment,MarginL,MarginR,MarginV,Encoding",
    st.format("Head", 54, -1, 2, 1, 106), st.format("Body", 36, 0, 2, 1, 60), st.format("Src", 20, 0, 1.5, 1, 28),
    st.format("Tag", 20, 0, 1.5, 9, 22), st.format("End", 56, -1, 2, 8, 110), st.format("Last", 54, -1, 2, 2, 84), st.format("Last2", 32, 0, 2, 2, 40),
    "", "[Events]", "Format: Layer,Start,End,Style,Name,MarginL,MarginR,MarginV,Effect,Text", *events]) + "\n")

def mask(name, f, size=(1280, 720)):
    im = Image.new("L", size)
    im.putdata([int(255 * min(1, max(0, f(x, y)))) for y in range(size[1]) for x in range(size[0])])
    im.save(HERE / name)


inputs, g = ["-i", "오프닝_원본.mp4", "-i", "로봇팔_원본.mp4"], []
for n, (k, (cx, cy, rx, ry)) in enumerate(TOY.items(), 2):
    mask(f"mask_{k}.png", lambda x, y: (1 - (((x - cx) / rx) ** 2 + ((y - cy) / ry) ** 2) ** 0.5) * 5)
    inputs += ["-loop", "1", "-i", f"mask_{k}.png"]
for k, (src, a, b, s) in CUTS.items():
    cut = f"[{src}:v]trim={a}:{b},setpts=(PTS-STARTPTS)*{s}"
    if k in TOY:
        g.append(f"{cut},split[{k}a][{k}b];[{k}b]hue=h=14:s=1.45:b=0.6[{k}c];"
                 f"[{k}c][{2 + list(TOY).index(k)}:v]alphamerge[{k}d];[{k}a][{k}d]overlay=shortest=1[{k}e]")
        cut = f"[{k}e]null"
    # minterpolate는 끝 프레임을 빠뜨리므로 마지막 장면을 늘려 길이를 맞춘다
    g.append(f"{cut},minterpolate=fps=30:mi_mode=mci:mc_mode=aobmc:vsbmc=1:scd=none,"
             f"tpad=stop_mode=clone:stop_duration=3,trim=end_frame={frames[k]},setpts=N/30/TB[{k}]")
g.append("".join(f"[{k}]" for k in CUTS) + f"concat=n={len(CUTS)}:v=1,format=yuv420p[v]")
# 자막이 있는 구간만 아래쪽을 어둡게 해서 글씨를 읽기 쉽게 한다
mask("mask_shade.png", lambda x, y: 0.82 * min(1, max(0, (y - 460) / 170)))
inputs += ["-loop", "1", "-i", "mask_shade.png"]
g.append(f"color=black:s=1280x720:r=30:d={total:.3f}[k];[k][{2 + len(TOY)}:v]alphamerge[shade];"
         f"[v][shade]overlay=shortest=1:enable='lt(t,{start['end']:.3f})+gt(t,{start['arm'] + 2.9:.3f})',"
         f"ass=오프닝.ass,fade=t=out:st={total - 0.4:.3f}:d=0.4[o]")
subprocess.run(["nice", "-n", "15", "ffmpeg", "-v", "error", "-y", "-threads", "4", *inputs,
                "-filter_complex", ";".join(g), "-map", "[o]", "-t", f"{total:.3f}", "-an", "-c:v", "libx264", "-crf", "17",
                "-preset", "medium", "-pix_fmt", "yuv420p", "-movflags", "+faststart", "오프닝.mp4"], cwd=HERE, check=True)
for f in HERE.glob("mask_*.png"):
    f.unlink()
out = float(subprocess.check_output(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0",
                                     "오프닝.mp4"], cwd=HERE))
assert abs(out - total) < 0.05, (out, total)
print(f"오프닝.mp4 {out:.1f}초", {k: round(v, 1) for k, v in start.items()})
