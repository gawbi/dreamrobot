"""주문 하나가 처리되는 순서를 A4 가로 한 장으로 그린다 (cell.py run_order 순서).   python3 make_workflow.py  → 워크플로우.pdf, .png"""
import pathlib
import subprocess

H = pathlib.Path(__file__).parent
BLUE, GREEN, GRAY = "#1f5fbf", "#0a7d3c", "#444"   # AI, 우리 프로그램, 사람


def step(x, n, color, who, title, body):
    return (f'<div class="step" style="left:{x}px;border-color:{color}"><div class="who" style="background:{color}">{who}</div>'
            f'<h3>{n}. {title}</h3><p>{body}</p></div>')


def alt(x, y, w, h, when, then):
    return f'<div class="alt" style="left:{x}px;top:{y}px;width:{w}px;height:{h}px"><b>{when}</b><br>{then}</div>'


def line(d, color="#222", dash=False):
    return f'<path d="{d}" stroke="{color}" {"stroke-dasharray=\'9 7\'" if dash else ""} marker-end="url(#{"o" if dash else "k"})"/>'


def label(x, y, text, color="#222"):
    return f'<text x="{x}" y="{y}" fill="{color}">{text}</text>'


OR = "#c4570a"
body = "".join([
    '<h1>주문 하나를 이렇게 처리합니다</h1>',
    f'<div class="legend"><i style="background:{GRAY}"></i>사람 <i style="background:{BLUE}"></i>Dream-1 (로봇을 움직이는 AI) '
    f'<i style="background:{GREEN}"></i>우리가 만든 프로그램</div>',
    step(40, 1, GRAY, "사람", "주문", "어떤 물건을 담을지 알려 줍니다"),
    step(356, 2, BLUE, "Dream-1", "집기", "카메라로 보면서 물건을 집습니다"),
    step(672, 3, GREEN, "우리 프로그램", "확인", "위 카메라에 색종이를 보여 주고, 주문한 물건이 맞는지 봅니다"),
    step(988, 4, BLUE, "Dream-1", "담기", "맞는 물건만 상자에 담습니다"),
    step(1304, 5, GREEN, "우리 프로그램", "마무리", "상자에 잘 들어갔는지 위 카메라로 한 번 더 봅니다"),
    alt(356, 640, 256, 112, "빈손이면", "집게를 벌리고<br>다시 집습니다"),
    alt(672, 640, 256, 112, "색종이가 안 보이면", "손목을 돌려 가며<br>찾습니다"),
    alt(988, 640, 256, 112, "주문과 다르면", "상자에 넣지 않고<br>옆에 빼 둡니다"),
    alt(1304, 640, 256, 112, "안 들어갔으면", "멈추고 사람이<br>확인합니다"),
    '<div class="bar" style="top:850px"><b>움직이기 전에 항상 검사합니다.</b> AI가 정한 동작이 구역을 벗어나거나 팔이 무리하게 꺾이면 '
    '움직이지 않습니다. 사람이 멈춤을 누르면 바로 멈춥니다.</div>',
    '<div class="bar light" style="top:968px"><b>옆 화면에서 같이 볼 수 있습니다.</b> 맞는 물건이면 ‘삑’ 소리가 나고, '
    '물건 이름과 주문 번호, 담을 곳이 뜹니다.</div>',
    '<svg viewBox="0 0 1600 1131"><defs>'
    '<marker id="k" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="5" markerHeight="5" orient="auto"><path d="M0 0L10 5L0 10z" fill="#222"/></marker>'
    f'<marker id="o" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="5" markerHeight="5" orient="auto"><path d="M0 0L10 5L0 10z" fill="{OR}"/></marker></defs>',
    *[line(f"M{x} 430H{x + 56}") for x in (298, 614, 930, 1246)],
    label(958, 408, "삑!", GREEN),
    # 담을 물건이 남았을 때
    line("M1432 280V226H484V276"), label(958, 212, "담을 물건이 남았으면 다음 물건을 집으러 갑니다"),
    # 문제가 생겼을 때: 내려갔다가(왼쪽) 돌아온다(오른쪽)
    line("M440 580V636", OR, True), line("M528 640V584", OR, True),
    line("M756 580V636", OR, True), line("M844 640V584", OR, True),
    line("M900 580V610H1116V636", OR, True),
    line("M1116 752V800H320V500H352", OR, True), label(716, 790, "다시 집으러 갑니다", OR),
    line("M1432 580V636", OR, True), "</svg>",
])
CSS = f"""@page{{size:297mm 210mm;margin:0}} *{{box-sizing:border-box;-webkit-print-color-adjust:exact}}
html,body{{margin:0;width:1600px;height:1131px;overflow:hidden}} body{{font-family:NanumSquare,sans-serif;color:#111;word-break:keep-all;position:relative;background:#fff}}
h1{{position:absolute;left:40px;top:36px;margin:0;font-size:60px}} .legend{{position:absolute;left:42px;top:122px;font-size:25px}}
.legend i{{display:inline-block;width:24px;height:24px;border-radius:5px;margin:0 8px 0 22px;vertical-align:-4px}} .legend i:first-child{{margin-left:0}}
.step{{position:absolute;top:280px;width:256px;height:300px;border:5px solid;border-radius:16px;background:#fff;text-align:center;overflow:hidden}}
.who{{color:#fff;font-size:24px;font-weight:700;padding:9px 0}} .step h3{{font-size:40px;margin:22px 0 10px}} .step p{{font-size:26px;line-height:1.4;margin:0 14px}}
.alt{{position:absolute;border:3px dashed {OR};border-radius:14px;background:#fff6ee;font-size:25px;line-height:1.32;text-align:center;display:block;padding-top:4px}} .alt b{{color:{OR}}}
.bar{{position:absolute;left:40px;width:1520px;padding:20px 28px;border-radius:14px;background:#111;color:#fff;font-size:27px;line-height:1.35;height:100px}} .light{{background:#e8f3ec;color:#111}}
svg{{position:absolute;inset:0;width:1600px;height:1131px;fill:none;stroke-width:5}} text{{font:700 26px NanumSquare;text-anchor:middle;stroke:none}}"""
page = H / "워크플로우.html"
page.write_text(f"<!doctype html><html lang=ko><meta charset=utf-8><style>{CSS}</style><body>{body}</body></html>")
chrome = ["google-chrome", "--headless=new", "--disable-gpu", "--allow-file-access-from-files"]
subprocess.run([*chrome, "--hide-scrollbars", "--force-device-scale-factor=2", "--window-size=1600,1131",
                f"--screenshot={H / '워크플로우.png'}", page.as_uri()], check=True, stderr=subprocess.DEVNULL)
from PIL import Image  # noqa: E402
Image.open(H / "워크플로우.png").convert("RGB").save(H / "워크플로우.pdf", resolution=3200 / 11.69)
print("저장:", H / "워크플로우.pdf")
