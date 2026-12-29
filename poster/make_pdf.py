"""포스터에 오려 붙일 조각을 A4 PDF로 만든다. 문구는 아래 HTML에서 고친다.   python3 make_pdf.py  → 포스터조각.pdf"""
import pathlib
import subprocess

H = pathlib.Path(__file__).parent
img = lambda name, pos="50% 50%", h="78mm": f'<img src="{(H / name).as_uri()}" style="object-position:{pos};height:{h}">'
PRE = '<span class="pre">대회 전날 미리 해 본 결과 (SO-101 로봇팔, 12월 14일)</span>'
cut = lambda body, cls="": f'<div class="cut {cls}">{body}</div>'

PAGES = [
    cut("<h1>주문한 물건을<br>대신 담아 주는<br>로봇팔</h1><p class='big'>물건을 집고, 주문한 게 맞는지 확인한 다음 상자에 담습니다</p>", "title")
    + cut("<p class='big'>우리 물건을 따로 학습시키지 않고, Dream-1 모델을 받은 그대로 썼습니다</p>")
    + cut("<h2>지금 물류창고에서는 이런 일이 생깁니다</h2>", "dark")
    + cut("<h2>그래서 이렇게 해 봤습니다</h2>", "dark")
    + cut("<h2>처음엔 안 됐습니다. 이렇게 고쳤습니다</h2>", "dark"),

    cut("""<h3>문제 1. 시킨 것과 다른 물건이 옵니다</h3>
        <p>노란 인형을 주문했는데 회색 고양이가 오는 식입니다. 창고 책임자 <b class='num red'>41.5%</b>가 ‘주문대로 정확히 골라 담는 일’이 큰 고민이라고 답했습니다. 잘못 담아도 창고에서는 모르고 지나갑니다. 손님이 상자를 열어 본 뒤에야 알게 되고, 그때부터 반품을 받고 다시 포장해서 또 보내야 합니다.</p>
        <p class='src'>출처: 물류 설비 회사 Kardex Remstar가 2025년 북미 고객사 창고 책임자 100여 명에게 물은 설문</p>""")
    + cut("""<h3>문제 2. 작업자가 하루 종일 걷습니다</h3>
        <p>창고에서 물건을 찾아 담는 사람은 하루에 <b class='num red'>2만 보</b> 가까이 걷기도 합니다. 주문이 들어오면 선반까지 걸어가서 허리를 숙여 물건을 꺼내고, 끌차를 끌고 다음 선반으로 갑니다. 이 일을 퇴근할 때까지 반복합니다.</p>
        <p class='src'>출처: 전자신문 2025년 11월 14일 기사, 파주 물류센터 취재</p>""")
    + cut("""<h3>문제 3. 일할 사람을 구하기 어렵습니다</h3>
        <p>물류 책임자에게 요즘 무엇이 가장 힘든지 물었더니 <b class='num red'>39%</b>가 인력 부족을 꼽았습니다. 가장 많이 나온 답입니다. 로봇을 들여놔도 걱정은 남습니다. 파는 물건이 바뀔 때마다 로봇에게 새 동작을 가르칠 사람이 또 필요하기 때문입니다.</p>
        <p class='src'>출처: 물류 자동화 회사 AutoStore가 2025년 여러 나라 물류 책임자에게 물은 조사</p>"""),

    cut("""<h3>해결 2. 걸어 다니는 일도 로봇에게 맡기려고 합니다</h3>
        <p>지금은 책상에 고정한 로봇팔 하나로 물건을 집어 상자에 담는 것까지 해 봤습니다. 다음에는 이 팔을 바퀴 달린 로봇에 올려서, 사람 대신 선반 사이를 돌아다니게 하려고 합니다.</p>
        <p><b>앞으로의 모습은 옆 모니터에 가상 영상으로 만들어 뒀습니다</b></p>""")
    + cut(f"""<h3>해결 3. 말하듯이 글로 시키면 됩니다</h3>
        <p>로봇에게 영어로 “pick up the plush toy(인형을 집어 줘)”라고 적어 주면 인형을 집습니다. 이 인형을 미리 보여 주며 가르친 적도 없고, 팔을 어떻게 움직이라고 하나하나 정해 준 적도 없습니다.</p>{PRE}""")
    + cut(f"""<h3>못 집으면 알아서 다시 집습니다 <b class='num'>3번</b> 성공</h3>
        <p>집게가 끝까지 닫혔다면 손에 잡힌 게 없다는 뜻입니다. 그러면 로봇이 집게를 벌리고 다시 집으러 갑니다. 이렇게 헛손질한 뒤에 다시 집는 데 세 번 성공했습니다.</p>{PRE}""")
    + cut(f"""<h3>위험하게 움직이려 하면 막습니다 <b class='num'>78번</b> 막음</h3>
        <p>AI가 시키는 대로 바로 움직이지 않습니다. 팔이 정해 둔 구역을 벗어나거나 무리하게 꺾이지 않는지 먼저 검사합니다. 하나라도 걸리면 그 동작은 버리고 움직이지 않습니다.</p>{PRE}"""),

    cut(f"<h3>① 처음에는 <b class='num red'>6번</b> 연속으로 실패했습니다</h3>{img('1b_고치기전_인형을_지나침.jpg', '85% 30%', '95mm')}<p>팔이 인형을 지나쳐 가서 빈 곳에서 집게를 닫았습니다.</p>{PRE}")
    + cut(f"<h3>이유를 찾아보니, 손목 카메라에 인형이 안 보였습니다</h3>{img('1a_고치기전_손목화면_인형이_안보임.jpg', '50% 60%', '80mm')}{PRE}"),

    cut(f"""<h3>② 그래서 이렇게 바꿨습니다</h3><table><tr><th></th><th>바꾸기 전</th><th>바꾼 후</th></tr>
        <tr><td>위쪽 카메라 높이</td><td>약 50cm</td><td><b>약 90cm</b><br><small>AI가 배울 때 보던 높이와 비슷하게 맞췄습니다</small></td></tr>
        <tr><td>손목 각도</td><td>86°</td><td><b>60°</b><br><small>인형이 화면 가운데에 들어옵니다</small></td></tr>
        <tr><td>인형 위치</td><td>책상 위</td><td><b>10cm 높이 받침 위</b></td></tr>
        <tr><td>팔을 앞으로 뻗는 거리</td><td>50cm</td><td><b>56cm</b></td></tr></table>{PRE}""")
    + cut(f"<h3>이제 인형이 화면 가운데에 잘 보입니다</h3>{img('2a_고친뒤_손목화면_인형이_가운데.jpg', '50% 80%', '88mm')}{PRE}"),

    cut(f"<h3>③ <b class='num'>7번째</b>에 드디어 집었습니다 <small>(39초 걸림)</small></h3>{img('2b_집기성공_1850.jpg', '72% 70%', '88mm')}{PRE}")
    + cut(f"<h3>상자에도 잘 넣었습니다 <small>(20초 걸림)</small></h3><div class='two'>{img('3a_상자로_옮기는중.jpg', '55% 80%', '78mm')}{img('3b_상자에_넣음.jpg', '42% 75%', '78mm')}</div>{PRE}"),

    cut(f"<h3>카메라에 색종이를 보여 주면 ‘삑’ 하고 어떤 물건인지 뜹니다</h3>{img('4_색종이스캔_빨강.jpg', '78% 40%', '78mm')}<p><b class='g'>초록 종이</b>는 피카츄(SKU-01), <b class='r'>빨간 종이</b>는 회색 고양이(SKU-02)입니다. 사진은 사람이 손으로 보여 준 것입니다.</p>{PRE}")
    + cut(f"<h3>해 보고 포기한 것도 있습니다: 두 팔로 건네주기</h3>{img('5_양팔건네기_실패.jpg', '55% 100%', '68mm')}<p>한 팔이 집어서 다른 팔에 건네주려고 했는데 두 번 다 실패했습니다. 그래서 팔 하나로 끝까지 하기로 했습니다.</p>{PRE}"),

    cut("<h3 class='later'>✂ 이 쪽은 현장에서 성공한 뒤에만 붙인다</h3>", "note")
    + cut("""<h3>해결 1. 상자에 담기 전에 한 번 더 확인합니다</h3>
        <p>로봇이 물건을 집어도 바로 상자에 넣지 않습니다. 먼저 카메라에 보여 주고, 물건에 붙은 색종이로 주문한 게 맞는지 확인합니다. 맞을 때만 상자에 담습니다. 색종이가 뒤로 가서 안 보이면 손목을 돌려 가며 찾습니다.</p>""", "wait")
    + cut("<h3>오늘 현장에서 해 본 결과 (reBot, 12월 15일)</h3><p class='fill'>____번 중 ____번 집었습니다<br>____번 중 ____번 확인했습니다<br>____번 중 ____번 상자에 담았습니다</p>", "wait")
    + cut("<h3>오늘 Codex와 함께 고친 것</h3><p class='fill'>안 되던 것: ______________________________</p><p class='fill'>고친 것: ________________________________</p><p class='fill'>잘되는지 확인한 방법: _____________________________</p>", "wait"),
]

CSS = """@page{size:A4;margin:9mm} *{box-sizing:border-box} body{margin:0;font-family:NanumSquare,sans-serif;color:#111;word-break:keep-all}
.page{page-break-after:always;display:flex;flex-direction:column;gap:4mm;justify-content:flex-start} .page:last-child{page-break-after:auto}
.cut{border:1px dashed #999;padding:4mm 6mm;break-inside:avoid} h1{font-size:54pt;line-height:1.15;margin:0 0 4mm} h2{font-size:27pt;margin:0} h3{font-size:22pt;margin:0 0 3mm}
p{font-size:17pt;line-height:1.45;margin:2mm 0} .src{font-size:11pt;color:#555} .big{font-size:25pt;font-weight:700} small{font-size:14pt;font-weight:400;color:#444} .num{font-size:36pt;color:#0a7d3c} .red{color:#c62828}
img{width:100%;object-fit:cover;display:block} .two{display:grid;grid-template-columns:1fr 1fr;gap:3mm} .title{padding:9mm 8mm} .dark{background:#111;color:#fff}
.pre{display:inline-block;margin-top:2mm;font-size:12pt;color:#fff;background:#555;padding:1mm 3mm;border-radius:2mm} .g{color:#0a7d3c}.r{color:#c62828}
table{width:100%;border-collapse:collapse;font-size:19pt} td,th{border-bottom:1px solid #bbb;padding:2.2mm;text-align:left} .note{border:0;padding:0} .later{color:#c62828;margin:0} .wait{background:#fffbe9} .fill{font-size:19pt;line-height:1.9}
*{-webkit-print-color-adjust:exact;print-color-adjust:exact}"""

html = H / "포스터조각.html"
html.write_text(f"<!doctype html><html lang=ko><meta charset=utf-8><style>{CSS}</style>" + "".join(f'<div class="page">{p}</div>' for p in PAGES))
subprocess.run(["google-chrome", "--headless=new", "--disable-gpu", "--no-pdf-header-footer", "--allow-file-access-from-files",
                f"--print-to-pdf={H / '포스터조각.pdf'}", html.as_uri()], check=True, stderr=subprocess.DEVNULL)
print("저장:", H / "포스터조각.pdf")
