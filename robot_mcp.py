"""로봇 도구를 MCP로 연다. 안쪽은 robotctl.py 그대로다 (팔이 무엇이든 같은 도구).

    Codex (stdio):  ~/.codex/config.toml 에
                      [mcp_servers.robot]
                      command = "/home/ga/드림로봇/.venv/bin/python"
                      args = ["/home/ga/드림로봇/robot_mcp.py"]
    Agora·Qwen (streamable HTTP, 공개 주소는 ngrok):
                    ROBOT_MCP_TOKEN=긴임의문자열 .venv/bin/python robot_mcp.py --http --port 8095
                    → https://<ngrok>/mcp , 헤더 Authorization: Bearer <토큰>
자가 검사: .venv/bin/python robot_mcp.py --selftest
"""
import argparse
import asyncio
import os
import sys
import threading

from mcp.server.mcpserver import Image, MCPServer

import robotctl as rc

mcp = MCPServer("robot", instructions=(
    "책상 위 로봇팔(Dream-1 기본 모델)을 부리는 도구. 지시문(prompt)은 영어 한 문장으로, 물체와 놓을 곳을 구체적으로 쓴다 "
    "(예: 'pick up the Pikachu plush toy and put it in the box on the left'). 사람이 '멈춰'라고 하면 다른 무엇보다 먼저 robot_stop."))

_bg = {"thread": None, "result": None}


@mcp.tool()
def robot_status() -> dict:
    """로봇의 지금 상태: state(home/running/holding...), 지시문, 마지막 시도 결과."""
    return rc._brief(rc.status())


@mcp.tool()
def robot_home() -> dict:
    """시작 자세로 올라가 그리퍼를 벌린다. 시도 중에는 거부된다(먼저 robot_stop)."""
    return rc.home()


@mcp.tool()
def robot_stop() -> dict:
    """즉시 멈추고 그 자세를 유지한다. 정지는 언제나 최우선이다."""
    return rc.stop()


@mcp.tool()
def robot_run(prompt: str, seconds: float = 60.0) -> dict:
    """한 번 시도하고 끝날 때까지 기다린다(최대 180초). 결과: result(넣음/시간 끝/실패/멈춤), 전후 사진 경로.
    결과를 믿기 전에 robot_look 이나 after 사진으로 실제로 들어갔는지 확인한다."""
    return rc.run(prompt, seconds)


@mcp.tool()
def robot_start(prompt: str, seconds: float = 60.0) -> dict:
    """시도를 시작만 하고 바로 돌아온다(음성 대화용: 말하는 동안 로봇이 움직인다). 결과는 robot_status 로 본다."""
    if _bg["thread"] is not None and _bg["thread"].is_alive():
        return {"error": "이미 시도 중이다. robot_stop 또는 robot_status"}

    def work():
        try:
            _bg["result"] = rc.run(prompt, seconds)
        except rc.RobotError as e:
            _bg["result"] = {"error": str(e)}

    _bg["result"] = None
    _bg["thread"] = threading.Thread(target=work, daemon=True)
    _bg["thread"].start()
    return {"started": True, "prompt": prompt}


@mcp.tool()
def robot_last_result() -> dict:
    """robot_start 로 시작한 시도의 결과 (아직 도는 중이면 running)."""
    if _bg["thread"] is not None and _bg["thread"].is_alive():
        return {"running": True}
    return _bg["result"] or {"result": None}


@mcp.tool()
def robot_look() -> Image:
    """지금 손목 카메라 화면 한 장 (JPEG)."""
    return Image(path=str(rc.HERE / rc.look()))


def http_app(token):
    """streamable HTTP 앱에 Bearer 토큰 검사를 씌운다. 공개 주소(ngrok)에 열리므로 토큰 없이는 띄우지 않는다."""
    from mcp.server.transport_security import TransportSecuritySettings
    app = mcp.streamable_http_app(stateless_http=True, json_response=True, host="0.0.0.0",
                                  transport_security=TransportSecuritySettings(enable_dns_rebinding_protection=False))
    want = f"Bearer {token}".encode()

    async def guarded(scope, receive, send):
        if scope["type"] == "http" and dict(scope.get("headers") or []).get(b"authorization") != want:
            await send({"type": "http.response.start", "status": 401, "headers": [(b"content-type", b"text/plain")]})
            await send({"type": "http.response.body", "body": b"unauthorized"})
            return
        await app(scope, receive, send)

    guarded.router = getattr(app, "router", None)
    return app, guarded


def selftest():
    names = {t.name for t in asyncio.run(mcp.list_tools())}
    want = {"robot_status", "robot_home", "robot_stop", "robot_run", "robot_start", "robot_last_result", "robot_look"}
    assert want <= names, names
    # 실행기가 없을 때 도구는 죽지 않고 이유를 말해야 한다
    rc.STATION = "http://127.0.0.1:9"
    try:
        robot_status()
        raise AssertionError("RobotError 였어야 한다")
    except rc.RobotError as e:
        assert "실행기가 없다" in str(e)
    # 토큰 없는 HTTP 요청은 401
    from starlette.testclient import TestClient
    _, guarded = http_app("t0k")
    with TestClient(guarded) as c:
        assert c.post("/mcp", json={}).status_code == 401
    print("자가 검사 통과")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--http", action="store_true", help="streamable HTTP (Agora·Qwen). 없으면 stdio (Codex)")
    ap.add_argument("--port", type=int, default=8095)
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if not a.http:
        return mcp.run("stdio")
    token = os.environ.get("ROBOT_MCP_TOKEN", "")
    if len(token) < 16:
        sys.exit("ROBOT_MCP_TOKEN 에 16자 넘는 임의 문자열을 넣고 띄운다 (공개 주소에 열리므로)")
    import uvicorn
    app, guarded = http_app(token)

    async def serve():  # 앱의 lifespan(세션 관리자)을 살리려고 원래 앱의 lifespan을 함께 돌린다
        async with app.router.lifespan_context(app):
            await uvicorn.Server(uvicorn.Config(guarded, host="0.0.0.0", port=a.port, lifespan="off")).serve()

    asyncio.run(serve())


if __name__ == "__main__":
    main()
