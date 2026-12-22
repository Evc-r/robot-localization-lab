"""Local, session-isolated simulator transport."""

import asyncio
import json
from pathlib import Path

import numpy as np
from engine import Session
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, Response

ROOT = Path(__file__).parent
app = FastAPI()
settings = json.loads((ROOT / "settings.json").read_text())


@app.get("/")
def home() -> FileResponse:
    return FileResponse(ROOT / "index.html")


@app.get("/{name}")
def asset(name: str) -> Response:
    if name == "client.js":
        return Response(
            "const config="
            + json.dumps(settings)
            + ";\n"
            + (ROOT / name).read_text(encoding="utf8"),
            media_type="text/javascript",
        )
    if (
        name not in {"app.js", "style.css", "hardware.js", "view.js", "files.js"}
        or not (ROOT / name).is_file()
    ):
        raise HTTPException(404)
    return FileResponse(ROOT / name)


def dispatch(session: Session, msg: dict) -> str:
    """Serialize numeric arrays once per batch."""
    try:
        data = session.handle(msg)
        return json.dumps(
            data, default=lambda a: a.tolist(), allow_nan=False, separators=(",", ":")
        )
    except (
        ValueError,
        KeyError,
        AttributeError,
        IndexError,
        TypeError,
        ArithmeticError,
        np.linalg.LinAlgError,
    ) as exc:
        return json.dumps({"errorMessage": str(exc)})


@app.websocket("/ws")
async def channel(ws: WebSocket) -> None:
    origin = ws.headers.get("origin")
    if origin and origin.split("://")[-1] != ws.headers.get("host"):
        await ws.close()
        return
    await ws.accept()
    session = Session()
    try:
        while True:
            msg = await ws.receive_json()
            await ws.send_text(await asyncio.to_thread(dispatch, session, msg))
    except WebSocketDisconnect:
        pass
