"""FastAPI GCS endpoint: registration, health, event WebSocket and MJPEG video.

Authentication is a shared local token compared in constant time. There are no
flight command endpoints; autopilot commands only exist behind the
SwarmController/SafetyKernel path.
"""

import asyncio
import time
from typing import Callable, Optional

from ..config import CVConfig
from ..models import VisualEvent
from .protocol import EventMessage, EventValidator, FrameMessage, check_token, parse_message


class CommunicationServer:
    def __init__(self, config: CVConfig, audit=None) -> None:
        self._cfg = config
        self._audit = audit
        self._validator = EventValidator()
        self._events: list[VisualEvent] = []
        self._health: dict = {}
        self._devices: dict[str, dict] = {}
        self._frame_provider: Optional[Callable[[], Optional[bytes]]] = None
        self._subscribers: set[asyncio.Queue] = set()
        self._app = None
        self._review_handler = None
        self._latest_frame: bytes | None = None
        self._last_frame_info: dict = {}

    def set_review_handler(self, handler) -> None:
        self._review_handler = handler

    def set_frame_provider(self, provider: Callable[[], Optional[bytes]]) -> None:
        self._frame_provider = provider

    @property
    def app(self):
        if self._app is None:
            self._app = self._build_app()
        return self._app

    @property
    def events(self) -> list[VisualEvent]:
        return list(self._events)

    @property
    def devices(self) -> dict:
        return dict(self._devices)

    def _build_app(self):
        from fastapi import FastAPI, Header, HTTPException, WebSocket, WebSocketDisconnect
        from fastapi.responses import JSONResponse, StreamingResponse

        app = FastAPI(title="SS Drone OS CV GCS", version="0.3.0")

        def auth(authorization: Optional[str]) -> None:
            token = authorization or ""
            if token.lower().startswith("bearer "):
                token = token[7:]
            if not check_token(token, self._cfg.network.api_token):
                raise HTTPException(status_code=401, detail="unauthorized")

        @app.get("/health")
        async def health(authorization: Optional[str] = Header(default=None)):
            auth(authorization)
            return {
                "ok": True,
                "devices": self.devices,
                "events": len(self._events),
                "cv": self._health,
                "video": self._last_frame_info,
            }

        @app.post("/register")
        async def register(payload: dict, authorization: Optional[str] = Header(default=None)):
            auth(authorization)
            try:
                msg = parse_message(payload)
            except Exception as exc:
                raise HTTPException(status_code=400, detail=f"invalid registration: {exc}") from exc
            if msg.kind != "register":
                raise HTTPException(status_code=400, detail="expected register")
            self._devices[msg.device_id] = msg.model_dump()
            self._append_audit("cv.device_registered", msg.model_dump(), "pi")
            return {"ok": True, "device_id": msg.device_id}

        @app.post("/events")
        async def post_event(payload: dict, authorization: Optional[str] = Header(default=None)):
            auth(authorization)
            try:
                msg = parse_message(payload)
            except Exception as exc:
                raise HTTPException(status_code=400, detail=f"invalid message: {exc}") from exc
            if msg.kind != "event":
                raise HTTPException(status_code=400, detail="expected event")
            return await self._accept_event(msg)

        @app.post("/review")
        async def review(payload: dict, authorization: Optional[str] = Header(default=None)):
            auth(authorization)
            event_id = str(payload.get("event_id", ""))
            status = str(payload.get("status", "")).upper()
            note = str(payload.get("note", ""))
            if status not in ("CONFIRMED", "REJECTED", "UNCERTAIN"):
                raise HTTPException(status_code=400, detail="invalid review status")
            handler = self._review_handler
            if handler is None:
                from ..models import ReviewStatus

                for index, stored in enumerate(self._events):
                    if stored.event_id != event_id:
                        continue
                    updated = stored.model_copy(
                        update={
                            "operator_review_status": ReviewStatus[status],
                            "operator_note": note,
                        }
                    )
                    self._events[index] = updated
                    handler = lambda *_: updated
                    break
            if handler is None:
                raise HTTPException(status_code=404, detail="unknown event")
            updated = handler(event_id, status, note)
            if updated is None:
                raise HTTPException(status_code=404, detail="unknown event")
            self._append_audit(
                "cv.operator_review",
                {"event_id": event_id, "status": status, "note": note},
                "operator-gcs",
            )
            if hasattr(updated, "model_dump"):
                updated = updated.model_dump(mode="json")
            return {"ok": True, "event": updated}

        @app.websocket(self._cfg.network.ws_path)
        async def websocket_events(websocket: WebSocket):
            token = websocket.query_params.get("token", "")
            if not check_token(token, self._cfg.network.api_token):
                await websocket.close(code=4401)
                return
            await websocket.accept()
            queue: asyncio.Queue = asyncio.Queue(maxsize=self._cfg.network.offline_queue_max)
            self._subscribers.add(queue)
            try:
                while True:
                    raw = await websocket.receive_text()
                    try:
                        import json

                        msg = parse_message(json.loads(raw))
                    except Exception as exc:
                        await websocket.send_json({"ok": False, "error": str(exc)})
                        continue
                    if msg.kind == "event":
                        await self._accept_event(msg)
                    elif msg.kind == "health":
                        self._health = msg.model_dump(mode="json")
                    elif msg.kind == "register":
                        self._devices[msg.device_id] = msg.model_dump()
                    elif isinstance(msg, FrameMessage):
                        import base64

                        self._latest_frame = base64.b64decode(msg.jpeg_b64)
                        self._last_frame_info = {
                            "device_id": msg.device_id,
                            "camera_id": msg.camera_id,
                            "frame_reference": msg.frame_reference,
                            "annotated": msg.annotated,
                            "sent_at": msg.sent_at,
                        }
            except WebSocketDisconnect:
                pass
            finally:
                self._subscribers.discard(queue)

        @app.get("/video/annotated")
        async def annotated_video(authorization: Optional[str] = Header(default=None)):
            auth(authorization)

            async def generate():
                while True:
                    frame = self._frame_provider() if self._frame_provider else None
                    if frame is None:
                        frame = self._latest_frame
                    if frame is not None:
                        yield (
                            b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + frame + b"\r\n"
                        )
                    await asyncio.sleep(0.1)

            return StreamingResponse(generate(), media_type="multipart/x-mixed-replace; boundary=frame")

        return app

    async def _accept_event(self, msg: EventMessage) -> dict:
        from fastapi.responses import JSONResponse

        ok, reason = self._validator.accept(msg)
        if not ok:
            self._append_audit(
                "cv.event_rejected",
                {"event_id": msg.event.event_id, "reason": reason},
                "gcs",
            )
            return JSONResponse(
                status_code=409,
                content={"ok": False, "event_id": msg.event.event_id, "reason": reason},
            )
        self._events.append(msg.event)
        self._append_audit("cv.event_received", msg.model_dump(mode="json"), "gcs")
        for queue in list(self._subscribers):
            await queue.put(msg.model_dump(mode="json"))
        return {
            "ok": True,
            "event_id": msg.event.event_id,
            "server_received_at": time.time(),
        }

    def _append_audit(self, kind: str, payload: dict, actor: str) -> None:
        if self._audit is not None:
            self._audit.append(kind, payload, time.time(), actor=actor)
