"""@file twin.py
@module LinkHub/飞行数字孪生
@brief 本机仿真作业与只读观测流，独立于飞控串口、回程和记录器。
@details 每个来源只有一个当前会话，时标回退整批拒收。慢客户端按游标补读，过期后保留历史供复查。
@frame 位置速度 NED，姿态为存档系机体到 NED 的 3-2-1 欧拉角。@ref MOD-002 §0
@units 秒、米、米每秒、度、百分比
"""
from __future__ import annotations

import sys
import threading
import time
from collections import deque
from pathlib import Path
from typing import Literal

from fastapi import APIRouter, FastAPI, HTTPException, Request
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, ConfigDict, Field, ValidationError, model_validator
from starlette.concurrency import run_in_threadpool

from . import twin_sil

Vehicle = Literal['tandem', 'coaxial', 'edf']
Vector = list[float | None]


class Contract(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True, allow_inf_nan=False)


class Pose(Contract):
    p: Vector | None = None
    rpy: Vector | None = None
    v: Vector | None = None

    @model_validator(mode='after')
    def validate_vectors(self):
        for vec in (self.p, self.rpy, self.v):
            if vec is not None and (len(vec) != 3 or any(abs(x) > 1e7 for x in vec if x is not None)):
                raise ValueError('三轴数据超出范围')
        if not any(x is not None for vec in (self.p, self.rpy) if vec for x in vec):
            raise ValueError('需要位置或姿态观测')
        return self


class Outputs(Contract):
    front_pct: float | None = Field(None, ge=0, le=100)
    rear_pct: float | None = Field(None, ge=0, le=100)
    upper_deg: float | None = Field(None, ge=-180, le=180)
    lower_deg: float | None = Field(None, ge=-180, le=180)


class Frame(Contract):
    t: float = Field(ge=0, le=1e10)
    vehicle: Vehicle
    truth: Pose | None = None
    estimate: Pose | None = None
    reference: Pose | None = None
    planner: Literal['pd', 'socp', 'minsnap', 'convex'] | None = None
    tracker: Literal['pd', 'mpc', 'none'] | None = None
    act: Outputs | None = None
    wind: list[float] | None = Field(None, min_length=3, max_length=3)
    plant: Literal['static', 'simple', 'dll', 'external'] | None = None

    @model_validator(mode='after')
    def has_measurement(self):
        if self.estimate is None and self.truth is None and self.reference is None:
            raise ValueError('帧为空')
        return self


class Batch(Contract):
    session: str = Field(pattern=r'^[a-zA-Z0-9_-]{1,64}$')
    frames: list[Frame] = Field(min_length=1, max_length=64)


class SilRequest(Contract):
    vehicle: Vehicle = 'tandem'
    scenario: Literal['altitude', 'position', 'leg', 'manual'] = 'altitude'
    seconds: int = Field(40, ge=1, le=60)
    seed: int = Field(1, ge=1, le=2147483647)
    wind: float = Field(0, ge=0, le=2)


class PlanRequest(Contract):
    planner: Literal['minsnap', 'convex'] = 'minsnap'
    path: Literal['circle', 'figure8', 'square'] = 'circle'
    tracker: Literal['mpc', 'none'] = 'mpc'


class ObservationStream:
    """@brief 以接收机单调钟判断流，帧内 t 始终保留仿真钟。"""
    def __init__(self):
        self._lock = threading.Lock()
        self._buffer = deque(maxlen=6000)
        self._past = deque(maxlen=32)
        self._session = ''
        self._stamp = 0.0
        self._cursor = 0

    def put(self, batch: Batch):
        rows = [item.model_dump(exclude_none=True) for item in batch.frames]
        with self._lock:
            changed = self._session != batch.session
            previous = None if changed else self._buffer[-1]
            if changed and batch.session in self._past:
                raise HTTPException(409, '旧会话已结束')
            for row in rows:
                if previous and (row['t'] <= previous['t'] or row['vehicle'] != previous['vehicle']
                                 or row.get('plant') != previous.get('plant')):
                    raise HTTPException(409, '时标必须递增，切换机型或模型时请更换会话')
                previous = row
            if changed:
                if self._session:
                    self._past.append(self._session)
                self._session = batch.session
                self._buffer.clear()
                self._cursor = 0
            self._buffer.extend(rows)
            self._cursor += len(rows)
            self._stamp = time.monotonic()
            return {'ok': True, 'cursor': self._cursor}

    def read(self, session: str, after: int):
        with self._lock:
            age = time.monotonic() - self._stamp if self._buffer else None
            old = self._cursor - len(self._buffer)
            reset = session != self._session or not old <= after <= self._cursor
            start = old if reset else after
            # 正常轮询通常只取 2–5 帧，不复制整段历史。
            frames = list(self._buffer) if start == old else [self._buffer[i - old] for i in range(start, self._cursor)]
            return {'ok': True, 'session': self._session, 'cursor': self._cursor,
                    'reset': reset, 'age': age, 'frames': frames}


async def _local_body(request: Request, schema: type[Contract], limit: int):
    if not request.client or (request.client.host not in ('127.0.0.1', '::1', 'localhost') and
                              not getattr(request.state, 'paired', False)):
        raise HTTPException(403, '只能从 LinkHub 本机发起仿真和写入观测')
    data = bytearray()
    async for chunk in request.stream():
        if len(data) + len(chunk) > limit:
            raise HTTPException(413, '请缩小数据批次')
        data.extend(chunk)
    try:
        return schema.model_validate_json(data)
    except ValidationError as exc:
        err = exc.errors(include_input=False)[0]
        field = '.'.join(map(str, err['loc']))
        raise HTTPException(422, f"{field} {err['msg']}") from exc


def install(app: FastAPI):
    """@brief 与原站复用同源校验、生命周期及回环写入限制，不新开端口。"""
    router = APIRouter(prefix='/api/twin')
    streams = {name: ObservationStream() for name in ('hil', 'external')}
    busy = threading.Lock()

    @router.get('/status')
    def status(request: Request):
        from . import twin_planner
        local = bool(request.client and request.client.host in ('127.0.0.1', '::1', 'localhost'))
        return {'local': local, 'sil': twin_sil.sil_status(),
                'plan': twin_planner.plan_status(), 'busy': busy.locked()}

    @router.post('/sil')
    @router.post('/plan')
    async def simulate(request: Request):
        from . import twin_planner
        planning = request.url.path.endswith('/plan')
        args = await _local_body(request, PlanRequest if planning else SilRequest, 2048)

        def execute():
            if not busy.acquire(blocking=False):
                raise HTTPException(409, '已有仿真正在运行')
            try:
                run = twin_planner.run_plan if planning else twin_sil.run_sil
                frames = run(**args.model_dump())
                return {'ok': True, 'frames': frames, 'config': args.model_dump()}
            except ValueError as exc:
                raise HTTPException(422, str(exc)) from exc
            except (RuntimeError, OSError, TimeoutError) as exc:
                raise HTTPException(503, str(exc)) from exc
            finally:
                busy.release()

        return await run_in_threadpool(execute)

    @router.post('/{source}')
    async def ingest(source: Literal['hil', 'external'], request: Request):
        return streams[source].put(await _local_body(request, Batch, 128 * 1024))

    @router.get('/{source}')
    def stream(source: Literal['hil', 'external'], after: int = 0, session: str = ''):
        return streams[source].read(session, after)

    app.include_router(router)
    here = Path(__file__).resolve().parent
    if getattr(sys, 'frozen', False):
        assets = {'three': here / 'twin-assets/three', 'physics': here / 'twin-assets/physics'}
    else:
        assets = {'three': here.parent / 'web/vendor/three-r170',
                  'physics': here.parents[2] / 'simulations/vector-thrust-lab/src/core'}
    for name, path in assets.items():
        if path.is_dir():
            app.mount(f'/twin-assets/{name}', StaticFiles(directory=path), name=f'twin_{name}')
