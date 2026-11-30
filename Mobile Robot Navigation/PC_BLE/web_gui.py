"""R17 local Web GUI: RBT5 BLE notifications or recorded CSV, read-only."""
import argparse
import asyncio
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import time
import webbrowser

from aiohttp import web, WSMsgType
import monitor_hc05 as protocol
from web_model import Model
from diagnostics_r166 import EVENT_FIELDS, TRACK_FIELDS

PC = Path(__file__).resolve().parent
WEB = PC / "web"
DEFAULT_MAC = "96:03:A3:0E:B0:C1"


class Receiver:
    """Adapter for the original, already-tested BLE receiver and CRC parser.
    The MCU never waits on browsers, and no GATT application writes exist."""
    def __init__(self, model, folder=None, print_interval=1.0):
        self.model = model
        self.last_packet_at = time.monotonic()
        self.last_print = 0.0
        self.print_interval = print_interval
        self.files = {}
        self.writers = {}
        if folder is not None:
            folder.mkdir(parents=True, exist_ok=False)
            (folder/"map_snapshot.json").write_text(json.dumps(model.arena,indent=2),encoding="utf-8")
            (folder/"sensor_mounts_snapshot.json").write_text(json.dumps(model.mounts,indent=2),encoding="utf-8")
            derived = ("nominal_mm","configured_trim_mm","encoder_residual_mm",
                       "turn_executed","turn_residual_deg","left_revolutions","right_revolutions")
            for kind,name in ((1,"live"),(2,"waypoints"),(3,"config"),(4,"dynamic")):
                handle=(folder/f"{name}.csv").open("w",newline="",encoding="utf-8-sig")
                self.files[kind]=handle
                columns=["pc_time","boot","sequence"]+[key for key,_ in protocol.SCHEMAS[kind]]
                if kind==2:
                    columns+=list(derived)
                writer=csv.DictWriter(handle,fieldnames=columns)
                writer.writeheader()
                self.writers[kind]=writer
            for key,fields in (("events",EVENT_FIELDS),("tracking",TRACK_FIELDS)):
                handle=(folder/f"{key}.csv").open("w",newline="",encoding="utf-8-sig")
                self.files[key]=handle
                self.writers[key]=csv.DictWriter(handle,fieldnames=["pc_time","boot","run_start_ms",*fields])
                self.writers[key].writeheader()
            print(f"[LOG] {folder.resolve()}")

    def process(self, kind, sequence, d):
        self.last_packet_at = time.monotonic()
        if kind not in protocol.SCHEMAS:
            return
        # Reject nonfinite values rather than publish invalid JSON or map points.
        if any(not math.isfinite(d[key]) for key,_ in protocol.SCHEMAS[kind]):
            self.model.skipped += 1
            return
        accepted = self.model.ingest(kind,sequence,d)
        if kind in self.writers and accepted:
            row = protocol.waypoint_values(d,self.model.config) if kind==2 else d
            self.writers[kind].writerow({"pc_time":datetime.now().isoformat(timespec="milliseconds"),
                                        "boot":self.model.generation,"sequence":sequence,**row})
            self.files[kind].flush()
            if kind==1 and self.model.detector.track and d.get("run_start_ms"):
                base={"pc_time":datetime.now().isoformat(timespec="milliseconds"),"boot":self.model.generation,"run_start_ms":d["run_start_ms"]}
                self.writers["tracking"].writerow({**base,**self.model.detector.track})
                self.files["tracking"].flush()
                for event in self.model.new_events:
                    self.writers["events"].writerow({**base,**event})
                self.files["events"].flush()
        now=time.monotonic()
        if accepted and kind==1 and now-self.last_print>=self.print_interval:
            print(protocol.live_text(d))
            self.last_print=now

    def close(self):
        for handle in self.files.values():
            handle.close()


def load_replay(folder):
    rows=[]
    for kind,name in ((1,"live"),(2,"waypoints"),(3,"config"),(4,"dynamic")):
        if kind==4 and not (folder/f"{name}.csv").exists():
            continue
        with (folder/f"{name}.csv").open(encoding="utf-8-sig",newline="") as f:
            reader=csv.DictReader(f)
            fields=protocol.DYNAMIC_LEGACY_FIELDS if kind==4 else protocol.LIVE_LEGACY_FIELDS if kind==1 else protocol.SCHEMAS[kind]
            required={"pc_time","sequence"}|{key for key,_ in fields}
            if not required.issubset(reader.fieldnames or []):
                raise ValueError(f"{name}.csv không đúng cấu trúc RBT5 của final(1).zip")
            for index,row in enumerate(reader,2):
                try:
                    stamp=datetime.fromisoformat(row["pc_time"]).timestamp()
                    values={key:(float(row[key]) if fmt=="f" else int(row[key])) for key,fmt in fields}
                    if kind==1:
                        values.update({key:(float(row[key]) if fmt=="f" else int(row[key])) if row.get(key) not in (None,"") else protocol.LIVE_EXTRA_DEFAULTS[key] for key,fmt in protocol.LIVE_EXTRA_FIELDS})
                    if kind==4:
                        values.update({key:(float(row[key]) if fmt=="f" else int(row[key])) if row.get(key) not in (None,"") else protocol.DYNAMIC_EXTRA_DEFAULTS[key] for key,fmt in protocol.DYNAMIC_EXTRA_FIELDS})
                    if not all(math.isfinite(v) for v in values.values()):
                        raise ValueError("nonfinite")
                    rows.append((stamp,kind,int(row["sequence"]),values))
                except (ValueError,TypeError,KeyError) as exc:
                    raise ValueError(f"{name}.csv dòng {index}: {exc}") from exc
    rows.sort(key=lambda r:r[0])
    if not any(x[1]==1 for x in rows):
        raise ValueError("live.csv không có dữ liệu")
    return rows


async def replay(receiver, rows, speed):
    receiver.model.set_connection("replay","Phát lại bản ghi CSV")
    start=time.monotonic()
    origin=rows[0][0]
    for stamp,kind,seq,d in rows:
        await asyncio.sleep(max(0,start+(stamp-origin)/speed-time.monotonic()))
        receiver.process(kind,seq,d)
    receiver.model.set_connection("replay_finished","Đã kết thúc phát lại CSV")


async def receive_ble(args, receiver):
    while True:
        receiver.model.set_connection("searching",f"Đang tìm BLE {args.mac}")
        try:
            await protocol.connect_once(args,receiver)
            receiver.model.set_connection("disconnected","BLE đã ngắt; đang thử kết nối lại")
        except asyncio.CancelledError:
            raise
        except ModuleNotFoundError as exc:
            receiver.model.set_connection("error",f"Thiếu thư viện: {exc}. Cài requirements_web.txt")
            raise
        except Exception as exc:
            receiver.model.set_connection("disconnected",f"{type(exc).__name__}: {exc}")
            print(f"[BLE] {type(exc).__name__}: {exc}")
        await asyncio.sleep(3)


def make_app(model):
    app=web.Application()

    async def index(request):
        return web.FileResponse(WEB/"index.html",headers={"Cache-Control":"no-store"})

    async def css(request):
        return web.FileResponse(WEB/"style.css")

    async def js(request):
        return web.FileResponse(WEB/"app.js")

    async def get_map(request):
        return web.json_response(model.arena)

    async def get_state(request):
        return web.json_response(model.snapshot(),headers={"Cache-Control":"no-store"})

    async def socket(request):
        # Only the local page may subscribe; no app commands accepted.
        origin=request.headers.get("Origin")
        expected={f"http://{request.host}"}
        if origin and origin not in expected:
            raise web.HTTPForbidden()
        ws=web.WebSocketResponse(heartbeat=15,max_msg_size=1024)
        await ws.prepare(request)
        previous=-1
        last_send=0.0
        try:
            while not ws.closed:
                now=time.monotonic()
                if model.revision!=previous or now-last_send>=1:
                    data=model.snapshot()
                    await asyncio.wait_for(ws.send_json(data, dumps=lambda d:json.dumps(
                        d,ensure_ascii=False,allow_nan=False,separators=(",",":"))),timeout=2)
                    previous=model.revision
                    last_send=now
                # Client messages are ignored, never forwarded to BLE.
                try:
                    msg=await ws.receive(timeout=0.2)
                    if msg.type in (WSMsgType.CLOSE,WSMsgType.CLOSED,WSMsgType.ERROR):
                        break
                except asyncio.TimeoutError:
                    pass
        except (ConnectionError,asyncio.TimeoutError):
            pass
        finally:
            await ws.close()
        return ws

    app.router.add_get("/",index)
    app.router.add_get("/style.css",css)
    app.router.add_get("/app.js",js)
    app.router.add_get("/api/map",get_map)
    app.router.add_get("/api/state",get_state)
    app.router.add_get("/ws",socket)
    return app


async def run(args):
    arena=json.loads((PC/"map.json").read_text(encoding="utf-8"))
    mounts=json.loads((PC/"sensor_mounts.json").read_text(encoding="utf-8"))
    for side in ("left","front","right"):
        for key in ("forward_mm","left_mm","angle_deg"):
            if not math.isfinite(mounts[side][key]):
                raise ValueError(f"sensor_mounts.json: {side}.{key} không hợp lệ")
    model=Model(arena,mounts,mode="replay" if args.replay else "live")
    rows=load_replay(args.replay) if args.replay else None
    folder=None if rows else (args.out_dir or PC/"logs"/datetime.now().strftime("R17_%Y%m%d_%H%M%S_%f"))
    receiver=Receiver(model,folder)
    runner=web.AppRunner(make_app(model))
    await runner.setup()
    try:
        await web.TCPSite(runner,"127.0.0.1",args.port).start()
        url=f"http://127.0.0.1:{args.port}"
        print(f"[WEB] {url}\n[WEB] CHỈ GIÁM SÁT / Ctrl+C để dừng")
        if not args.no_browser:
            webbrowser.open(url)
        task=asyncio.create_task(replay(receiver,rows,args.speed) if rows else receive_ble(args,receiver))
        try:
            await task
            # Retain final replay frame until Ctrl+C.
            await asyncio.Event().wait()
        finally:
            task.cancel()
            await asyncio.gather(task,return_exceptions=True)
    finally:
        receiver.close()
        await runner.cleanup()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    mode=p.add_mutually_exclusive_group()
    mode.add_argument("--mac",default=DEFAULT_MAC,help="MAC BLE, default xe của bạn")
    mode.add_argument("--replay",type=Path,help="thư mục log RBT5 (3 hoặc 4 CSV)")
    p.add_argument("--uuid",default="FFE1")
    p.add_argument("--timeout",type=float,default=10.0)
    p.add_argument("--port",type=int,default=8000)
    p.add_argument("--speed",type=float,default=1.0,help="hệ số thời gian replay")
    p.add_argument("--out-dir",type=Path)
    p.add_argument("--no-browser",action="store_true")
    args=p.parse_args()
    if not 1<=args.port<=65535 or not math.isfinite(args.speed) or args.speed<=0 or not math.isfinite(args.timeout) or args.timeout<=0:
        p.error("port, speed và timeout không hợp lệ")
    try:
        asyncio.run(run(args))
    except KeyboardInterrupt:
        print("\nĐã dừng GUI.")
    except Exception as exc:
        print(f"[ERROR] {type(exc).__name__}: {exc}")
        return 1
    return 0


if __name__=="__main__":
    raise SystemExit(main())
