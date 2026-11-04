#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5"]
# ///
"""Thermal tracking viewer at http://127.0.0.1:8640/.

python view.py --demo                         # display demo, no hardware
uv run view.py --port COM5 --record run.txt    # real serial, optional recording
uv run view.py --port COM5 --console           # same connection, local commands
python view.py --replay run.txt --replay-loop # replay without pyserial

Desktop --demo generates display fixtures, not results of the C++ detector.
Firmware simulation exercises the actual detector and controller on the board.
The HTTP viewer has no endpoint that sends motor commands. With --console,
commands typed in this terminal are forwarded by the sole serial reader.
"""
import argparse, json, math, threading, time
from pathlib import Path
from queue import Empty, Full, Queue
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

W, H = 32, 24
state = {"version": 0, "seq": 0, "ta": None, "px": None, "fps": 0.0,
         "note": "waiting for board", "tracking": None, "frame_at": None, "tracking_at": None}
cond = threading.Condition()
times = []


def parse_line(line):
    """Parse comments, a complete finite T frame, or finite D diagnostics."""
    line = line.strip()
    if line.startswith("#"):
        return {"kind": "note", "note": line[1:].strip()[:300]}
    if line.startswith("T,"):
        p = line.split(",")
        if len(p) != 2 + W * H:
            return None
        try:
            values = [float(value) for value in p[1:]]
        except ValueError:
            return None
        if not all(math.isfinite(value) for value in values):
            return None
        return {"kind": "frame", "ta": values[0], "px": values[1:]}
    if line.startswith("D,"):
        try:
            data = json.loads(line[2:])
        except (json.JSONDecodeError, ValueError):
            return None
        if not isinstance(data, dict):
            return None
        if any(not isinstance(data.get(key), str) for key in ("state", "source", "detection")):
            return None
        if data.get("state") not in {"DISARMED", "READY", "TRACK", "HOLD", "FAULT", "BENCH"}:
            return None
        if data.get("source") not in {"real", "sim"}:
            return None
        if data.get("detection") not in {"valid", "no_target", "ambiguous", "clipped", "invalid_frame", "too_large"}:
            return None
        if not isinstance(data.get("actual_joint_feedback", False), bool):
            return None
        if data["source"] == "sim" and data.get("actual_joint_feedback", False):
            # Simulated motion must never be presented as a physical measurement.
            return None
        result = {key: data[key] for key in ("state", "source", "detection")}
        for key in ("calibrated", "pose_confirmed", "feedback_valid"):
            if not isinstance(data.get(key, False), bool):
                return None
            result[key] = data.get(key, False)
        if "feedback_calibrated" in data and not isinstance(data["feedback_calibrated"], bool):
            return None
        # None distinguishes older camera-only telemetry from an explicit false
        # value while the analog feedback calibration is still being performed.
        result["feedback_calibrated"] = data.get("feedback_calibrated")
        for key in ("motor_outputs", "dryrun", "stop_input_ok"):
            if key in data and not isinstance(data[key], bool):
                return None
            result[key] = data.get(key)
        result["actual_joint_feedback"] = data.get("actual_joint_feedback", False)
        if data.get("bench_joint") not in (None, "shoulder", "elbow", "both"):
            return None
        result["bench_joint"] = data.get("bench_joint")
        for key in ("u", "v", "ex_mm", "ey_mm", "q1_cmd_deg", "q2_cmd_deg",
                    "q1_target_deg", "q2_target_deg", "servo1_us", "servo2_us", "age_ms",
                    "complete_fps", "x_cmd_mm", "y_cmd_mm", "q1_meas_deg", "q2_meas_deg",
                    "feedback_age_ms", "feedback1_mv", "feedback2_mv", "joint1_error_deg", "joint2_error_deg",
                    "bench_pulse_us"):
            value = data.get(key)
            if value is not None:
                try:
                    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
                        return None
                except OverflowError:
                    return None
            result[key] = value
        if result["age_ms"] is not None and result["age_ms"] < 0:
            return None
        if result["feedback_age_ms"] is not None and result["feedback_age_ms"] < 0:
            return None
        if result["u"] is not None and not 0 <= result["u"] < W:
            return None
        if result["v"] is not None and not 0 <= result["v"] < H:
            return None
        if result["detection"] == "valid" and (result["u"] is None or result["v"] is None):
            return None
        return {"kind": "diagnostic", "tracking": result}
    return None


def set_note(note):
    with cond:
        state["note"] = note
        state["version"] += 1
        cond.notify_all()


def process_line(line, source_note=None, now=None):
    """Publish an accepted line. Any update wakes SSE subscribers, not just frames."""
    event = parse_line(line)
    if event is None:
        return False
    stamp = time.time() if now is None else now
    with cond:
        if event["kind"] == "frame":
            times.append(stamp)
            while times and stamp - times[0] > 3:
                times.pop(0)
            state.update(seq=state["seq"] + 1, ta=event["ta"], px=event["px"], frame_at=stamp,
                         fps=(len(times) - 1) / (stamp - times[0]) if len(times) > 1 and stamp > times[0] else 0.0)
            if source_note is not None:
                state["note"] = source_note
        elif event["kind"] == "diagnostic":
            state.update(tracking=event["tracking"], tracking_at=stamp)
        else:
            state["note"] = event["note"]
        state["version"] += 1
        cond.notify_all()
    return True


def queue_command(text, pending):
    """Queue a single printable ASCII command, at most 254 bytes plus LF.

    Reject embedded newlines rather than allowing one console entry to send
    several firmware commands. No background code invents or retries commands.
    """
    if not isinstance(text, str):
        raise ValueError("command must be text")
    if text.endswith("\r\n"):
        text = text[:-2]
    elif text.endswith(("\r", "\n")):
        text = text[:-1]
    if "\r" in text or "\n" in text:
        raise ValueError("one command per line")
    text = text.strip(" ")
    if not text:
        raise ValueError("command is empty")
    try:
        encoded = text.encode("ascii")
    except UnicodeEncodeError as error:
        raise ValueError("commands must be ASCII") from error
    if any(value < 32 or value > 126 for value in encoded):
        raise ValueError("one command per line; printable ASCII only")
    if len(encoded) > 254:
        raise ValueError("command exceeds 254 bytes")
    try:
        pending.put_nowait(encoded + b"\n")
    except Full as error:
        raise ValueError("command queue is full; wait for the board") from error


def send_pending(serial_port, pending, echo=False):
    """Only the serial-reader thread calls this; never requeue a failed write."""
    if pending is None:
        return
    for _ in range(8):
        try:
            command = pending.get_nowait()
        except Empty:
            return
        try:
            count = serial_port.write(command)
            if count != len(command):
                raise OSError("partial command write; command was not retried")
            if echo:
                print(f"> {command.decode('ascii').rstrip()}", flush=True)
        finally:
            pending.task_done()


def discard_pending(pending):
    if pending is not None:
        while True:
            try:
                pending.get_nowait()
                pending.task_done()
            except Empty:
                break


def console_reader(pending, connected):
    print("Local console enabled. Type help for firmware commands; no commands come from the browser.", flush=True)
    while True:
        try:
            line = input()
        except EOFError:
            print("Console input ended; the viewer remains connected.", flush=True)
            return
        if not line.strip():
            continue
        if not connected.is_set():
            print("Command not queued: board is disconnected.", flush=True)
            continue
        try:
            queue_command(line, pending)
        except ValueError as error:
            print(f"Command rejected: {error}", flush=True)


def reader(port, baud, record_path=None, pending=None, connected=None):
    import serial
    recording = Path(record_path).open("a", encoding="ascii", errors="replace") if record_path else None
    while True:
        try:
            # Set control lines before opening: pyserial defaults assert both,
            # which can stall this board's native USB-Serial/JTAG connection.
            connection = serial.Serial(None, baud, timeout=.1 if pending is not None else 1, write_timeout=.5)
            connection.dtr = False
            connection.rts = False
            connection.port = port
            with connection as s:
                s.reset_input_buffer()
                discard_pending(pending)  # Never send stale commands after reconnecting.
                if connected is not None:
                    connected.set()
                fragment = bytearray()
                discarding = False
                while True:
                    send_pending(s, pending, echo=pending is not None)
                    raw = s.readline()
                    if not raw:
                        continue
                    fragment.extend(raw)
                    if len(fragment) > 16384:
                        fragment.clear()
                        discarding = True
                    if not raw.endswith(b"\n"):
                        continue
                    if discarding:
                        fragment.clear()
                        discarding = False
                        continue
                    line = fragment.decode("ascii", "replace").strip()
                    fragment.clear()
                    if recording is not None:
                        recording.write(line + "\n")
                        recording.flush()
                    process_line(line, source_note=port)
                    if pending is not None and line.startswith("#"):
                        print(line, flush=True)
        except (serial.SerialException, OSError):
            if connected is not None:
                connected.clear()
            discard_pending(pending)
            set_note(f"waiting for {port}")
            time.sleep(1)


def replay_lines(path):
    """Iterate a raw serial recording without loading the session into RAM."""
    with Path(path).open("r", encoding="ascii", errors="replace") as recording:
        yield from recording


def replay(path, loop=False, fps=8.0):
    while True:
        frames = 0
        for line in replay_lines(path):
            if process_line(line, source_note=f"REPLAY {Path(path).name}") and line.startswith("T,"):
                frames += 1
                time.sleep(1 / fps)
        if not loop or not frames:
            set_note("REPLAY finished; displayed data will become stale" if frames else "REPLAY contains no valid thermal frames")
            return


def demo_frame(t):
    """Known synthetic heat location for display QA, not a duplicate detector."""
    u, v = 15.5 + 7 * math.sin(t * .65), 11.5 + 4 * math.cos(t * .8)
    px = [25 + 220 * math.exp(-((x-u)**2 + (y-v)**2) / 2) for y in range(H) for x in range(W)]
    diagnostic = {"state": "DISARMED", "source": "sim", "detection": "valid", "u": u, "v": v,
                  "ex_mm": (u-15.5)*104.1/32, "ey_mm": (v-11.5)*63.1/24,
                  "q1_cmd_deg": None, "q2_cmd_deg": None, "q1_target_deg": None, "q2_target_deg": None,
                  "servo1_us": None, "servo2_us": None, "actual_joint_feedback": False,
                  "calibrated": False, "pose_confirmed": False, "age_ms": 0}
    return "T,25," + ",".join(f"{value:.2f}" for value in px), "D," + json.dumps(diagnostic, allow_nan=False)


def demo():
    beginning = time.monotonic()
    while True:
        thermal, diagnostic = demo_frame(time.monotonic() - beginning)
        process_line(thermal, source_note="DISPLAY DEMO - generated heat location; no motor outputs")
        process_line(diagnostic)
        time.sleep(.125)


HTML = r"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>Thermal tracking</title>
<style>
:root{--bg:#fcfcfb;--fg:#0b0b0b;--muted:#52514e;--line:#d9d8d3}
@media(prefers-color-scheme:dark){:root{--bg:#1a1a19;--fg:#f0efec;--muted:#c3c2b7;--line:#3a3a38}}
body{margin:0;background:var(--bg);color:var(--fg);font:14px system-ui,sans-serif}
main{max-width:900px;margin:0 auto;padding:16px}
h1{font-size:18px;margin:0 0 6px}
#status,#stats{color:var(--muted);font-variant-numeric:tabular-nums;margin:6px 0}
#v{width:100%;aspect-ratio:4/3;display:block;border:1px solid var(--line);border-radius:8px}
#legend{display:grid;grid-template-columns:auto 1fr auto;gap:8px;align-items:center;margin-top:8px;color:var(--muted)}
#bar{width:100%;height:12px;border-radius:3px;border:1px solid var(--line)}
.telemetry{display:grid;grid-template-columns:repeat(auto-fit,minmax(245px,1fr));gap:12px;margin:14px 0}
.card{border:1px solid var(--line);border-radius:8px;padding:12px;line-height:1.6}
.label,.hint{color:var(--muted);font-size:12px}
.value{font-size:16px;font-variant-numeric:tabular-nums}
#calibration{color:#c57924}
</style></head><body><main>
<h1>MLX90640 · thermal tracking</h1>
<div id="status">connecting…</div>
<canvas id="v" width="640" height="480"></canvas>
<div id="legend"><span id="lo">—</span><canvas id="bar" width="256" height="1"></canvas><span id="hi">—</span></div>
<div id="stats">—</div>
<div class="telemetry">
<div class="card"><div class="label">Tip localization</div><div class="value" id="tracking">Waiting for telemetry</div><div id="error">—</div><div id="calibration">Calibration not confirmed</div></div>
<div class="card"><div class="label">Joint angles (degrees)</div><div class="value" id="target">Target: shoulder — · elbow —</div><div id="joints">Commanded: shoulder — · elbow —</div><div id="pulses">PWM —</div><div id="bench"></div><div id="measured">Measured angles unavailable: waiting for feedback</div><div id="joint_error">Command − measured: —</div><div class="label">FEETECH FS5115M-FB analog position feedback</div><div id="feedback_raw">Feedback ADC nodes (after divider): shoulder — mV · elbow — mV</div></div>
</div>
<p class="hint">Image mirrored horizontally. Cyan marker: latest raw localization; only the heatmap is smoothed. This viewer sends no motor commands.</p>
<p class="hint" id="source">—</p>
</main>
<script>
const W=32,H=24,EMA=0.35,MIN_SPAN=5;  // frame averaging weight; auto range never narrower than 5 °C
const STOPS=[[0,[0,0,4]],[.13,[31,12,72]],[.25,[85,15,109]],[.38,[136,34,106]],[.5,[186,54,85]],[.63,[227,89,51]],[.75,[249,140,10]],[.88,[249,201,50]],[1,[252,255,164]]];
const LUT=new Uint8ClampedArray(768);
for(let i=0;i<256;i++){const t=i/255;let k=0;while(k<STOPS.length-2&&STOPS[k+1][0]<t)k++;const[t0,c0]=STOPS[k],[t1,c1]=STOPS[k+1],f=(t-t0)/(t1-t0);for(let c=0;c<3;c++)LUT[i*3+c]=c0[c]+(c1[c]-c0[c])*f;}
const $=id=>document.getElementById(id),v=$('v'),ctx=v.getContext('2d');
const off=document.createElement('canvas');off.width=W;off.height=H;const octx=off.getContext('2d'),img=octx.createImageData(W,H);
{const b=$('bar').getContext('2d'),bi=b.createImageData(256,1);for(let i=0;i<256;i++)bi.data.set([LUT[i*3],LUT[i*3+1],LUT[i*3+2],255],i*4);b.putImageData(bi,0,0);}
let acc=null,last=null,hover=null,lastFrame=-1;
const finite=n=>typeof n==='number'&&Number.isFinite(n),fmt=(n,d=1)=>finite(n)?n.toFixed(d):'—';
function feedbackDisplay(d,elapsedMs){
  const age=finite(d.feedback_age_ms)?d.feedback_age_ms+Math.max(0,elapsedMs):Infinity;
  let reason='';
  if(d.source!=='real')reason='simulated input';
  else if(d.feedback_calibrated===false)reason='feedback not calibrated';
  else if(!d.actual_joint_feedback)reason='no physical feedback';
  else if(d.feedback_calibrated!==true)reason='feedback not calibrated';
  else if(!d.feedback_valid||!finite(d.q1_meas_deg)||!finite(d.q2_meas_deg))reason='invalid feedback';
  else if(age>100)reason='stale feedback';
  return {valid:reason==='',age,reason};
}
function telemetry(){
  if(!last)return null;
  const d=last.tracking,now=Date.now()/1000;
  const frameAge=last.frame_at==null?Infinity:(now-last.frame_at)*1000;
  const diagAge=d&&last.tracking_at!=null?(now-last.tracking_at)*1000+(d.age_ms||0):Infinity;
  const stale=frameAge>500||diagAge>250;
  $('status').textContent=`${last.fps.toFixed(1)} fps · frame ${last.seq} · ${last.note}`+(frameAge>500?' · image stale':'');
  if(!d){$('tracking').textContent='Waiting for tracking telemetry';$('source').textContent='The camera-only sketch supplies images; the tracking sketch also supplies tip and joint calculations.';return null;}
  $('tracking').textContent=`${d.state} · ${d.detection.replaceAll('_',' ')}`+(stale?' · stale':'');
  $('error').textContent=`Hood-relative estimate: x ${fmt(d.ex_mm)} mm · y ${fmt(d.ey_mm)} mm`;
  $('calibration').textContent=d.calibrated?'Calibration confirmed in firmware':'Uncalibrated estimate — verify mapping and tip offset before motion';
  $('target').textContent=`Target: shoulder ${fmt(d.q1_target_deg)}° · elbow ${fmt(d.q2_target_deg)}°`;
  $('joints').textContent=`Commanded: shoulder ${fmt(d.q1_cmd_deg)}° · elbow ${fmt(d.q2_cmd_deg)}°`;
  $('pulses').textContent=`PWM ${fmt(d.servo1_us,0)} / ${fmt(d.servo2_us,0)} µs`;
  $('bench').textContent=d.state==='BENCH'?`BENCH: unloaded ${d.bench_joint||'single-joint'} servo commissioning · ${fmt(d.bench_pulse_us,0)} µs · automatic tracking off`:'';
  const feedback=feedbackDisplay(d,last.tracking_at==null?Infinity:(now-last.tracking_at)*1000);
  $('measured').textContent=feedback.valid?`Measured: shoulder ${fmt(d.q1_meas_deg)}° · elbow ${fmt(d.q2_meas_deg)}°`:`Measured angles unavailable: ${feedback.reason}`;
  $('joint_error').textContent=feedback.valid?`Command − measured: shoulder ${fmt(d.joint1_error_deg)}° · elbow ${fmt(d.joint2_error_deg)}°`:'Command − measured: —';
  $('feedback_raw').textContent=d.source==='real'?`Feedback ADC nodes (after divider): shoulder ${fmt(d.feedback1_mv,0)} mV · elbow ${fmt(d.feedback2_mv,0)} mV`+(feedback.age>100?' · last reading (stale)':''):'Feedback ADC nodes: unavailable for simulated input';
  $('source').textContent=(d.source==='sim'?'SIMULATED INPUT — no measured target. Desktop --demo previews the display; firmware simulation tests the controller.':'Camera input. Target and commanded angles are requests; measured angles use calibrated analog feedback when available.')+(d.pose_confirmed?'':' Commanded pose is unconfirmed; target geometry uses measured joints when valid, otherwise nominal park.')+(typeof d.motor_outputs==='boolean'?` Physical servo PWM: ${d.motor_outputs?'ON':'off'}.`:'');
  return !stale&&['valid','clipped'].includes(d.detection)&&finite(d.u)&&finite(d.v)?d:null;
}
function draw(){
  const marker=telemetry();
  if(!acc)return;
  const px=acc,s=px.slice().sort((a,b)=>a-b),n=s.length;
  let lo=s[Math.floor(n*.02)],hi=s[Math.ceil(n*.98)-1];
  if(hi-lo<MIN_SPAN){const m=(hi+lo)/2;lo=m-MIN_SPAN/2;hi=m+MIN_SPAN/2;}
  for(let i=0;i<n;i++){const k=Math.max(0,Math.min(255,Math.round((px[i]-lo)/(hi-lo)*255)));img.data.set([LUT[k*3],LUT[k*3+1],LUT[k*3+2],255],i*4);}
  octx.putImageData(img,0,0);
  ctx.save();ctx.imageSmoothingEnabled=true;ctx.translate(v.width,0);ctx.scale(-1,1);ctx.drawImage(off,0,0,v.width,v.height);ctx.restore();  // mirrored
  const cw=v.width/W,ch=v.height/H;ctx.strokeStyle='#fff';ctx.lineWidth=2;ctx.strokeRect(v.width/2-cw/2,v.height/2-ch/2,cw,ch);
  if(marker){const x=(W-marker.u-.5)*cw,y=(marker.v+.5)*ch;
    ctx.strokeStyle=marker.detection==='clipped'?'#ff9900':'#00ffe0';ctx.lineWidth=3;ctx.beginPath();ctx.arc(x,y,11,0,Math.PI*2);ctx.stroke();
    ctx.beginPath();ctx.moveTo(x-18,y);ctx.lineTo(x+18,y);ctx.moveTo(x,y-18);ctx.lineTo(x,y+18);ctx.stroke();}
  $('lo').textContent=lo.toFixed(1)+' °C';$('hi').textContent=hi.toFixed(1)+' °C';
  const c=(px[11*W+15]+px[11*W+16]+px[12*W+15]+px[12*W+16])/4;
  $('stats').textContent=`min ${s[0].toFixed(1)} · max ${s[n-1].toFixed(1)} · centre ${c.toFixed(1)} · sensor ${last.ta==null?'—':last.ta.toFixed(1)} °C`+(hover?` · hover ${hover}`:'');
}
v.onmousemove=e=>{if(!acc)return;const r=v.getBoundingClientRect();
  const x=Math.min(W-1,Math.max(0,W-1-Math.floor((e.clientX-r.left)/r.width*W))),y=Math.min(H-1,Math.max(0,Math.floor((e.clientY-r.top)/r.height*H)));
  hover=`(${x},${y}) ${acc[y*W+x].toFixed(1)} °C`;draw();};
v.onmouseleave=()=>{hover=null;draw();};
function connect(){const es=new EventSource('/stream');
  es.onmessage=e=>{const f=JSON.parse(e.data);last=f;
    if(f.px&&f.seq!==lastFrame){if(!acc)acc=f.px.slice();else for(let i=0;i<acc.length;i++)acc[i]+=(f.px[i]-acc[i])*EMA;lastFrame=f.seq;}
    draw();};
  es.onerror=()=>{es.close();$('status').textContent='viewer offline, reconnecting…';setTimeout(connect,1500);};}
setInterval(draw,125);
connect();
</script></body></html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path == "/":
            body = HTML.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last = -1
            try:
                while True:
                    with cond:
                        cond.wait_for(lambda: state["version"] != last, timeout=1)
                        payload = json.dumps(state, allow_nan=False).encode() if state["version"] != last else None
                        last = state["version"]
                    self.wfile.write(b"data: " + payload + b"\n\n" if payload else b": keepalive\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass
        else:
            self.send_error(404)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    source = ap.add_mutually_exclusive_group()
    source.add_argument("--demo", action="store_true", help="preview display without hardware")
    source.add_argument("--replay", type=Path, help="replay raw serial recording")
    ap.add_argument("--replay-loop", action="store_true")
    ap.add_argument("--replay-fps", type=float, default=8.0)
    ap.add_argument("--record", type=Path, help="append raw serial data to a file")
    ap.add_argument("--console", action="store_true", help="forward commands from local stdin over the same serial connection")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--http-port", type=int, default=8640)
    a = ap.parse_args()
    if not math.isfinite(a.replay_fps) or a.replay_fps <= 0:
        ap.error("--replay-fps must be finite and positive")
    if a.record and (a.demo or a.replay):
        ap.error("--record requires real serial input")
    if a.console and (a.demo or a.replay):
        ap.error("--console requires real serial input; use firmware source sim for hardware-free controller tests")
    if a.replay_loop and not a.replay:
        ap.error("--replay-loop requires --replay")
    if a.replay and not a.replay.is_file():
        ap.error(f"replay file not found: {a.replay}")
    if a.record:
        try:
            with a.record.open("a", encoding="ascii"):
                pass
        except OSError as error:
            ap.error(f"cannot open recording: {error}")
    if not a.demo and not a.replay:
        try:
            import serial
        except ImportError:
            ap.error("serial input needs pyserial; use uv, or python -m pip install pyserial")
    srv = ThreadingHTTPServer((a.host, a.http_port), Handler)
    srv.daemon_threads = True
    pending = Queue(maxsize=32) if a.console else None
    connected = threading.Event() if a.console else None
    if a.demo:
        worker = threading.Thread(target=demo, daemon=True)
    elif a.replay:
        worker = threading.Thread(target=replay, args=(a.replay, a.replay_loop, a.replay_fps), daemon=True)
    else:
        worker = threading.Thread(target=reader, args=(a.port, a.baud, a.record, pending, connected), daemon=True)
    worker.start()
    if a.console:
        threading.Thread(target=console_reader, args=(pending, connected), daemon=True).start()
    print(f"http://{a.host}:{a.http_port}/  (Ctrl-C to stop)", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
