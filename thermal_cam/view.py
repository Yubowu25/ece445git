#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5"]
# ///
"""Web viewer for thermal_cam.ino: uv run view.py [--port /dev/ttyACM0]  ->  http://127.0.0.1:8640/"""
import argparse, json, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

W, H = 32, 24
state = {"seq": 0, "ta": None, "px": None, "fps": 0.0, "note": "waiting for board"}
cond = threading.Condition()
times = []


def reader(port, baud):
    import serial
    while True:
        try:
            # Plain open. Changing DTR/RTS here would reset the board through its USB-Serial-JTAG.
            with serial.Serial(port, baud, timeout=1) as s:
                s.reset_input_buffer()
                while True:
                    line = s.readline().decode("ascii", "replace").strip()
                    if line.startswith("#"):
                        with cond:
                            state["note"] = line[1:].strip()
                            cond.notify_all()
                        continue
                    p = line.split(",")
                    if not line.startswith("T,") or len(p) != 2 + W * H:
                        continue
                    try:
                        ta, px = float(p[1]), [float(v) for v in p[2:]]
                    except ValueError:
                        continue
                    now = time.time()
                    times.append(now)
                    while now - times[0] > 3:
                        times.pop(0)
                    with cond:
                        state.update(seq=state["seq"] + 1, ta=ta, px=px, note=port,
                                     fps=(len(times) - 1) / (now - times[0]) if len(times) > 1 else 0.0)
                        cond.notify_all()
        except (serial.SerialException, OSError):
            with cond:
                state["note"] = f"waiting for {port}"
                cond.notify_all()
            time.sleep(1)


HTML = r"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>Thermal cam</title>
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
</style></head><body><main>
<h1>MLX90640 · 32 × 24</h1>
<div id="status">connecting…</div>
<canvas id="v" width="640" height="480"></canvas>
<div id="legend"><span id="lo">—</span><canvas id="bar" width="256" height="1"></canvas><span id="hi">—</span></div>
<div id="stats">—</div>
</main>
<script>
const W=32,H=24,EMA=0.35,MIN_SPAN=5;  // frame averaging weight; auto range never narrower than 5 °C
const STOPS=[[0,[0,0,4]],[.13,[31,12,72]],[.25,[85,15,109]],[.38,[136,34,106]],[.5,[186,54,85]],[.63,[227,89,51]],[.75,[249,140,10]],[.88,[249,201,50]],[1,[252,255,164]]];
const LUT=new Uint8ClampedArray(768);
for(let i=0;i<256;i++){const t=i/255;let k=0;while(k<STOPS.length-2&&STOPS[k+1][0]<t)k++;const[t0,c0]=STOPS[k],[t1,c1]=STOPS[k+1],f=(t-t0)/(t1-t0);for(let c=0;c<3;c++)LUT[i*3+c]=c0[c]+(c1[c]-c0[c])*f;}
const $=id=>document.getElementById(id),v=$('v'),ctx=v.getContext('2d');
const off=document.createElement('canvas');off.width=W;off.height=H;const octx=off.getContext('2d'),img=octx.createImageData(W,H);
{const b=$('bar').getContext('2d'),bi=b.createImageData(256,1);for(let i=0;i<256;i++)bi.data.set([LUT[i*3],LUT[i*3+1],LUT[i*3+2],255],i*4);b.putImageData(bi,0,0);}
let acc=null,last=null,hover=null;
function draw(){
  if(!acc)return;
  const px=acc,s=px.slice().sort((a,b)=>a-b),n=s.length;
  let lo=s[Math.floor(n*.02)],hi=s[Math.ceil(n*.98)-1];
  if(hi-lo<MIN_SPAN){const m=(hi+lo)/2;lo=m-MIN_SPAN/2;hi=m+MIN_SPAN/2;}
  for(let i=0;i<n;i++){const k=Math.max(0,Math.min(255,Math.round((px[i]-lo)/(hi-lo)*255)));img.data.set([LUT[k*3],LUT[k*3+1],LUT[k*3+2],255],i*4);}
  octx.putImageData(img,0,0);
  ctx.save();ctx.imageSmoothingEnabled=true;ctx.translate(v.width,0);ctx.scale(-1,1);ctx.drawImage(off,0,0,v.width,v.height);ctx.restore();  // mirrored
  const cw=v.width/W,ch=v.height/H;ctx.strokeStyle='#fff';ctx.lineWidth=2;ctx.strokeRect(v.width/2-cw/2,v.height/2-ch/2,cw,ch);
  $('lo').textContent=lo.toFixed(1)+' °C';$('hi').textContent=hi.toFixed(1)+' °C';
  const c=(px[11*W+15]+px[11*W+16]+px[12*W+15]+px[12*W+16])/4;
  $('stats').textContent=`min ${s[0].toFixed(1)} · max ${s[n-1].toFixed(1)} · centre ${c.toFixed(1)} · sensor ${last.ta==null?'—':last.ta.toFixed(1)} °C`+(hover?` · hover ${hover}`:'');
}
v.onmousemove=e=>{if(!acc)return;const r=v.getBoundingClientRect();
  const x=Math.min(W-1,Math.max(0,W-1-Math.floor((e.clientX-r.left)/r.width*W))),y=Math.min(H-1,Math.max(0,Math.floor((e.clientY-r.top)/r.height*H)));
  hover=`(${x},${y}) ${acc[y*W+x].toFixed(1)} °C`;draw();};
v.onmouseleave=()=>{hover=null;draw();};
function connect(){const es=new EventSource('/stream');
  es.onmessage=e=>{const f=JSON.parse(e.data);
    if(f.px){if(!acc)acc=f.px.slice();else for(let i=0;i<acc.length;i++)acc[i]+=(f.px[i]-acc[i])*EMA;last=f;draw();}
    $('status').textContent=f.px?`${f.fps.toFixed(1)} fps · frame ${f.seq} · ${f.note}`:f.note;};
  es.onerror=()=>{es.close();$('status').textContent='viewer offline, reconnecting…';setTimeout(connect,1500);};}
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
                        cond.wait_for(lambda: state["seq"] != last, timeout=1)
                        payload = json.dumps(state).encode() if state["seq"] != last else None
                        last = state["seq"]
                    self.wfile.write(b"data: " + payload + b"\n\n" if payload else b": keepalive\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.send_error(404)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--http-port", type=int, default=8640)
    a = ap.parse_args()
    threading.Thread(target=reader, args=(a.port, a.baud), daemon=True).start()
    srv = ThreadingHTTPServer((a.host, a.http_port), Handler)
    srv.daemon_threads = True
    print(f"http://{a.host}:{a.http_port}/  (Ctrl-C to stop)", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
