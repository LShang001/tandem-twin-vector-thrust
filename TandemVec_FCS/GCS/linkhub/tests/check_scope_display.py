"""用 Edge 回归历史波形滚动与回填。运行 py -3.12 check_scope_display.py，需要 Playwright。

@file check_scope_display.py
@module LinkHub/前端回归
@brief 对照稀疏与密集采样的 Canvas 绘图坐标，检查历史值与滚动几何。
@ref docs/memory/2026-12-11-LinkHub波形与布局验收.md
"""
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Thread

from playwright.sync_api import sync_playwright


class QuietHandler(SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass


def check_wave(page, count):
    # 载入生产示波器，只替换采样源，记录实际送给 Canvas 的折线坐标。
    result = page.evaluate("""async count => {
      const { mountScope } = await import('/js/scope.js');
      const base = Date.now() / 1000;
      const raw = Array.from({length: count}, (_, i) =>
        [base - 2 + i * 2 / count, Math.sin(i * 9 * Math.PI / count)]);
      const samples = {roll_deg: raw};
      const root = document.getElementById('plot');
      const unmount = mountScope(root, {onTick: () => () => {}});
      try {
        const scope = window.__linkhubScope;
        const cv = root.querySelector('canvas'), c = cv.getContext('2d');
        const line = c.lineTo.bind(c), stroke = c.stroke.bind(c), begin = c.beginPath.bind(c);
        let points = [], trace = [];
        c.beginPath = () => { points = []; begin(); };
        c.lineTo = (x, y) => { points.push([x, y]); line(x, y); };
        c.stroke = () => { if (c.lineWidth === 1.5 && points.length) trace = points; stroke(); };
        const { S } = scope;
        S.persist = false;
        S.chans.forEach(ch => { ch.on = ch.key === 'roll_deg'; });
        S.run = 'hold';
        window.fixture = samples;
        await scope.backfill();
        const plot = async end => {
          S.tEnd = end;
          await new Promise(requestAnimationFrame);
          return trace.slice();
        };
        const earlier = await plot(base - 0.4);
        samples.roll_deg = raw.map(([t]) => [t, 42]);
        samples.roll_deg.push([base + 0.05, 5]);
        await scope.backfill();
        const accepted = scope.buf.get('roll_deg');
        const immutable = raw.every(([t, v], i) => accepted[i].t === t && accepted[i].v === v);
        const later = await plot(base + 0.1);
        // 右端尚未采齐的最后一个时间桶可继续生长。其余点只应水平移动。
        const dx = later[0][0] - earlier[0][0];
        return {immutable, dx, count: earlier.length,
          rigid: earlier.slice(0, -4).every(([x,y], i) =>
            Math.abs(later[i][1] - y) < 1e-6 && Math.abs(later[i][0] - x - dx) < 1e-6)};
      } finally { unmount(); }
    }""", count)
    assert result["immutable"] and result["rigid"], result
    assert result["count"] > 20 and result["dx"] < 0, result


def main():
    web = Path(__file__).resolve().parents[1] / "web"
    handler = partial(QuietHandler, directory=web)
    with ThreadingHTTPServer(("127.0.0.1", 0), handler) as server, sync_playwright() as pw:
        Thread(target=server.serve_forever, daemon=True).start()
        try:
            browser = pw.chromium.launch(channel="msedge")
            for count in (200, 12000):
                page = browser.new_page()
                page.route("**/fixture", lambda route: route.fulfill(content_type="text/html", body=
                    '<link rel="stylesheet" href="/css/app.css"><main id="plot" style="width:650px;height:360px"></main>'))
                page.goto(f"http://127.0.0.1:{server.server_port}/fixture")
                page.evaluate("""() => {
                  const fetchOriginal = window.fetch.bind(window);
                  window.fetch = (url, opts) => String(url).startsWith('/api/analysis/series')
                    ? Promise.resolve(Response.json({ok:true, series:window.fixture || {}}))
                    : fetchOriginal(url, opts);
                }""")
                check_wave(page, count)
                page.close()
            browser.close()
        finally:
            server.shutdown()
    print("PASS: historical samples and canvas translation at both sampling densities")


if __name__ == "__main__":
    main()
