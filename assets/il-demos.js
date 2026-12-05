// Small interactive figures for the learning-based control chapters.
// .il-tips [data-tip]   hover explanations on diagrams
// .il-drift             compounding error of a cloned policy, with and without noise in the demonstrations
// .il-modes             averaging two ways round an obstacle
// .il-wilson            confidence interval of a measured success rate
(() => {
  const cn = document.documentElement.lang === "zh-CN", t = (a, b) => (cn ? b : a);
  const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
  const C = { ink: "#181b20", body: "#323943", muted: "#56606d", line: "#dce0e5", wash: "#eaf2fc", policy: "#2f6fb3", expert: "#323943", bad: "#c53030", band: "rgba(47,111,179,.12)" };
  const el = (tag, cls, text) => { const e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; };

  // ---------- shared tooltip ----------
  const tip = el("div", "il-tip"); tip.hidden = true; document.body.append(tip);
  function showTip(text, x, y) {
    tip.textContent = text; tip.hidden = false;
    const w = tip.offsetWidth, h = tip.offsetHeight;
    tip.style.left = Math.min(x + 14, window.innerWidth - w - 8) + "px";
    tip.style.top = (y - h - 12 < 4 ? y + 18 : y - h - 12) + "px";
  }
  const hideTip = () => (tip.hidden = true);
  document.querySelectorAll(".il-tips [data-tip]").forEach((n) => {
    n.addEventListener("pointermove", (e) => showTip(n.dataset.tip, e.clientX, e.clientY));
    n.addEventListener("pointerleave", hideTip);
    n.setAttribute("tabindex", "0");
    n.addEventListener("focus", () => { const r = n.getBoundingClientRect(); showTip(n.dataset.tip, r.left + r.width / 2, r.top); });
    n.addEventListener("blur", hideTip);
  });

  function canvas(parent, h) {
    const c = el("canvas", "il-canvas"); parent.append(c);
    const fit = () => {
      const w = parent.clientWidth, r = Math.min(window.devicePixelRatio || 1, 2);
      c.width = Math.round(w * r); c.height = Math.round(h * r); c.style.height = h + "px";
      const g = c.getContext("2d"); g.setTransform(r, 0, 0, r, 0, 0); return { g, w, h };
    };
    return { c, fit };
  }
  function slider(label, min, max, step, value, fmt) {
    const wrap = el("label", "il-ctl"); const s = el("input"); Object.assign(s, { type: "range", min, max, step, value });
    const v = el("span", "il-val"); const upd = () => (v.textContent = fmt(+s.value)); upd(); s.addEventListener("input", upd);
    wrap.append(el("span", "il-lab", label), s, v); return { wrap, s };
  }
  function toggle(label, on) {
    const wrap = el("label", "il-ctl il-check"); const b = el("input"); b.type = "checkbox"; b.checked = on;
    wrap.append(b, el("span", "il-lab", label)); return { wrap, b };
  }
  function rng(seed) { let s = seed >>> 0; return () => { s = (s * 1664525 + 1013904223) >>> 0; return s / 4294967296; }; }
  function gauss(r) { let u = 0, v = 0; while (u === 0) u = r(); v = r(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); }

  // ---------- compounding error ----------
  document.querySelectorAll(".il-drift").forEach((root) => {
    const T = 240, K = 0.22, N = 16;
    const ref = (x) => 0.075 * Math.sin(2 * Math.PI * (0.9 * x + 0.05)) + 0.02 * Math.sin(7 * x);
    const dref = (x) => (ref(x + 1e-4) - ref(x - 1e-4)) / 2e-4;
    const ctl = el("div", "il-ctls");
    const eps = slider(t("Per-step error of the clone", "克隆策略的单步误差"), 0, 10, 1, 4, (v) => (v === 0 ? t("none", "无") : v <= 3 ? t("small", "小") : v <= 6 ? t("medium", "中") : t("large", "大")));
    const dart = toggle(t("Noise injected while demonstrating (DART)", "示范时注入噪声（DART）"), false);
    const again = el("button", "il-btn", t("New rollouts", "重新试跑")); again.type = "button";
    ctl.append(eps.wrap, dart.wrap, again);
    const top = el("div", "il-plot"), bottom = el("div", "il-plot");
    const A = canvas(top, 230), B = canvas(bottom, 120);
    const read = el("p", "il-read");
    root.append(ctl, top, bottom, read);
    let seed = 7, runs = [], cover = 0;

    function simulate() {
      const r = rng(seed), e = +eps.s.value * 0.0012, wide = dart.b.checked;
      cover = wide ? 0.11 : 0.022;                       // half-width of the band the demonstrations visited
      runs = [];
      for (let i = 0; i < N; i++) {
        let y = ref(0) + gauss(r) * 0.004, out = false, left = -1;
        const bias = (r() - 0.5) * 2 * e, drift = (r() < 0.5 ? -1 : 1) * (0.3 + 0.7 * r()) * e * 0.6;
        const pts = [];
        for (let k = 0; k <= T; k++) {
          const x = k / T, d = y - ref(x); pts.push([x, y, d, Math.abs(d) > cover]);
          const expert = dref(x) / T + K * (ref(x) - y);
          let a;
          if (Math.abs(d) <= cover) { a = expert + bias + gauss(r) * e * 0.4; }
          else { if (!out) { out = true; left = k; } a = dref(x) / T + drift + gauss(r) * e * 0.5; }   // no data here: no corrective action learned
          y += a;
        }
        runs.push({ pts, left });
      }
    }
    function draw() {
      const { g, w, h } = A.fit(); const px = (x) => 16 + x * (w - 32), py = (y) => h / 2 - y * (h / 0.42);
      g.clearRect(0, 0, w, h);
      g.fillStyle = C.band; g.beginPath();
      for (let k = 0; k <= 200; k++) { const x = k / 200; g.lineTo(px(x), py(ref(x) + cover)); }
      for (let k = 200; k >= 0; k--) { const x = k / 200; g.lineTo(px(x), py(ref(x) - cover)); }
      g.fill();
      g.strokeStyle = C.expert; g.lineWidth = 2.2; g.beginPath();
      for (let k = 0; k <= 200; k++) { const x = k / 200; k ? g.lineTo(px(x), py(ref(x))) : g.moveTo(px(x), py(ref(x))); } g.stroke();
      for (const run of runs) {
        g.lineWidth = 1.3;
        for (let k = 1; k < run.pts.length; k++) {
          const [x0, y0] = run.pts[k - 1], [x1, y1, , o] = run.pts[k];
          g.strokeStyle = o ? C.bad : C.policy; g.globalAlpha = o ? 0.75 : 0.55;
          g.beginPath(); g.moveTo(px(x0), py(y0)); g.lineTo(px(x1), py(y1)); g.stroke();
        }
      }
      g.globalAlpha = 1;
      g.font = "12px " + css("--sans"); g.fillStyle = C.muted;
      g.fillStyle = C.band; g.fillRect(px(0), h - 18, 14, 10); g.fillStyle = C.muted; g.fillText(t("band covered by the demonstrations", "示范覆盖到的范围"), px(0) + 20, h - 9);
      // deviation over time
      const b = B.fit(), G = b.g, W = b.w, H = b.h; G.clearRect(0, 0, W, H);
      const mean = []; for (let k = 0; k <= T; k++) mean.push(runs.reduce((s, r_) => s + Math.abs(r_.pts[k][2]), 0) / runs.length);
      const ymax = Math.min(Math.max(cover * 1.6, ...mean), cover * 5) * 1.15, bx = (k) => 46 + (k / T) * (W - 62), by = (v) => H - 22 - (v / ymax) * (H - 34);
      G.strokeStyle = C.line; G.lineWidth = 1; G.beginPath(); G.moveTo(46, by(0)); G.lineTo(W - 16, by(0)); G.moveTo(46, by(0)); G.lineTo(46, 8); G.stroke();
      G.setLineDash([4, 3]); G.strokeStyle = C.muted; G.beginPath(); G.moveTo(46, by(cover)); G.lineTo(W - 16, by(cover)); G.stroke(); G.setLineDash([]);
      G.save(); G.beginPath(); G.rect(40, 0, W, H - 20); G.clip(); G.strokeStyle = C.policy; G.lineWidth = 2; G.beginPath(); mean.forEach((v, k) => (k ? G.lineTo(bx(k), by(v)) : G.moveTo(bx(k), by(v)))); G.stroke(); G.restore();
      G.fillStyle = C.muted; G.font = "11.5px " + css("--sans");
      G.fillText(t("mean distance from the expert path", "离专家路径的平均距离"), 52, 16);
      G.fillText(t("edge of the data", "数据边缘"), W - 120, by(cover) - 5);
      G.fillText(t("step", "步"), W - 40, H - 6); G.fillText("0", 34, by(0) + 4);
      const left = runs.filter((r_) => r_.left >= 0).length;
      read.textContent = left
        ? t(`${left} of ${N} rollouts left the demonstrated band (red). Outside it the clone never saw a corrective action, so the error keeps growing instead of shrinking.`,
            `${N} 次试跑中有 ${left} 次离开了示范覆盖的范围（红色）。在范围之外，克隆策略从没见过纠正动作，误差只会继续变大。`)
        : t(`All ${N} rollouts stayed inside the demonstrated band: every state they visited had a nearby demonstration, including how to steer back.`,
            `${N} 次试跑都留在示范范围内：经过的每个状态附近都有示范，也包括怎样纠正回来。`);
    }
    const run = () => { simulate(); draw(); };
    eps.s.addEventListener("input", run); dart.b.addEventListener("change", run);
    again.addEventListener("click", () => { seed += 101; run(); });
    new ResizeObserver(draw).observe(top);
    A.c.addEventListener("pointermove", (e) => {
      const r = A.c.getBoundingClientRect(), w = r.width, h = r.height;
      const mx = e.clientX - r.left, my = e.clientY - r.top; let best = null, bd = 12;
      for (const run_ of runs) for (let k = 0; k < run_.pts.length; k += 2) {
        const [x, y, d, o] = run_.pts[k]; const dx = 16 + x * (w - 32) - mx, dy = h / 2 - y * (h / 0.42) - my, dist = Math.hypot(dx, dy);
        if (dist < bd) { bd = dist; best = [k, d, o]; }
      }
      if (!best) return hideTip();
      showTip(t(`step ${best[0]} · ${(Math.abs(best[1]) * 1000).toFixed(0)} units from the expert · ${best[2] ? "outside the data" : "inside the data"}`,
                `第 ${best[0]} 步 · 离专家 ${(Math.abs(best[1]) * 1000).toFixed(0)} 个单位 · ${best[2] ? "在数据之外" : "在数据之内"}`), e.clientX, e.clientY);
    });
    A.c.addEventListener("pointerleave", hideTip);
    run();
  });

  // ---------- averaging two modes ----------
  document.querySelectorAll(".il-modes").forEach((root) => {
    const Aamp = 0.32, R = 0.13, OY = 0.5, N = 14;
    const ctl = el("div", "il-ctls");
    const p = slider(t("Demonstrations passing on the left", "从左边绕过的示范比例"), 0, 100, 5, 50, (v) => v + " %");
    const again = el("button", "il-btn", t("Sample again", "重新采样")); again.type = "button";
    ctl.append(p.wrap, again);
    const box = el("div", "il-plot"); const A = canvas(box, 300); const read = el("p", "il-read");
    const legend = el("div", "il-legend");
    legend.innerHTML = `<span><i style="background:${C.expert}"></i>${t("demonstrations", "示范")}</span><span><i style="background:${C.bad}"></i>${t("MSE regression: the average", "均方误差回归：平均值")}</span><span><i style="background:${C.policy}"></i>${t("a model of the distribution, sampled", "建模整个分布，再采样")}</span>`;
    root.append(ctl, box, legend, read);
    let seed = 3, demos = [], samples = [];
    const path = (s, t_) => s * Aamp * Math.sin(Math.PI * t_);
    function simulate() {
      const r = rng(seed), pl = +p.s.value / 100; demos = []; samples = [];
      const nl = Math.round(N * pl);
      for (let i = 0; i < N; i++) demos.push({ s: i < nl ? -1 : 1, a: 1 + gauss(r) * 0.08, off: gauss(r) * 0.012 });
      for (let i = 0; i < 5; i++) samples.push({ s: r() < pl ? -1 : 1, a: 1 + gauss(r) * 0.06 });
    }
    function draw() {
      const { g, w, h } = A.fit(); g.clearRect(0, 0, w, h);
      const sc = Math.min(w * 0.9, h * 1.25), px = (x) => w / 2 + x * sc, py = (y) => h - 16 - y * (h - 32);
      g.fillStyle = "#f4f6f8"; g.strokeStyle = C.muted; g.lineWidth = 1.5;
      g.beginPath(); g.ellipse(px(0), py(OY), R * sc, R * (h - 32), 0, 0, 2 * Math.PI); g.fill(); g.stroke();
      g.fillStyle = C.muted; g.font = "12px " + css("--sans"); g.textAlign = "center"; g.fillText(t("obstacle", "障碍物"), px(0), py(OY) + 4);
      g.fillText(t("start", "起点"), px(0), py(0) + 14); g.fillText(t("goal", "终点"), px(0), py(1) - 6); g.textAlign = "start";
      const line = (f, col, wdt, alpha) => { g.strokeStyle = col; g.lineWidth = wdt; g.globalAlpha = alpha; g.beginPath(); for (let k = 0; k <= 80; k++) { const tt = k / 80; const x = f(tt); k ? g.lineTo(px(x), py(tt)) : g.moveTo(px(x), py(tt)); } g.stroke(); g.globalAlpha = 1; };
      for (const d of demos) line((tt) => path(d.s * d.a, tt) + d.off * Math.sin(Math.PI * tt), C.expert, 1.2, 0.45);
      for (const s of samples) line((tt) => path(s.s * s.a, tt), C.policy, 2.2, 0.85);
      const pl = +p.s.value / 100, mean = (tt) => (1 - 2 * pl) * Aamp * Math.sin(Math.PI * tt);
      line(mean, C.bad, 3, 1);
      const off = Math.abs((1 - 2 * pl) * Aamp), clear = off - R;
      read.textContent = off < 0.01
        ? t("The average of the demonstrations goes straight through the centre of the obstacle: no demonstrator ever did that. Sampled paths keep to one side or the other.",
            "示范的平均路径正好穿过障碍物中心：没有任何一次示范这样走。采样出的路径则总是从某一侧绕过。")
        : clear < 0
        ? t(`The average of the demonstrations passes ${(Math.abs((1 - 2 * pl) * Aamp) * 100).toFixed(0)} units from the centre of the obstacle, inside it: no demonstrator ever did that. Sampled paths keep to one side or the other.`,
            `示范的平均路径离障碍物中心只有 ${(Math.abs((1 - 2 * pl) * Aamp) * 100).toFixed(0)} 个单位，穿过了障碍物：没有任何一次示范这样走。采样出的路径则总是从某一侧绕过。`)
        : t("With one side dominating, the average stays clear of the obstacle, but it still cuts closer than the demonstrations on that side.",
            "当某一侧占多数时，平均路径能避开障碍物，但仍比那一侧的示范贴得更近。");
    }
    const run = () => { simulate(); draw(); };
    p.s.addEventListener("input", run); again.addEventListener("click", () => { seed += 17; run(); });
    new ResizeObserver(draw).observe(box);
    A.c.addEventListener("pointermove", (e) => {
      const r = A.c.getBoundingClientRect(), w = r.width, h = r.height, sc = Math.min(w * 0.9, h * 1.25);
      const x = (e.clientX - r.left - w / 2) / sc, y = (h - 16 - (e.clientY - r.top)) / (h - 32);
      if (Math.hypot(x / R, (y - OY) / R) < 1) return showTip(t("Left and right are both good. Their average is not.", "左绕和右绕都对，它们的平均却是错的。"), e.clientX, e.clientY);
      const pl = +p.s.value / 100;
      if (y > 0.05 && y < 0.95 && Math.abs(x - (1 - 2 * pl) * Aamp * Math.sin(Math.PI * y)) < 0.02) return showTip(t("What a network trained with mean-squared error predicts: the conditional mean E[a | o].", "用均方误差训练的网络会输出条件均值 E[a | o]。"), e.clientX, e.clientY);
      hideTip();
    });
    A.c.addEventListener("pointerleave", hideTip);
    run();
  });

  // ---------- success rate with a confidence interval ----------
  document.querySelectorAll(".il-wilson").forEach((root) => {
    const z = 1.96;
    const wilson = (k, n) => { if (!n) return [0, 0, 1]; const ph = k / n, d = 1 + z * z / n, c = (ph + z * z / (2 * n)) / d, hw = (z * Math.sqrt(ph * (1 - ph) / n + z * z / (4 * n * n))) / d; return [ph, Math.max(0, c - hw), Math.min(1, c + hw)]; };
    const rows = [["A", 17, 20], ["B", 14, 20]].map(([name, k, n]) => {
      const row = el("div", "il-wrow"); const kk = el("input"), nn = el("input");
      Object.assign(kk, { type: "number", min: 0, value: k }); Object.assign(nn, { type: "number", min: 1, value: n });
      const bar = el("div", "il-wbar"), fill = el("span", "il-wci"), dot = el("i", "il-wdot"); bar.append(fill, dot);
      const out = el("span", "il-wout");
      row.append(el("b", null, t("Policy ", "策略 ") + name), kk, el("span", "il-wof", t("successes in", "次成功 /")), nn, el("span", "il-wof", t("trials", "次试验")), bar, out);
      root.append(row); return { kk, nn, fill, dot, out, bar };
    });
    const read = el("p", "il-read"); root.append(read);
    function upd() {
      const iv = rows.map((r) => {
        const n = Math.max(1, Math.round(+r.nn.value || 1)), k = Math.min(n, Math.max(0, Math.round(+r.kk.value || 0)));
        const [ph, lo, hi] = wilson(k, n);
        r.fill.style.left = lo * 100 + "%"; r.fill.style.width = (hi - lo) * 100 + "%"; r.dot.style.left = ph * 100 + "%";
        r.out.textContent = `${Math.round(ph * 100)} %  [${Math.round(lo * 100)}, ${Math.round(hi * 100)}]`;
        r.bar.dataset.tip = t(`Measured ${k}/${n}. With 95 % confidence the true success rate lies between ${Math.round(lo * 100)} % and ${Math.round(hi * 100)} %.`, `实测 ${k}/${n}。真实成功率有 95% 的把握落在 ${Math.round(lo * 100)}% 到 ${Math.round(hi * 100)}% 之间。`);
        return [lo, hi];
      });
      const overlap = iv[0][0] <= iv[1][1] && iv[1][0] <= iv[0][1];
      read.textContent = overlap
        ? t("The intervals overlap: these trials cannot tell the two policies apart. More trials, or a larger difference, are needed.", "两个区间重叠：这些试验还区分不出两个策略的好坏，需要更多试验或更大的差距。")
        : t("The intervals do not overlap: the difference is larger than the uncertainty of the measurement.", "两个区间不重叠：差距大于测量本身的不确定性。");
    }
    rows.forEach((r) => { [r.kk, r.nn].forEach((i) => i.addEventListener("input", upd)); r.bar.addEventListener("pointermove", (e) => showTip(r.bar.dataset.tip, e.clientX, e.clientY)); r.bar.addEventListener("pointerleave", hideTip); });
    upd();
  });
})();
