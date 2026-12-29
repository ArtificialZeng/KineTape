"use strict";
const byId = id => document.getElementById(id);
const write = (id, value) => { byId(id).textContent = value; };
const data = JSON.parse(byId("payload").textContent);
const {dt, base, bounds, radius, cases, full_evals:full} = data;
const N = base[0].length, T = base.length - 1;
const fmt = value => value.toLocaleString("en-US");
let digits = 2;
while (digits < 6 && Math.abs(Number(dt.toFixed(digits)) - dt) > 1e-10) ++digits;
const time = t => (t * dt).toFixed(digits);
const robot = i => "#" + String(i).padStart(Math.max(2, String(N - 1).length), "0");
const mint = "#55efd3", amber = "#ffb451", blue = "#b3cbe4", ink = "#09172b";
const world = byId("world"), plot = byId("plot"), slider = byId("frame");
let item, counts, peak, tick, selected = -1, hover = -1, overlay = true;
let preview = false, playing = false, origin, start, speed = 1, layout, raf, zoomed = false;
const cells = [];
const physics = data.physics?.name === "MuJoCo" ? data.physics : null;
if (physics) {
  write("brand-note", "MuJoCo 车队反事实实验");
  byId("physics-note").hidden = byId("physics-guide").hidden = false;
  write("model", "每台车单独求解轮地接触，传感器把附近车辆的位置传给本车控制器。车道从下往上编号，第 2、4 道晚 " +
    time(physics.offset_ticks) + " 秒起步。一个控制步包含 " + physics.substeps +
    " 个物理子步。图标方向来自车身姿态。程序使用 MuJoCo " + physics.version + "，没有车与车之间的接触求解器。");
  byId("matrix").classList.add("fleet");
}
write("robots", fmt(N));
write("steps", fmt(T));
write("seconds", Number(time(T)));
write("duration", time(T));
write("total", "/ " + N + " 台");
write("full", fmt(full));
slider.max = T;

function select(index) {
  pause();
  item = cases[index];
  selected = hover = -1;
  counts = item.changed.map(row => row.reduce((s, flag) => s + Number(flag), 0));
  peak = counts.reduce((best, n, t) => n > counts[best] ? t : best, 0);
  for (const [i, btn] of Array.from(byId("cases").children).entries())
    btn.setAttribute("aria-pressed", i === index);
  write("label", item.label);
  if (physics && item.fork_vs_rerun_byte_equal) {
    write("verified", "✓ 与全量重跑逐字节一致");
    byId("verified").className = "pass";
    write("checks", "此案例中，每个控制步的完整状态都与全量重跑逐字节一致。另用保存的轮控指令逐个物理子步重放，" +
      "采样到的最小车心间距为 " + item.minimum_substep_gap_m.toFixed(4) +
      " 米，车身包围球直径为 " + (2 * radius).toFixed(4) + " 米。此检查仅适用于本段仿真。");
  }
  write("interval", time(item.t) + " – " + time(item.end) + " s");
  write("jump", "峰值 " + counts[peak] + " 台 · " + time(peak) + " s ↗");
  const saved = 100 * (full - item.evals) / full;
  write("saving", saved > 99.95 && item.evals > 0 ? ">99.9%" :
    saved < 0.05 && item.evals < full ? "<0.1%" : saved.toFixed(1) + "%");
  write("mobile-saving", byId("saving").textContent);
  write("partial", fmt(item.evals));
  byId("fill").style.width = (100 * item.evals / full) + "%";
  show(peak);
  preview = true;
  byId("play").title = "播放全程";
  byId("play").setAttribute("aria-label", "播放全程");
}

function show(step) {
  tick = Math.max(0, Math.min(T, step));
  slider.value = tick;
  slider.setAttribute("aria-valuetext", time(tick) + " 秒");
  write("tick", "第 " + fmt(tick) + " 步");
  write("time", time(tick));
  write("phase", tick < item.t ? "干预前" : tick < item.end ? "干预中" : "干预后");
  write("now", counts[tick]);
  write("count", counts[tick]);
  const changed = item.changed[tick], names = [];
  for (let i = 0; i < N; i++) {
    const c = cells[i];
    c.className = [i === item.agent ? "focus" : "", changed[i] ? "altered" : "",
                   i === selected ? "selected" : ""].join(" ");
    c.title = robot(i) + (i === item.agent ? " 干预车" : "") + (changed[i] ? " · 状态已变化" : " · 状态未变化");
    c.setAttribute("aria-label", c.title);
    if (changed[i]) names.push(robot(i));
  }
  write("list", physics ? "方格按初始车道排列，点击编号跟踪车辆。" : !names.length ? "当前所有状态与基准相同" :
        names.slice(0, 5).join("  ·  ") + (names.length > 5 ? " 等 " + names.length + " 台" : ""));
  drawWorld();
  drawPlot();
}

// Render only recorded samples. Playback uses elapsed time to choose a sample.
function pause() {
  playing = false;
  cancelAnimationFrame(raf);
  byId("play").setAttribute("aria-label", "播放");
  byId("play").title = "播放";
  byId("play").querySelector("path").setAttribute("d", "M7 4L21 12L7 20Z");
}
function play() {
  if (playing) return;
  if (preview || tick === T) show(0);
  preview = false;
  playing = true;
  byId("play").setAttribute("aria-label", "暂停");
  byId("play").title = "暂停";
  byId("play").querySelector("path").setAttribute("d", "M6 5H9V19H6ZM15 5H18V19H15Z");
  start = tick;
  origin = performance.now();
  raf = requestAnimationFrame(advance);
}
function advance(now) {
  if (!playing) return;
  const step = start + Math.floor(Math.max(0, now - origin) * speed / (1000 * dt));
  if (step !== tick) show(step);
  if (tick < T) raf = requestAnimationFrame(advance);
  else pause();
}
function seek(t) {
  preview = false;
  pause();
  show(t);
}

function setup(el) {
  const scale = Math.min(window.devicePixelRatio || 1, 3);
  const w = el.clientWidth, h = el.clientHeight;
  if (!(w && h)) return null;
  if (el.width !== Math.round(w*scale) || el.height !== Math.round(h*scale)) {
    el.width = Math.round(w*scale);
    el.height = Math.round(h*scale);
  }
  const ctx = el.getContext("2d");
  ctx.setTransform(scale, 0, 0, scale, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return {ctx, w, h};
}

function drawPlot() {
  const size = setup(plot);
  if (!size) return;
  const {ctx, w, h} = size;
  const x = t => 5 + (w - 10) * t / T;
  const floor = h - 6;
  const y = t => floor - (floor - 6) * counts[t] / Math.max(1, counts[peak]);
  ctx.fillStyle = "#55efd31e";
  ctx.fillRect(x(item.t), 1, x(item.end) - x(item.t), floor);
  ctx.fillStyle = mint;
  ctx.fillRect(x(item.t), 1, 1, floor);
  ctx.fillStyle = "#49617a";
  ctx.fillRect(5, floor, w - 10, 2);
  ctx.beginPath();
  ctx.moveTo(x(0), y(0));
  for (let t = 1; t <= T; ++t) {
    ctx.lineTo(x(t), y(t-1));
    ctx.lineTo(x(t), y(t));
  }
  ctx.strokeStyle = amber;
  ctx.lineWidth = 1.5;
  ctx.stroke();
  ctx.lineTo(x(T), floor);
  ctx.lineTo(x(0), floor);
  ctx.fillStyle = "#f8ac433b";
  ctx.fill();
  ctx.fillStyle = "white";
  ctx.fillRect(x(tick) - 1, 0, 2, floor);
  ctx.beginPath();
  ctx.arc(x(tick), floor, 5, 0, Math.PI*2);
  ctx.fill();
}

function gridSpacing(minimum) {
  const scale = 10 ** Math.floor(Math.log10(minimum));
  return scale * [1,2,5,10].find(x => x*scale >= minimum);
}
function drawWorld() {
  const size = setup(world);
  if (!size) return;
  const {ctx, w, h} = size;
  const [xmin, ymin, xmax, ymax] = bounds;
  const who = selected < 0 ? item.agent : selected;
  const [cx,cy] = zoomed ? item.states[tick][who] : [(xmin+xmax)/2, (ymin+ymax)/2];
  const s = (zoomed ? 2.4 : 1) * Math.min((w-38)/(xmax-xmin+radius*2), (h-68)/(ymax-ymin+radius*2));
  const r = Math.max(3, radius*s);
  const X = x => w/2 + (x - cx)*s;
  const Y = y => h/2 + 9 - (y - cy)*s;
  const p = item.states[tick].map(([x,y]) => [X(x), Y(y)]);
  layout = {p, r};
  const change = item.changed[tick], focus = item.agent;
  const colors = change.map((v, i) => i === focus ? mint : v ? amber : blue);
  const line = (a,b,c,d) => { ctx.moveTo(a,b); ctx.lineTo(c,d); };
  const circle = (x,y,r) => {
    ctx.beginPath();
    ctx.arc(x,y,r,0,2*Math.PI);
  };

  // A single stroke visualises the union of all paths in the recorded baseline.
  if (overlay) {
    ctx.beginPath();
    for (let i = 0; i < N; ++i) {
      ctx.moveTo(X(base[0][i][0]), Y(base[0][i][1]));
      for (let t=1; t<=T; ++t) ctx.lineTo(X(base[t][i][0]), Y(base[t][i][1]));
    }
    ctx.lineCap = ctx.lineJoin = "round";
    ctx.lineWidth = r*3.4 + 2;
    ctx.strokeStyle = "#669fd238";
    ctx.stroke();
    ctx.strokeStyle = "#1c324c";
    ctx.lineWidth = r*3.4;
    ctx.stroke();
  }

  // Metric grid, centred on the simulator's world origin.
  const spacing = gridSpacing(38/s), delta = spacing*s;
  const x0 = X(0) % delta, y0 = Y(0) % delta;
  ctx.lineWidth = 1;
  ctx.strokeStyle = "#8ac1fa14";
  ctx.beginPath();
  for (let x = x0; x < w; x += delta) line(x,0,x,h);
  for (let y = y0; y < h; y += delta) line(0,y,w,y);
  ctx.stroke();
  ctx.strokeStyle = "#a6cdec44";
  ctx.beginPath();
  for (let x=x0; x<w; x+=delta) for (let y=y0; y<h; y+=delta) {
    line(x-2,y,x+2,y); line(x,y-2,x,y+2);
  }
  ctx.stroke();
  ctx.font = "11px Menlo, Consolas, monospace";
  ctx.strokeStyle = ctx.fillStyle = "#a6bdd6";
  ctx.beginPath();
  line(17,h-17,17+delta,h-17); line(17,h-20,17,h-14); line(17+delta,h-20,17+delta,h-14);
  ctx.stroke();
  ctx.fillText(Number(spacing.toPrecision(4)) + " m", 24+delta, h-13);

  if (physics && !zoomed) {
    ctx.font = "bold 11px Menlo, monospace";
    for (let lane=0; lane<N/physics.depth; ++lane) {
      const y = Y(lane*physics.lane_width_m);
      ctx.fillStyle = "#94afc9";
      ctx.fillText(String(lane+1), 9, y+4);
    }
  }
  const first = Math.max(0, tick - Math.ceil(2.5/dt));
  function path(samples, i, from) {
    ctx.beginPath();
    for (let t=from; t<=tick; ++t) {
      const [x,y] = samples[t][i];
      ctx.lineTo(X(x),Y(y));
    }
    ctx.stroke();
  }
  // A dashed reference and hollow circle reveal the unedited path and current position.
  if (overlay) {
    ctx.lineWidth = 1.3;
    ctx.strokeStyle = "#dceaffb0";
    ctx.setLineDash([4,4]);
    for (let i = 0; i < N; i++) {
      if (!change[i] && i !== focus) continue;
      path(base, i, first);
      const [x,y] = base[tick][i];
      circle(X(x),Y(y),r);
      ctx.stroke();
    }
    ctx.setLineDash([]);
  }
  ctx.lineCap = "round";
  for (let i=0; i<N; i++) {
    const hot = i === focus || change[i];
    ctx.lineWidth = hot ? 2.2 : 1.3;
    ctx.strokeStyle = colors[i] + (hot ? "b0" : "4b");
    path(item.states, i, i === focus ? Math.min(first, item.t) :
         hot ? first : Math.max(0, tick - Math.ceil(1/dt)));
  }

  // Draw unaffected robots first, and the edited agent last so its outline remains visible.
  const order = p.map((_,i) => i).sort((a,b) =>
    (2*(a===focus)+change[a]) - (2*(b===focus)+change[b]));
  for (const i of order) {
    const [x,y] = p[i], color = colors[i], hot = i === focus || change[i];
    if (hot) {
      circle(x,y,r+5);
      ctx.fillStyle = color + "26";
      ctx.fill();
    }
    if (physics && item.yaw) {
      // Draw the 0.30 m × 0.164 m cart and its two driven wheels from above.
      ctx.save();
      ctx.translate(x,y);
      ctx.rotate(-item.yaw[tick][i]);
      const unit = Math.max(s, 4 / radius);
      const hull = (a,b,c,d,corner) => {
        ctx.beginPath();
        ctx.roundRect(a*unit,b*unit,c*unit,d*unit,corner*unit);
        ctx.fill();
      };
      ctx.fillStyle = color;
      hull(-.15,-.082,.30,.164,.037);
      hull(-.065,-.124,.13,.036,.014);
      hull(-.065,.088,.13,.036,.014);
      ctx.fillStyle = ink;
      ctx.beginPath();
      ctx.moveTo(.105*unit,0);
      ctx.lineTo(-.038*unit,-.05*unit);
      ctx.lineTo(-.018*unit,0);
      ctx.lineTo(-.038*unit,.05*unit);
      ctx.fill();
      ctx.restore();
    } else {
      circle(x,y,r);
      ctx.fillStyle = color;
      ctx.fill();
      ctx.lineWidth = 1;
      ctx.strokeStyle = hot ? "#ffffffbd" : "#d6eafd9e";
      ctx.stroke();
      const [a,b] = item.states[Math.max(0,tick-1)][i];
      const dx = x-X(a), dy = y-Y(b);
      ctx.fillStyle = ink;
      if (r > 4 && Math.hypot(dx,dy) > 0.02) {
        ctx.save();
        ctx.translate(x,y);
        ctx.rotate(Math.atan2(dy,dx));
        ctx.beginPath();
        ctx.moveTo(r*.67,0);
        ctx.lineTo(-r*.4,-r*.46);
        ctx.lineTo(-r*.18,0);
        ctx.lineTo(-r*.4,r*.46);
        ctx.fill();
        ctx.restore();
      } else {
        circle(x,y,r*.30);
        ctx.fill();
      }
    }
    if (i === focus) {
      circle(x,y,r+5);
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.5;
      ctx.stroke();
    }
  }

  // Place labels near changed robots, skipping crowded locations.
  const boxes = [];
  function tag(i, prominent) {
    const [x,y] = p[i], text = robot(i), color = colors[i];
    ctx.font = prominent ? "bold 13px Menlo, monospace" : "bold 11px Menlo, monospace";
    const width = Math.ceil(ctx.measureText(text).width + 12), height = prominent ? 22 : 18;
    const dist = r + 12;
    const spots = [[x-width/2,y-dist-height],[x-width/2,y+dist],
                   [x+dist,y-height/2],[x-dist-width,y-height/2]];
    const free = ([a,b]) => a >= 4 && b >= 4 && a+width < w-4 && b+height < h-4 &&
      !p.some(([u,v]) => u>a-r-2 && u<a+width+r+2 && v>b-r-2 && v<b+height+r+2) &&
      !boxes.some(([u,v,c,d]) => u<a+width+3 && v<b+height+3 && u+c>a-3 && v+d>b-3);
    let spot = spots.find(free);
    if (!spot && prominent) spot = spots.find(([a,b]) => a>0 && b>0 && a+width<w && b+height<h);
    if (!spot) return;
    const [a,b] = spot;
    boxes.push([a,b,width,height]);
    ctx.strokeStyle = color;
    ctx.lineWidth = 1;
    ctx.beginPath();
    line(x,y,a+width/2,b+height/2);
    ctx.stroke();
    ctx.fillStyle = prominent ? color : ink;
    ctx.beginPath();
    ctx.roundRect(a,b,width,height,4);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = prominent ? ink : color;
    ctx.fillText(text, a+6,b+height/2+4);
  }
  if (overlay) {
    const [a,b] = base[tick][focus], [x,y] = p[focus];
    if (Math.hypot(X(a)-x,Y(b)-y)>r) {
      ctx.setLineDash([3,3]);
      circle(X(a),Y(b),r+3);
      ctx.strokeStyle = "#e5fff7";
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.setLineDash([]);
    }
  }
  tag(focus,true);
  if (counts[tick] <= 10) for (let i = 0; i<N; i++) {
    if (change[i] && i !== focus && i !== hover && i !== selected) tag(i,false);
  }
  const inspect = hover === -1 ? selected : hover;
  if (inspect >= 0) {
    const [x,y] = p[inspect];
    circle(x,y,r+9);
    ctx.strokeStyle = "white";
    ctx.lineWidth = 1.5;
    ctx.stroke();
    if (inspect !== focus) tag(inspect,true);
  }
  const id = inspect >= 0 ? inspect : focus;
  const [a,b] = base[tick][id], [x,y] = item.states[tick][id];
  const diff = Math.hypot(x-a,y-b);
  write("inspect", robot(id) + " 距基准 " + (diff > 0 && diff < .005 ? "<0.01" : diff.toFixed(2)) + " m");
}

function nearest(e) {
  const rect = world.getBoundingClientRect();
  const x = e.clientX - rect.left, y = e.clientY - rect.top;
  let nearest = -1, best = Math.max(15, layout.r+5);
  layout.p.forEach(([a,b],i) => {
    const d = Math.hypot(a-x,b-y);
    if (d <= best) { nearest = i; best = d; }
  });
  return nearest;
}
function pin(i) {
  selected = selected === i ? -1 : i;
  hover = -1;
  show(tick);
}
function highlight(i) {
  if (hover !== i) { hover = i; drawWorld(); }
}

cases.forEach((entry, i) => {
  const b = document.createElement("button");
  b.textContent = robot(entry.agent);
  if (entry.title) {
    const title = document.createElement("span");
    title.textContent = physics && entry.title !== "换道" ? entry.title + "暂停" : entry.title;
    b.appendChild(title);
    b.className = "case-title";
  }
  b.title = entry.label;
  b.onclick = () => select(i);
  byId("cases").appendChild(b);
});
const columns = physics?.depth || Math.min(N, Math.max(12,Math.ceil(N/4)));
byId("matrix").style.gridTemplateColumns = "repeat(" + columns + ", 1fr)";
for (let i = 0; i<N; i++) {
  const b = document.createElement("button");
  if (physics) {
    b.textContent = robot(i);
    b.style.order = N - i;
  }
  b.onmouseenter = () => highlight(i);
  b.onmouseleave = () => highlight(-1);
  b.onclick = () => pin(i);
  cells.push(b);
  byId("matrix").appendChild(b);
}
world.onpointermove = e => {
  if (e.pointerType === "touch") return;
  highlight(nearest(e));
  world.style.cursor = hover >= 0 ? "pointer" : "auto";
};
world.onpointerleave = () => highlight(-1);
world.onclick = e => pin(nearest(e));
byId("restart").onclick = () => { seek(0); play(); };
byId("play").onclick = () => playing ? pause() : play();
byId("speed").onclick = () => {
  speed = speed === 4 ? 0.5 : speed*2;
  start = tick;
  origin = performance.now();
  write("speed", speed + "×");
};
byId("zoom").onclick = () => {
  zoomed = !zoomed;
  const button = byId("zoom");
  button.querySelector("span").textContent = zoomed ? "查看全场" : "局部放大";
  button.title = zoomed ? "查看全场" : "放大并跟踪所选机器人";
  button.setAttribute("aria-pressed", zoomed);
  button.querySelector("path").setAttribute("d", "M15.1 15.1L21 21M7.5 10.5h6" +
                                          (zoomed ? "" : "M10.5 7.5v6"));
  drawWorld();
};
byId("ghost").onclick = () => {
  overlay = !overlay;
  byId("ghost").setAttribute("aria-pressed",overlay);
  drawWorld();
};
byId("jump").onclick = () => seek(peak);
byId("seek").onclick = () => seek(Math.max(0,item.t - Math.ceil(.5/dt)));
byId("help").onclick = () => { pause(); byId("guide").showModal(); };
slider.oninput = () => seek(Number(slider.value));
document.addEventListener("keydown", e => {
  if (byId("guide").open || e.ctrlKey || e.altKey || e.metaKey) return;
  if (e.code === "Space" && e.target.tagName !== "BUTTON") {
    e.preventDefault();
    playing ? pause() : play();
  }
  if (e.key === "ArrowRight" || e.key === "ArrowLeft") {
    e.preventDefault();
    seek(tick + (e.key === "ArrowRight" ? 1 : -1));
  }
});
document.addEventListener("visibilitychange", () => { if (document.hidden) pause(); });
select(0);
const observer = new ResizeObserver(() => {drawWorld();drawPlot();});
observer.observe(world);
observer.observe(plot);
