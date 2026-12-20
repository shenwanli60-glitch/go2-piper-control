import { view } from "./view.js";
const $ = (id) => document.getElementById(id);
const all = (sel) => Array.from(document.querySelectorAll(sel));
const keys = new Set(),
  touch = new Map();
const sliders = ["speed", "turn", "height"];
const units = ["m/s", "rad/s", "m"];
const legs = ["FL", "FR", "RL", "RR"];
const directions = ["q", "w", "e", "a", "s", "d"];
let socket,
  renderer,
  latest,
  locked = false,
  lastState = 0;
const held = (k) => Number(keys.has(k) || [...touch.values()].includes(k));
const fmt = (v, places = 2) =>
  Math.abs(v) < 0.5 * 10 ** -places ? (0).toFixed(places) : v.toFixed(places);
const say = (msg) => {
  $("notice").hidden = !msg;
  $("notice").textContent = msg;
};
const send = (value) => {
  if (socket?.readyState === 1) socket.send(JSON.stringify(value));
};
function drive() {
  for (let k of directions)
    document.querySelector('[data-key="' + k + '"]').classList.toggle("press", !!held(k));
  const s = Number($("speed").value),
    vx = held("w") - held("s"),
    vy = held("a") - held("d");
  const gain = s / Math.max(1, Math.hypot(vx, vy));
  send({
    action: "drive",
    cmd: [
      gain * vx,
      Math.max(-0.28, Math.min(0.28, gain * vy)),
      (held("q") - held("e")) * Number($("turn").value),
      Number($("height").value),
    ],
  });
}
function stop() {
  keys.clear();
  touch.clear();
  drive();
}
function slidersUI() {
  sliders.forEach(
    (id, i) =>
      ($(id + "Out").textContent = Number($(id).value).toFixed(i === 2 ? 3 : 2) + " " + units[i]),
  );
}
for (const id of sliders)
  $(id).oninput = () => {
    slidersUI();
    drive();
  };
slidersUI();
$("stop").onclick = stop;
$("pause").onclick = () => {
  stop();
  send({ action: "pause" });
};
$("reset").onclick = () => {
  stop();
  $("height").value = ".320";
  slidersUI();
  send({ action: "reset" });
};
window.addEventListener("keydown", (e) => {
  if (e.altKey || e.metaKey || e.ctrlKey) return;
  const k = e.key.toLowerCase();
  if (k === " " || k === "escape") {
    e.preventDefault();
    stop();
    return;
  }
  if (!directions.includes(k) || e.repeat || latest?.paused || latest?.bad) return;
  e.preventDefault();
  keys.add(k);
  drive();
});
window.addEventListener("keyup", (e) => {
  if (keys.delete(e.key.toLowerCase())) drive();
});
window.addEventListener("blur", stop);
document.addEventListener("visibilitychange", () => {
  if (document.hidden) stop();
});
for (const b of all("[data-key]")) {
  b.oncontextmenu = (e) => e.preventDefault();
  b.onpointerdown = (e) => {
    if (e.button !== 0 || latest?.paused || latest?.bad) return;
    e.preventDefault();
    b.setPointerCapture(e.pointerId);
    touch.set(e.pointerId, b.dataset.key);
    drive();
  };
  b.onpointerup =
    b.onpointercancel =
    b.onlostpointercapture =
      (e) => {
        if (touch.delete(e.pointerId)) drive();
      };
}
for (const b of all("[data-view]"))
  b.onclick = () => {
    for (const c of all("[data-view]")) c.classList.toggle("on", c === b);
    renderer?.camera(b.dataset.view);
  };
let pathOn = true;
$("trail").onclick = () => {
  pathOn = !pathOn;
  renderer?.trail(pathOn);
  $("trail").textContent = "轨迹　" + (pathOn ? "开" : "关");
};
for (const b of all("[data-tab]"))
  b.onclick = () => {
    for (const c of all("[data-tab]")) {
      c.classList.toggle("active", c === b);
      $(c.dataset.tab).hidden = c !== b;
    }
  };
$("motion").innerHTML = ["前向速度", "侧向速度", "偏航角速度", "机身高度"]
  .map(
    (label, i) =>
      '<div class="metric"><span>' +
      label +
      '</span><b id="m' +
      i +
      '">—</b><i>' +
      ["m/s", "m/s", "rad/s", "m"][i] +
      "</i></div>",
  )
  .join("");
$("feet").innerHTML = legs
  .map(
    (l, i) =>
      '<div class="foot"><div>' +
      l +
      '<b id="f' +
      i +
      '">—</b></div><i><span id="bar' +
      i +
      '"></span></i></div>',
  )
  .join("");
$("torques").innerHTML = legs
  .map((l, i) => "<div><b>" + l + ' · 髋 / 股 / 膝</b><span id="joint' + i + '"></span></div>')
  .join("");
function display(s) {
  const changed = latest?.paused !== s.paused || latest?.bad !== s.bad || s.epoch !== latest?.epoch;
  if (changed) {
    stop();
    $("state").textContent = s.bad ? "异常" : s.paused ? "已暂停" : "仿真运行中";
    $("led").classList.toggle("live", !s.paused && !s.bad);
    $("pause").textContent = s.paused ? "▶　继续" : "Ⅱ　暂停";
    $("pause").disabled = !!s.bad;
    say(s.bad || (s.paused ? "仿真已暂停" : ""));
  }
  latest = s;
  renderer.update(s);
  if (!changed && performance.now() - lastState < 66) return;
  lastState = performance.now();
  $("time").textContent = s.t.toFixed(2) + " s";
  $("gait").textContent = s.walking ? "对角小跑" : "站立";
  $("ms").textContent = s.mpc.toFixed(2);
  $("rt").textContent = s.paused ? "0.00" : s.rate.toFixed(2);
  [...s.vel, s.body[0][2]].forEach((v, i) => {
    $("m" + i).textContent = fmt(v, i === 3 ? 3 : 2);
    const f = s.f[i];
    $("f" + i).textContent = f.toFixed(0) + " N";
    $("f" + i).title = "MPC 计划垂向力 " + s.planned[i].toFixed(1) + " N";
    $("bar" + i).style.width = Math.min(100, f / 1.1) + "%";
    $("joint" + i).textContent = s.tau
      .slice(i * 3, i * 3 + 3)
      .map((n) => fmt(n, 1))
      .join(innerWidth < 831 ? "\n" : "  ");
  });
}
function connect() {
  socket = new WebSocket("ws://" + location.host + "/ws");
  socket.onmessage = (e) => display(JSON.parse(e.data));
  socket.onclose = (e) => {
    stop();
    latest = null;
    $("state").textContent = "离线";
    $("led").classList.remove("live");
    if (e.code === 4001) {
      say("已有控制窗口，请关闭其他控制页后刷新");
      return;
    }
    say("仿真服务已断开，正在重连…");
    setTimeout(connect, 1400);
  };
}
for (const b of all("[data-tab]"))
  b.addEventListener("click", () => {
    document.querySelector(".tabs small").textContent =
      b.dataset.tab === "torques" ? "输出 · N·m" : "实测值";
  });
try {
  renderer = await view($("scene"), $("overlay"));
  connect();
  setInterval(() => {
    if (!document.hidden && latest && !latest.paused && !latest.bad) drive();
  }, 100);
} catch (e) {
  say(e.message);
  console.error(e);
}
