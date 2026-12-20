// Z-up WebGL2 renderer. Only incoming MuJoCo transforms move robot links.
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const vec = (a, b, k = 1) => a.map((x, i) => x + k * b[i]);
function rotate(p, q) {
  let v = q.slice(1),
    t = cross(v, p);
  return vec(vec(p, t, 2 * q[0]), cross(v, t), 2);
}
const vs = `#version 300 es
layout(location=0) in vec3 pos;
layout(location=1) in vec3 normal;
uniform vec3 eye,side,up,forward,origin;
uniform mat3 rot;
uniform vec2 proj;
uniform highp int mode;
out vec3 world,n;
void main(){
 world=rot*pos+origin;
 n=rot*normal;
 if(mode==2){world.xy-=world.z*vec2(.34,.24);world.z=.00015;}
 vec3 d=world-eye;
 float z=dot(d,forward);
 gl_Position=vec4(dot(d,side)*proj.x,dot(d,up)*proj.y,1.0004*z-.040008,z);
}`;
const fs = `#version 300 es
precision highp float;
in vec3 world,n;
uniform vec3 eye,paint,base;
uniform highp int mode;
uniform vec4 paws[4];
out vec4 outColor;
float grid(float k){
 vec2 g=world.xy*k;
 vec2 aa=fwidth(g);
 vec2 cell=abs(fract(g-.5)-.5)/max(aa,vec2(.00001));
 return (1.-smoothstep(.1,.90,min(cell.x,cell.y)))*(1.-smoothstep(.15,.75,max(aa.x,aa.y)));
}
void main(){
 if(mode==0){
  vec2 d=world.xy-base.xy;
  float fade=exp(-.17*length(d));
  vec3 c=mix(vec3(.79,.84,.86),vec3(.938,.955,.963),fade);
  c-=vec3(.08,.068,.061)*fade*(grid(5.)+.95*grid(1.));
  c-=vec3(.125,.112,.10)*exp(-14.*dot(d,d));
  for(int i=0;i<4;i++){
   float r=distance(world.xy,paws[i].xy);
   c-=.27*exp(-r*r*420.)*clamp(1.1-paws[i].z*9.,.2,1.);
   if(paws[i].w>.5){
    float ring=1.-smoothstep(.001,.0035,abs(r-.043));
    c=mix(c,vec3(.01,.66,.51),.89*ring);
   }
  }
  outColor=vec4(c,1.);
 }else if(mode==2){outColor=vec4(.1,.16,.21,.135);}
 else if(mode==3){outColor=vec4(paint,1.);}
 else{
  vec3 N=normalize(n),V=normalize(eye-world);
  if(dot(N,V)<0.)N=-N;
  vec3 L=normalize(vec3(.45,-.36,.92));
  float f=.61+.17*N.z+.31*max(0.,dot(L,N))+.17*max(0.,dot(N,vec3(-.8,.45,.42)));
  vec3 C=paint*f;
  C+=vec3(.17)*pow(max(dot(N,normalize(L+V)),0.),38.);
  C+=vec3(.135,.16,.18)*pow(1.-clamp(dot(N,V),0.,1.),3.);
  C+=vec3(.02,.024,.039)*max(.0,-N.z);
  outColor=vec4(C,1.);
 }
}`;
export async function view(canvas, overlay) {
  const gl = canvas.getContext("webgl2", { antialias: true, stencil: true, alpha: false });
  if (!gl) throw Error("无法启用 WebGL 2，请打开浏览器硬件加速后刷新");
  const p = gl.createProgram();
  for (let [type, src] of [
    [gl.VERTEX_SHADER, vs],
    [gl.FRAGMENT_SHADER, fs],
  ]) {
    const s = gl.createShader(type);
    gl.shaderSource(s, src);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(s));
    gl.attachShader(p, s);
  }
  gl.linkProgram(p);
  gl.useProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(p));
  const loc = {};
  for (let k of [
    "origin",
    "rot",
    "eye",
    "side",
    "up",
    "forward",
    "mode",
    "paint",
    "proj",
    "paws",
    "base",
  ])
    loc[k] = gl.getUniformLocation(p, k);
  const set = (k, val) => gl.uniform3fv(loc[k], val);
  function geometry(v, n, f) {
    const vao = gl.createVertexArray();
    gl.bindVertexArray(vao);
    for (const [i, data] of [v, n].entries()) {
      gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(data), gl.STATIC_DRAW);
      gl.enableVertexAttribArray(i);
      gl.vertexAttribPointer(i, 3, gl.FLOAT, false, 0, 0);
    }
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gl.createBuffer());
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, new Uint16Array(f), gl.STATIC_DRAW);
    return { vao, count: f.length };
  }
  const floor = geometry(
    [-50, -50, 0, 50, -50, 0, 50, 50, 0, -50, 50, 0],
    Array(12).fill(1),
    [0, 1, 2, 0, 2, 3],
  );
  const load = await (await fetch("/model")).json();
  function decode(s, Type) {
    return new Type(Uint8Array.from(atob(s), (x) => x.charCodeAt(0)).buffer);
  }
  const palette = {
    black: [0.098, 0.123, 0.155],
    gray: [0.73, 0.78, 0.81],
    white: [0.97, 0.98, 1],
    metal: [0.29, 0.34, 0.39],
  };
  const names = [
    "base",
    ...["FL", "FR", "RL", "RR"].flatMap((l) => ["hip", "thigh", "calf"].map((t) => l + "_" + t)),
  ];
  const cache = {};
  const parts = load.parts.map(([link, name, mat, off, q]) => {
    const key = JSON.stringify([name, q, off]);
    if (!cache[key]) {
      const [v, n, f] = load.meshes[name];
      const make = (arr, k, offset) => {
        let vals = [];
        for (let i = 0; i < arr.length; i += 3)
          vals.push(...vec(offset, rotate(Array.from(arr.slice(i, i + 3)), q), 1 / k));
        return vals;
      };
      cache[key] = geometry(
        make(decode(v, Int16Array), 60000, off),
        make(decode(n, Int8Array), 127, [0, 0, 0]),
        decode(f, Uint16Array),
      );
    }
    return [cache[key], names.indexOf(link), palette[mat]];
  });
  function draw(geo, b, paint) {
    set("origin", b.slice(0, 3));
    gl.uniformMatrix3fv(loc.rot, false, [b[3], b[6], b[9], b[4], b[7], b[10], b[5], b[8], b[11]]);
    if (paint) set("paint", paint);
    gl.bindVertexArray(geo.vao);
    gl.drawElements(gl.TRIANGLES, geo.count, gl.UNSIGNED_SHORT, 0);
  }
  let az = -1.01,
    el = 0.39,
    dist = 1.26,
    follow = false,
    drag = null,
    scene = null,
    history = [],
    past = -1,
    epoch = -1;
  const ctx = overlay.getContext("2d");
  let trail = true,
    overhead = false;
  function render() {
    if (!scene) return;
    let ratio = Math.min(devicePixelRatio, 2),
      w = Math.round(canvas.clientWidth * ratio),
      h = Math.round(canvas.clientHeight * ratio);
    if (!w || !h) return;
    if (w !== canvas.width || h !== canvas.height) {
      canvas.width = overlay.width = w;
      canvas.height = overlay.height = h;
      gl.viewport(0, 0, w, h);
    }
    let b = scene.body[0],
      center = [b[0], b[1], 0.218],
      a = az + (follow ? scene.pose[2] : 0);
    let front = [-Math.cos(a) * Math.cos(el), -Math.sin(a) * Math.cos(el), -Math.sin(el)];
    let side = [-Math.sin(a), Math.cos(a), 0],
      up = cross(side, front),
      eye = vec(center, front, -dist);
    let fy = 2.56 * Math.min(1, w / h / 1.42);
    set("eye", eye);
    set("side", side);
    set("up", up);
    set("forward", front);
    set("base", center);
    gl.uniform2f(loc.proj, (fy * h) / w, fy);
    gl.uniform4fv(
      loc.paws,
      scene.feet.flatMap((p, i) => [...p, Number(scene.f[i] > 3)]),
    );
    gl.clearColor(0.81, 0.85, 0.87, 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT | gl.STENCIL_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.uniform1i(loc.mode, 0);
    draw(floor, [b[0], b[1], 0, 1, 0, 0, 0, 1, 0, 0, 0, 1]);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.enable(gl.STENCIL_TEST);
    gl.stencilFunc(gl.EQUAL, 0, 255);
    gl.stencilOp(gl.KEEP, gl.KEEP, gl.INCR);
    gl.disable(gl.DEPTH_TEST);
    gl.uniform1i(loc.mode, 2);
    for (let [g, i] of parts) draw(g, scene.body[i]);
    gl.disable(gl.STENCIL_TEST);
    gl.disable(gl.BLEND);
    gl.enable(gl.DEPTH_TEST);
    gl.uniform1i(loc.mode, 1);
    for (let [g, i, paint] of parts) draw(g, scene.body[i], paint);
    ctx.clearRect(0, 0, w, h);
    const screen = (v) => {
      let d = vec([...v, 0.003], eye, -1),
        z = dot(d, front);
      return z < 0.15
        ? null
        : [w * 0.5 + (dot(d, side) * h * fy) / (2 * z), h * 0.5 - (dot(d, up) * h * fy) / (2 * z)];
    };
    if (trail) {
      ctx.lineCap = "round";
      ctx.lineWidth = 2.8 * ratio;
      ctx.strokeStyle = "#00897470";
      ctx.beginPath();
      let moved = false;
      for (let pt of history) {
        let pp = screen(pt);
        if (!pp) {
          moved = false;
          continue;
        }
        if (!moved) ctx.moveTo(...pp);
        else ctx.lineTo(...pp);
        moved = true;
      }
      ctx.stroke();
    }
    if (trail && overhead) {
      ctx.save();
      ctx.strokeStyle = "#d36305";
      ctx.fillStyle = "#803800";
      ctx.lineWidth = 3 * ratio;
      ctx.setLineDash([5 * ratio, 4 * ratio]);
      ctx.beginPath();
      for (const xy of [b.slice(0, 2), ...scene.pred]) {
        const pt = screen(xy);
        if (pt) ctx.lineTo(...pt);
      }
      ctx.stroke();
      ctx.font = "bold " + 12 * ratio + "px sans-serif";
      ctx.fillText("橙色虚线 · MPC 预测 0.4 s", 20 * ratio, 78 * ratio);
      ctx.restore();
    }
    // Coordinate triad in world axes.
    ctx.save();
    ctx.scale(ratio, ratio);
    ctx.translate(50, h / ratio - 53);
    ctx.font = "bold 12px monospace";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ["#d74938", "#008c72", "#346ad2"].forEach((color, i) => {
      ctx.strokeStyle = ctx.fillStyle = color;
      ctx.lineWidth = 2.1;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(side[i] * 26, -up[i] * 26);
      ctx.stroke();
      ctx.fillText("XYZ"[i], side[i] * 36, -up[i] * 36);
    });
    ctx.restore();
  }
  let pending = false;
  function refresh() {
    if (!pending) {
      pending = true;
      requestAnimationFrame(() => {
        pending = false;
        render();
      });
    }
  }
  const clamp = (a, l, h) => Math.min(h, Math.max(a, l));
  canvas.onpointerdown = (e) => {
    drag = [e.pointerId, e.clientX, e.clientY];
    canvas.setPointerCapture(e.pointerId);
  };
  canvas.onpointermove = (e) => {
    if (drag && drag[0] === e.pointerId) {
      az -= (e.clientX - drag[1]) * 0.009;
      el = clamp(el + (e.clientY - drag[2]) * 0.008, 0.11, 1.54);
      drag = [e.pointerId, e.clientX, e.clientY];
      refresh();
    }
  };
  canvas.onlostpointercapture = () => (drag = null);
  canvas.onwheel = (e) => {
    e.preventDefault();
    dist = clamp(dist * Math.exp(e.deltaY * 0.001), 0.86, 4);
    refresh();
  };
  new ResizeObserver(refresh).observe(canvas);
  return {
    update(s) {
      scene = s;
      if (s.epoch !== epoch || s.t < past) {
        history = [];
        epoch = s.epoch;
        past = -1;
      }
      if (s.t - past > 0.06) {
        history.push(s.body[0].slice(0, 2));
        if (history.length > 410) history.shift();
        past = s.t;
      }
      refresh();
    },
    camera(type) {
      follow = type === "follow";
      overhead = type === "top";
      [az, el, dist] = {
        orbit: [-1.01, 0.39, 1.26],
        top: [-Math.PI / 2, 1.54, 1.6],
        follow: [-2.65, 0.5, 1.5],
      }[type];
      refresh();
    },
    trail(on) {
      trail = on;
      refresh();
    },
  };
}
