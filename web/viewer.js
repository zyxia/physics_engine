(() => {
  "use strict";

  const byId = (id) => document.getElementById(id);
  const ui = Object.fromEntries([
    "config-form", "scene", "broad", "solver", "count", "iterations", "apply",
    "show-joints", "show-pairs", "show-contacts", "fit-camera", "viewport", "stage",
    "play", "play-label", "play-icon", "single-step", "reset", "speed", "connection",
    "scene-title", "scene-detail", "simulation-time", "step-count", "metric-candidates",
    "metric-contacts", "metric-penetration", "metric-joint", "unsupported", "error",
    "loading", "announcement", "solver-note",
  ].map((id) => [id, byId(id)]));

  const state = {
    snapshot: null, playing: false, busyAction: false, stepPending: false,
    connected: false, frameCount: 0, renderedColliders: 0, renderedLineVertices: 0,
    lastError: null, lastTick: 0, requestTail: Promise.resolve(),
  };
  const camera = { target: [0, 2.5, 0], distance: 12, yaw: 0.65, pitch: 0.36 };
  const math = {
    add: (a, b) => a.map((v, i) => v + b[i]),
    sub: (a, b) => a.map((v, i) => v - b[i]),
    scale: (v, s) => v.map((x) => x * s),
    dot: (a, b) => a.reduce((sum, x, i) => sum + x * b[i], 0),
    cross: (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]],
    normalize(v) { const n = Math.hypot(...v); return n ? v.map((x) => x / n) : [0, 0, 0]; },
    multiply(a, b) {
      const out = new Float32Array(16);
      for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) {
        for (let k = 0; k < 4; k++) out[c * 4 + r] += a[k * 4 + r] * b[c * 4 + k];
      }
      return out;
    },
    identity: () => new Float32Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]),
    model(p, q, h) {
      const [x, y, z, w] = q;
      const xx = x * x, yy = y * y, zz = z * z, xy = x * y, xz = x * z, yz = y * z;
      const wx = w * x, wy = w * y, wz = w * z;
      return new Float32Array([
        (1 - 2 * (yy + zz)) * h[0], 2 * (xy + wz) * h[0], 2 * (xz - wy) * h[0], 0,
        2 * (xy - wz) * h[1], (1 - 2 * (xx + zz)) * h[1], 2 * (yz + wx) * h[1], 0,
        2 * (xz + wy) * h[2], 2 * (yz - wx) * h[2], (1 - 2 * (xx + yy)) * h[2], 0,
        p[0], p[1], p[2], 1,
      ]);
    },
    transform(m, p) {
      return [0, 1, 2].map((r) => m[r] * p[0] + m[4 + r] * p[1] + m[8 + r] * p[2] + m[12 + r]);
    },
    perspective(aspect) {
      const near = 0.03, far = 2000, f = 1 / Math.tan(Math.PI / 8);
      return new Float32Array([f / aspect, 0, 0, 0, 0, f, 0, 0, 0, 0,
        (far + near) / (near - far), -1, 0, 0, 2 * far * near / (near - far), 0]);
    },
    view(eye, target) {
      const z = math.normalize(math.sub(eye, target));
      const x = math.normalize(math.cross([0, 1, 0], z));
      const y = math.cross(z, x);
      return new Float32Array([x[0], y[0], z[0], 0, x[1], y[1], z[1], 0,
        x[2], y[2], z[2], 0, -math.dot(x, eye), -math.dot(y, eye), -math.dot(z, eye), 1]);
    },
  };

  const cubeCorners = [
    [-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1],
    [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1],
  ];
  const cubeEdges = [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]];
  const dynamicPalette = [[0.30, 0.78, 0.70], [0.36, 0.83, 0.73], [0.37, 0.73, 0.76], [0.42, 0.80, 0.73], [0.29, 0.72, 0.68]];
  let renderer;

  function initRenderer() {
    const gl = ui.viewport.getContext("webgl", { antialias: true, alpha: false });
    if (!gl) throw new Error("当前浏览器无法启用 WebGL，请使用支持 WebGL 的本地浏览器打开。");
    function shader(type, source) {
      const value = gl.createShader(type);
      gl.shaderSource(value, source);
      gl.compileShader(value);
      if (!gl.getShaderParameter(value, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(value));
      return value;
    }
    const program = gl.createProgram();
    gl.attachShader(program, shader(gl.VERTEX_SHADER, `
      attribute vec3 aPosition;
      attribute vec3 aNormal;
      uniform mat4 uViewProjection;
      uniform mat4 uModel;
      varying vec3 vNormal;
      varying vec3 vWorld;
      void main() {
        vec4 world = uModel * vec4(aPosition, 1.0);
        vWorld = world.xyz;
        vNormal = mat3(uModel) * aNormal;
        gl_Position = uViewProjection * world;
        gl_PointSize = 5.0;
      }
    `));
    gl.attachShader(program, shader(gl.FRAGMENT_SHADER, `
      precision mediump float;
      uniform vec3 uColor;
      uniform float uLit;
      varying vec3 vNormal;
      varying vec3 vWorld;
      void main() {
        float lighting = 1.0;
        if (uLit > 0.5) {
          vec3 n = normalize(vNormal);
          lighting = 0.51 + 0.38 * max(dot(n, normalize(vec3(-0.5, 0.85, 0.7))), 0.0)
            + 0.11 * max(dot(n, normalize(vec3(0.7, 0.3, -0.5))), 0.0);
        }
        gl_FragColor = vec4(uColor * lighting, 1.0);
      }
    `));
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program));
    gl.useProgram(program);
    const locations = {
      position: gl.getAttribLocation(program, "aPosition"), normal: gl.getAttribLocation(program, "aNormal"),
      model: gl.getUniformLocation(program, "uModel"), vp: gl.getUniformLocation(program, "uViewProjection"),
      color: gl.getUniformLocation(program, "uColor"), lit: gl.getUniformLocation(program, "uLit"),
    };
    const cube = [];
    const faces = [
      [[1, 2, 6, 5], [1, 0, 0]], [[0, 4, 7, 3], [-1, 0, 0]],
      [[3, 7, 6, 2], [0, 1, 0]], [[0, 1, 5, 4], [0, -1, 0]],
      [[4, 5, 6, 7], [0, 0, 1]], [[0, 3, 2, 1], [0, 0, -1]],
    ];
    for (const [corners, normal] of faces) {
      for (const i of [0, 1, 2, 0, 2, 3]) cube.push(...cubeCorners[corners[i]], ...normal);
    }
    const cubeBuffer = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, cubeBuffer);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(cube), gl.STATIC_DRAW);
    const lineBuffer = gl.createBuffer();
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    gl.clearColor(0.061, 0.093, 0.139, 1);
    return { gl, locations, cubeBuffer, lineBuffer };
  }

  function lineGeometry(vertices, color, mode) {
    if (!vertices.length) return;
    const { gl, locations: u, lineBuffer } = renderer;
    gl.bindBuffer(gl.ARRAY_BUFFER, lineBuffer);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(vertices), gl.DYNAMIC_DRAW);
    gl.enableVertexAttribArray(u.position);
    gl.vertexAttribPointer(u.position, 3, gl.FLOAT, false, 0, 0);
    gl.disableVertexAttribArray(u.normal);
    gl.vertexAttrib3f(u.normal, 0, 1, 0);
    gl.uniformMatrix4fv(u.model, false, math.identity());
    gl.uniform3fv(u.color, color);
    gl.uniform1f(u.lit, 0);
    gl.drawArrays(mode ?? gl.LINES, 0, vertices.length / 3);
    state.renderedLineVertices += vertices.length / 3;
  }

  function boxEdges(corners) {
    return cubeEdges.flatMap(([a, b]) => [...corners[a], ...corners[b]]);
  }

  function draw() {
    if (!renderer) return;
    const { gl, locations: u, cubeBuffer } = renderer;
    const rect = ui.viewport.getBoundingClientRect();
    const ratio = Math.min(window.devicePixelRatio || 1, 2);
    const width = Math.max(1, Math.round(rect.width * ratio));
    const height = Math.max(1, Math.round(rect.height * ratio));
    if (ui.viewport.width !== width || ui.viewport.height !== height) {
      ui.viewport.width = width;
      ui.viewport.height = height;
    }
    gl.viewport(0, 0, width, height);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    state.frameCount++;
    state.renderedColliders = 0;
    state.renderedLineVertices = 0;
    const eye = math.add(camera.target, [
      camera.distance * Math.cos(camera.pitch) * Math.sin(camera.yaw),
      camera.distance * Math.sin(camera.pitch),
      camera.distance * Math.cos(camera.pitch) * Math.cos(camera.yaw),
    ]);
    gl.uniformMatrix4fv(u.vp, false, math.multiply(math.perspective(width / height), math.view(eye, camera.target)));

    const snap = state.snapshot;
    if (snap) {
      const bodies = new Map(snap.bodies.map((body) => [body.id, body]));
      // Solid geometry comes directly from each collider's world-space pose.
      gl.enable(gl.POLYGON_OFFSET_FILL);
      gl.polygonOffset(1, 1);
      gl.bindBuffer(gl.ARRAY_BUFFER, cubeBuffer);
      gl.enableVertexAttribArray(u.position);
      gl.enableVertexAttribArray(u.normal);
      gl.vertexAttribPointer(u.position, 3, gl.FLOAT, false, 24, 0);
      gl.vertexAttribPointer(u.normal, 3, gl.FLOAT, false, 24, 12);
      gl.uniform1f(u.lit, 1);
      for (const collider of snap.colliders) {
        const dynamic = bodies.get(collider.body)?.dynamic;
        const color = dynamic ? dynamicPalette[collider.body % dynamicPalette.length] : [0.18, 0.24, 0.31];
        gl.uniformMatrix4fv(u.model, false, math.model(collider.position, collider.rotation, collider.half_extents));
        gl.uniform3fv(u.color, color);
        gl.drawArrays(gl.TRIANGLES, 0, 36);
        state.renderedColliders++;
      }
      gl.disable(gl.POLYGON_OFFSET_FILL);
      const edges = [], staticEdges = [];
      for (const collider of snap.colliders) {
        const model = math.model(collider.position, collider.rotation, collider.half_extents);
        const target = bodies.get(collider.body)?.dynamic ? edges : staticEdges;
        target.push(...boxEdges(cubeCorners.map((p) => math.transform(model, p))));
      }
      lineGeometry(staticEdges, [0.28, 0.37, 0.46]);
      lineGeometry(edges, [0.12, 0.39, 0.39]);
    }

    const extent = Math.max(12, snap?.config.scene === "chain" ? Math.ceil(snap.config.count * 0.6) : 12);
    const grid = [], gridMajor = [];
    for (let i = -extent; i <= extent; i++) {
      const target = i % 5 === 0 ? gridMajor : grid;
      target.push(-extent, 0.003, i, extent, 0.003, i, i, 0.003, -extent, i, 0.003, extent);
    }
    lineGeometry(grid, [0.14, 0.20, 0.27]);
    lineGeometry(gridMajor, [0.19, 0.27, 0.34]);
    lineGeometry([0, 0.008, 0, 2, 0.008, 0], [0.54, 0.30, 0.32]);
    lineGeometry([0, 0.008, 0, 0, 2, 0], [0.27, 0.51, 0.40]);
    lineGeometry([0, 0.008, 0, 0, 0.008, 2], [0.29, 0.40, 0.59]);

    if (!snap) return;
    if (ui["show-joints"].checked) {
      lineGeometry(snap.joints.flatMap((joint) => [...joint.a, ...joint.b]), [0.48, 0.63, 0.98]);
      lineGeometry(snap.joints.flatMap((joint) => [...joint.a, ...joint.b]), [0.65, 0.77, 1], gl.POINTS);
    }
    if (ui["show-pairs"].checked) {
      const bounds = [], connectors = [];
      const colliders = new Map(snap.colliders.map((collider) => [collider.id, collider]));
      const involved = new Set(snap.pairs.flat());
      for (const collider of snap.colliders) {
        if (!involved.has(collider.id)) continue;
        const model = math.model(collider.position, collider.rotation, collider.half_extents);
        const world = cubeCorners.map((p) => math.transform(model, p));
        // Match the pipeline's conservative prediction-expanded AABBs (0.02 m each side).
        const low = [0, 1, 2].map((i) => Math.min(...world.map((p) => p[i])) - 0.02);
        const high = [0, 1, 2].map((i) => Math.max(...world.map((p) => p[i])) + 0.02);
        bounds.push(...boxEdges(cubeCorners.map((p) => p.map((v, i) => v < 0 ? low[i] : high[i]))));
      }
      for (const [a, b] of snap.pairs) {
        if (colliders.has(a) && colliders.has(b)) connectors.push(...colliders.get(a).position, ...colliders.get(b).position);
      }
      lineGeometry(bounds, [0.46, 0.37, 0.23]);
      lineGeometry(connectors, [0.83, 0.65, 0.36]);
    }
    if (ui["show-contacts"].checked) {
      const normals = [], points = [];
      for (const contact of snap.contacts) {
        const center = math.scale(math.add(contact.point_a, contact.point_b), 0.5);
        const tip = math.add(center, math.scale(contact.normal, 0.35));
        const side = math.normalize(math.cross(contact.normal, Math.abs(contact.normal[1]) > 0.9 ? [1, 0, 0] : [0, 1, 0]));
        const base = math.sub(tip, math.scale(contact.normal, 0.075));
        normals.push(...center, ...tip, ...tip, ...math.add(base, math.scale(side, 0.035)), ...tip, ...math.sub(base, math.scale(side, 0.035)));
        points.push(...center);
      }
      // Debug contacts remain visible on coplanar surfaces and slightly inside a box.
      gl.disable(gl.DEPTH_TEST);
      lineGeometry(normals, [1, 0.65, 0.43]);
      lineGeometry(points, [1, 0.82, 0.60], gl.POINTS);
      gl.enable(gl.DEPTH_TEST);
    }
  }

  function fitCamera() {
    const snap = state.snapshot;
    if (!snap) return;
    const dynamic = snap.colliders.filter((collider) => snap.bodies.find((body) => body.id === collider.body)?.dynamic);
    if (!dynamic.length) return;
    const low = [0, 1, 2].map((i) => Math.min(...dynamic.map((c) => c.position[i] - Math.max(...c.half_extents))));
    const high = [0, 1, 2].map((i) => Math.max(...dynamic.map((c) => c.position[i] + Math.max(...c.half_extents))));
    const center = math.scale(math.add(low, high), 0.5);
    const span = math.sub(high, low);
    const aspect = ui.viewport.clientWidth / Math.max(ui.viewport.clientHeight, 1);
    const size = Math.max(span[1], span[0] / Math.max(0.55, aspect), span[2], 3.5);
    camera.target = center;
    camera.yaw = 0.64;
    camera.pitch = snap.config.scene === "chain" ? 0.18 : 0.31;
    camera.distance = size * 1.7 + 2;
    if (snap.config.scene === "chain" && snap.step === 0) {
      const length = snap.config.count * 0.5;
      camera.target[1] -= Math.min(3, length * 0.26);
      camera.distance = Math.max(camera.distance, length * 1.55 + 4);
    }
  }

  function controls() {
    const disabled = !state.connected || state.busyAction;
    ui.play.disabled = disabled;
    ui["single-step"].disabled = disabled;
    ui.reset.disabled = disabled;
    ui.apply.disabled = state.busyAction;
    ui["play-label"].textContent = state.playing ? "暂停" : "播放";
    ui["play-icon"].textContent = state.playing ? "Ⅱ" : "▶";
    ui.play.setAttribute("aria-label", state.playing ? "暂停模拟" : "播放模拟");
    ui.play.setAttribute("aria-pressed", String(state.playing));
  }

  function setPlaying(playing) {
    state.playing = playing && state.connected;
    state.lastTick = performance.now();
    controls();
  }

  function setSnapshot(snapshot) {
    state.snapshot = snapshot;
    state.connected = true;
    state.lastError = null;
    ui.loading.hidden = true;
    ui.error.hidden = true;
    ui.connection.className = "connection connected";
    ui.connection.lastElementChild.textContent = "本地引擎已连接";
    ui["scene-title"].textContent = snapshot.config.scene === "stack" ? "箱体堆叠" : "距离关节长链";
    ui["scene-detail"].textContent = `${snapshot.config.count} 个动态体 / ${snapshot.config.broad.toUpperCase()} / ${snapshot.config.solver === "pgs" ? "PGS" : "FreeFlight"}`;
    ui["simulation-time"].replaceChildren(document.createTextNode(snapshot.time.toFixed(3)), Object.assign(document.createElement("span"), { textContent: "s" }));
    ui["step-count"].textContent = `第 ${snapshot.step.toLocaleString("zh-CN")} 步`;
    ui["metric-candidates"].textContent = snapshot.stats.candidates;
    ui["metric-contacts"].textContent = snapshot.stats.contacts;
    ui["metric-penetration"].textContent = snapshot.stats.max_penetration.toFixed(4);
    ui["metric-joint"].textContent = snapshot.stats.max_joint_error.toFixed(4);
    ui.unsupported.hidden = !snapshot.stats.unsupported;
    ui.unsupported.textContent = `${snapshot.stats.unsupported} 对形状不支持窄相位查询，请勿将它们视为无碰撞。`;
    controls();
  }

  function showError(error) {
    state.lastError = error.message || String(error);
    state.connected = false;
    setPlaying(false);
    ui.error.hidden = false;
    ui.error.textContent = `无法更新模拟：${state.lastError}。请检查本地服务，或点击“应用并重置”重试。`;
    ui.connection.className = "connection failed";
    ui.connection.lastElementChild.textContent = "连接异常";
    if (!state.snapshot) ui.loading.textContent = "物理引擎尚未连接";
    ui.announcement.textContent = ui.error.textContent;
  }

  function requestSnapshot(path, method = "GET") {
    // One request at a time. A reset is queued behind any already-sent step, so a
    // stale step response cannot overwrite a newer scene configuration.
    const request = state.requestTail.then(async () => {
      const response = await fetch(path, { method, cache: "no-store" });
      const data = await response.json();
      if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);
      setSnapshot(data);
      return data;
    });
    state.requestTail = request.catch(() => {});
    return request;
  }

  async function action(operation, successMessage) {
    if (state.busyAction) return;
    const resume = state.playing;
    setPlaying(false);
    state.busyAction = true;
    controls();
    try {
      await operation();
      ui.announcement.textContent = successMessage;
      setPlaying(resume && !document.hidden);
    } catch (error) {
      showError(error);
    } finally {
      state.busyAction = false;
      controls();
    }
  }

  function syncForm(snapshot) {
    for (const key of ["scene", "broad", "solver", "count", "iterations"]) ui[key].value = snapshot.config[key];
    solverNote();
  }

  function solverNote() {
    const free = ui.solver.value === "free";
    ui.iterations.disabled = free;
    ui["solver-note"].textContent = free
      ? "FreeFlight 仅自由积分，保留接触检测，但不解算碰撞与关节，会穿过地板。"
      : "同一 World、固定 Parry 窄相位，独立替换候选算法与解算器。";
  }

  ui["config-form"].addEventListener("submit", (event) => {
    event.preventDefault();
    if (!ui["config-form"].reportValidity()) return;
    const params = new URLSearchParams({
      scene: ui.scene.value, broad: ui.broad.value, solver: ui.solver.value,
      count: ui.count.value, iterations: ui.solver.value === "free" ? "0" : ui.iterations.value,
    });
    action(async () => {
      const snapshot = await requestSnapshot(`/api/reset?${params}`, "POST");
      syncForm(snapshot);
      fitCamera();
    }, "实验设置已应用，模拟已重置。");
  });
  ui.scene.addEventListener("change", () => {
    ui.count.value = ui.scene.value === "chain" ? "20" : "5";
    ui.iterations.value = ui.scene.value === "chain" ? "40" : "20";
  });
  ui.solver.addEventListener("change", () => {
    if (ui.solver.value === "pgs" && Number(ui.iterations.value) < 1) ui.iterations.value = "20";
    solverNote();
  });
  ui.play.addEventListener("click", () => setPlaying(!state.playing));
  ui["single-step"].addEventListener("click", () => {
    setPlaying(false);
    action(() => requestSnapshot("/api/step?steps=1", "POST"), "模拟已前进一步。");
  });
  ui.reset.addEventListener("click", () => {
    if (!state.snapshot) return;
    const params = new URLSearchParams(state.snapshot.config);
    action(async () => {
      const snapshot = await requestSnapshot(`/api/reset?${params}`, "POST");
      syncForm(snapshot);
      fitCamera();
    }, "当前实验已重置。");
  });
  ui["fit-camera"].addEventListener("click", fitCamera);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) setPlaying(false);
  });
  document.addEventListener("keydown", (event) => {
    if (event.code !== "Space" || /^(INPUT|SELECT|BUTTON|TEXTAREA)$/.test(event.target.tagName)) return;
    event.preventDefault();
    if (state.connected && !state.busyAction) setPlaying(!state.playing);
  });

  let drag = null;
  ui.viewport.addEventListener("pointerdown", (event) => {
    drag = { x: event.clientX, y: event.clientY, pointerId: event.pointerId };
    ui.viewport.setPointerCapture(event.pointerId);
    ui.viewport.classList.add("dragging");
  });
  ui.viewport.addEventListener("pointermove", (event) => {
    if (!drag || drag.pointerId !== event.pointerId) return;
    const dx = event.clientX - drag.x, dy = event.clientY - drag.y;
    drag.x = event.clientX;
    drag.y = event.clientY;
    if (event.shiftKey || event.buttons === 2) {
      const scale = camera.distance * 0.0014;
      camera.target[0] -= dx * Math.cos(camera.yaw) * scale;
      camera.target[2] += dx * Math.sin(camera.yaw) * scale;
      camera.target[1] += dy * scale;
    } else {
      camera.yaw -= dx * 0.006;
      camera.pitch = Math.max(-1.25, Math.min(1.45, camera.pitch + dy * 0.006));
    }
  });
  const stopDrag = () => { drag = null; ui.viewport.classList.remove("dragging"); };
  ui.viewport.addEventListener("pointerup", stopDrag);
  ui.viewport.addEventListener("pointercancel", stopDrag);
  ui.viewport.addEventListener("lostpointercapture", stopDrag);
  ui.viewport.addEventListener("contextmenu", (event) => event.preventDefault());
  ui.viewport.addEventListener("wheel", (event) => {
    event.preventDefault();
    camera.distance = Math.max(1, Math.min(600, camera.distance * Math.exp(Math.max(-200, Math.min(200, event.deltaY)) * 0.0015)));
  }, { passive: false });
  ui.viewport.addEventListener("webglcontextlost", (event) => {
    event.preventDefault();
    renderer = null;
    showError(new Error("3D 显示上下文已丢失，请刷新页面"));
  });

  Object.defineProperty(window, "__viewerDebug", {
    value: Object.freeze({
      get snapshot() { return state.snapshot ? JSON.parse(JSON.stringify(state.snapshot)) : null; },
      get playing() { return state.playing; },
      get connected() { return state.connected; },
      get error() { return state.lastError; },
      get rendering() {
        return Object.freeze({ frames: state.frameCount, colliders: state.renderedColliders,
          lineVertices: state.renderedLineVertices, width: ui.viewport.width, height: ui.viewport.height,
          webgl: Boolean(renderer) });
      },
      get camera() { return JSON.parse(JSON.stringify(camera)); },
    }),
    writable: false, configurable: false,
  });

  function animate(timestamp) {
    draw();
    if (state.playing && !state.stepPending && !state.busyAction && timestamp - state.lastTick >= 1000 / 30) {
      state.lastTick = timestamp;
      state.stepPending = true;
      requestSnapshot(`/api/step?steps=${ui.speed.value}`, "POST")
        .catch(showError)
        .finally(() => { state.stepPending = false; });
    }
    requestAnimationFrame(animate);
  }

  async function start() {
    try {
      renderer = initRenderer();
      requestAnimationFrame(animate);
      const snapshot = await requestSnapshot("/api/state");
      syncForm(snapshot);
      fitCamera();
      ui.announcement.textContent = "本地物理引擎已连接，三维场景已准备好。";
      // Start paused so the initial configuration remains inspectable.
      setPlaying(false);
    } catch (error) {
      showError(error);
    }
  }
  start();
})();
