(() => {
  "use strict";

  const RAD2DEG = 180 / Math.PI;
  const HISTORY_MAX = 360;

  const POSTURE_LABELS = {
    supine: "仰向け",
    left_side: "左向き横寝",
    right_side: "右向き横寝",
    sitting: "長座",
    calibration: "直立較正",
    calibration_hold: "トリガー較正保持",
    lost: "追跡喪失",
  };

  const CAL_STATE_LABELS = {
    idle: ["待機 (idle)", "badge-muted"],
    armed: ["開始待ち (armed)", "badge-info"],
    holding: ["較正姿勢保持中", "badge-ok"],
    release_grace: ["解除猶予 (grace)", "badge-warn"],
  };

  const JOINT_LABELS = [
    ["head", "頭 (Head)"],
    ["chest", "胸 (Chest)"],
    ["waist", "腰 (Waist)"],
    ["left_knee", "左膝 (L Knee)"],
    ["right_knee", "右膝 (R Knee)"],
    ["left_foot", "左足 (L Foot)"],
    ["right_foot", "右足 (R Foot)"],
  ];

  const TRACKER_NODES = ["waist", "left_knee", "right_knee", "left_foot", "right_foot"];
  const BONES = [
    ["head", "chest", "#34d399"],
    ["chest", "waist", "#34d399"],
    ["waist", "left_knee", "#38bdf8"],
    ["left_knee", "left_foot", "#38bdf8"],
    ["waist", "right_knee", "#fb923c"],
    ["right_knee", "right_foot", "#fb923c"],
  ];

  const state = {
    payload: null,
    schema: [],
    serverSettings: {},
    recalDraft: {},
    activeNumberKeys: new Set(),
    viewMode: "3d",
    coordMode: "bed",
    showAxes: true,
    showHands: true,
    showDebug: true,
    camera: { yaw: 0.72, pitch: 0.48, dist: 2.35 },
    dragging: false,
    lastPointer: { x: 0, y: 0 },
    graphsPaused: false,
    history: [],
    scenariosLoaded: false,
    liveThrottleTimers: new Map(),
  };

  const el = {
    badgeSse: document.getElementById("badge-sse"),
    badgeLive: document.getElementById("badge-live"),
    badgeDriver: document.getElementById("badge-driver"),
    badgePosture: document.getElementById("badge-posture"),
    badgeHz: document.getElementById("badge-hz"),
    badgeRecovery: document.getElementById("badge-recovery"),
    viewerSourceLabel: document.getElementById("viewer-source-label"),
    skeletonCanvas: document.getElementById("skeleton-canvas"),
    graphRoll: document.getElementById("graph-roll"),
    graphSit: document.getElementById("graph-sit"),
    graphShift: document.getElementById("graph-shift"),
    diagSolver: document.getElementById("diag-solver"),
    diagJoints: document.getElementById("diag-joints"),
    diagCounters: document.getElementById("diag-counters"),
    simScenarioPane: document.getElementById("sim-scenario-pane"),
    simManualPane: document.getElementById("sim-manual-pane"),
    simScenarioSelect: document.getElementById("sim-scenario-select"),
    simScenarioDesc: document.getElementById("sim-scenario-desc"),
    simPlayBtn: document.getElementById("sim-play-btn"),
    simStepBtn: document.getElementById("sim-step-btn"),
    simResetBtn: document.getElementById("sim-reset-btn"),
    simLoop: document.getElementById("sim-loop"),
    simSpeed: document.getElementById("sim-speed"),
    simSeek: document.getElementById("sim-seek"),
    simTimeLabel: document.getElementById("sim-time-label"),
    manAngle: document.getElementById("man-angle"),
    manX: document.getElementById("man-x"),
    manY: document.getElementById("man-y"),
    manZ: document.getElementById("man-z"),
    manHandX: document.getElementById("man-handx"),
    manNeckArc: document.getElementById("man-neck-arc"),
    manLeftHand: document.getElementById("man-left-hand"),
    manRightHand: document.getElementById("man-right-hand"),
    manLost: document.getElementById("man-lost"),
    valManAngle: document.getElementById("val-man-angle"),
    valManX: document.getElementById("val-man-x"),
    valManY: document.getElementById("val-man-y"),
    valManZ: document.getElementById("val-man-z"),
    valManHandX: document.getElementById("val-man-handx"),
    manLTrig: document.getElementById("man-ltrig"),
    manRTrig: document.getElementById("man-rtrig"),
    valManLTrig: document.getElementById("val-man-ltrig"),
    valManRTrig: document.getElementById("val-man-rtrig"),
    calStateBadge: document.getElementById("cal-state-badge"),
    calError: document.getElementById("cal-error"),
    btnCalArm: document.getElementById("btn-cal-arm"),
    btnCalCancel: document.getElementById("btn-cal-cancel"),
    btnCalSavePose: document.getElementById("btn-cal-save-pose"),
    btnCalClearPose: document.getElementById("btn-cal-clear-pose"),
    btnCalSimLog: document.getElementById("btn-cal-sim-log"),
    trigLeftBar: document.getElementById("trig-left-bar"),
    trigRightBar: document.getElementById("trig-right-bar"),
    trigLeftThresh: document.getElementById("trig-left-thresh"),
    trigRightThresh: document.getElementById("trig-right-thresh"),
    trigLeftFlags: document.getElementById("trig-left-flags"),
    trigRightFlags: document.getElementById("trig-right-flags"),
    calKv: document.getElementById("cal-kv"),
    calEvents: document.getElementById("cal-events"),
    settingsPath: document.getElementById("settings-path"),
    settingsError: document.getElementById("settings-error"),
    settingsRecalBar: document.getElementById("settings-recal-bar"),
    settingsContainer: document.getElementById("settings-container"),
    btnApplyRecal: document.getElementById("btn-apply-recal"),
    btnDiscardRecal: document.getElementById("btn-discard-recal"),
    btnResetAll: document.getElementById("btn-settings-reset-all"),
    btnGraphPause: document.getElementById("btn-graph-pause"),
    btnGraphClear: document.getElementById("btn-graph-clear"),
  };

  function vSub(a, b) {
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  }
  function vDot(a, b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  }
  function vCross(a, b) {
    return [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0],
    ];
  }
  function vLen(a) {
    return Math.hypot(a[0], a[1], a[2]);
  }
  function vUnit(a, fallback) {
    const n = vLen(a);
    return n > 1e-6 ? [a[0] / n, a[1] / n, a[2] / n] : fallback;
  }

  function quatAxes(q) {
    const [w, x, y, z] = q;
    return [
      [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)],
      [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)],
      [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)],
    ];
  }

  function buildCoordFrame(snap) {
    if (state.coordMode === "world") {
      return {
        origin: [0, 0, 0],
        left: [1, 0, 0],
        up: [0, 1, 0],
        forward: [0, 0, 1],
        floorY: snap && snap.bed ? snap.bed.floor_y : 0,
        hasBed: Boolean(snap && snap.bed),
      };
    }
    if (snap && snap.bed) {
      const f = vUnit([snap.bed.footward[0], 0, snap.bed.footward[2]], [0, 0, 1]);
      const up = [0, 1, 0];
      const l = vUnit(vCross(up, f), [1, 0, 0]);
      return {
        origin: [snap.bed.pillow[0], snap.bed.floor_y, snap.bed.pillow[2]],
        left: l,
        up,
        forward: f,
        floorY: snap.bed.floor_y,
        hasBed: true,
      };
    }
    const skel = snap && snap.skeleton;
    const rawFwd = skel ? skel.forward : (snap && snap.input ? snap.input.forward : [0, 0, -1]);
    const f = vUnit([rawFwd[0], 0, rawFwd[2]], [0, 0, -1]);
    const up = [0, 1, 0];
    const l = vUnit(vCross(up, f), [1, 0, 0]);
    const head = skel ? skel.nodes.head.p : (snap && snap.input ? snap.input.head : [0, 1.5, 0]);
    const waist = skel ? skel.nodes.waist.p : [head[0], 0.9, head[2]];
    const footY = skel ? Math.min(skel.nodes.left_foot.p[1], skel.nodes.right_foot.p[1]) - 0.05 : 0;
    return {
      origin: [waist[0], footY, waist[2]],
      left: l,
      up,
      forward: f,
      floorY: footY,
      hasBed: false,
    };
  }

  function toDisplayPoint(p, frame) {
    const d = vSub(p, frame.origin);
    return [vDot(d, frame.left), vDot(d, frame.up), vDot(d, frame.forward)];
  }

  function toDisplayDir(v, frame) {
    return [vDot(v, frame.left), vDot(v, frame.up), vDot(v, frame.forward)];
  }

  async function postJson(url, body) {
    const res = await fetch(url, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    const data = await res.json().catch(() => ({}));
    if (!res.ok) {
      throw new Error(data.error || `HTTP ${res.status}`);
    }
    return data;
  }

  function showSettingsError(msg) {
    if (!msg) {
      el.settingsError.classList.add("hidden");
      el.settingsError.textContent = "";
    } else {
      el.settingsError.textContent = msg;
      el.settingsError.classList.remove("hidden");
    }
  }

  function refreshRecalBar() {
    const dirtyKeys = Object.keys(state.recalDraft);
    if (dirtyKeys.length > 0) {
      el.settingsRecalBar.classList.remove("hidden");
    } else {
      el.settingsRecalBar.classList.add("hidden");
    }
  }

  function renderSettingsSchema() {
    el.settingsContainer.innerHTML = "";
    const groups = new Map();
    for (const spec of state.schema) {
      if (!groups.has(spec.category))
        groups.set(spec.category, []);
      groups.get(spec.category).push(spec);
    }

    for (const [category, specs] of groups.entries()) {
      const groupEl = document.createElement("div");
      groupEl.className = "setting-group";
      const title = document.createElement("h3");
      title.className = "setting-group-title";
      title.textContent = category;
      groupEl.appendChild(title);

      for (const spec of specs) {
        const itemEl = document.createElement("div");
        itemEl.className = "setting-item";
        itemEl.dataset.settingKey = spec.key;

        const head = document.createElement("div");
        head.className = "setting-head";
        const label = document.createElement("span");
        label.className = "setting-label";
        label.textContent = spec.label;

        const tags = document.createElement("div");
        tags.className = "setting-tags";
        const eff = document.createElement("span");
        eff.className = `effect-tag ${spec.effect === "recalibrate" ? "effect-recal" : "effect-live"}`;
        eff.textContent = spec.effect === "recalibrate" ? "再較正" : "即時反映";
        const resetBtn = document.createElement("button");
        resetBtn.type = "button";
        resetBtn.className = "reset-mini";
        resetBtn.title = "この項目を既定値に戻す";
        resetBtn.textContent = "↺";
        resetBtn.addEventListener("click", async () => {
          try {
            showSettingsError("");
            delete state.recalDraft[spec.key];
            const res = await postJson("/api/settings/reset", { key: spec.key });
            applyServerSettings(res.values);
          } catch (err) {
            showSettingsError(err.message);
          }
        });
        tags.append(eff, resetBtn);
        head.append(label, tags);
        itemEl.appendChild(head);

        if (spec.description) {
          const desc = document.createElement("p");
          desc.className = "setting-desc";
          desc.textContent = spec.description;
          itemEl.appendChild(desc);
        }

        if (spec.type === "number") {
          const row = document.createElement("div");
          row.className = "setting-num-row";
          const range = document.createElement("input");
          range.type = "range";
          range.min = String(spec.min);
          range.max = String(spec.max);
          range.step = String(spec.step || 0.01);
          range.dataset.role = "range";

          const num = document.createElement("input");
          num.type = "number";
          num.className = "num-input";
          num.min = String(spec.min);
          num.max = String(spec.max);
          num.step = String(spec.step || 0.01);
          num.dataset.role = "number";

          const unit = document.createElement("span");
          unit.className = "unit-tag";
          unit.textContent = spec.unit || "";

          const commitValue = (val, immediate) => {
            if (!Number.isFinite(val))
              return;
            if (spec.effect === "recalibrate") {
              state.recalDraft[spec.key] = val;
              syncSettingControls();
              return;
            }
            const sendNow = async () => {
              try {
                showSettingsError("");
                const res = await postJson("/api/settings", { values: { [spec.key]: val } });
                applyServerSettings(res.values);
              } catch (err) {
                showSettingsError(err.message);
              }
            };
            if (immediate) {
              clearTimeout(state.liveThrottleTimers.get(spec.key));
              state.liveThrottleTimers.delete(spec.key);
              sendNow();
            } else if (!state.liveThrottleTimers.has(spec.key)) {
              state.liveThrottleTimers.set(spec.key, setTimeout(() => {
                state.liveThrottleTimers.delete(spec.key);
                sendNow();
              }, 80));
            }
          };

          range.addEventListener("pointerdown", () => state.activeNumberKeys.add(spec.key));
          range.addEventListener("pointerup", () => state.activeNumberKeys.delete(spec.key));
          range.addEventListener("blur", () => state.activeNumberKeys.delete(spec.key));
          range.addEventListener("input", () => {
            num.value = range.value;
            commitValue(parseFloat(range.value), false);
          });
          range.addEventListener("change", () => {
            state.activeNumberKeys.delete(spec.key);
            num.value = range.value;
            commitValue(parseFloat(range.value), true);
          });

          num.addEventListener("focus", () => state.activeNumberKeys.add(spec.key));
          num.addEventListener("blur", () => state.activeNumberKeys.delete(spec.key));
          num.addEventListener("change", () => {
            const v = parseFloat(num.value);
            if (Number.isFinite(v)) {
              range.value = String(v);
              commitValue(v, true);
            }
          });

          row.append(range, num, unit);
          itemEl.appendChild(row);
        } else if (spec.type === "enum") {
          const opts = spec.options || [];
          if (opts.length <= 4) {
            const row = document.createElement("div");
            row.className = "enum-row";
            for (const opt of opts) {
              const btn = document.createElement("button");
              btn.type = "button";
              btn.className = "enum-btn";
              btn.dataset.value = opt.value;
              btn.textContent = opt.label;
              btn.addEventListener("click", () => updateEnumOrBool(spec, opt.value));
              row.appendChild(btn);
            }
            itemEl.appendChild(row);
          } else {
            const sel = document.createElement("select");
            sel.className = "input-select";
            sel.dataset.role = "select";
            for (const opt of opts) {
              const o = document.createElement("option");
              o.value = opt.value;
              o.textContent = opt.label;
              sel.appendChild(o);
            }
            sel.addEventListener("change", () => updateEnumOrBool(spec, sel.value));
            itemEl.appendChild(sel);
          }
        } else if (spec.type === "bool") {
          const chkLabel = document.createElement("label");
          chkLabel.className = "check-pill";
          const chk = document.createElement("input");
          chk.type = "checkbox";
          chk.dataset.role = "bool";
          chk.addEventListener("change", () => updateEnumOrBool(spec, chk.checked));
          const txt = document.createElement("span");
          txt.textContent = "有効にする";
          chkLabel.append(chk, txt);
          itemEl.appendChild(chkLabel);
        } else if (spec.type === "string") {
          const txtInput = document.createElement("input");
          txtInput.type = "text";
          txtInput.className = "text-input";
          txtInput.placeholder = "(空欄で自動検出)";
          txtInput.dataset.role = "string";
          txtInput.addEventListener("focus", () => state.activeNumberKeys.add(spec.key));
          txtInput.addEventListener("blur", () => state.activeNumberKeys.delete(spec.key));
          txtInput.addEventListener("change", () => {
            state.activeNumberKeys.delete(spec.key);
            updateEnumOrBool(spec, txtInput.value);
          });
          itemEl.appendChild(txtInput);
        }

        groupEl.appendChild(itemEl);
      }

      el.settingsContainer.appendChild(groupEl);
    }
    syncSettingControls();
  }

  async function updateEnumOrBool(spec, val) {
    if (spec.effect === "recalibrate") {
      state.recalDraft[spec.key] = val;
      syncSettingControls();
      return;
    }
    try {
      showSettingsError("");
      const res = await postJson("/api/settings", { values: { [spec.key]: val } });
      applyServerSettings(res.values);
    } catch (err) {
      showSettingsError(err.message);
    }
  }

  function applyServerSettings(values) {
    if (!values)
      return;
    state.serverSettings = values;
    for (const k of Object.keys(state.recalDraft)) {
      if (state.recalDraft[k] === values[k])
        delete state.recalDraft[k];
    }
    syncSettingControls();
  }

  function syncSettingControls() {
    for (const spec of state.schema) {
      const itemEl = el.settingsContainer.querySelector(`[data-setting-key="${spec.key}"]`);
      if (!itemEl)
        continue;
      const hasDraft = Object.prototype.hasOwnProperty.call(state.recalDraft, spec.key);
      const val = hasDraft ? state.recalDraft[spec.key] : state.serverSettings[spec.key];
      itemEl.classList.toggle("setting-dirty", hasDraft);
      if (val === undefined)
        continue;

      if (spec.type === "number") {
        if (!state.activeNumberKeys.has(spec.key) || hasDraft) {
          const range = itemEl.querySelector('[data-role="range"]');
          const num = itemEl.querySelector('[data-role="number"]');
          if (range) range.value = String(val);
          if (num) num.value = Number(val).toFixed(spec.step && spec.step < 0.1 ? 2 : 1);
        }
      } else if (spec.type === "enum") {
        itemEl.querySelectorAll(".enum-btn").forEach((btn) => {
          btn.classList.toggle("active", btn.dataset.value === val);
        });
        const sel = itemEl.querySelector('[data-role="select"]');
        if (sel) sel.value = String(val);
      } else if (spec.type === "bool") {
        const chk = itemEl.querySelector('[data-role="bool"]');
        if (chk) chk.checked = Boolean(val);
      } else if (spec.type === "string") {
        if (!state.activeNumberKeys.has(spec.key) || hasDraft) {
          const txt = itemEl.querySelector('[data-role="string"]');
          if (txt) txt.value = String(val);
        }
      }
    }
    refreshRecalBar();
  }

  async function loadSettingsSchema() {
    const res = await fetch("/api/settings");
    const data = await res.json();
    state.schema = data.schema || [];
    state.serverSettings = data.values || {};
    el.settingsPath.textContent = data.config_path ? `設定ファイル: ${data.config_path}` : "";
    renderSettingsSchema();
  }

  function resizeCanvasToDisplaySize(canvas) {
    const rect = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    const w = Math.max(1, Math.round(rect.width * dpr));
    const h = Math.max(1, Math.round(rect.height * dpr));
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    return { width: rect.width, height: rect.height, dpr };
  }

  function drawSkeletonView() {
    const canvas = el.skeletonCanvas;
    const { width, height, dpr } = resizeCanvasToDisplaySize(canvas);
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, width, height);

    const payload = state.payload;
    const snap = payload ? payload.snapshot : null;
    if (!snap) {
      ctx.fillStyle = "#93a3bc";
      ctx.font = "14px sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("テレメトリ待機中...", width / 2, height / 2);
      return;
    }

    const frame = buildCoordFrame(snap);
    if (state.viewMode === "ortho") {
      drawOrthoViews(ctx, width, height, snap, frame);
    } else {
      draw3dView(ctx, width, height, snap, frame);
    }

    if (!snap.hmd_valid) {
      ctx.fillStyle = "rgba(12, 16, 23, 0.72)";
      ctx.fillRect(14, 14, 230, 34);
      ctx.strokeStyle = "#f87171";
      ctx.strokeRect(14, 14, 230, 34);
      ctx.fillStyle = "#fca5a5";
      ctx.font = "bold 12px sans-serif";
      ctx.textAlign = "left";
      ctx.fillText("HMD 追跡喪失 / 待機中", 26, 35);
    }
  }

  function project3D(pt, cam, width, height) {
    const center = [0, 0.25, 0.70];
    const rel = vSub(pt, center);
    const cy = Math.cos(cam.yaw);
    const sy = Math.sin(cam.yaw);
    const cp = Math.cos(cam.pitch);
    const sp = Math.sin(cam.pitch);

    const x1 = rel[0] * cy - rel[2] * sy;
    const z1 = rel[0] * sy + rel[2] * cy;
    const y2 = rel[1] * cp - z1 * sp;
    const z2 = rel[1] * sp + z1 * cp + cam.dist;

    if (z2 <= 0.15)
      return null;
    const f = Math.min(width, height) * 0.92;
    return [width / 2 + (x1 * f) / z2, height / 2 - (y2 * f) / z2, z2];
  }

  function drawLine3D(ctx, cam, w, h, a, b, color, lineWidth = 2, dash = []) {
    const pa = project3D(a, cam, w, h);
    const pb = project3D(b, cam, w, h);
    if (!pa || !pb)
      return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = lineWidth;
    ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(pa[0], pa[1]);
    ctx.lineTo(pb[0], pb[1]);
    ctx.stroke();
    ctx.restore();
  }

  function drawPoint3D(ctx, cam, w, h, p, radius, color, label) {
    const pp = project3D(p, cam, w, h);
    if (!pp)
      return;
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(pp[0], pp[1], radius, 0, Math.PI * 2);
    ctx.fill();
    if (label) {
      ctx.fillStyle = "#cbd5e1";
      ctx.font = "10px monospace";
      ctx.textAlign = "left";
      ctx.fillText(label, pp[0] + radius + 3, pp[1] + 3);
    }
  }

  function draw3dView(ctx, w, h, snap, frame) {
    const cam = state.camera;

    // Floor grid (x: -0.9..0.9, z: -0.4..2.0)
    for (let x = -0.8; x <= 0.81; x += 0.4)
      drawLine3D(ctx, cam, w, h, [x, 0, -0.4], [x, 0, 2.0], "rgba(148,163,184,0.12)", 1);
    for (let z = -0.4; z <= 2.01; z += 0.4)
      drawLine3D(ctx, cam, w, h, [-0.8, 0, z], [0.8, 0, z], "rgba(148,163,184,0.12)", 1);

    // Bed outline in display coordinates
    const corners = [
      [-0.48, 0, -0.95],
      [0.48, 0, -0.95],
      [0.48, 0, 1.10],
      [-0.48, 0, 1.10],
    ];
    for (let i = 0; i < 4; i++) {
      drawLine3D(ctx, cam, w, h, corners[i], corners[(i + 1) % 4],
        frame.hasBed ? "rgba(56,189,248,0.45)" : "rgba(148,163,184,0.25)", 1.5);
    }
    // Bed direction arrow (head side -> foot side around seated origin)
    drawLine3D(ctx, cam, w, h, [0, 0.005, -0.80], [0, 0.005, 1.00], "rgba(56,189,248,0.65)", 1.5, [5, 4]);
    drawPoint3D(ctx, cam, w, h, [0, 0.01, 1.05], 3, "#38bdf8", "足側 +F");
    drawLine3D(ctx, cam, w, h, [0, 0.005, 0], [0.35, 0.005, 0], "rgba(167,139,250,0.65)", 1.5);
    drawPoint3D(ctx, cam, w, h, [0.35, 0.01, 0], 2.5, "#a78bfa", "左 +L");

    const skel = snap.skeleton;
    if (skel && skel.nodes) {
      for (const [aName, bName, color] of BONES) {
        const a = toDisplayPoint(skel.nodes[aName].p, frame);
        const b = toDisplayPoint(skel.nodes[bName].p, frame);
        drawLine3D(ctx, cam, w, h, a, b, color, 4);
      }
      for (const [name] of JOINT_LABELS) {
        const pt = toDisplayPoint(skel.nodes[name].p, frame);
        const color = name.startsWith("left_") ? "#38bdf8"
          : name.startsWith("right_") ? "#fb923c" : "#34d399";
        drawPoint3D(ctx, cam, w, h, pt, name === "head" ? 5.5 : 4.2, color, name);
      }
      if (state.showAxes) {
        for (const tName of TRACKER_NODES) {
          const node = skel.nodes[tName];
          const p0 = toDisplayPoint(node.p, frame);
          const [ax, ay, az] = quatAxes(node.q);
          const s = 0.11;
          const dx = toDisplayDir(ax, frame);
          const dy = toDisplayDir(ay, frame);
          const dz = toDisplayDir(az, frame);
          drawLine3D(ctx, cam, w, h, p0, [p0[0] + dx[0] * s, p0[1] + dx[1] * s, p0[2] + dx[2] * s], "#f87171", 1.8);
          drawLine3D(ctx, cam, w, h, p0, [p0[0] + dy[0] * s, p0[1] + dy[1] * s, p0[2] + dy[2] * s], "#4ade80", 1.8);
          drawLine3D(ctx, cam, w, h, p0, [p0[0] + dz[0] * s, p0[1] + dz[1] * s, p0[2] + dz[2] * s], "#60a5fa", 1.8);
        }
      }
    }

    if (snap.input) {
      const hPos = toDisplayPoint(snap.input.head, frame);
      const hFwd = toDisplayDir(snap.input.forward, frame);
      drawLine3D(ctx, cam, w, h, hPos,
        [hPos[0] + hFwd[0] * 0.25, hPos[1] + hFwd[1] * 0.25, hPos[2] + hFwd[2] * 0.25],
        "#fbbf24", 2);
      if (state.showHands && snap.input.hands) {
        if (snap.input.hands[0])
          drawPoint3D(ctx, cam, w, h, toDisplayPoint(snap.input.hands[0], frame), 4.5, "#38bdf8", "L手");
        if (snap.input.hands[1])
          drawPoint3D(ctx, cam, w, h, toDisplayPoint(snap.input.hands[1], frame), 4.5, "#fb923c", "R手");
      }
    }

    if (state.showDebug && snap.solver) {
      drawPoint3D(ctx, cam, w, h, toDisplayPoint(snap.solver.pivot, frame), 4, "#fbbf24", "pivot");
      drawPoint3D(ctx, cam, w, h, toDisplayPoint(snap.solver.hip_base, frame), 4, "#a78bfa", "hipBase");
    }
  }

  function drawOrthoViews(ctx, w, h, snap, frame) {
    const panes = [
      { title: "上面 (L - F)", x: 0, w: w / 3, map: (p) => [p[0], -p[2]], cx: 0, cy: -0.75, scale: 145 },
      { title: "側面 (F - Y)", x: w / 3, w: w / 3, map: (p) => [p[2], -p[1]], cx: 0.75, cy: -0.45, scale: 145 },
      { title: "正面 (L - Y)", x: (2 * w) / 3, w: w / 3, map: (p) => [p[0], -p[1]], cx: 0, cy: -0.45, scale: 165 },
    ];

    for (let idx = 0; idx < panes.length; idx++) {
      const pane = panes[idx];
      ctx.save();
      ctx.beginPath();
      ctx.rect(pane.x, 0, pane.w, h);
      ctx.clip();

      if (idx > 0) {
        ctx.strokeStyle = "#273247";
        ctx.beginPath();
        ctx.moveTo(pane.x, 0);
        ctx.lineTo(pane.x, h);
        ctx.stroke();
      }

      const toPx = (p) => {
        const [u, v] = pane.map(p);
        return [pane.x + pane.w / 2 + (u - pane.cx) * pane.scale, h / 2 + (v - pane.cy) * pane.scale];
      };

      // Floor / bed baseline
      ctx.strokeStyle = "rgba(56, 189, 248, 0.35)";
      ctx.lineWidth = 1;
      if (idx === 0) {
        const a = toPx([-0.48, 0, -0.20]);
        const b = toPx([0.48, 0, 1.75]);
        ctx.strokeRect(Math.min(a[0], b[0]), Math.min(a[1], b[1]), Math.abs(b[0] - a[0]), Math.abs(b[1] - a[1]));
      } else {
        const a = toPx([-0.9, 0, -0.3]);
        const b = toPx([0.9, 0, 1.8]);
        ctx.beginPath();
        ctx.moveTo(a[0], a[1]);
        ctx.lineTo(b[0], b[1]);
        ctx.stroke();
      }

      const skel = snap.skeleton;
      if (skel && skel.nodes) {
        for (const [aName, bName, color] of BONES) {
          const pa = toPx(toDisplayPoint(skel.nodes[aName].p, frame));
          const pb = toPx(toDisplayPoint(skel.nodes[bName].p, frame));
          ctx.strokeStyle = color;
          ctx.lineWidth = 3;
          ctx.beginPath();
          ctx.moveTo(pa[0], pa[1]);
          ctx.lineTo(pb[0], pb[1]);
          ctx.stroke();
        }
        for (const [name] of JOINT_LABELS) {
          const pp = toPx(toDisplayPoint(skel.nodes[name].p, frame));
          ctx.fillStyle = name.startsWith("left_") ? "#38bdf8"
            : name.startsWith("right_") ? "#fb923c" : "#34d399";
          ctx.beginPath();
          ctx.arc(pp[0], pp[1], 3.5, 0, Math.PI * 2);
          ctx.fill();
        }
      }

      if (state.showHands && snap.input && snap.input.hands) {
        [0, 1].forEach((i) => {
          if (!snap.input.hands[i]) return;
          const pp = toPx(toDisplayPoint(snap.input.hands[i], frame));
          ctx.fillStyle = i === 0 ? "#38bdf8" : "#fb923c";
          ctx.fillRect(pp[0] - 3, pp[1] - 3, 6, 6);
        });
      }

      ctx.fillStyle = "#93a3bc";
      ctx.font = "bold 11px sans-serif";
      ctx.textAlign = "left";
      ctx.fillText(pane.title, pane.x + 10, 18);
      ctx.restore();
    }
  }

  function pushHistory(snap) {
    if (state.graphsPaused || !snap)
      return;
    const sol = snap.solver;
    state.history.push({
      headDeg: sol ? sol.head_angle_deg : 0,
      rollDeg: sol ? sol.roll * RAD2DEG : 0,
      kneeDeg: sol ? sol.knee_roll * RAD2DEG : 0,
      ankleDeg: sol ? sol.ankle_roll * RAD2DEG : 0,
      h: sol ? sol.normalized_h : 0,
      sit: sol ? sol.sit : 0,
      evNorm: sol ? Math.min(1, sol.evidence / 0.22) : 0,
      dx: sol ? (sol.lateral_x - sol.anchor_x) : 0,
      minShift: sol ? sol.minimum_shift : 0.038,
    });
    if (state.history.length > HISTORY_MAX)
      state.history.shift();
  }

  function drawLineGraph(canvas, minVal, maxVal, refs, seriesList) {
    const { width, height, dpr } = resizeCanvasToDisplaySize(canvas);
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, width, height);

    const padL = 32;
    const padR = 6;
    const padT = 8;
    const padB = 8;
    const gw = Math.max(10, width - padL - padR);
    const gh = Math.max(10, height - padT - padB);
    const yOf = (v) => padT + ((maxVal - v) / (maxVal - minVal)) * gh;

    ctx.strokeStyle = "rgba(148,163,184,0.15)";
    ctx.lineWidth = 1;
    for (const ref of refs) {
      const y = yOf(ref.v);
      ctx.save();
      ctx.strokeStyle = ref.color || "rgba(148,163,184,0.25)";
      ctx.setLineDash(ref.dash || [4, 4]);
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + gw, y);
      ctx.stroke();
      ctx.restore();
      ctx.fillStyle = "#64748b";
      ctx.font = "9px monospace";
      ctx.textAlign = "right";
      ctx.fillText(ref.label, padL - 4, y + 3);
    }

    const hist = state.history;
    if (hist.length < 2)
      return;

    for (const s of seriesList) {
      ctx.save();
      ctx.strokeStyle = s.color;
      ctx.lineWidth = s.width || 1.6;
      if (s.dash) ctx.setLineDash(s.dash);
      ctx.beginPath();
      for (let i = 0; i < hist.length; i++) {
        const x = padL + (i / (HISTORY_MAX - 1)) * gw;
        const y = Math.max(padT, Math.min(padT + gh, yOf(s.get(hist[i]))));
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.restore();
    }
  }

  function drawAllGraphs() {
    drawLineGraph(el.graphRoll, -105, 105, [
      { v: 43, label: "+43°", color: "rgba(251,191,36,0.28)" },
      { v: 0, label: "0°", color: "rgba(148,163,184,0.22)", dash: [] },
      { v: -43, label: "-43°", color: "rgba(251,191,36,0.28)" },
    ], [
      { color: "#fbbf24", get: (d) => d.headDeg },
      { color: "#34d399", get: (d) => d.rollDeg },
      { color: "#38bdf8", get: (d) => d.kneeDeg },
      { color: "#a78bfa", get: (d) => d.ankleDeg },
    ]);

    drawLineGraph(el.graphSit, 0, 1.2, [
      { v: 1.0, label: "1.0", color: "rgba(148,163,184,0.2)" },
      { v: 0.44, label: "0.44", color: "rgba(56,189,248,0.35)" },
      { v: 0.32, label: "0.32", color: "rgba(52,211,153,0.35)" },
    ], [
      { color: "#38bdf8", get: (d) => d.h },
      { color: "#34d399", get: (d) => d.sit },
      { color: "#fb923c", get: (d) => d.evNorm },
    ]);

    drawLineGraph(el.graphShift, -0.15, 0.15, [
      { v: 0.08, label: "+0.08" },
      { v: 0, label: "0.00", dash: [] },
      { v: -0.08, label: "-0.08" },
    ], [
      { color: "#fbbf24", dash: [3, 3], width: 1.2, get: (d) => d.minShift },
      { color: "#fbbf24", dash: [3, 3], width: 1.2, get: (d) => -d.minShift },
      { color: "#38bdf8", get: (d) => d.dx },
    ]);
  }

  function renderKv(container, rows) {
    container.innerHTML = "";
    for (const [k, v] of rows) {
      const dt = document.createElement("dt");
      dt.textContent = k;
      const dd = document.createElement("dd");
      dd.textContent = v;
      container.append(dt, dd);
    }
  }

  function updateDiagnostics(snap) {
    if (!snap)
      return;
    const sol = snap.solver;
    if (sol) {
      renderKv(el.diagSolver, [
        ["normalized h", sol.normalized_h.toFixed(3)],
        ["head angle", `${sol.head_angle_deg.toFixed(1)}°`],
        ["body / knee / ankle", `${(sol.roll * RAD2DEG).toFixed(1)}° / ${(sol.knee_roll * RAD2DEG).toFixed(1)}° / ${(sol.ankle_roll * RAD2DEG).toFixed(1)}°`],
        ["side / obs / cand", `${sol.side} / ${sol.observed_side} / ${sol.candidate_side}`],
        ["x / anchor", `${sol.lateral_x.toFixed(3)} / ${sol.anchor_x.toFixed(3)} m`],
        ["minShift / handSup", `${sol.minimum_shift.toFixed(3)} m / ${sol.hand_supports ? "有" : "無"}`],
        ["evidence", `${sol.evidence.toFixed(3)} / 0.220 s`],
        ["sitting / sit", `${sol.sitting ? "YES" : "NO"} / ${sol.sit.toFixed(3)}`],
      ]);
    } else {
      renderKv(el.diagSolver, [["状態", snap.aligned ? "較正・待機" : "未較正 (長座較正待ち)"]]);
    }

    const frame = buildCoordFrame(snap);
    el.diagJoints.innerHTML = "";
    if (snap.skeleton && snap.skeleton.nodes) {
      for (const [key, label] of JOINT_LABELS) {
        const pt = toDisplayPoint(snap.skeleton.nodes[key].p, frame);
        const row = document.createElement("div");
        row.className = "joint-row";
        const nm = document.createElement("span");
        nm.className = "joint-name";
        nm.textContent = label;
        const val = document.createElement("span");
        val.textContent = `${pt[0].toFixed(3)}, ${pt[1].toFixed(3)}, ${pt[2].toFixed(3)}`;
        row.append(nm, val);
        el.diagJoints.appendChild(row);
      }
    }

    const c = snap.counters || {};
    const step = c.max_step_m || [0, 0, 0];
    renderKv(el.diagCounters, [
      ["姿勢 / モード", `${POSTURE_LABELS[snap.posture] || snap.posture} (${snap.mode})`],
      ["サンプル / HMD欠測", `${c.samples ?? 0} / ${c.lost_head ?? 0}`],
      ["左手 / 右手 欠測", `${c.missing_left ?? 0} / ${c.missing_right ?? 0}`],
      ["送信失敗 (unsent)", String(c.unsent ?? 0)],
      ["最大移動 (腰/膝/足)", `${(step[0] * 1000).toFixed(1)} / ${(step[1] * 1000).toFixed(1)} / ${(step[2] * 1000).toFixed(1)} mm`],
      ["Universe / Ref", `${snap.universe} / ${snap.overlay_reference}`],
    ]);
  }

  function updateHeaderAndSim(payload) {
    const snap = payload.snapshot;
    document.querySelectorAll(".source-switch .seg-btn").forEach((btn) => {
      btn.classList.toggle("active", btn.dataset.source === payload.source_preference);
    });

    el.badgeLive.className = `badge ${payload.live_connected ? "badge-ok" : "badge-muted"}`;
    el.badgeLive.textContent = payload.live_connected ? "実機: 接続中" : "実機: 未起動";

    if (snap) {
      const backendTag = snap.backend === "openxr_osc" ? "LIVE (OpenXR/OSC)"
        : snap.backend === "openvr_driver" ? "LIVE (OpenVR)"
        : "SIMULATOR";
      el.viewerSourceLabel.textContent = `SOURCE: ${backendTag}`;
      if (snap.source === "live") {
        if (snap.backend === "openxr_osc") {
          el.badgeDriver.className = `badge ${snap.driver_connected ? "badge-ok" : "badge-warn"}`;
          el.badgeDriver.textContent = snap.driver_connected
            ? `OSC送信: ${snap.output_target || "OK"}`
            : "OSC: 待機中";
        } else {
          el.badgeDriver.className = `badge ${snap.driver_connected ? "badge-ok" : "badge-warn"}`;
          el.badgeDriver.textContent = snap.driver_connected ? "ドライバー: 接続中" : "ドライバー: 待機中";
        }
      } else {
        el.badgeDriver.className = "badge badge-info";
        el.badgeDriver.textContent = "出力: シミュレーター";
      }

      el.badgePosture.className = `badge ${snap.hmd_valid ? "badge-info" : "badge-danger"}`;
      el.badgePosture.textContent = `姿勢: ${POSTURE_LABELS[snap.posture] || snap.posture}`;
      el.badgeHz.textContent = `${Number(snap.hz || 0).toFixed(1)} Hz`;

      if (snap.recovery_active) {
        el.badgeRecovery.className = "badge badge-warn";
        el.badgeRecovery.textContent = `復帰補間 ${Math.round(snap.recovery_progress * 100)}%`;
      } else {
        el.badgeRecovery.className = "badge badge-muted hidden";
      }
    } else {
      el.viewerSourceLabel.textContent = payload.source_preference === "live"
        ? "SOURCE: LIVE (未接続)" : "SOURCE: ---";
      el.badgeDriver.className = "badge badge-muted";
      el.badgeDriver.textContent = "ドライバー: 未接続";
      el.badgePosture.className = "badge badge-muted";
      el.badgePosture.textContent = "姿勢: ---";
      el.badgeHz.textContent = "0.0 Hz";
      el.badgeRecovery.className = "badge badge-muted hidden";
    }

    const sim = payload.simulator;
    if (!sim)
      return;
    if (!state.scenariosLoaded && Array.isArray(sim.scenarios)) {
      el.simScenarioSelect.innerHTML = "";
      for (const sc of sim.scenarios) {
        const o = document.createElement("option");
        o.value = sc.id;
        o.textContent = `${sc.label} (${sc.duration_s}s)`;
        o.dataset.desc = sc.description;
        el.simScenarioSelect.appendChild(o);
      }
      state.scenariosLoaded = true;
    }

    document.querySelectorAll("#sim-mode-group .tool-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.simMode === sim.control_mode);
    });
    const isScenario = sim.control_mode === "scenario";
    el.simScenarioPane.classList.toggle("hidden", !isScenario);
    el.simManualPane.classList.toggle("hidden", isScenario);

    el.simScenarioSelect.value = sim.scenario_id;
    const activeOpt = el.simScenarioSelect.selectedOptions[0];
    el.simScenarioDesc.textContent = activeOpt ? (activeOpt.dataset.desc || "") : "";

    el.simPlayBtn.textContent = sim.playing ? "一時停止" : "再生";
    el.simLoop.checked = Boolean(sim.loop);
    el.simSpeed.value = String(sim.speed);
    el.simSeek.max = String(sim.duration_s);
    if (!state.activeNumberKeys.has("sim-seek"))
      el.simSeek.value = String(sim.time_s);
    el.simTimeLabel.textContent = `${Number(sim.time_s).toFixed(1)}s / ${Number(sim.duration_s).toFixed(1)}s`;

    const m = sim.manual || {};
    const setManualSlider = (id, inputEl, valEl, val, fmt) => {
      if (!state.activeNumberKeys.has(id))
        inputEl.value = String(val);
      valEl.textContent = fmt(val);
    };
    setManualSlider("man-angle", el.manAngle, el.valManAngle, m.head_angle_deg ?? 0, (v) => `${Math.round(v)}°`);
    setManualSlider("man-x", el.manX, el.valManX, m.head_x ?? 0, (v) => `${Number(v).toFixed(3)} m`);
    setManualSlider("man-y", el.manY, el.valManY, m.head_y ?? 0.18, (v) => `${Number(v).toFixed(2)} m`);
    setManualSlider("man-z", el.manZ, el.valManZ, m.head_z ?? 0, (v) => `${Number(v).toFixed(2)} m`);
    setManualSlider("man-handx", el.manHandX, el.valManHandX, m.hand_shift_x ?? 0, (v) => `${Number(v).toFixed(3)} m`);
    setManualSlider("man-ltrig", el.manLTrig, el.valManLTrig, m.left_trigger_value ?? 0, (v) => Number(v).toFixed(2));
    setManualSlider("man-rtrig", el.manRTrig, el.valManRTrig, m.right_trigger_value ?? 0, (v) => Number(v).toFixed(2));
    el.manNeckArc.checked = Boolean(m.neck_arc);
    el.manLeftHand.checked = Boolean(m.left_hand_tracked);
    el.manRightHand.checked = Boolean(m.right_hand_tracked);
    el.manLost.checked = Boolean(m.tracking_lost);
  }

  function showCalError(msg) {
    if (!msg) {
      el.calError.classList.add("hidden");
      el.calError.textContent = "";
    } else {
      el.calError.textContent = msg;
      el.calError.classList.remove("hidden");
    }
  }

  function updateCalibrationPanel(payload) {
    const snap = payload ? payload.snapshot : null;
    const cal = snap && snap.calibration ? snap.calibration : null;
    const isSim = payload && payload.active_source === "simulator";
    el.btnCalSimLog.classList.toggle("hidden", !isSim);

    const thresh = Number(state.serverSettings.cal_trigger_threshold ?? 0.15);
    const threshPct = `${Math.max(0, Math.min(100, thresh * 100))}%`;
    el.trigLeftThresh.style.left = threshPct;
    el.trigRightThresh.style.left = threshPct;

    if (!cal) {
      el.calStateBadge.className = "badge badge-muted";
      el.calStateBadge.textContent = "未接続";
      renderKv(el.calKv, [["状態", "テレメトリ待機中"]]);
      el.calEvents.innerHTML = "";
      return;
    }

    const [stLabel, stCls] = CAL_STATE_LABELS[cal.state] || [cal.state, "badge-muted"];
    el.calStateBadge.className = `badge ${stCls}`;
    el.calStateBadge.textContent = stLabel;

    const updateMeter = (barEl, flagsEl, trig) => {
      const val = trig && trig.connected ? Number(trig.value || 0) : 0;
      barEl.style.width = `${Math.max(0, Math.min(100, val * 100))}%`;
      barEl.className = "trigger-bar"
        + (trig && trig.clicked ? " clicked" : trig && trig.touched ? " touched" : "");
      if (!trig || !trig.connected) {
        flagsEl.textContent = "未接続";
      } else {
        const flags = (trig.touched ? "T" : "-") + (trig.clicked ? "C" : "-");
        flagsEl.textContent = `${val.toFixed(2)} ${flags}`;
      }
    };
    const trigs = cal.triggers || [];
    updateMeter(el.trigLeftBar, el.trigLeftFlags, trigs[0]);
    updateMeter(el.trigRightBar, el.trigRightFlags, trigs[1]);

    const timerText = cal.state === "armed"
      ? `Arm残り ${Number(cal.arm_remaining_s || 0).toFixed(1)} s`
      : cal.state === "holding"
        ? `保持 ${Number(cal.hold_elapsed_s || 0).toFixed(1)}s / 残り ${Number(cal.hold_remaining_s || 0).toFixed(1)}s`
        : cal.state === "release_grace"
          ? `猶予残り ${Math.round(cal.grace_remaining_ms || 0)} ms`
          : "-";

    renderKv(el.calKv, [
      ["タイマー", timerText],
      ["保存テンプレート", cal.template_loaded ? "保存済み" : "未保存 (組み込み使用)"],
      ["保持入力 / 離し待ち", `${cal.hold_input_active ? "ON" : "OFF"} / ${cal.waiting_for_release || cal.locked_until_release ? "離し待ち" : "準備OK"}`],
      ["VRChat / ログ", `${cal.vrchat_active ? "起動中" : "未検出"} / ${cal.vrchat_log_file || "-"}`],
      ["直近ログ / 理由", `${cal.last_vrchat_log_event || "-"} / ${cal.last_transition_reason || "-"}`],
    ]);

    el.calEvents.innerHTML = "";
    const events = (cal.events || []).slice(-6).reverse();
    for (const ev of events) {
      const div = document.createElement("div");
      const t = ev.timestamp_ms ? new Date(ev.timestamp_ms).toLocaleTimeString("ja-JP", { hour12: false }) : "";
      div.textContent = `${t} ${ev.from} -> ${ev.to} (${ev.reason})`;
      el.calEvents.appendChild(div);
    }
  }

  function handleStatePayload(payload) {
    state.payload = payload;
    if (payload.snapshot && payload.snapshot.settings) {
      applyServerSettings(payload.snapshot.settings);
    }
    updateHeaderAndSim(payload);
    updateCalibrationPanel(payload);
    pushHistory(payload.snapshot);
    drawSkeletonView();
    drawAllGraphs();
    updateDiagnostics(payload.snapshot);
  }

  function bindEvents() {
    document.querySelectorAll(".source-switch .seg-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        postJson("/api/simulator", { source_preference: btn.dataset.source }).catch(console.error);
      });
    });

    document.querySelectorAll("#view-mode-group .tool-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        state.viewMode = btn.dataset.view;
        document.querySelectorAll("#view-mode-group .tool-btn").forEach((b) =>
          b.classList.toggle("active", b === btn));
        drawSkeletonView();
      });
    });

    document.querySelectorAll("#coord-mode-group .tool-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        state.coordMode = btn.dataset.coord;
        document.querySelectorAll("#coord-mode-group .tool-btn").forEach((b) =>
          b.classList.toggle("active", b === btn));
        drawSkeletonView();
        if (state.payload) updateDiagnostics(state.payload.snapshot);
      });
    });

    document.querySelectorAll("#camera-presets .tool-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        const p = btn.dataset.preset;
        if (p === "iso") state.camera = { yaw: 0.72, pitch: 0.48, dist: 2.35 };
        else if (p === "top") state.camera = { yaw: 0.0, pitch: 1.52, dist: 2.4 };
        else if (p === "side") state.camera = { yaw: 1.57, pitch: 0.08, dist: 2.3 };
        else if (p === "front") state.camera = { yaw: 0.0, pitch: 0.14, dist: 2.1 };
        drawSkeletonView();
      });
    });

    document.getElementById("opt-axes").addEventListener("change", (e) => {
      state.showAxes = e.target.checked;
      drawSkeletonView();
    });
    document.getElementById("opt-hands").addEventListener("change", (e) => {
      state.showHands = e.target.checked;
      drawSkeletonView();
    });
    document.getElementById("opt-debug").addEventListener("change", (e) => {
      state.showDebug = e.target.checked;
      drawSkeletonView();
    });

    el.skeletonCanvas.addEventListener("pointerdown", (e) => {
      state.dragging = true;
      state.lastPointer = { x: e.clientX, y: e.clientY };
      el.skeletonCanvas.setPointerCapture(e.pointerId);
    });
    el.skeletonCanvas.addEventListener("pointermove", (e) => {
      if (!state.dragging || state.viewMode !== "3d")
        return;
      const dx = e.clientX - state.lastPointer.x;
      const dy = e.clientY - state.lastPointer.y;
      state.lastPointer = { x: e.clientX, y: e.clientY };
      state.camera.yaw -= dx * 0.008;
      state.camera.pitch = Math.max(-1.45, Math.min(1.55, state.camera.pitch + dy * 0.008));
      drawSkeletonView();
    });
    el.skeletonCanvas.addEventListener("pointerup", () => { state.dragging = false; });
    el.skeletonCanvas.addEventListener("wheel", (e) => {
      if (state.viewMode !== "3d")
        return;
      e.preventDefault();
      state.camera.dist = Math.max(0.8, Math.min(5.0, state.camera.dist * (1 + e.deltaY * 0.001)));
      drawSkeletonView();
    }, { passive: false });

    el.btnGraphPause.addEventListener("click", () => {
      state.graphsPaused = !state.graphsPaused;
      el.btnGraphPause.classList.toggle("active", state.graphsPaused);
      el.btnGraphPause.textContent = state.graphsPaused ? "グラフ再開" : "グラフ一時停止";
    });
    el.btnGraphClear.addEventListener("click", () => {
      state.history = [];
      drawAllGraphs();
    });

    document.querySelectorAll("#sim-mode-group .tool-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        postJson("/api/simulator", { control_mode: btn.dataset.simMode }).catch(console.error);
      });
    });
    el.simScenarioSelect.addEventListener("change", () => {
      postJson("/api/simulator", { scenario_id: el.simScenarioSelect.value }).catch(console.error);
    });
    el.simPlayBtn.addEventListener("click", () => {
      postJson("/api/simulator", { action: "toggle_play" }).catch(console.error);
    });
    el.simStepBtn.addEventListener("click", () => {
      postJson("/api/simulator", { action: "step" }).catch(console.error);
    });
    el.simResetBtn.addEventListener("click", () => {
      postJson("/api/simulator", { action: "reset" }).catch(console.error);
    });
    el.simLoop.addEventListener("change", () => {
      postJson("/api/simulator", { loop: el.simLoop.checked }).catch(console.error);
    });
    el.simSpeed.addEventListener("change", () => {
      postJson("/api/simulator", { speed: parseFloat(el.simSpeed.value) }).catch(console.error);
    });
    el.simSeek.addEventListener("pointerdown", () => state.activeNumberKeys.add("sim-seek"));
    el.simSeek.addEventListener("pointerup", () => state.activeNumberKeys.delete("sim-seek"));
    el.simSeek.addEventListener("input", () => {
      postJson("/api/simulator", { seek_s: parseFloat(el.simSeek.value) }).catch(console.error);
    });
    el.simSeek.addEventListener("change", () => {
      state.activeNumberKeys.delete("sim-seek");
      postJson("/api/simulator", { seek_s: parseFloat(el.simSeek.value) }).catch(console.error);
    });

    const sendManualPatch = (patch) => {
      postJson("/api/simulator", { control_mode: "manual", manual: patch }).catch(console.error);
    };
    const bindManualRange = (id, inputEl, key) => {
      inputEl.addEventListener("pointerdown", () => state.activeNumberKeys.add(id));
      inputEl.addEventListener("pointerup", () => state.activeNumberKeys.delete(id));
      inputEl.addEventListener("input", () => sendManualPatch({ [key]: parseFloat(inputEl.value) }));
      inputEl.addEventListener("change", () => {
        state.activeNumberKeys.delete(id);
        sendManualPatch({ [key]: parseFloat(inputEl.value) });
      });
    };
    bindManualRange("man-angle", el.manAngle, "head_angle_deg");
    bindManualRange("man-x", el.manX, "head_x");
    bindManualRange("man-y", el.manY, "head_y");
    bindManualRange("man-z", el.manZ, "head_z");
    bindManualRange("man-handx", el.manHandX, "hand_shift_x");
    const bindManualTrigRange = (id, inputEl, valKey, touchKey, clickKey) => {
      inputEl.addEventListener("pointerdown", () => state.activeNumberKeys.add(id));
      inputEl.addEventListener("pointerup", () => state.activeNumberKeys.delete(id));
      const send = () => {
        const v = parseFloat(inputEl.value);
        sendManualPatch({ [valKey]: v, [touchKey]: v > 0.01, [clickKey]: v >= 0.95 });
      };
      inputEl.addEventListener("input", send);
      inputEl.addEventListener("change", () => {
        state.activeNumberKeys.delete(id);
        send();
      });
    };
    bindManualTrigRange("man-ltrig", el.manLTrig, "left_trigger_value", "left_trigger_touch", "left_trigger_click");
    bindManualTrigRange("man-rtrig", el.manRTrig, "right_trigger_value", "right_trigger_touch", "right_trigger_click");

    document.querySelectorAll("[data-quick-trig]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const k = btn.dataset.quickTrig;
        const map = {
          release: { left_trigger_touch: false, left_trigger_value: 0, left_trigger_click: false, right_trigger_touch: false, right_trigger_value: 0, right_trigger_click: false },
          touch: { left_trigger_touch: true, left_trigger_value: 0, left_trigger_click: false, right_trigger_touch: true, right_trigger_value: 0, right_trigger_click: false },
          shallow: { left_trigger_touch: true, left_trigger_value: 0.25, left_trigger_click: false, right_trigger_touch: true, right_trigger_value: 0.25, right_trigger_click: false },
          deep: { left_trigger_touch: true, left_trigger_value: 1.0, left_trigger_click: true, right_trigger_touch: true, right_trigger_value: 1.0, right_trigger_click: true },
        };
        sendManualPatch(map[k]);
      });
    });

    const sendCalAction = async (action) => {
      try {
        showCalError("");
        await postJson("/api/calibration", { action });
      } catch (err) {
        showCalError(err.message);
      }
    };
    el.btnCalArm.addEventListener("click", () => sendCalAction("arm"));
    el.btnCalCancel.addEventListener("click", () => sendCalAction("cancel"));
    el.btnCalSavePose.addEventListener("click", () => sendCalAction("capture_pose"));
    el.btnCalClearPose.addEventListener("click", () => sendCalAction("clear_pose"));
    el.btnCalSimLog.addEventListener("click", () => sendCalAction("simulate_vrchat_log"));

    el.manNeckArc.addEventListener("change", () => sendManualPatch({ neck_arc: el.manNeckArc.checked }));
    el.manLeftHand.addEventListener("change", () => sendManualPatch({ left_hand_tracked: el.manLeftHand.checked }));
    el.manRightHand.addEventListener("change", () => sendManualPatch({ right_hand_tracked: el.manRightHand.checked }));
    el.manLost.addEventListener("change", () => sendManualPatch({ tracking_lost: el.manLost.checked }));

    document.querySelectorAll("[data-quick-pose]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const k = btn.dataset.quickPose;
        const presets = {
          supine: { head_angle_deg: 0, head_x: 0, head_y: 0.18, head_z: 0, hand_shift_x: 0, tracking_lost: false },
          left: { head_angle_deg: 79, head_x: 0.125, head_y: 0.18, head_z: 0, hand_shift_x: 0.08, tracking_lost: false },
          right: { head_angle_deg: -79, head_x: -0.125, head_y: 0.18, head_z: 0, hand_shift_x: -0.08, tracking_lost: false },
          sit: { head_angle_deg: 0, head_x: 0, head_y: 0.80, head_z: 0.51, hand_shift_x: 0, tracking_lost: false },
        };
        sendManualPatch(presets[k]);
      });
    });

    el.btnApplyRecal.addEventListener("click", async () => {
      if (Object.keys(state.recalDraft).length === 0)
        return;
      try {
        showSettingsError("");
        const res = await postJson("/api/settings", { values: state.recalDraft });
        state.recalDraft = {};
        applyServerSettings(res.values);
      } catch (err) {
        showSettingsError(err.message);
      }
    });
    el.btnDiscardRecal.addEventListener("click", () => {
      state.recalDraft = {};
      showSettingsError("");
      syncSettingControls();
    });
    el.btnResetAll.addEventListener("click", async () => {
      try {
        showSettingsError("");
        state.recalDraft = {};
        const res = await postJson("/api/settings/reset", {});
        applyServerSettings(res.values);
      } catch (err) {
        showSettingsError(err.message);
      }
    });

    window.addEventListener("resize", () => {
      drawSkeletonView();
      drawAllGraphs();
    });
  }

  function connectStream() {
    const es = new EventSource("/api/stream");
    es.onopen = () => {
      el.badgeSse.className = "badge badge-ok";
      el.badgeSse.textContent = "SSE: 接続中";
    };
    es.onmessage = (ev) => {
      try {
        handleStatePayload(JSON.parse(ev.data));
      } catch (err) {
        console.error("Failed to parse SSE state:", err);
      }
    };
    es.onerror = () => {
      el.badgeSse.className = "badge badge-warn";
      el.badgeSse.textContent = "SSE: 再接続中";
    };
  }

  async function init() {
    bindEvents();
    await loadSettingsSchema();
    const initial = await fetch("/api/state").then((r) => r.json()).catch(() => null);
    if (initial) handleStatePayload(initial);
    connectStream();
  }

  init().catch(console.error);
})();
