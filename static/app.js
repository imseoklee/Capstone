"use strict";

// ---------------------------------------------------------------------------
// 상태
// ---------------------------------------------------------------------------
let cfg = null;
let experiments = {};          // {project: {label: {...}}}

// 체크 "순서"가 곧 실행 순서다. Set 이나 DOM 순회로는 순서를 복원할 수 없으므로
// 배열 하나를 단일 진실로 둔다. 체크 → push, 해제 → splice.
const checkedOrder = [];

const kpiSelection = {};       // {blockIndex: label}
let logStream = "planner";
let logOffset = 0;
let lastRunId = null;
let currentRun = null;
let lastStatus = null;

const $ = (id) => document.getElementById(id);
const fmtSec = (s) => {
  if (s == null || !isFinite(s)) return "—";
  s = Math.round(s);
  const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60);
  return h ? `${h}시간 ${m}분` : (m ? `${m}분 ${s % 60}초` : `${s}초`);
};

async function api(path, opts) {
  const res = await fetch(path, opts);
  const data = await res.json().catch(() => ({ error: "응답을 읽을 수 없습니다." }));
  if (!res.ok) throw new Error(data.error || `HTTP ${res.status}`);
  return data;
}
const post = (path, body) => api(path, {
  method: "POST",
  headers: { "Content-Type": "application/json" },
  body: JSON.stringify(body || {}),
});

const token = (line) => cfg.order_token.replace("{L}", line);
const display = (line) => cfg.display_token.replace("{L}", line);
const lineOf = (tok) => { const p = String(tok).split("_"); return p[p.length - 2]; };

// ---------------------------------------------------------------------------
// 옵션 행 (체크박스 한 줄) — 주문 격자와 KPI 블록이 함께 쓴다
// ---------------------------------------------------------------------------
function optionRow(labelText, opts) {
  const row = document.createElement("label");
  row.className = "opt";
  const input = document.createElement("input");
  input.type = "checkbox";
  const box = document.createElement("span");
  box.className = "box";
  const text = document.createElement("span");
  text.className = "label";
  text.textContent = labelText;
  row.append(input, box, text);
  if (opts && opts.sub) {
    const sub = document.createElement("span");
    sub.className = "sub";
    sub.textContent = opts.sub;
    row.append(sub);
  }
  const seq = document.createElement("span");
  seq.className = "seq";
  seq.hidden = true;
  row.append(seq);
  return { row, input, seq };
}

// ---------------------------------------------------------------------------
// 1) 주문 격자
// ---------------------------------------------------------------------------
const orderRows = {};

function buildOrderGrid() {
  const grid = $("order-grid");
  grid.innerHTML = "";
  // 좌열 A–F, 우열 G–L. grid 는 행 우선이므로 두 열을 번갈아 넣는다.
  const half = Math.ceil(cfg.lines.length / 2);
  const left = cfg.lines.slice(0, half), right = cfg.lines.slice(half);
  for (let i = 0; i < half; i++) {
    for (const line of [left[i], right[i]]) {
      if (!line) continue;
      const { row, input, seq } = optionRow(display(line));
      input.addEventListener("change", () => toggleOrder(line, input.checked));
      grid.append(row);
      orderRows[line] = { input, seq };
    }
  }

  const sel = $("prefix-n");
  sel.innerHTML = '<option value="">선택…</option>';
  for (let n = 1; n <= cfg.prefix_sequence.length; n++) {
    const opt = document.createElement("option");
    opt.value = String(n);
    opt.textContent = `${n}개 (${cfg.prefix_sequence.slice(0, n).join(" → ")})`;
    sel.append(opt);
  }
  sel.addEventListener("change", () => {
    if (!sel.value) return;
    setOrders(cfg.prefix_sequence.slice(0, Number(sel.value)).map(token));
    sel.value = "";
  });
  $("clear-orders").addEventListener("click", () => setOrders([]));
}

function toggleOrder(line, checked) {
  const tok = token(line);
  const at = checkedOrder.indexOf(tok);
  if (checked && at < 0) checkedOrder.push(tok);
  if (!checked && at >= 0) checkedOrder.splice(at, 1);
  renderOrders();
}

function setOrders(tokens) {
  checkedOrder.length = 0;
  tokens.forEach((t) => checkedOrder.push(t));
  renderOrders();
}

function renderOrders() {
  for (const [line, ref] of Object.entries(orderRows)) {
    const at = checkedOrder.indexOf(token(line));
    ref.input.checked = at >= 0;
    ref.seq.hidden = at < 0;
    ref.seq.textContent = at + 1;
  }
  refreshPreview();
}

// ---------------------------------------------------------------------------
// 2) 적용될 순서 미리보기
// ---------------------------------------------------------------------------
let previewTimer = null;

function refreshPreview() {
  const chain = $("order-chain");
  chain.innerHTML = "";
  if (!checkedOrder.length) {
    chain.innerHTML = '<span class="muted">주문을 선택하세요.</span>';
    $("order-meta").textContent = "";
    $("order-warn").hidden = true;
    updateLaunchNote(null);
    return;
  }
  checkedOrder.forEach((tok, i) => {
    if (i) {
      const arrow = document.createElement("span");
      arrow.className = "arrow";
      arrow.textContent = "➡";
      chain.append(arrow);
    }
    const item = document.createElement("span");
    item.className = "item";
    item.textContent = display(lineOf(tok));
    chain.append(item);
  });

  // 서버가 라벨·타임아웃·기존 회차 수를 계산한다 (클라이언트와 규칙이 어긋나지 않게).
  clearTimeout(previewTimer);
  previewTimer = setTimeout(async () => {
    const project = currentProjectGuess();
    try {
      const p = await post("/api/orders/preview", { orders: checkedOrder, project });
      $("order-meta").textContent =
        `결과 폴더: ${p.label}_Result  (${cfg.projects[project].title} 기준 기존 ${p.existing_trials} 회차)`;
      const warn = $("order-warn");
      warn.hidden = p.is_prefix;
      warn.textContent = p.is_prefix ? "" :
        "이 순서는 prefix 설계가 아니므로 아래 '다중 주문 KPI' 창에 나타나지 않습니다. " +
        "주문 수 효과와 라인 효과를 분리하려면 'prefix 순서로 채우기'를 쓰세요.";
      if (!$("timeout").dataset.manual) $("timeout").value = p.trial_timeout_sec;
      updateLaunchNote(p);
    } catch (e) { $("order-meta").textContent = String(e.message || e); }
  }, 120);
}

// 미리보기의 "기존 회차"는 버전에 따라 다르다. 마지막으로 누른 실행 버튼의 버전을
// 기준으로 삼되, 아직 없으면 협업을 기본으로 본다.
let lastProject = "collab";
const currentProjectGuess = () => lastProject;

function updateLaunchNote(preview) {
  const n = checkedOrder.length;
  const repeat = Number($("repeat").value) || 1;
  if (!n) { $("cost-estimate").textContent = ""; $("launch-note").textContent = ""; return; }
  // RTF 0.27 기준 대략값. 실측 1주문 ≈ sim 182 s.
  const perTrialWall = (n * cfg.defaults.sim_sec_per_order) / 0.27;
  $("cost-estimate").textContent =
    `예상 ${fmtSec(perTrialWall)}/회 × ${repeat}회 ≈ ${fmtSec(perTrialWall * repeat)}`;
  const timeout = Number($("timeout").value) || (preview && preview.trial_timeout_sec) || 0;
  $("launch-note").textContent = timeout && timeout < perTrialWall * 1.2
    ? `⚠ 회차 타임아웃 ${timeout}초가 예상 소요보다 짧습니다 — 정상 진행 중인 회차가 FAILED 로 기록될 수 있습니다.`
    : "";
}

// ---------------------------------------------------------------------------
// 3) 실행 / 중지
// ---------------------------------------------------------------------------
function bindLaunch() {
  document.querySelectorAll(".run-btn").forEach((btn) => {
    if (btn.dataset.mode === "gui" && !cfg.display_available) {
      btn.disabled = true;
      btn.title = "DISPLAY 가 없어 GUI 모드를 쓸 수 없습니다 (headless 로 실행하세요).";
    }
    btn.addEventListener("click", async () => {
      lastProject = btn.dataset.project;
      if (!checkedOrder.length) { alert("주문을 하나 이상 선택하세요."); return; }
      const label = checkedOrder.map((t) => lineOf(t)).join(" → ");
      if (!confirm(`${cfg.projects[btn.dataset.project].title} · ${btn.dataset.mode}\n` +
                   `주문 ${checkedOrder.length}개: ${label}\n` +
                   `반복 ${$("repeat").value}회\n\n실행할까요?`)) return;
      document.querySelectorAll(".run-btn").forEach((b) => (b.disabled = true));
      try {
        await post("/api/run/start", {
          project: btn.dataset.project,
          mode: btn.dataset.mode,
          orders: checkedOrder,
          repeat_count: Number($("repeat").value) || 1,
          trial_timeout_sec: Number($("timeout").value) || null,
          rviz: $("rviz").checked,
        });
        logOffset = 0;
        $("log-view").textContent = "";
        await tick();
      } catch (e) {
        alert("실행 실패: " + (e.message || e));
        setRunButtons(true);
      }
    });
  });

  $("stop-btn").addEventListener("click", async () => {
    if (!confirm("stop_all.sh 로 Isaac Sim / Nav2 / 플래너를 모두 중지합니다.")) return;
    $("stop-btn").disabled = true;
    try { await post("/api/run/stop"); await tick(); }
    catch (e) { alert(e.message || e); }
    finally { $("stop-btn").disabled = false; }
  });

  $("clear-btn").addEventListener("click", async () => {
    await post("/api/run/clear"); await tick();
  });

  // Isaac 만 끄는 버튼. 중지 버튼(stop_all.sh)과 달리 Nav2/플래너는 그대로 둔다.
  // 대시보드 밖에서 띄운 잔재도 잡는다 — Isaac 이 남아 있으면 다음 실행이 GPU/sim
  // 컨텍스트 충돌로 segfault 나기 때문에 정리 수단이 따로 있어야 한다.
  $("kill-isaac").addEventListener("click", async () => {
    const running = currentRun && ACTIVE.has(currentRun.status);
    if (!confirm("지금 떠 있는 Isaac Sim 을 종료합니다 (GUI · headless 모두).\n" +
                 (running ? "\n⚠ 실행 중인 실험이 있습니다. Isaac 만 끄면 Nav2 와 플래너는 계속 돌아갑니다.\n" +
                            "   전부 정리하려면 아래 '중지 (stop_all.sh)' 를 쓰세요.\n" : "") +
                 "\n진행할까요?")) return;
    const btn = $("kill-isaac");
    btn.disabled = true;
    btn.textContent = "종료 중…";
    try {
      const r = await post("/api/isaac/kill");
      $("isaac-state").textContent = r.remaining.length
        ? `종료 실패 — 남은 PID ${r.remaining.join(", ")}`
        : (r.killed.length ? `Isaac 종료됨 (PID ${r.killed.join(", ")})` : "종료할 Isaac 이 없었습니다.");
    } catch (e) {
      $("isaac-state").textContent = "종료 실패: " + (e.message || e);
    } finally {
      btn.textContent = "Isaac Sim 종료";
      await tick();
    }
  });

  // result/kpi_report.html 은 매 회차 끝날 때마다 다시 생성된다 → 긴 실행 중에도
  // 지금까지의 간트/평균을 볼 수 있다.
  $("live-kpi").addEventListener("click", () => {
    const run = currentRun;
    if (!run) return;
    reportContext = { project: run.project, label: run.label };
    $("report-block").hidden = false;
    $("report-title").textContent = `${run.project_title} · 현재 실행 (매 회차 갱신)`;
    $("report-summary").innerHTML = "";
    $("tool-output").hidden = true;
    $("btn-compare").disabled = true;
    $("report-frame").src =
      `/report/kpi?project=${encodeURIComponent(run.project)}&label=__current__`;
    $("report-block").scrollIntoView({ behavior: "smooth", block: "start" });
  });

  $("repeat").addEventListener("input", () => updateLaunchNote(null));
  $("timeout").addEventListener("input", (e) => { e.target.dataset.manual = "1"; updateLaunchNote(null); });
  $("timeout-auto").addEventListener("click", () => {
    delete $("timeout").dataset.manual;
    refreshPreview();
  });
}

function setRunButtons(enabled) {
  document.querySelectorAll(".run-btn").forEach((b) => {
    const guiBlocked = b.dataset.mode === "gui" && !cfg.display_available;
    b.disabled = !enabled || guiBlocked;
  });
  Object.values(orderRows).forEach((r) => (r.input.disabled = !enabled));
  $("prefix-n").disabled = !enabled;
  $("clear-orders").disabled = !enabled;
}

// ---------------------------------------------------------------------------
// 4) 상태 폴링
// ---------------------------------------------------------------------------
const ACTIVE = new Set(["running", "finishing", "orphaned"]);

const STAGE_TEXT = {
  STARTING: "기동 준비", ISAAC_STARTING: "Isaac Sim 로딩",
  WAIT_CLOCK: "Isaac /clock 대기", NAV2_LAUNCHING: "Nav2 기동",
  WAIT_NAV2: "Nav2 대기", PLANNER_STARTING: "플래너 기동", TRIAL_RUNNING: "회차 진행",
  FINISHED: "완료",
};
const STATUS_TEXT = {
  running: "실행 중", finishing: "완료 — 정리하려면 중지", finished: "완료",
  aborted: "중지됨", crashed: "비정상 종료", orphaned: "고아 상태",
};

async function tick() {
  let snap;
  try { snap = await api("/api/state"); }
  catch { return; }

  const warnBox = $("warnings");
  warnBox.innerHTML = (snap.warnings || []).map((w) => `<p>${escapeHtml(w)}</p>`).join("");
  warnBox.hidden = !(snap.warnings || []).length;

  const isaac = snap.isaac || { alive: false, pids: [] };
  $("kill-isaac").disabled = !isaac.alive;
  $("isaac-state").textContent = isaac.alive
    ? `Isaac 실행 중 · PID ${isaac.pids.join(", ")}`
    : "Isaac 꺼짐";

  const run = snap.run, prog = snap.progress;
  currentRun = run;
  if (!run) {
    $("status-block").hidden = true;
    $("log-block").hidden = true;
    setRunButtons(true);
    lastStatus = null;
    return;
  }

  if (run.run_id !== lastRunId) { lastRunId = run.run_id; logOffset = 0; $("log-view").textContent = ""; buildLogTabs(run); }

  const active = ACTIVE.has(run.status);
  setRunButtons(!active);
  $("status-block").hidden = false;
  $("log-block").hidden = false;
  $("stop-btn").disabled = !active && run.status !== "orphaned";
  $("clear-btn").hidden = active;

  const dot = active ? (run.status === "running" ? "running" : "done")
    : (run.status === "finished" ? "done" : "bad");
  $("status-line").innerHTML =
    `<span class="dot ${dot}"></span>` +
    escapeHtml(`${STATUS_TEXT[run.status] || run.status} · ${run.project_title} · ` +
      `${run.mode} · 주문 ${run.order_count}개 (${run.label}) · 반복 ${run.repeat_count}회 · ` +
      `경과 ${fmtSec(prog.elapsed_sec)}`) +
    (prog.eta_wall_sec != null ? escapeHtml(` · 남은 시간 약 ${fmtSec(prog.eta_wall_sec)}`) : "");

  $("pipeline").innerHTML = ["isaac", "nav2", "planner"].map((name) => {
    const st = (run.stages || {})[name] || {};
    const cls = st.alive ? "on" : (active ? "off" : "");
    return `<span class="pill ${cls}">${name} ${st.alive ? "✓" : "✕"}</span>`;
  }).join("") + `<span class="pill">${STAGE_TEXT[prog.stage] || prog.stage}</span>`;

  const pct = Math.round(100 * prog.trials_done / Math.max(1, prog.trial_total));
  $("trial-fill").style.width = pct + "%";
  $("trial-text").textContent =
    `회차 ${prog.trials_done} / ${prog.trial_total} 완료` +
    (prog.mean_total_sec != null ? ` · 평균 ${prog.mean_total_sec.toFixed(1)}초(sim)` : "") +
    (prog.trials_failed.length ? ` · 실패 ${prog.trials_failed.length}` : "") +
    (prog.labeled_dir ? ` · ${prog.labeled_dir} 누적 ${prog.trial_offset + 1}~${prog.trial_offset + prog.trial_total}회차` : "");

  const chips = [];
  for (let i = 1; i <= prog.trial_total; i++) {
    const failed = prog.trials_failed.includes(i);
    const done = i <= prog.trials_ok && !failed;
    const now = active && i === prog.trial;
    const time = prog.trial_times[i - 1];
    chips.push(`<span class="chip ${failed ? "bad" : done ? "ok" : now ? "now" : ""}">` +
      `${failed ? "✗" : done ? "✓" : now ? "▶" : "·"}${i}` +
      `${time != null ? " " + time.toFixed(1) + "s" : ""}</span>`);
  }
  $("trial-chips").innerHTML = chips.join("");
  $("live").innerHTML = renderLive(run, prog);

  if (lastStatus && lastStatus !== run.status && !ACTIVE.has(run.status)) refreshExperiments();
  lastStatus = run.status;
}

function renderLive(run, prog) {
  const rows = [];
  for (const [key, m] of Object.entries(prog.mission || {})) {
    rows.push([key === "_" ? "미션" : `미션 ${key}`,
      `${m.status || "—"}${m.sim_time != null ? ` · sim ${m.sim_time.toFixed(1)}초` : ""}`]);
  }
  if (prog.orders_progress) {
    const op = prog.orders_progress;
    rows.push(["주문", `${op.done} / ${op.total} 완료`]);
  }
  for (const [ns, r] of Object.entries(prog.robots || {})) {
    rows.push([ns, `${r.state || "—"} / ${r.phase || "—"}` +
      (r.log_age_sec != null ? ` (${Math.round(r.log_age_sec)}초 전)` : "")]);
  }
  if (prog.status_note) rows.push(["안내", prog.status_note]);
  return "<table>" + rows.map(([a, b]) =>
    `<tr><td>${escapeHtml(a)}</td><td>${escapeHtml(b)}</td></tr>`).join("") + "</table>";
}

// ---------------------------------------------------------------------------
// 5) 로그 — 바이트 오프셋 폴링
// ---------------------------------------------------------------------------
function buildLogTabs(run) {
  const streams = [["isaac", "Isaac"], ["nav2", "Nav2"], ["planner", "Planner"],
                   ["result_log", "result_log"], ["bridge", "lift bridge"]];
  for (const ns of (cfg.projects[run.project] || {}).namespaces || []) {
    streams.push([`robot:${ns}`, ns]);
  }
  $("log-tabs").innerHTML = streams.map(([id, name]) =>
    `<button class="tab ${id === logStream ? "active" : ""}" data-stream="${id}">${name}</button>`
  ).join("");
  $("log-tabs").querySelectorAll(".tab").forEach((tab) => {
    tab.addEventListener("click", () => {
      logStream = tab.dataset.stream;
      logOffset = 0;
      $("log-view").textContent = "";
      $("log-tabs").querySelectorAll(".tab").forEach((t) =>
        t.classList.toggle("active", t === tab));
      pollLog();
    });
  });
}

async function pollLog() {
  if ($("log-block").hidden) return;
  let data;
  try { data = await api(`/api/logs?stream=${encodeURIComponent(logStream)}&offset=${logOffset}`); }
  catch { return; }
  const view = $("log-view");
  // 플래너는 기동 시 iw_hub_ros_log 를 리셋한다 → 서버가 truncated 를 알려주면 비운다.
  if (data.truncated) view.textContent = "";
  if (data.data) {
    const atBottom = view.scrollTop + view.clientHeight >= view.scrollHeight - 40;
    view.textContent += data.data;
    if (atBottom) view.scrollTop = view.scrollHeight;
  }
  logOffset = data.next_offset;
}

// ---------------------------------------------------------------------------
// 6) KPI 블록
// ---------------------------------------------------------------------------
function buildKpiBlocks() {
  const host = $("kpi-blocks");
  host.innerHTML = "";
  cfg.kpi_blocks.forEach((block, index) => {
    const section = document.createElement("section");
    section.className = "block";
    section.innerHTML =
      `<h2>${escapeHtml(block.title)}</h2>` +
      `<div class="panel"><p class="meta" style="margin-top:0">${escapeHtml(block.subtitle)}</p>` +
      `<div class="grid2" id="kpi-grid-${index}"></div>` +
      `<div class="kpi-go"><span class="arrow">➡</span>` +
      `<button type="button" class="go" id="kpi-go-${index}" disabled>클릭: 결과 보기</button></div></div>`;
    host.append(section);
    $(`kpi-go-${index}`).addEventListener("click", () => openReport(block, kpiSelection[index]));
  });
  renderKpiBlocks();
}

function kpiEntries(block) {
  // 단일 주문: 라인 A..L → 라벨 "<L>_02"
  if (block.kind === "single") {
    return cfg.lines.map((line) => ({ key: line, label: `${line}_02`, text: display(line) }));
  }
  // 다중 주문: prefix 규칙 고정. N개 → 고정 순서의 앞 N개.
  // 자유 순서로 돌린 실행은 여기 나타나지 않는다(위 미리보기에서 그렇게 안내한다).
  const out = [];
  for (let n = 2; n <= cfg.prefix_sequence.length; n++) {
    const seq = cfg.prefix_sequence.slice(0, n);
    out.push({ key: String(n), label: seq.join("_") + "_02", text: `${n}개` });
  }
  return out;
}

function renderKpiBlocks() {
  cfg.kpi_blocks.forEach((block, index) => {
    const grid = $(`kpi-grid-${index}`);
    if (!grid) return;
    grid.innerHTML = "";
    const known = experiments[block.project] || {};
    const entries = kpiEntries(block);
    const half = Math.ceil(entries.length / 2);
    const left = entries.slice(0, half), right = entries.slice(half);
    for (let i = 0; i < half; i++) {
      for (const entry of [left[i], right[i]]) {
        if (!entry) continue;
        const info = known[entry.label];
        // 폴더만 있고 회차 파일이 없는 조건이 실제로 있다(D_02 등 0회차). 폴더 존재가
        // 아니라 kpi_report.html 유무로 활성화해야 빈 리포트를 열지 않는다.
        const viewable = !!(info && info.has_kpi);
        const sub = !info ? `${entry.label} · 결과 없음`
                  : viewable ? `${entry.label} · ${info.trials}회차`
                  : `${entry.label} · 리포트 없음`;
        const { row, input } = optionRow(entry.text, { sub });
        input.disabled = !viewable;
        input.checked = kpiSelection[index] === entry.label;
        // 리포트는 한 번에 하나만 본다 → 체크박스 모양이지만 단일 선택으로 동작.
        input.addEventListener("change", () => {
          kpiSelection[index] = input.checked ? entry.label : null;
          renderKpiBlocks();
          $(`kpi-go-${index}`).disabled = !kpiSelection[index];
        });
        grid.append(row);
      }
    }
    $(`kpi-go-${index}`).disabled = !kpiSelection[index];
  });
}

async function refreshExperiments() {
  try { experiments = await api("/api/experiments"); } catch { return; }
  renderKpiBlocks();
  refreshPreview();
}

// ---------------------------------------------------------------------------
// 7) 결과 보기
// ---------------------------------------------------------------------------
let reportContext = null;

async function openReport(block, label) {
  if (!label) return;
  reportContext = { project: block.project, label };
  $("report-block").hidden = false;
  $("report-title").textContent =
    `${cfg.projects[block.project].title} · ${label}_Result`;
  $("tool-output").hidden = true;
  $("report-frame").src =
    `/report/kpi?project=${encodeURIComponent(block.project)}&label=${encodeURIComponent(label)}`;

  const both = (experiments.collab || {})[label] && (experiments.solo || {})[label];
  $("btn-compare").disabled = !both;
  $("btn-compare").title = both ? "" : "이 라벨이 양쪽 프로젝트에 모두 있어야 비교할 수 있습니다.";

  $("report-summary").innerHTML = "";
  try {
    const s = await api(`/api/experiments/summary?project=${encodeURIComponent(block.project)}` +
                        `&label=${encodeURIComponent(label)}`);
    $("report-summary").innerHTML = [
      ["회차", s.trials, "누적"],
      ["평균", s.mean_sec != null ? s.mean_sec.toFixed(1) + "초" : "—", "sim 시간 · 복귀 제외"],
      ["최소", s.times.length ? Math.min(...s.times).toFixed(1) + "초" : "—", "sim"],
      ["최대", s.times.length ? Math.max(...s.times).toFixed(1) + "초" : "—", "sim"],
    ].map(([k, v, note]) =>
      `<div class="card"><b>${escapeHtml(String(v))}</b><span>${escapeHtml(k)} · ${escapeHtml(note)}</span></div>`
    ).join("");
  } catch { /* 요약이 없어도 리포트 자체는 보여준다 */ }

  $("report-block").scrollIntoView({ behavior: "smooth", block: "start" });
}

function bindReport() {
  $("report-close").addEventListener("click", () => {
    $("report-block").hidden = true;
    $("report-frame").src = "about:blank";
  });

  $("btn-detail").addEventListener("click", async () => {
    if (!reportContext) return;
    await runTool("/api/tools/report", { label: reportContext.label }, (r) => {
      if (r.ok) $("report-frame").src =
        `/report/detail?project=${encodeURIComponent(reportContext.project)}` +
        `&label=${encodeURIComponent(reportContext.label)}`;
    });
  });

  $("btn-compare").addEventListener("click", async () => {
    if (!reportContext) return;
    await runTool("/api/compare", { label: reportContext.label }, (r) => {
      if (r.ok) $("report-frame").src =
        `/report/compare?label=${encodeURIComponent(reportContext.label)}`;
    });
  });
}

async function runTool(path, body, onDone) {
  const out = $("tool-output");
  out.hidden = false;
  out.textContent = "실행 중…";
  try {
    const r = await post(path, body);
    // stdout 을 그대로 보여준다 — '!! 비협업 회차 0개' 같은 경고가 여기 찍히는데,
    // 삼키면 비교표가 빈 채로 정상 생성되어 알아채기 어렵다.
    out.textContent = [r.error, r.stdout, r.stderr].filter(Boolean).join("\n") || "(출력 없음)";
    await refreshExperiments();
    onDone(r);
  } catch (e) { out.textContent = String(e.message || e); }
}

// ---------------------------------------------------------------------------
function escapeHtml(s) {
  return String(s == null ? "" : s).replace(/[&<>"']/g,
    (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
}

async function init() {
  cfg = await api("/api/config");
  $("repeat").value = cfg.defaults.repeat_count;
  buildOrderGrid();
  buildKpiBlocks();
  bindLaunch();
  bindReport();
  await refreshExperiments();
  renderOrders();
  await tick();

  setInterval(tick, 1000);
  // 보이는 로그 패널 하나만 폴링한다. 숨겨진 탭에서는 2초로 늦춘다.
  setInterval(() => { if (!document.hidden) pollLog(); }, 1000);
  setInterval(() => { if (document.hidden) pollLog(); }, 2000);
}

init().catch((e) => {
  document.body.innerHTML =
    `<div class="warnings">대시보드를 초기화하지 못했습니다: ${escapeHtml(e.message || e)}</div>`;
});
