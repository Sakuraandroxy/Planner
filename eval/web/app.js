"use strict";

// ---------- 示例数据 ----------
// 评测报告与对比报告共用这一份定义：同一批样例、同一组专家轨迹，
// 每套配置各自一条飞行轨迹，指标由轨迹现算，两个视图的数字对得上。
const DEMO_SCENE = "城市核心区";
const DEMO_RADIUS = 10;
const DEMO_RUN = "demo-city-core";
const DEMO_VLM_RUN = "demo-city-core-vlm";
const DEMO_PROFILES = [
  {
    run: DEMO_RUN,
    label: "世界模型",
    time: "2025-06-18 14:30",
    wander: 1,
  },
  {
    run: DEMO_VLM_RUN,
    label: "普通 VLM",
    time: "2025-06-18 14:45",
    wander: 1.8,
  },
];

// 每条样例给起点与目标，外加两套配置各自的末端偏差（米）和是否碰撞。
const DEMO_SAMPLES = [
  {
    uuid: "city-core-001",
    instruction: "Fly to the white car on the right side of the street",
    start: [-46, -12, -16],
    target: [6, 30, -12],
    miss: [2.6, 3.9],
    collided: [false, false],
  },
  {
    uuid: "city-core-002",
    instruction: "Fly to the red car in front of the building",
    start: [-38, 8, -15],
    target: [12, -6, -13],
    miss: [4.2, 6.4],
    collided: [false, false],
  },
  {
    uuid: "city-core-003",
    instruction: "Fly to the blue trash can beside the road",
    start: [-30, 26, -17],
    target: [18, 12, -11],
    miss: [7.5, 11.8],
    collided: [false, false],
  },
  {
    uuid: "city-core-004",
    instruction: "Fly to the statue in the middle of the square",
    start: [-22, -18, -14],
    target: [22, 34, -12],
    miss: [9.2, 5.1],
    collided: [true, false],
  },
  {
    uuid: "city-core-005",
    instruction: "Fly to the white table near the barbed wire",
    start: [-12, 4, -16],
    target: [30, -12, -14],
    miss: [7, 31.5],
    collided: [false, false],
  },
  {
    uuid: "city-core-006",
    instruction: "Fly to the purple motorcycle on the grass",
    start: [-4, 20, -15],
    target: [34, 26, -11],
    miss: [3, 2.4],
    collided: [false, false],
  },
];

function round(value, digits = 2) {
  const scale = 10 ** digits;
  return Math.round(value * scale) / scale;
}

function demoPath(from, to, { bow, wobble, steps }) {
  const dx = to[0] - from[0];
  const dy = to[1] - from[1];
  const len = Math.hypot(dx, dy) || 1;
  const nx = -dy / len;
  const ny = dx / len;
  const points = [];
  for (let i = 0; i <= steps; i++) {
    const t = i / steps;
    const s = t * t * (3 - 2 * t); // 起停柔和一点，别是折线
    const arc = Math.sin(Math.PI * s) * bow * len;
    const wig = Math.sin(Math.PI * 3.2 * s) * wobble;
    points.push([
      from[0] + (to[0] - from[0]) * s + nx * (arc + wig),
      from[1] + (to[1] - from[1]) * s + ny * (arc + wig),
      from[2] + (to[2] - from[2]) * s - Math.sin(Math.PI * s) * 1.5,
    ]);
  }
  return points;
}

const demoCache = new Map();

// 示例样例的轨迹：run + uuid 取同一份几何，重复点开不会再生成一遍。
function demoTraj(run, uuid) {
  const key = run + "|" + uuid;
  if (demoCache.has(key)) return demoCache.get(key);
  const who = DEMO_PROFILES.findIndex((item) => item.run === run);
  const idx = DEMO_SAMPLES.findIndex((item) => item.uuid === uuid);
  if (who < 0 || idx < 0) return null;
  const sample = DEMO_SAMPLES[idx];
  const angle = 0.6 + idx * 1.7;
  const miss = sample.miss[who];
  const end = [
    sample.target[0] + Math.cos(angle) * miss,
    sample.target[1] + Math.sin(angle) * miss,
    sample.target[2] + (sample.collided[who] ? 1.5 : 0.3),
  ];
  const traj = {
    positions: demoPath(sample.start, end, {
      bow: 0.2 + idx * 0.014,
      wobble: 0.9 * DEMO_PROFILES[who].wander,
      steps: 26 + idx,
    }),
    expert: demoPath(sample.start, sample.target, {
      bow: -0.06,
      wobble: 0.3,
      steps: 34,
    }),
    target: sample.target,
    start: sample.start,
    radius: DEMO_RADIUS,
  };
  demoCache.set(key, traj);
  return traj;
}

function pathLength(points) {
  let total = 0;
  for (let i = 1; i < points.length; i++) total += dist(points[i - 1], points[i]);
  return total;
}

function demoReport(who) {
  const profile = DEMO_PROFILES[who];
  const episodes = DEMO_SAMPLES.map((sample) => {
    const traj = demoTraj(profile.run, sample.uuid);
    const last = traj.positions[traj.positions.length - 1];
    const finalNe = dist(last, sample.target);
    const collided = sample.collided[who];
    const success = !collided && finalNe <= DEMO_RADIUS;
    return {
      uuid: sample.uuid,
      scene: DEMO_SCENE,
      instruction: sample.instruction,
      success,
      collided,
      final_ne: round(finalNe),
      steps: traj.positions.length,
      path_length: round(pathLength(traj.positions), 1),
      expert_length: round(pathLength(traj.expert), 1),
      error: collided ? "碰撞终止（示例）" : success ? undefined : "未到达（示例）",
    };
  });
  const total = episodes.length;
  const ok = episodes.filter((item) => item.success).length;
  const collided = episodes.filter((item) => item.collided).length;
  const reachable = episodes.filter(
    (item) => item.final_ne <= DEMO_RADIUS,
  ).length;
  const neSum = episodes.reduce((sum, item) => sum + item.final_ne, 0);
  const splSum = episodes.reduce((sum, item) => {
    const best = Math.max(0, item.expert_length - DEMO_RADIUS);
    return sum + best / Math.max(best, item.path_length);
  }, 0);
  return {
    demo: true,
    run: profile.run,
    time: profile.time,
    planner: profile.label,
    num_episodes: total,
    num_success: ok,
    num_collided: collided,
    num_failed: total - ok - collided,
    dataset: {
      split: "test",
      scenes: [DEMO_SCENE],
      success_radius_m: DEMO_RADIUS,
    },
    metrics: {
      sr: round((ok / total) * 100, 1),
      osr: round((reachable / total) * 100, 1),
      ne_mean: round(neSum / total),
      spl: round((splSum / total) * 100, 1),
    },
    episodes,
  };
}

const DEMO_BATCHES = DEMO_PROFILES.map((profile, index) => ({
  name: profile.run,
  label: profile.label,
  report: demoReport(index),
}));

const state = {
  view: "eval", // eval / compare，中间区域显示哪个视图
  demoActive: false,
  demoPinned: false, // 用户主动点开的示例数据，不被自动切回真实数据
  run: null, // 当前所选 episode 所属的 run（看轨迹/画面用）
  latestRun: null, // 最新的 run 名（顶部指标来源）
  history: [], // 平铺时间线：所有 run 的每集结果
  runSummaries: {}, // run 名 -> 汇总（/api/runs，左侧卡片用）
  summaryRun: null, // 当前选中的评测结果（与 episode 选择互斥）
  selectedUuid: null,
  aiReport: null, // 当前上下文已保存的 AI 评语 {text, model, created}
  // {series: [{key,label,color,positions}], expert, target, start, radius}
  traj: null,
  compare: { scene: null, runs: [], uuid: null }, // 对比视图的选择
  compareEpisodes: {}, // run 名 -> episodes[]（对比逐样例表用）
  compareTraj: null, // 对比视图展开的轨迹
  cam: "front",
  viewSaved: false, // 正在看已保存记录（无相机帧）
  viewDir: null, // 正在看的那条已保存记录目录名
  savedTabVisible: false,
  profileTouched: false, // 用户手动选过 profile 后，不再自动跟随主界面当前值
  az: -Math.PI / 4, // 方位角
  el: Math.PI / 6, // 俯仰角
  dragging: false,
  lastMouse: null,
};

const $ = (id) => document.getElementById(id);
const plannerPort = new URLSearchParams(location.search).get("planner-port");
const theme = getComputedStyle(document.documentElement);
const chartColors = {
  panel: theme.getPropertyValue("--panel").trim(),
  background: theme.getPropertyValue("--bg").trim(),
  text: theme.getPropertyValue("--muted").trim(),
  start: theme.getPropertyValue("--accent").trim(),
  target: theme.getPropertyValue("--danger").trim(),
};
// 轨迹配色：第一条是本模型的绿，专家固定蓝色虚线，和柱状图配色一致。
const SERIES_COLORS = ["#61d6b2", "#ffc86b", "#f18b86", "#b5a0ff"];
const EXPERT_COLOR = "#82aee8";
let selectionRequest = 0;
let comparisonCharts = [];
window.addEventListener("resize", () =>
  comparisonCharts.forEach((chart) => chart.resize()),
);

function setPlannerLink(configuredPort = 8000) {
  const port = plannerPort ?? String(configuredPort);
  const url = new URL("/", location.href);
  url.port =
    port === "" ||
    (/^[0-9]{1,5}$/.test(port) && Number(port) > 0 && Number(port) <= 65535)
      ? port
      : String(configuredPort);
  $("plannerLink").href = url.href;
}

function escapeHTML(value) {
  return String(value).replace(
    /[&<>]/g,
    (char) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;" })[char],
  );
}

function fmt(v, suffix = "") {
  if (v === null || v === undefined || Number.isNaN(v)) return "—";
  return (typeof v === "number" ? v.toFixed(2) : v) + suffix;
}

async function getJSON(url) {
  const r = await fetch(url);
  if (!r.ok) throw new Error(r.status);
  return r.json();
}

// run_YYYYmmdd_HHMMSS -> "MM-DD HH:MM"（历史卡片上显示跑批时间）
function runTimeLabel(run) {
  const m = /^run_(\d{4})(\d{2})(\d{2})_(\d{2})(\d{2})(\d{2})$/.exec(run || "");
  return m ? `${m[2]}-${m[3]} ${m[4]}:${m[5]}` : run || "";
}

async function poll() {
  let hist = null,
    s = null,
    runs = null;
  try {
    hist = await getJSON("/api/history");
  } catch (e) {}
  try {
    s = await getJSON("/api/state");
  } catch (e) {} // 不带 run = 最新一批
  try {
    runs = await getJSON("/api/runs");
  } catch (e) {} // 汇总（SR 后端现算）
  if (runs && Array.isArray(runs.runs)) {
    state.runSummaries = {};
    for (const r of runs.runs) state.runSummaries[r.name] = r;
  }
  if (hist) {
    state.history = hist.episodes || [];
    renderCards(state.history);
    if (state.summaryRun && !state.demoActive)
      renderRunSummaryStats(state.summaryRun);
  }
  if (!s) return;
  const m = s.metrics || {};
  const progress = s.progress || {};
  const done = Number(progress.done || 0),
    total = Number(progress.total || 0);
  const running = progress.state === "running";
  if (running) {
    if (state.demoActive && !state.demoPinned) {
      state.demoActive = false;
      clearSelection();
      renderCards(state.history);
    }
  }
  const progressBox = $("runProgress");
  progressBox.hidden = !running && !total;
  $("stopBtn").hidden = !running;
  if (!progressBox.hidden) {
    const percent = total ? Math.min(100, Math.round((done * 100) / total)) : 0;
    $("runProgressLabel").textContent =
      running && progress.current
        ? `正在测试 ${progress.current}`
        : running
          ? "批量评测进行中"
          : "最近一次评测进度";
    $("runProgressValue").textContent = `${done}/${total || "—"} · ${percent}%`;
    $("runProgressBar").style.width = `${percent}%`;
  }
  state.latestRun = s.run || null;
  if (!state.savedTabVisible && !state.summaryRun && !state.selectedUuid) {
    $("m-sr").textContent = m.sr != null ? m.sr.toFixed(1) + "%" : "—";
    $("m-osr").textContent = m.osr != null ? m.osr.toFixed(1) + "%" : "—";
    $("m-ne").textContent =
      m.ne_mean != null ? m.ne_mean.toFixed(1) + "m" : "—";
    $("m-spl").textContent = m.spl != null ? m.spl.toFixed(1) + "%" : "—";
  }
  if (
    state.view === "eval" &&
    !state.savedTabVisible &&
    !state.summaryRun &&
    !state.selectedUuid &&
    !progress.current &&
    state.history.length
  ) {
    selectRunSummary(state.history[0].run);
  }
  if (
    state.view === "eval" &&
    running &&
    !state.savedTabVisible &&
    !state.summaryRun &&
    !state.selectedUuid &&
    progress.current
  ) {
    const hit = state.history.find(
      (e) => e.uuid === progress.current && e.run === s.run,
    );
    if (hit) selectEpisode(hit.uuid, hit.run);
  }
}

function revealViewer() {
  if (matchMedia("(max-width: 760px)").matches) {
    document.querySelector(".viewer").scrollIntoView({ block: "start" });
  }
}

let historySig = null;
function renderCards(entries) {
  const box = $("cards");
  if (state.demoActive && entries.length && !state.demoPinned) {
    // 真实结果出现且示例视图不是用户主动打开的，交回真实数据视图
    state.demoActive = false;
    clearSelection();
  }
  const sig = JSON.stringify([
    entries,
    state.selectedUuid,
    state.run,
    state.summaryRun,
    state.runSummaries,
    profileLabels,
  ]);
  if (sig !== historySig) {
    historySig = sig;
    const scrollTop = box.scrollTop;
    box.innerHTML = entries.length
      ? ""
      : '<div class="stats">暂无批量测试结果。</div>';
    for (const run of [...new Set(entries.map((e) => e.run))]) {
      box.appendChild(buildRunSummaryCard(run));
    }
    renderDemoCards();
    box.scrollTop = scrollTop;
  }
  if (!entries.length && !state.demoActive && !state.savedTabVisible) {
    renderDemoBoard();
  }
}

function renderDemoBoard() {
  if (state.demoActive) return;
  state.demoActive = true;
  state.demoPinned = false;
  state.selectedUuid = null;
  state.run = null;
  state.summaryRun = DEMO_RUN;
  renderDemoCards();
  renderDemoOverview(DEMO_RUN);
}

// 示例数据卡片常驻列表，真实结果和运行中都不会把它隐藏掉。
function renderDemoCards() {
  const box = $("cards");
  box.querySelectorAll(".demo-run-card").forEach((card) => card.remove());
  box.insertAdjacentHTML(
    "beforeend",
    DEMO_BATCHES.map(({ name, label, report }) => {
      const active = state.summaryRun === name || state.run === name;
      return `<div class="card card-run demo-run-card${active ? " active" : ""}" data-run="${name}">
      <div class="row1"><span class="uuid run-title">${DEMO_SCENE} · ${label}</span><span class="pill demo-pill">示例数据</span></div>
      <div class="scene">${label}　·　${report.num_episodes} 个样例</div>
      <div class="meta run-metrics"><span>SR <b>${report.metrics.sr.toFixed(1)}%</b></span><span>OSR <b>${report.metrics.osr.toFixed(1)}%</b></span><span>NE <b>${report.metrics.ne_mean.toFixed(2)}m</b></span><span>SPL <b>${report.metrics.spl.toFixed(1)}%</b></span></div>
    </div>`;
    }).join(""),
  );
  box.querySelectorAll(".demo-run-card").forEach((card) => {
    card.onclick = () => {
      selectDemoRun(card.dataset.run);
      revealViewer();
    };
  });
}

function selectDemoRun(run) {
  showView("eval");
  state.demoPinned = true;
  state.summaryRun = run;
  state.selectedUuid = null;
  state.run = null;
  state.traj = null;
  renderDemoCards();
  renderDemoOverview(run);
}

function renderDemoOverview(run = DEMO_RUN) {
  const batch =
    DEMO_BATCHES.find((item) => item.name === run) || DEMO_BATCHES[0];
  const report = batch.report;
  const episodes = report.episodes;
  const numSuccess = episodes.filter((episode) => episode.success).length;
  const numCollided = episodes.filter((episode) => episode.collided).length;
  const numFailed = episodes.length - numSuccess - numCollided;
  state.demoActive = true;
  state.summaryRun = batch.name;
  $("viewerDetail").hidden = true;
  $("viewer").classList.remove("has-episode");
  $("reportOverview").hidden = false;
  $("exportReportBtn").disabled = false;
  $("reportEyebrow").textContent = "示例数据";
  $("epTitle").textContent = "评测报告";
  $("reportSubtitle").textContent =
    `${DEMO_SCENE}（示例）　/　${batch.label}　/　${episodes.length} 个样例`;
  $("m-sr").textContent = `${report.metrics.sr.toFixed(1)}%`;
  $("m-osr").textContent = `${report.metrics.osr.toFixed(1)}%`;
  $("m-ne").textContent = `${report.metrics.ne_mean.toFixed(2)} m`;
  $("m-spl").textContent = `${report.metrics.spl.toFixed(1)}%`;
  const rows = episodes
    .map((episode) => {
      const status = episode.success
        ? '<span class="pill ok">成功</span>'
        : episode.collided
          ? '<span class="pill coll">碰撞</span>'
          : '<span class="pill fail">未完成</span>';
      return `<tr class="report-episode-row" data-uuid="${episode.uuid}"><td class="mono">${episode.uuid}</td><td>${status}</td><td>${episode.final_ne.toFixed(2)} m</td><td>${episode.steps}</td></tr>`;
    })
    .join("");
  $("reportOverview").innerHTML =
    `<div class="overview-banner"><div><span class="section-kicker">示例数据</span><h3>${DEMO_SCENE}（示例）</h3><p>${batch.label}　·　${episodes.length} 个样例</p></div>
      <div class="completion-ring"><b>${numSuccess}<small>/${episodes.length}</small></b><span>成功样例</span></div></div>
    <div class="result-counts"><div><i class="count-success"></i>成功 <b>${numSuccess}</b></div><div><i class="count-collision"></i>碰撞 <b>${numCollided}</b></div><div><i class="count-failed"></i>未完成 <b>${numFailed}</b></div></div>
    <div class="overview-table-head"><div><span class="section-kicker">EPISODE BREAKDOWN</span><h3>样例结果</h3></div></div>
    <div class="report-table-wrap"><table class="report-table"><thead><tr><th>样例 ID</th><th>结果</th><th>末端距离 NE</th><th>步数</th></tr></thead><tbody>${rows}</tbody></table></div>`;
  $("reportOverview")
    .querySelectorAll(".report-episode-row")
    .forEach((row) => {
      row.onclick = () => selectDemoEpisode(row.dataset.uuid, batch.name);
    });
  syncAiState("run");
}

function selectDemoEpisode(uuid, run) {
  const batch = DEMO_BATCHES.find((item) => item.name === run);
  const ep = batch?.report.episodes.find((item) => item.uuid === uuid);
  const traj = demoTraj(run, uuid);
  if (!ep || !traj) return;
  state.selectedUuid = uuid;
  state.run = run;
  state.summaryRun = null;
  state.viewSaved = false;
  state.traj = {
    series: [
      {
        key: run,
        label: batch.label || "本次评测",
        color: SERIES_COLORS[0],
        positions: traj.positions,
      },
    ],
    expert: traj.expert,
    target: traj.target,
    start: traj.start,
    radius: traj.radius,
  };
  renderDemoCards();
  $("reportOverview").hidden = false;
  $("viewerDetail").hidden = false;
  $("viewer").classList.add("has-episode");
  $("reportEyebrow").textContent = "示例数据";
  $("epTitle").textContent = "评测报告";
  $("episodeHeading").textContent = ep.uuid;
  refreshCamView();
  renderStats();
  draw();
}

function runStatePill(sum) {
  if (!sum) return "";
  if (sum.state === "running") {
    const prog = `${sum.done ?? 0}/${sum.total ?? "?"}`;
    return `<span class="pill run">运行中 ${prog}</span>`;
  }
  if (sum.state === "done") return `<span class="pill done">已完成</span>`;
  if (sum.state === "stopped") return `<span class="pill fail">已停止</span>`;
  return "";
}

function buildRunSummaryCard(run) {
  const sum = (state.runSummaries || {})[run] || null;
  const div = document.createElement("div");
  const active = state.summaryRun === run;
  div.className = "card card-run" + (active ? " active" : "");
  const ptxt = profileText(sum && sum.planner);
  const ptag = ptxt
    ? `<span class="pill model">${escapeHTML(ptxt)}</span>`
    : "";
  const scene =
    sum && sum.scenes && sum.scenes.length
      ? sum.scenes.join(", ")
      : runTimeLabel(run)
        ? ""
        : run;
  const sr = sum && sum.sr != null ? sum.sr.toFixed(1) + "%" : "—";
  const osr = sum && sum.osr != null ? sum.osr.toFixed(1) + "%" : "—";
  const ne = sum && sum.ne_mean != null ? sum.ne_mean.toFixed(1) + "m" : "—";
  const spl = sum && sum.spl != null ? sum.spl.toFixed(1) + "%" : "—";
  const counts = sum
    ? `成功 ${sum.num_success}/${sum.num_episodes} · 碰撞 ${sum.num_collided} · 失败 ${sum.num_failed}`
    : "汇总加载中…";
  div.innerHTML = `<div class="row1"><span class="uuid run-title">${escapeHTML(runTimeLabel(run))}</span>
       <span class="row1-right">${ptag}${runStatePill(sum)}<button class="card-del" aria-label="删除这次评测" title="删除这次评测">×</button></span></div>
     <div class="scene">${escapeHTML(scene)}</div>
     <div class="meta run-metrics"><span>SR <b>${sr}</b></span><span>OSR <b>${osr}</b></span>
       <span>NE <b>${ne}</b></span><span>SPL <b>${spl}</b></span></div>
     <div class="meta run-counts">${counts}</div>`;
  div.querySelector(".card-del").onclick = (ev) => deleteRun(run, div, ev);
  div.onclick = () => {
    selectRunSummary(run);
    revealViewer();
  };
  return div;
}

function setViewerTitle(title) {
  const heading = $("epTitle");
  heading.textContent = title;
  heading.title = title;
  $("episodeHeading").textContent = title;
}

function clearSelection() {
  selectionRequest++;
  state.selectedUuid = null;
  state.run = null;
  state.viewSaved = false;
  state.viewDir = null;
  state.summaryRun = null;
  state.demoPinned = false;
  state.traj = null;
  setViewerTitle("评测报告");
  $("reportEyebrow").textContent = "EVALUATION REPORT";
  $("reportSubtitle").textContent = "选择左侧评测结果查看摘要与逐样例结果";
  $("reportOverview").hidden = false;
  $("reportOverview").innerHTML =
    '<div class="report-empty"><span class="empty-mark">◎</span><b>等待评测结果</b></div>';
  $("viewerDetail").hidden = true;
  $("viewer").classList.remove("has-episode");
  $("exportReportBtn").disabled = true;
  $("m-sr").textContent =
    $("m-osr").textContent =
    $("m-ne").textContent =
    $("m-spl").textContent =
      "—";
  refreshCamView();
  draw();
}

// 点左侧卡片：中间显示这份评测结果的指标 + 逐样例明细（不选具体样例）。
function selectRunSummary(run) {
  selectionRequest++; // 取消可能在途的轨迹请求
  state.demoActive = false;
  state.demoPinned = false;
  state.selectedUuid = null;
  state.run = null;
  state.viewSaved = false;
  state.viewDir = null;
  state.traj = null;
  state.summaryRun = run;
  showView("eval");
  $("viewerDetail").hidden = true;
  $("viewer").classList.remove("has-episode");
  $("reportOverview").hidden = false;
  setViewerTitle("评测报告");
  refreshCamView();
  renderCards(state.history); // 更新卡片高亮
  renderRunSummaryStats(run);
  draw();
}

async function deleteEpisode(run, uuid, card, ev) {
  ev.stopPropagation();
  if (!confirm(`删除该集结果？\n${uuid}`)) return;
  card.remove();
  historySig = null;
  if (state.selectedUuid === uuid && state.run === run) clearSelection();
  try {
    await postJSON("/api/episode/delete", { run, id: uuid });
  } catch (e) {
    alert("删除失败：" + e.message);
  }
  await poll(); // 拉最新列表与重算后的指标
}

async function deleteRun(run, card, ev) {
  ev.stopPropagation();
  if (!confirm(`删除这次评测？\n${run}\n该次评测下所有样例都会被删除。`)) return;
  card.remove();
  historySig = null;
  if (state.summaryRun === run) clearSelection();
  try {
    await postJSON("/api/runs/delete", { run });
  } catch (e) {
    alert("删除失败：" + e.message);
  }
  await poll();
}

async function selectEpisode(uuid, run) {
  const requestId = ++selectionRequest;
  state.viewSaved = false;
  state.viewDir = null;
  state.summaryRun = null; // 选具体样例时退出汇总视图
  state.demoActive = false;
  state.demoPinned = false;
  showView("eval");
  state.selectedUuid = uuid;
  state.run = run || state.run;
  state.traj = null;
  renderCards(state.history);
  $("episodeHeading").textContent = "评测样例 " + uuid.slice(0, 13);
  // 没有样例表格时收起概览区，不留下只有占位语的空白块
  $("reportOverview").hidden = !$("reportOverview").querySelector(
    ".overview-banner, .report-table-wrap",
  );
  $("viewerDetail").hidden = false;
  $("viewer").classList.add("has-episode");
  renderAiPanel("");
  $("reportEyebrow").textContent = "EVALUATION REPORT";
  updateFrame();
  renderStats();
  draw();
  let traj = null;
  try {
    traj = await getJSON(
      `/api/traj?run=${encodeURIComponent(state.run)}&id=${encodeURIComponent(uuid)}`,
    );
  } catch (e) {}
  if (requestId !== selectionRequest) return;
  state.traj = traj
    ? {
        series: [
          {
            key: state.run,
            label:
              profileText((state.runSummaries[state.run] || {}).planner) ||
              "本次评测",
            color: SERIES_COLORS[0],
            positions: traj.positions || [],
          },
        ],
        expert: traj.expert || [],
        target: traj.target,
        start: traj.start,
        radius: traj.radius,
      }
    : null;
  renderStats();
  draw();
}

// 相机缩略图的显隐与「无画面」占位（不再出现碎图图标）。
function refreshCamView() {
  const front = $("camFront"),
    down = $("camDown"),
    empty = $("camEmpty");
  const showEmpty = (text) => {
    empty.textContent = text;
    empty.hidden = false;
  };
  front.hidden = true;
  down.hidden = true;
  if (state.viewSaved) {
    showEmpty("该记录仅保存轨迹与指标，无画面");
    return;
  }
  if (!state.selectedUuid) {
    showEmpty("选择一条评测结果查看画面");
    return;
  }
  if (state.demoActive) {
    showEmpty("示例数据无画面");
    return;
  }
  const active = state.cam === "front" ? front : down;
  if (active.dataset.ok === "1") {
    active.hidden = false;
    empty.hidden = true;
  } else {
    showEmpty(
      active.dataset.ok === "0" ? "未采集到此视角的画面" : "正在读取画面…",
    );
  }
}

function bindCamImages() {
  for (const img of [$("camFront"), $("camDown")]) {
    img.addEventListener("load", () => {
      if (img.naturalWidth > 0) {
        img.dataset.ok = "1";
        refreshCamView();
      }
    });
    img.addEventListener("error", () => {
      img.dataset.ok = "0";
      refreshCamView();
    });
  }
}

function updateFrame() {
  if (!state.selectedUuid) return;
  const img = state.cam === "front" ? $("camFront") : $("camDown");
  img.dataset.ok = "";
  refreshCamView();
  const url = `/api/frame?run=${encodeURIComponent(state.run)}&id=${encodeURIComponent(state.selectedUuid)}&cam=${state.cam}&t=${Date.now()}`;
  img.src = url;
}

function renderStats() {
  if (state.summaryRun && !state.selectedUuid) {
    renderRunSummaryStats(state.summaryRun);
    return;
  }
  const t = state.traj;
  const box = $("epStats");
  const positions = t?.series?.[0]?.positions || [];
  if (!positions.length) {
    box.innerHTML = "";
    return;
  }
  const target = t.target;
  const ne = target ? dist(positions[positions.length - 1], target) : null;
  const rows = [
    `<div>目标: <b>${target ? `[${target.map((v) => v.toFixed(1)).join(", ")}]` : "—"}</b></div>`,
    `<div>成功半径: <b>${t.radius != null ? t.radius + " m" : "—"}</b></div>`,
    `<div>末点 NE: <b>${ne != null ? ne.toFixed(2) + " m" : "—"}</b></div>`,
  ];
  const expert = expertMetrics(positions, t.expert);
  if (expert) {
    rows.push('<div class="stats-divider">与专家轨迹对比</div>');
    rows.push(
      `<div>路径长度: <b>本次 ${expert.pathLen.toFixed(1)} m / 专家 ${expert.expertLen.toFixed(1)} m</b></div>`,
    );
    rows.push(`<div>终点偏差: <b>${expert.fde.toFixed(2)} m</b></div>`);
    rows.push(`<div>平均偏差: <b>${expert.ade.toFixed(2)} m</b></div>`);
  }
  rows.push(`<div>轨迹点: <b>${positions.length}</b></div>`);
  box.innerHTML = rows.join("");
}

// 两条轨迹帧数不同，不能逐帧对：按弧长各自等分后再取对应点。
function resampleByArc(points, count) {
  if (!Array.isArray(points) || points.length < 2) return [];
  const total = pathLength(points);
  if (!(total > 0)) return [];
  const step = total / (count - 1);
  const out = [points[0].slice()];
  let idx = 1;
  let segStart = points[0];
  let segLen = dist(points[0], points[1]);
  let walked = 0;
  for (let k = 1; k < count - 1; k++) {
    const wanted = k * step;
    while (idx < points.length - 1 && walked + segLen < wanted) {
      walked += segLen;
      segStart = points[idx];
      idx += 1;
      segLen = dist(points[idx - 1], points[idx]);
    }
    const rest = segLen > 0 ? Math.min(1, (wanted - walked) / segLen) : 0;
    const end = points[idx];
    out.push([
      segStart[0] + (end[0] - segStart[0]) * rest,
      segStart[1] + (end[1] - segStart[1]) * rest,
      segStart[2] + (end[2] - segStart[2]) * rest,
    ]);
  }
  out.push(points[points.length - 1].slice());
  return out;
}

function expertMetrics(positions, expert) {
  if (!Array.isArray(expert) || expert.length < 2) return null;
  if (!Array.isArray(positions) || positions.length < 2) return null;
  const count = 50;
  const mine = resampleByArc(positions, count);
  const theirs = resampleByArc(expert, count);
  if (mine.length !== count || theirs.length !== count) return null;
  let sum = 0;
  for (let i = 0; i < count; i++) sum += dist(mine[i], theirs[i]);
  return {
    pathLen: pathLength(positions),
    expertLen: pathLength(expert),
    ade: sum / count,
    fde: dist(positions[positions.length - 1], expert[expert.length - 1]),
  };
}

// 汇总同时作为报告概览；完整逐样例数据按需读取。
function renderRunSummaryStats(run) {
  const sum = (state.runSummaries || {})[run];
  const overview = $("reportOverview");
  overview.hidden = false;
  $("viewer").classList.remove("has-episode");
  $("viewerDetail").hidden = true;
  if (!sum) {
    $("exportReportBtn").disabled = true;
    overview.innerHTML = `<div class="report-empty"><b>评测结果加载中</b></div>`;
    return;
  }
  $("exportReportBtn").disabled = sum.state === "running";
  const pct = (v) => (v != null ? v.toFixed(1) + "%" : "—");
  const mt = (v) => (v != null ? v.toFixed(2) + " m" : "—");
  const eps = state.history.filter((e) => e.run === run);
  const rows = eps
    .map((e) => {
      const status = e.success
        ? '<span class="pill ok">成功</span>'
        : e.collided
          ? '<span class="pill coll">碰撞</span>'
          : '<span class="pill fail">未完成</span>';
      return `<tr class="report-episode-row" data-uuid="${escapeHTML(e.uuid || "")}">
      <td class="mono">${escapeHTML(e.uuid || "")}</td><td>${status}</td>
      <td>${fmt(e.final_ne, " m")}</td><td>${e.steps ?? "—"}</td></tr>`;
    })
    .join("");
  const scenes = (sum.scenes || []).join(", ") || "—";
  const profile = profileText(sum.planner) || sum.planner || "—";
  $("reportEyebrow").textContent = "EVALUATION REPORT";
  $("epTitle").textContent = "评测报告";
  $("reportSubtitle").textContent =
    `${scenes}　/　${profile}　/　${runTimeLabel(run)}　/　${sum.num_episodes} 个样例`;
  $("m-sr").textContent = pct(sum.sr);
  $("m-osr").textContent = pct(sum.osr);
  $("m-ne").textContent = mt(sum.ne_mean);
  $("m-spl").textContent = pct(sum.spl);
  overview.innerHTML = `<div class="overview-banner"><div><span class="section-kicker">BATCH SUMMARY</span>
      <h3>${escapeHTML(scenes)}</h3><p>${escapeHTML(profile)}　·　${escapeHTML(runTimeLabel(run))}</p></div>
      <div class="completion-ring"><b>${sum.num_success ?? 0}<small>/${sum.num_episodes ?? 0}</small></b><span>成功样例</span></div></div>
     <div class="result-counts"><div><i class="count-success"></i>成功 <b>${sum.num_success ?? 0}</b></div>
       <div><i class="count-collision"></i>碰撞 <b>${sum.num_collided ?? 0}</b></div><div><i class="count-failed"></i>未完成 <b>${sum.num_failed ?? 0}</b></div></div>
     <div class="overview-table-head"><div><span class="section-kicker">EPISODE BREAKDOWN</span><h3>样例结果</h3></div></div>
     <div class="report-table-wrap"><table class="report-table"><thead><tr><th>样例 ID</th><th>结果</th><th>末端距离 NE</th><th>步数</th></tr></thead>
       <tbody>${rows || '<tr><td colspan="4" class="table-empty">暂无逐样例结果</td></tr>'}</tbody></table></div>`;
  overview.querySelectorAll(".report-episode-row").forEach((row) => {
    row.onclick = () => selectEpisode(row.dataset.uuid, run);
  });
  syncAiState("run");
}

// ---------- AI 评测结果 ----------
const AI_LABEL = {
  run: ["生成评测报告", "重新生成评测报告"],
  compare: ["生成对比报告", "重新生成对比报告"],
};
let aiTyping = null;

const AI_STORE_PREFIX = "avln.ai-report.";

function demoBatch(name) {
  return DEMO_BATCHES.find((batch) => batch.name === name) || null;
}

function aiTarget(kind) {
  if (kind === "run") {
    const run = state.summaryRun || state.run;
    if (!run) return null;
    const batch = demoBatch(run);
    // 示例数据没有落盘记录，数据随请求带上，评语存浏览器本地。
    return batch
      ? { kind: "run", run, demo: true, report: batch.report }
      : { kind: "run", run };
  }
  const selected = comparisonSelection();
  if (selected.length < 2) return null;
  const scene = state.compare.scene || "";
  const runs = selected.map((run) => run.name);
  if (selected.every((run) => run.demo)) {
    const reports = {};
    for (const run of selected) reports[run.name] = run.report || demoBatch(run.name)?.report;
    return { kind: "compare", scene, runs, demo: true, reports };
  }
  return { kind: "compare", scene, runs };
}

function aiStoreKey(target) {
  if (target.kind === "run") return `${AI_STORE_PREFIX}run.${target.run}`;
  return `${AI_STORE_PREFIX}compare.${target.scene}.${[...target.runs].sort().join(",")}`;
}

function readLocalAi(target) {
  try {
    const raw = localStorage.getItem(aiStoreKey(target));
    return raw ? JSON.parse(raw) : null;
  } catch (error) {
    return null;
  }
}

function writeLocalAi(target, record) {
  try {
    localStorage.setItem(aiStoreKey(target), JSON.stringify(record));
  } catch (error) {}
}

function aiQuery(target) {
  if (target.kind === "run") {
    return `kind=run&run=${encodeURIComponent(target.run)}`;
  }
  return `kind=compare&scene=${encodeURIComponent(target.scene)}&runs=${encodeURIComponent(target.runs.join(","))}`;
}

function markAiState(kind, available) {
  const [idle, again] = AI_LABEL[kind];
  const main = kind === "run" ? $("exportReportBtn") : $("exportCompareBtn");
  const view = kind === "run" ? $("viewAiBtn") : $("viewCompareAiBtn");
  main.textContent = available ? again : idle;
  view.hidden = !available;
}

function renderAiPanel(text) {
  $("aiPanel").hidden = !text;
  $("aiPanelText").textContent = text || "";
}

// 选中评测结果或对比组合时同步按钮文案；评语段只填当前视图那一块。
async function syncAiState(kind) {
  const target = aiTarget(kind);
  let record = null;
  if (target) {
    if (target.demo) {
      record = readLocalAi(target);
    } else {
      try {
        const data = await getJSON(`/api/ai-report?${aiQuery(target)}`);
        record = data.ai_report || null;
      } catch (error) {
        record = null;
      }
    }
  }
  markAiState(kind, !!record);
  if (state.view !== kind) return;
  state.aiReport = record;
  renderAiPanel(record ? record.text : "");
}

function aiPrintSection() {
  const text = state.aiReport && state.aiReport.text;
  if (!text) return "";
  return `<section class="print-ai"><div class="print-section-title"><span>AI 评测结果</span></div>
    <p>${escapeHTML(text)}</p></section>`;
}

function showAiDialog(text, { typing, saveLabel, onSave }) {
  if (aiTyping) {
    clearInterval(aiTyping);
    aiTyping = null;
  }
  const box = $("aiDialogText");
  const save = $("aiSaveBtn");
  box.textContent = "";
  save.textContent = saveLabel || "保存并导出 PDF";
  save.onclick = null;
  save.disabled = true;
  if (!typing) {
    box.textContent = text;
    save.disabled = false;
    save.onclick = onSave || null;
  } else {
    let shown = 0;
    aiTyping = setInterval(() => {
      shown = Math.min(text.length, shown + 3);
      box.textContent = text.slice(0, shown);
      const body = box.parentElement;
      body.scrollTop = body.scrollHeight;
      if (shown >= text.length) {
        clearInterval(aiTyping);
        aiTyping = null;
        save.disabled = false;
        save.onclick = onSave || null;
      }
    }, 18);
  }
  if (!$("aiDialog").open) $("aiDialog").showModal();
}

async function generateAiReport(kind) {
  const target = aiTarget(kind);
  if (!target) return;
  const main = kind === "run" ? $("exportReportBtn") : $("exportCompareBtn");
  const label = main.textContent;
  main.disabled = true;
  main.textContent = "生成中…";
  let data;
  try {
    data = await postJSON("/api/ai-report", target);
  } catch (error) {
    main.disabled = false;
    main.textContent = label;
    alert(`生成失败：${error.message}`);
    return;
  }
  main.disabled = false;
  main.textContent = label;
  showAiDialog(data.text, {
    typing: true,
    saveLabel: "保存并导出 PDF",
    onSave: async () => {
      const save = $("aiSaveBtn");
      save.disabled = true;
      try {
        if (target.demo) {
          const record = {
            text: data.text,
            model: data.model,
            created: new Date()
              .toLocaleString("zh-CN", { hour12: false })
              .replace(/\//g, "-"),
          };
          writeLocalAi(target, record);
          state.aiReport = record;
        } else {
          const saved = await postJSON("/api/ai-report/save", {
            ...target,
            text: data.text,
            model: data.model,
          });
          state.aiReport = saved.ai_report;
        }
      } catch (error) {
        save.disabled = false;
        alert(`保存失败：${error.message}`);
        return;
      }
      $("aiDialog").close();
      markAiState(kind, true);
      renderAiPanel(state.aiReport.text);
      if (kind === "run") await printRunReport(target.run);
      else await printCompareReport();
    },
  });
}

async function viewSavedAi(kind) {
  const target = aiTarget(kind);
  if (!target) return;
  let record = target.demo ? readLocalAi(target) : null;
  if (!record) {
    try {
      record = (await getJSON(`/api/ai-report?${aiQuery(target)}`)).ai_report;
    } catch (error) {
      alert(`读取失败：${error.message}`);
      return;
    }
  }
  state.aiReport = record;
  showAiDialog(record.text, {
    typing: false,
    saveLabel: "导出 PDF",
    onSave: async () => {
      $("aiDialog").close();
      if (kind === "run") await printRunReport(target.run);
      else await printCompareReport();
    },
  });
}

async function exportReport() {
  const run = state.summaryRun || state.run;
  if (!run) return;
  await generateAiReport("run");
}

// 只负责渲染与前印，模型调用在 generateAiReport 里。
async function printRunReport(run) {
  let report;
  try {
    report =
      DEMO_BATCHES.find((batch) => batch.name === run)?.report ||
      (await getJSON(`/api/report?run=${encodeURIComponent(run)}`));
  } catch (error) {
    alert(
      error.message === "404"
        ? "未完成的评测无法生成报告"
        : "报告加载失败：" + error.message,
    );
    return;
  }
  state.aiReport = report.ai_report || readLocalAi({ kind: "run", run }) || null;
  renderFullReport(report);
  printReportPage();
}

function nextFrame() {
  return new Promise((resolve) => requestAnimationFrame(() => resolve()));
}

function imageReady(img) {
  if (img.complete && img.naturalWidth) return Promise.resolve();
  const onLoad = () =>
    new Promise((resolve) => {
      img.addEventListener("load", resolve, { once: true });
      img.addEventListener("error", resolve, { once: true });
    });
  if (typeof img.decode === "function") return img.decode().catch(onLoad);
  return onLoad();
}

// 打印前等所有 <img> 解码完，避免第一次打印时图位空白。
function waitImages(root) {
  return Promise.all([...root.querySelectorAll("img")].map(imageReady));
}

function printReportPage() {
  $("reportPrint").hidden = false;
  window.addEventListener(
    "afterprint",
    () => {
      $("reportPrint").hidden = true;
    },
    { once: true },
  );
  window.print();
}

function renderFullReport(report) {
  const episodes = report.episodes || [];
  const metrics = report.metrics || {};
  const pct = (value) => (value != null ? `${Number(value).toFixed(1)}%` : "—");
  const num = (value, suffix = "") =>
    value != null && Number.isFinite(Number(value))
      ? `${Number(value).toFixed(2)}${suffix}`
      : "—";
  const rows = episodes
    .map((ep, index) => {
      const status = ep.success ? "成功" : ep.collided ? "碰撞" : "未完成";
      return `<tr><td>${index + 1}</td><td class="mono">${escapeHTML(ep.uuid || "—")}</td>
      <td>${escapeHTML(ep.scene || "—")}</td><td>${status}</td><td>${ep.collided ? "是" : "否"}</td>
      <td>${num(ep.final_ne, " m")}</td><td>${ep.steps ?? "—"}</td><td>${num(ep.path_length, " m")}</td>
      <td>${escapeHTML(ep.error || "—")}</td></tr>`;
    })
    .join("");
  const dataset = report.dataset || {};
  const scenes = Array.isArray(dataset.scenes)
    ? dataset.scenes.join("、")
    : dataset.scenes || "—";
  const demoBatch = DEMO_BATCHES.find(
    (batch) => batch.name === (state.summaryRun || state.run),
  );
  const planner = report.demo
    ? demoBatch?.label || "—"
    : profileText(report.planner) || report.planner || "—";
  $("reportPrint").innerHTML =
    `<article class="print-report ${report.demo ? "is-demo" : ""}">
    <header class="print-report-head"><div><div class="print-brand">UAV-VLN <span>评测报告</span></div><div class="print-kicker">EVALUATION REPORT</div>
      <h1>${escapeHTML(scenes)}</h1><p>${escapeHTML(report.run || "")}　·　${escapeHTML(report.time || "")}</p></div>
      <div class="print-stamp">${report.demo ? "示例数据" : "评测报告"}</div></header>
    <section class="print-meta"><div><span>规划配置</span><b>${escapeHTML(planner)}</b></div><div><span>数据集切分</span><b>${escapeHTML(dataset.split || "—")}</b></div>
      <div><span>样例总数</span><b>${report.num_episodes ?? episodes.length}</b></div><div><span>成功半径</span><b>${num(dataset.success_radius_m, " m")}</b></div></section>
    <section class="print-metrics"><div><span>成功率　SR</span><b>${pct(metrics.sr)}</b></div><div><span>可达率　OSR</span><b>${pct(metrics.osr)}</b></div>
      <div><span>末端距离　NE</span><b>${num(metrics.ne_mean, " m")}</b></div><div><span>路径效率　SPL</span><b>${pct(metrics.spl)}</b></div></section>
    <section class="print-episodes"><div class="print-section-title"><span>逐样例结果</span><small>${episodes.length} 个样例</small></div>
      <table><thead><tr><th>#</th><th>样例 ID</th><th>数据集</th><th>结果</th><th>碰撞</th><th>NE</th><th>步数</th><th>路径长度</th><th>错误信息</th></tr></thead><tbody>${rows}</tbody></table></section>
    ${aiPrintSection()}
    <footer class="print-report-footer"><span>UAV-VLN · Evaluation System</span><span>${escapeHTML(new Date().toLocaleString("zh-CN"))}</span></footer>
  </article>`;
}

function comparisonRunData() {
  const demoRuns = DEMO_BATCHES.map(({ name, label, report }) => ({
    name,
    scenes: report.dataset.scenes,
    planner: label,
    ...report.metrics,
    num_episodes: report.num_episodes,
    demo: true,
  }));
  const visibleRuns = new Set(state.history.map((episode) => episode.run));
  const realRuns = Object.values(state.runSummaries).filter(
    (run) =>
      visibleRuns.has(run.name) &&
      run.state !== "running" &&
      (run.scenes || []).length === 1,
  );
  return [...realRuns, ...demoRuns];
}

const COMPARE_METRICS = [
  ["成功率 · SR", "sr", "%"],
  ["可达率 · OSR", "osr", "%"],
  ["末端距离 · NE", "ne_mean", " m"],
  ["路径效率 · SPL", "spl", "%"],
];

let compareRequest = 0;

// echarts 走 CDN，加载慢或失败时不至于把图表区留成空白：就绪后再画。
function whenEcharts(render) {
  if (window.echarts) {
    render();
    return;
  }
  let tries = 0;
  const timer = setInterval(() => {
    tries += 1;
    if (window.echarts) {
      clearInterval(timer);
      render();
    } else if (tries > 80) {
      clearInterval(timer);
    }
  }, 250);
}

function compareRunName(run) {
  return profileText(run.planner) || run.planner || "未知配置";
}

function compareCandidates(scene) {
  return comparisonRunData().filter((run) => run.scenes?.[0] === scene);
}

function compareScenes() {
  return [...new Set(comparisonRunData().flatMap((run) => run.scenes || []))].sort();
}

// 默认落在至少有两种配置可比的数据集上，否则第一个数据集。
function defaultCompareScene(scenes) {
  for (const scene of scenes) {
    const profiles = new Set(
      compareCandidates(scene).map((run) => run.planner),
    );
    if (profiles.size >= 2) return scene;
  }
  return scenes[0];
}

// 同一数据集下，每种规划配置默认各取最新的一份。
function defaultCompareRuns(scene) {
  const picked = [];
  const profiles = new Set();
  for (const run of compareCandidates(scene)) {
    if (profiles.has(run.planner)) continue;
    profiles.add(run.planner);
    picked.push(run.name);
    if (picked.length === 3) break;
  }
  return picked;
}

function selectedCompareRuns() {
  const names = state.compare.runs;
  return compareCandidates(state.compare.scene).filter((run) =>
    names.includes(run.name),
  );
}

function toggleCompareRun(name, on) {
  const runs = new Set(state.compare.runs);
  if (on) runs.add(name);
  else runs.delete(name);
  state.compare.runs = [...runs];
}

// 切到对比视图：可能还没有选过数据集，先补齐选择再渲染。
async function openCompareView() {
  const scenes = compareScenes();
  if (!scenes.length) {
    state.compare = { scene: null, runs: [], uuid: null };
    renderCompareChrome([], []);
    $("compareCharts").innerHTML = "";
    $("compareTable").innerHTML =
      '<div class="compare-empty">暂无可对比的评测结果，先跑几次评测</div>';
    $("compareDetail").hidden = true;
    $("compareSubtitle").textContent = "暂无可对比的评测结果";
    $("exportCompareBtn").disabled = true;
    syncAiState("compare");
    return;
  }
  if (!state.compare.scene || !scenes.includes(state.compare.scene)) {
    state.compare.scene = defaultCompareScene(scenes);
    state.compare.runs = defaultCompareRuns(state.compare.scene);
    state.compare.uuid = null;
  }
  await renderCompareView();
}

async function renderCompareView() {
  const requestId = ++compareRequest;
  const scenes = compareScenes();
  const select = $("compareScene");
  if (scenes.join("|") !== (select.dataset.scenes || "")) {
    select.dataset.scenes = scenes.join("|");
    select.innerHTML = scenes
      .map(
        (scene) =>
          `<option value="${escapeHTML(scene)}">${escapeHTML(scene)}</option>`,
      )
      .join("");
  }
  select.value = state.compare.scene || "";
  const candidates = compareCandidates(state.compare.scene);
  const names = new Set(candidates.map((run) => run.name));
  state.compare.runs = state.compare.runs.filter((name) => names.has(name));
  const selected = selectedCompareRuns();
  renderCompareChrome(candidates, selected);

  const episodes = await Promise.all(selected.map(comparisonEpisodes));
  if (requestId !== compareRequest) return;
  selected.forEach((run, index) => {
    state.compareEpisodes[run.name] = episodes[index];
  });

  const profiles = new Set(selected.map((run) => run.planner));
  const valid = selected.length >= 2 && profiles.size >= 2;
  $("exportCompareBtn").disabled = !valid;
  if (!valid) {
    disposeComparisonCharts();
    $("compareSubtitle").textContent = state.compare.scene
      ? `${state.compare.scene}　/　选择同一数据集下至少两份评测结果`
      : "选择同一数据集下的多份评测结果";
    $("compareCharts").innerHTML =
      '<div class="compare-empty">选择同一数据集下至少两种规划配置</div>';
    $("compareTable").innerHTML = "";
    $("compareDetail").hidden = true;
    state.compareTraj = null;
    draw();
    syncAiState("compare");
    return;
  }

  const sampleCount = new Set(
    episodes.flat().map((episode) => episode.uuid),
  ).size;
  $("compareSubtitle").textContent =
    `${state.compare.scene}　/　${sampleCount} 个样例　/　${profiles.size} 种配置`;
  disposeComparisonCharts();
  whenEcharts(() => {
    if (requestId !== compareRequest) return;
    $("compareCharts").innerHTML = COMPARE_METRICS.map(
      ([label, key], index) =>
        `<section class="compare-chart-panel"><div class="compare-chart-heading"><b>${label}</b><span>${key === "ne_mean" ? "越低越好" : "越高越好"}</span></div><div class="compare-chart" id="compareChart${index}"></div></section>`,
    ).join("");
    renderComparisonCharts(selected, COMPARE_METRICS);
  });
  renderCompareTable(selected, episodes);
  syncAiState("compare");
}

// 已选的 chip 与候选浮层
function renderCompareChrome(candidates, selected) {
  const chips = $("compareChips");
  chips.innerHTML = selected
    .map(
      (run) =>
        `<span class="compare-chip">${escapeHTML(compareRunName(run))}<button data-run="${escapeHTML(run.name)}" aria-label="移除">×</button></span>`,
    )
    .join("");
  chips.querySelectorAll("button").forEach((btn) => {
    btn.onclick = () => {
      toggleCompareRun(btn.dataset.run, false);
      if (state.compare.uuid) state.compare.uuid = null;
      renderCompareView();
    };
  });
  const pop = $("comparePop");
  pop.innerHTML =
    candidates
      .map((run) => {
        const on = state.compare.runs.includes(run.name);
        const sr = run.sr != null ? run.sr.toFixed(1) + "%" : "—";
        return `<label class="compare-pop-item"><input type="checkbox" value="${escapeHTML(run.name)}" ${on ? "checked" : ""}>
      <span class="compare-pop-main"><b>${escapeHTML(compareRunName(run))}</b><small>${escapeHTML(runTimeLabel(run.name) || run.name)}　·　${run.num_episodes ?? 0} 个样例　·　SR ${sr}</small></span></label>`;
      })
      .join("") || '<div class="compare-empty">该数据集暂无评测结果</div>';
  pop.querySelectorAll("input").forEach((input) => {
    input.onchange = () => {
      toggleCompareRun(input.value, input.checked);
      if (state.compare.uuid) state.compare.uuid = null;
      renderCompareView();
    };
  });
}

// 逐样例对比表：行是样例，列是各份评测结果，点一行在下面展开轨迹。
function renderCompareTable(runs, episodesByRun) {
  const box = $("compareTable");
  const maps = episodesByRun.map(
    (episodes) => new Map(episodes.map((episode) => [episode.uuid, episode])),
  );
  const uuids = [];
  for (const episodes of episodesByRun) {
    for (const episode of episodes) {
      if (episode?.uuid && !uuids.includes(episode.uuid)) uuids.push(episode.uuid);
    }
  }
  if (!uuids.length) {
    box.innerHTML = '<div class="compare-empty">暂无可对比样例</div>';
    $("compareDetail").hidden = true;
    return;
  }
  if (state.compare.uuid && !uuids.includes(state.compare.uuid)) {
    state.compare.uuid = null;
  }
  const head = runs
    .map((run, index) => {
      const episodes = episodesByRun[index] || [];
      const ok = episodes.filter((episode) => episode.success).length;
      return `<th>${escapeHTML(compareRunName(run))}<small class="cmp-head-sub">${escapeHTML(runTimeLabel(run.name) || run.name)}　·　成功 ${ok}/${episodes.length}</small></th>`;
    })
    .join("");
  const body = uuids
    .map((uuid) => {
      const cells = maps
        .map((map) => {
          const episode = map.get(uuid);
          if (!episode) return '<td class="cmp-none">—</td>';
          const pill = episode.success
            ? '<span class="pill ok">成功</span>'
            : episode.collided
              ? '<span class="pill coll">碰撞</span>'
              : '<span class="pill fail">未完成</span>';
          const ne =
            episode.final_ne != null
              ? `<b class="cmp-ne">${Number(episode.final_ne).toFixed(2)} m</b>`
              : "";
          return `<td>${pill}${ne}</td>`;
        })
        .join("");
      const active = state.compare.uuid === uuid ? " cmp-active" : "";
      return `<tr class="compare-row${active}" data-uuid="${escapeHTML(uuid)}"><td class="mono">${escapeHTML(uuid)}</td>${cells}</tr>`;
    })
    .join("");
  box.innerHTML = `<table class="report-table"><thead><tr><th>样例</th>${head}</tr></thead><tbody>${body}</tbody></table>`;
  box.querySelectorAll(".compare-row").forEach((row) => {
    row.onclick = () => selectCompareSample(row.dataset.uuid);
  });
  if (state.compare.uuid) renderCompareDetail(runs);
  else $("compareDetail").hidden = true;
}

function compareSampleTraj(run, uuid) {
  if (run.demo) return Promise.resolve(demoTraj(run.name, uuid));
  return getJSON(
    `/api/traj?run=${encodeURIComponent(run.name)}&id=${encodeURIComponent(uuid)}`,
  ).catch(() => null);
}

async function selectCompareSample(uuid) {
  const requestId = ++compareRequest;
  state.compare.uuid = uuid;
  $("compareTable")
    .querySelectorAll(".compare-row")
    .forEach((row) =>
      row.classList.toggle("cmp-active", row.dataset.uuid === uuid),
    );
  $("compareEpisodeHeading").textContent = "样例轨迹对比 · " + uuid;
  $("compareDetail").hidden = false;
  const runs = selectedCompareRuns();
  const trajs = await Promise.all(runs.map((run) => compareSampleTraj(run, uuid)));
  if (requestId !== compareRequest) return;
  const series = [];
  let expert = [];
  let target = null;
  let start = null;
  let radius = null;
  runs.forEach((run, index) => {
    const traj = trajs[index];
    if (!traj || !(traj.positions || []).length) return;
    series.push({
      key: run.name,
      label: compareRunName(run),
      color: SERIES_COLORS[index % SERIES_COLORS.length],
      positions: traj.positions,
    });
    if (!expert.length && (traj.expert || []).length) expert = traj.expert;
    if (!target && traj.target) target = traj.target;
    if (!start && traj.start) start = traj.start;
    if (radius == null && traj.radius != null) radius = traj.radius;
  });
  state.compareTraj = { series, expert, target, start, radius };
  renderCompareDetail(runs, trajs);
  draw();
}

// 选中的样例在各配置下的数字，末行是专家路径长度。
function renderCompareDetail(runs, trajs) {
  const t = state.compareTraj;
  $("compareDetail").hidden = false;
  if (!t || !t.series.length) {
    $("compareStats").innerHTML = "";
    return;
  }
  const rows = [`<div>样例: <b>${escapeHTML(state.compare.uuid || "")}</b></div>`];
  if (t.target) {
    rows.push(
      `<div>目标: <b>[${t.target.map((v) => v.toFixed(1)).join(", ")}]</b></div>`,
    );
  }
  rows.push(
    `<div>成功半径: <b>${t.radius != null ? t.radius + " m" : "—"}</b></div>`,
  );
  rows.push('<div class="stats-divider">各配置</div>');
  runs.forEach((run, index) => {
    const traj = trajs ? trajs[index] : null;
    const positions = t.series.find((item) => item.key === run.name)?.positions;
    if (!positions) {
      rows.push(`<div>${escapeHTML(compareRunName(run))}: <b>无轨迹</b></div>`);
      return;
    }
    const episode = (state.compareEpisodes[run.name] || []).find(
      (item) => item.uuid === state.compare.uuid,
    );
    const status = episode
      ? episode.success
        ? "成功"
        : episode.collided
          ? "碰撞"
          : "未完成"
      : "—";
    const ne =
      t.target != null
        ? dist(positions[positions.length - 1], t.target)
        : null;
    const length = pathLength(positions);
    rows.push(
      `<div>${escapeHTML(compareRunName(run))}: <b>${status}　NE ${ne != null ? ne.toFixed(2) + " m" : "—"}　${positions.length} 步　路径 ${length.toFixed(1)} m</b></div>`,
    );
  });
  if ((t.expert || []).length > 1) {
    rows.push('<div class="stats-divider">专家轨迹</div>');
    rows.push(
      `<div>路径长度: <b>${pathLength(t.expert).toFixed(1)} m</b></div>`,
    );
    const first = t.series[0].positions;
    const metrics = expertMetrics(first, t.expert);
    if (metrics) {
      rows.push(`<div>${escapeHTML(t.series[0].label)} 终点偏差: <b>${metrics.fde.toFixed(2)} m</b></div>`);
      rows.push(`<div>${escapeHTML(t.series[0].label)} 平均偏差: <b>${metrics.ade.toFixed(2)} m</b></div>`);
    }
  }
  $("compareStats").innerHTML = rows.join("");
}

function disposeComparisonCharts() {
  comparisonCharts.forEach((chart) => chart.dispose());
  comparisonCharts = [];
}

// 导出 PDF 用浅色，屏幕上的对比弹窗保持深色
const COMPARE_CHART_THEMES = {
  dark: {
    axisLabel: "#8e9f9d",
    categoryLabel: "#cbd6d4",
    axisLine: "#354443",
    splitLine: "#263433",
    barBackground: "#202c2d",
    valueLabel: "#dce6e3",
    imageBackground: "#14201f",
  },
  light: {
    axisLabel: "#6e7f7b",
    categoryLabel: "#253431",
    axisLine: "#c8d8d3",
    splitLine: "#dce5e2",
    barBackground: "#eef3f1",
    valueLabel: "#253431",
    imageBackground: "#ffffff",
  },
};

function applyCompareChartTheme(chart, theme) {
  chart.setOption({
    xAxis: {
      axisLabel: { color: theme.axisLabel },
      axisLine: { lineStyle: { color: theme.axisLine } },
      splitLine: { lineStyle: { color: theme.splitLine } },
    },
    yAxis: { axisLabel: { color: theme.categoryLabel } },
    series: [
      {
        backgroundStyle: { color: theme.barBackground },
        label: { color: theme.valueLabel },
      },
    ],
  });
}

function renderComparisonCharts(selected, rows) {
  if (!window.echarts) return;
  const colors = ["#61d6b2", "#82b8ff", "#ffc86b", "#f18b86", "#b5a0ff"];
  rows.forEach(([label, key, suffix], index) => {
    const values = selected
      .map((run) => Number(run[key]))
      .filter(Number.isFinite);
    const maxValue = key === "ne_mean" ? Math.max(12, ...values) : 100;
    const chart = window.echarts.init($("compareChart" + index));
    chart.setOption({
      animationDuration: 650,
      grid: { left: 78, right: 54, top: 8, bottom: 20 },
      xAxis: {
        type: "value",
        min: 0,
        max: maxValue,
        splitNumber: 4,
        axisLabel: {
          color: "#8e9f9d",
          fontSize: 10,
          formatter: (value) => `${value}${suffix}`,
        },
        axisLine: { lineStyle: { color: "#354443" } },
        splitLine: { lineStyle: { color: "#263433", type: "dashed" } },
      },
      yAxis: {
        type: "category",
        inverse: true,
        data: selected.map(
          (run) => profileText(run.planner) || run.planner || "未知配置",
        ),
        axisLabel: {
          color: "#cbd6d4",
          fontSize: 11,
          width: 70,
          overflow: "truncate",
        },
        axisLine: { show: false },
        axisTick: { show: false },
      },
      tooltip: {
        trigger: "axis",
        axisPointer: { type: "shadow" },
        valueFormatter: (value) => `${Number(value).toFixed(suffix === "%" ? 1 : 2)}${suffix}`,
      },
      series: [
        {
          type: "bar",
          barWidth: 19,
          showBackground: true,
          backgroundStyle: { color: "#202c2d", borderRadius: 4 },
          itemStyle: {
            borderRadius: [0, 4, 4, 0],
            color: (params) => colors[params.dataIndex % colors.length],
          },
          label: {
            show: true,
            position: "right",
            color: "#dce6e3",
            fontSize: 10,
            formatter: (params) =>
              `${Number(params.value).toFixed(suffix === "%" ? 1 : 2)}${suffix}`,
          },
          data: selected.map((run) => Number(run[key])),
        },
      ],
    });
    comparisonCharts.push(chart);
  });
}

// 对比 PDF 用：取一份评测结果的逐用例结果，读不到时给空数组
async function comparisonEpisodes(run) {
  if (run.demo) {
    const batch = DEMO_BATCHES.find((item) => item.name === run.name);
    return batch?.report?.episodes || [];
  }
  try {
    const report = await getJSON(
      `/api/report?run=${encodeURIComponent(run.name)}`,
    );
    return report.episodes || [];
  } catch (error) {
    return [];
  }
}

function comparisonEpisodeCell(ep) {
  if (!ep) return '<td class="cmp-cell cmp-none">—</td>';
  const status = ep.success ? "成功" : ep.collided ? "碰撞" : "未完成";
  const cls = ep.success ? "cmp-ok" : ep.collided ? "cmp-collide" : "cmp-fail";
  const ne =
    ep.final_ne != null && Number.isFinite(Number(ep.final_ne))
      ? `${Number(ep.final_ne).toFixed(2)} m`
      : "—";
  return `<td class="cmp-cell ${cls}"><span>${status}</span><b>${ne}</b></td>`;
}

function comparisonEpisodeTable(runs, episodesByRun) {
  const uuids = [];
  const seen = new Set();
  for (const episodes of episodesByRun) {
    for (const ep of episodes) {
      if (ep && ep.uuid && !seen.has(ep.uuid)) {
        seen.add(ep.uuid);
        uuids.push(ep.uuid);
      }
    }
  }
  if (!uuids.length) return "";
  const byRun = episodesByRun.map(
    (episodes) => new Map(episodes.map((ep) => [ep.uuid, ep])),
  );
  const heads = runs
    .map((run, index) => {
      const episodes = episodesByRun[index];
      const ok = episodes.filter((ep) => ep.success).length;
      const label = profileText(run.planner) || run.planner || "未知配置";
      return `<th>${escapeHTML(label)}<small>${escapeHTML(run.name)} · 成功 ${ok}/${episodes.length}</small></th>`;
    })
    .join("");
  const rows = uuids
    .map(
      (uuid) =>
        `<tr><td class="cmp-uuid mono">${escapeHTML(uuid.length > 16 ? uuid.slice(0, 8) : uuid)}</td>${byRun
          .map((map) => comparisonEpisodeCell(map.get(uuid)))
          .join("")}</tr>`,
    )
    .join("");
  return `<section class="print-episodes"><div class="print-section-title"><span>逐用例对比</span><small>${uuids.length} 个用例　·　${runs.length} 种配置</small></div>
    <table class="print-compare-table"><thead><tr><th class="cmp-uuid">用例</th>${heads}</tr></thead><tbody>${rows}</tbody></table>
    <div class="print-compare-legend">结果列依次为判定与末端距离 NE，同一行是一个用例在各配置下的结果。</div></section>`;
}

function comparisonSelection() {
  return selectedCompareRuns();
}

async function exportComparisonPdf() {
  const runs = comparisonSelection();
  if (runs.length < 2) return;
  await generateAiReport("compare");
}

async function printCompareReport() {
  const scene = state.compare.scene || "";
  const runs = comparisonSelection();
  if (runs.length < 2) return;
  const target = aiTarget("compare");
  if (target && target.demo) state.aiReport = readLocalAi(target);
  const episodesByRun = await Promise.all(runs.map(comparisonEpisodes));
  const metrics = [
    ["成功率 · SR", "sr", "%"],
    ["可达率 · OSR", "osr", "%"],
    ["末端距离 · NE", "ne_mean", " m"],
    ["路径效率 · SPL", "spl", "%"],
  ];
  const demo = runs.some((run) => run.demo);
  // echarts 还没加载完就先补画一次，否则导出的 PDF 会缺图。
  if (!comparisonCharts.length && window.echarts) {
    renderComparisonCharts(runs, COMPARE_METRICS);
  }
  const theme = COMPARE_CHART_THEMES.light;
  comparisonCharts.forEach((chart) => {
    chart.setOption({ animation: false });
    applyCompareChartTheme(chart, theme);
    // setOption 只是排了一帧重绘，强制刷一次再取图，否则可能抓到清屏后的空白画布。
    chart.getZr().flush();
  });
  await nextFrame();
  const chartImages = comparisonCharts.map((chart, index) => ({
    title: metrics[index][0],
    src: chart.getDataURL({
      pixelRatio: 2,
      backgroundColor: theme.imageBackground,
    }),
  }));
  // 截图之后再恢复屏幕上的深色
  comparisonCharts.forEach((chart) =>
    applyCompareChartTheme(chart, COMPARE_CHART_THEMES.dark),
  );
  $("reportPrint").innerHTML =
    `<article class="print-report ${demo ? "is-demo" : ""}">
    <header class="print-report-head"><div><div class="print-brand">UAV-VLN <span>规划配置对比</span></div><div class="print-kicker">SCENE COMPARISON</div><h1>${escapeHTML(scene)}</h1><p>${runs.length} 份评测结果　·　${new Set(runs.map((run) => run.planner)).size} 种配置</p></div>
      <div class="print-stamp">${demo ? "示例数据" : "对比报告"}</div></header>
    <section class="print-metrics compare-print-metrics">${runs.map((run) => `<div><span>${escapeHTML(profileText(run.planner) || run.planner || "未知配置")} · SR</span><b>${run.sr != null ? run.sr.toFixed(1) + "%" : "—"}</b></div>`).join("")}</section>
    <section class="print-chart-grid">${chartImages.map((chart) => `<figure><figcaption>${escapeHTML(chart.title)}</figcaption><img src="${chart.src}" alt="${escapeHTML(chart.title)}对比图"></figure>`).join("")}</section>
    ${comparisonEpisodeTable(runs, episodesByRun)}
    ${aiPrintSection()}
    <footer class="print-report-footer"><span>UAV-VLN · ${demo ? "示例数据" : "Evaluation System"}</span><span>${escapeHTML(new Date().toLocaleString("zh-CN"))}</span></footer></article>`;
  // 图表是 data URL，解码完成前调 print() 会打出空图；等图片就绪再打印。
  await waitImages($("reportPrint"));
  printReportPage();
}

function dist(a, b) {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

// ---------- 3D 画布 ----------
function project(p, center, scale, W, H, az, el) {
  const x = (p[0] - center[0]) * scale;
  const y = (p[1] - center[1]) * scale;
  const z = (p[2] - center[2]) * scale;
  const x1 = x * Math.cos(az) - y * Math.sin(az);
  const y1 = x * Math.sin(az) + y * Math.cos(az);
  // z 朝下（NED），屏幕上取 -z 为向上
  const up = -z * Math.cos(el) - y1 * Math.sin(el);
  return [W / 2 + x1, H / 2 - up];
}

function draw() {
  if (state.view === "compare") {
    drawScene($("traj3dCompare"), $("compareLegend"), state.compareTraj);
  } else {
    drawScene($("traj3d"), $("trajLegend"), state.traj);
  }
}

function renderTrajLegend(box, t) {
  const series = (t?.series || []).filter((item) => (item.positions || []).length);
  if (!series.length) {
    box.hidden = true;
    box.innerHTML = "";
    return;
  }
  const items = series.map(
    (item) =>
      `<span class="legend-series" style="color:${item.color}">${escapeHTML(item.label)}</span>`,
  );
  if ((t.expert || []).length > 1) items.push('<span class="legend-expert">专家</span>');
  items.push('<span class="legend-start">起点</span>');
  if (t.target) items.push('<span class="legend-target">目标</span>');
  box.innerHTML = items.join("");
  box.hidden = false;
}

function drawScene(cv, legend, t) {
  const ctx = cv.getContext("2d");
  // 按显示尺寸 × devicePixelRatio 渲染，高分屏不糊、拉伸不变形。
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const cssW = cv.clientWidth || 640;
  const cssH = cv.clientHeight || 440;
  const bw = Math.round(cssW * dpr),
    bh = Math.round(cssH * dpr);
  if (cv.width !== bw || cv.height !== bh) {
    cv.width = bw;
    cv.height = bh;
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const W = cssW,
    H = cssH;

  // 背景径向渐变（看着有纵深）
  ctx.clearRect(0, 0, W, H);
  const bg = ctx.createRadialGradient(
    W * 0.5,
    H * 0.4,
    30,
    W * 0.5,
    H * 0.5,
    Math.max(W, H) * 0.8,
  );
  bg.addColorStop(0, chartColors.panel);
  bg.addColorStop(1, chartColors.background);
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, W, H);

  const series = (t?.series || []).filter((item) => (item.positions || []).length);
  const expert = Array.isArray(t?.expert) ? t.expert : [];
  renderTrajLegend(legend, t);
  if (!series.length) {
    ctx.fillStyle = chartColors.text;
    ctx.font = "13px sans-serif";
    ctx.textAlign = "center";
    ctx.fillText("暂无轨迹", W / 2, H / 2);
    ctx.textAlign = "start";
    return;
  }

  const all = [];
  for (const item of series) all.push(...item.positions);
  for (const point of expert) all.push(point);
  if (t.target) all.push(t.target);
  const mn = [Infinity, Infinity, Infinity],
    mx = [-Infinity, -Infinity, -Infinity];
  for (const point of all)
    for (let i = 0; i < 3; i++) {
      mn[i] = Math.min(mn[i], point[i]);
      mx[i] = Math.max(mx[i], point[i]);
    }
  const center = [
    (mn[0] + mx[0]) / 2,
    (mn[1] + mx[1]) / 2,
    (mn[2] + mx[2]) / 2,
  ];
  // 固定取景，与 main 一致：缩放按三维跨度一次算定，转轴是包围盒中心。
  // 拖动只改视角，不重算缩放/中心，避免旋转时画面呼吸、转轴漂移。
  const span = Math.max(mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2], 1);
  const scale = (Math.min(W, H) * 0.72) / span;
  const proj = (point) => project(point, center, scale, W, H, state.az, state.el);
  const targetRing =
    t.target && t.radius != null
      ? Array.from({ length: 64 }, (_, i) => {
          const angle = (i / 64) * Math.PI * 2;
          return [
            t.target[0] + t.radius * Math.cos(angle),
            t.target[1] + t.radius * Math.sin(angle),
            t.target[2],
          ];
        })
      : [];

  // 地面参考面：取轨迹最低处 z（NED 里 z 越大越靠下）
  const zG = mx[2];
  const padX = (mx[0] - mn[0]) * 0.25 + 1,
    padY = (mx[1] - mn[1]) * 0.25 + 1;
  const X0 = mn[0] - padX,
    X1 = mx[0] + padX,
    Y0 = mn[1] - padY,
    Y1 = mx[1] + padY;
  const corners = [
    proj([X0, Y0, zG]),
    proj([X1, Y0, zG]),
    proj([X1, Y1, zG]),
    proj([X0, Y1, zG]),
  ];

  // 地面菱形填充
  ctx.save();
  ctx.beginPath();
  ctx.moveTo(corners[0][0], corners[0][1]);
  for (let i = 1; i < 4; i++) ctx.lineTo(corners[i][0], corners[i][1]);
  ctx.closePath();
  const gg = ctx.createLinearGradient(
    corners[0][0],
    corners[0][1],
    corners[2][0],
    corners[2][1],
  );
  gg.addColorStop(0, "rgba(76,194,165,0.10)");
  gg.addColorStop(1, "rgba(76,194,165,0.02)");
  ctx.fillStyle = gg;
  ctx.fill();
  ctx.restore();

  // 地面网格
  const N = 8;
  ctx.strokeStyle = "rgba(141,160,168,0.22)";
  ctx.lineWidth = 1;
  for (let i = 0; i <= N; i++) {
    const fx = X0 + ((X1 - X0) * i) / N;
    const a = proj([fx, Y0, zG]),
      b = proj([fx, Y1, zG]);
    ctx.beginPath();
    ctx.moveTo(a[0], a[1]);
    ctx.lineTo(b[0], b[1]);
    ctx.stroke();
    const fy = Y0 + ((Y1 - Y0) * i) / N;
    const c = proj([X0, fy, zG]),
      d = proj([X1, fy, zG]);
    ctx.beginPath();
    ctx.moveTo(c[0], c[1]);
    ctx.lineTo(d[0], d[1]);
    ctx.stroke();
  }

  // 高度垂线只在单条轨迹时画，多条会糊成一片
  if (series.length === 1) {
    const pts = series[0].positions;
    ctx.save();
    ctx.strokeStyle = "rgba(76,194,165,0.18)";
    ctx.setLineDash([3, 4]);
    ctx.lineWidth = 1;
    const stepN = Math.max(1, Math.floor(pts.length / 24));
    for (let i = 0; i < pts.length; i += stepN) {
      const point = pts[i];
      const a = proj(point),
        b = proj([point[0], point[1], zG]);
      ctx.beginPath();
      ctx.moveTo(a[0], a[1]);
      ctx.lineTo(b[0], b[1]);
      ctx.stroke();
    }
    ctx.restore();
  }

  // 成功半径球（水平圆）
  if (targetRing.length) {
    ctx.strokeStyle = chartColors.target;
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    targetRing.forEach((point, i) => {
      const [x, y] = proj(point);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.closePath();
    ctx.stroke();
  }

  // 专家轨迹：虚线，画在模型轨迹下方
  if (expert.length > 1) {
    ctx.save();
    ctx.strokeStyle = EXPERT_COLOR;
    ctx.lineWidth = 2;
    ctx.setLineDash([6, 5]);
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    ctx.beginPath();
    const e0 = proj(expert[0]);
    ctx.moveTo(e0[0], e0[1]);
    for (let i = 1; i < expert.length; i++) {
      const e = proj(expert[i]);
      ctx.lineTo(e[0], e[1]);
    }
    ctx.stroke();
    ctx.restore();
  }

  // 每条模型轨迹：先一道同色发光底线，再叠细线
  ctx.save();
  ctx.lineJoin = "round";
  ctx.lineCap = "round";
  for (const item of series) {
    const pts = item.positions;
    ctx.save();
    ctx.shadowColor = item.color;
    ctx.shadowBlur = series.length > 1 ? 6 : 10;
    ctx.strokeStyle = item.color;
    ctx.globalAlpha = 0.28;
    ctx.lineWidth = 5;
    ctx.beginPath();
    const s0 = proj(pts[0]);
    ctx.moveTo(s0[0], s0[1]);
    for (let i = 1; i < pts.length; i++) {
      const point = proj(pts[i]);
      ctx.lineTo(point[0], point[1]);
    }
    ctx.stroke();
    ctx.restore();

    ctx.strokeStyle = item.color;
    ctx.globalAlpha = 1;
    ctx.lineWidth = 2;
    ctx.beginPath();
    const p0 = proj(pts[0]);
    ctx.moveTo(p0[0], p0[1]);
    for (let i = 1; i < pts.length; i++) {
      const point = proj(pts[i]);
      ctx.lineTo(point[0], point[1]);
    }
    ctx.stroke();
  }
  ctx.restore();

  // 标记颜色与图例对应。
  const marker = (point, color, r) => {
    const s = proj(point);
    ctx.save();
    ctx.shadowColor = color;
    ctx.shadowBlur = 12;
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(s[0], s[1], r, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();
    ctx.strokeStyle = "rgba(255,255,255,0.85)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.arc(s[0], s[1], r, 0, Math.PI * 2);
    ctx.stroke();
  };
  marker(series[0].positions[0], chartColors.start, 5);
  for (const item of series) {
    marker(item.positions[item.positions.length - 1], item.color, 4);
  }
  if (t.target) marker(t.target, chartColors.target, 6);
}

// ---------- 视图切换 ----------
function showView(view) {
  state.view = view === "compare" ? "compare" : "eval";
  document.querySelectorAll(".report-tab").forEach((tab) => {
    const on = tab.dataset.view === state.view;
    tab.classList.toggle("active", on);
    tab.setAttribute("aria-selected", String(on));
  });
  $("evalView").hidden = state.view !== "eval";
  $("compareView").hidden = state.view !== "compare";
  $("evalActions").hidden = state.view !== "eval";
  $("compareActions").hidden = state.view !== "compare";
  if (state.view === "compare") {
    closeComparePop();
    openCompareView();
  } else {
    draw();
    syncAiState("run");
  }
}

function bindViewTabs() {
  document.querySelectorAll(".report-tab").forEach((tab) => {
    tab.onclick = () => {
      if (tab.dataset.view === state.view) return;
      showView(tab.dataset.view);
    };
  });
  $("compareScene").onchange = () => {
    state.compare.scene = $("compareScene").value;
    state.compare.runs = defaultCompareRuns(state.compare.scene);
    state.compare.uuid = null;
    renderCompareView();
  };
  $("compareAddBtn").onclick = (event) => {
    event.stopPropagation();
    const pop = $("comparePop");
    pop.hidden = !pop.hidden;
    $("compareAddBtn").setAttribute("aria-expanded", String(!pop.hidden));
  };
  $("comparePop").onclick = (event) => event.stopPropagation();
  document.addEventListener("click", closeComparePop);
}

function closeComparePop() {
  $("comparePop").hidden = true;
  $("compareAddBtn").setAttribute("aria-expanded", "false");
}

// 拖拽旋转
function bindDrag() {
  for (const cv of [$("traj3d"), $("traj3dCompare")]) {
    bindCanvasDrag(cv);
  }
}

function bindCanvasDrag(cv) {
  cv.addEventListener("mousedown", (e) => {
    state.dragging = true;
    state.lastMouse = [e.clientX, e.clientY];
  });
  window.addEventListener("mouseup", () => {
    state.dragging = false;
  });
  window.addEventListener("mousemove", (e) => {
    if (!state.dragging) return;
    const dx = e.clientX - state.lastMouse[0];
    const dy = e.clientY - state.lastMouse[1];
    state.lastMouse = [e.clientX, e.clientY];
    state.az -= dx * 0.01;
    state.el = Math.max(-1.4, Math.min(1.4, state.el + dy * 0.01));
    draw();
  });
}

function bindCamTabs() {
  document.querySelectorAll(".cam-tabs button").forEach((btn) => {
    btn.onclick = () => {
      document.querySelectorAll(".cam-tabs button").forEach((item) => {
        item.classList.toggle("active", item === btn);
        item.setAttribute("aria-pressed", String(item === btn));
      });
      state.cam = btn.dataset.cam;
      if (state.demoActive) {
        $("camEmpty").textContent = "示例数据无画面";
        refreshCamView();
        return;
      }
      if (state.viewSaved || !state.selectedUuid) {
        refreshCamView();
        return;
      }
      updateFrame();
    };
  });
}

// ---------- 发起评测 ----------
async function postJSON(url, body) {
  const r = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
  let data = null;
  try {
    data = await r.json();
  } catch (_) {}
  if (!r.ok) throw new Error((data && data.error) || "HTTP " + r.status);
  return data;
}

let lastActive = false;

function setRunState(text, on) {
  const el = $("runState");
  el.textContent = text;
  el.classList.toggle("on", !!on);
}

function setLaunchDisabled(disabled) {
  $("batchBtn").disabled = disabled || !$("sceneSelect").value;
  document.querySelectorAll(".ep-test").forEach((b) => (b.disabled = disabled));
}

let lastProfileSig = null;
const profileLabels = {}; // profile id -> 中文名（default→世界模型，vlm→普通VLM）
// 只返回已知的中文名；未知/缺失返回空串（老数据没有 profile 就不显示，不显示裸 id）。
function profileText(id) {
  if (!id) return "";
  return profileLabels[id] || "";
}
// 规划器下拉：选项来自主服务（世界模型/普通VLM）。默认为主界面当前 profile，可手动改；
// 选了就用所选 profile 跑评测（仅影响评测，不动主界面实时会话）。
async function loadPlannerProfile() {
  const sel = $("modeSelect");
  let p;
  try {
    p = await getJSON("/api/eval/profile");
  } catch (e) {
    p = { online: false };
  }
  setPlannerLink(p.planner_port ?? 8000);
  if (!p.online) {
    if (lastProfileSig !== "offline") {
      sel.innerHTML = "";
      const opt = document.createElement("option");
      opt.value = "";
      opt.textContent = "主界面未连接";
      sel.appendChild(opt);
      lastProfileSig = "offline";
    }
    return;
  }
  const profiles = p.profiles || [];
  for (const info of profiles) {
    if (info.id) profileLabels[info.id] = info.label || info.id;
  }
  const sig = profiles.map((x) => x.id + ":" + x.label).join(",");
  if (sig !== lastProfileSig) {
    lastProfileSig = sig;
    sel.innerHTML = "";
    for (const info of profiles) {
      const opt = document.createElement("option");
      opt.value = info.id;
      opt.textContent = info.label || info.id;
      sel.appendChild(opt);
    }
    state.profileTouched = false; // 选项变了，重置为跟随主界面
  }
  // 默认跟随主界面当前值；用户手动选过就不再覆盖。
  if (!state.profileTouched && p.current) sel.value = p.current;
}

async function loadDataset() {
  let data;
  try {
    data = await getJSON("/api/dataset");
  } catch (e) {
    return;
  }
  const sel = $("sceneSelect");
  sel.innerHTML = "";
  for (const s of data.scenes || []) {
    const opt = document.createElement("option");
    opt.value = s.id;
    opt.textContent = `${s.id} (${s.num_episodes})`;
    sel.appendChild(opt);
  }
  sel.onchange = () => loadEpisodes(sel.value);
  setLaunchDisabled(lastActive);
  if (sel.value) await loadEpisodes(sel.value);
  else $("epList").innerHTML = '<div class="stats">暂无可评测的数据集。</div>';
}

async function loadEpisodes(scene) {
  const box = $("epList");
  box.innerHTML = "";
  if (!scene) return;
  let data;
  try {
    data = await getJSON(`/api/episodes?scene=${encodeURIComponent(scene)}`);
  } catch (e) {
    return;
  }
  if (scene !== $("sceneSelect").value) return;
  for (const ep of data.episodes || []) {
    const row = document.createElement("div");
    row.className = "ep";
    const info = document.createElement("div");
    info.className = "info";
    const ins = document.createElement("div");
    ins.className = "ins";
    ins.textContent = ep.instruction || "(无指令)";
    ins.title = ep.instruction || "";
    const uid = document.createElement("div");
    uid.className = "uid";
    uid.textContent = (ep.uuid || "").slice(0, 18);
    info.appendChild(ins);
    info.appendChild(uid);
    const btn = document.createElement("button");
    btn.className = "ep-test";
    btn.textContent = "测试";
    btn.disabled = lastActive;
    btn.onclick = () => startRun(scene, [ep.uuid]);
    row.appendChild(info);
    row.appendChild(btn);
    box.appendChild(row);
  }
}

async function startRun(scene, uuids) {
  if (!scene) {
    setRunState("先选一个数据集", false);
    return;
  }
  if (state.demoActive && !state.demoPinned) {
    state.demoActive = false;
    clearSelection();
  }
  const profile = $("modeSelect").value || null;
  const label = ($("modeSelect").selectedOptions[0] || {}).textContent || "";
  setRunState(
    `提交中: ${scene}${uuids ? " / 1集" : " / 全数据集"}${label ? " (" + label + ")" : ""}…`,
    false,
  );
  try {
    await postJSON("/api/start", { scene, uuids: uuids || null, profile });
    setRunState(`已提交，数据集 ${scene} 启动中…`, true);
    await pollRunStatusOnce();
  } catch (e) {
    setRunState("启动失败: " + e.message, false);
  }
}

async function stopRun() {
  if (!confirm("停止当前评测？已完成的样例结果会保留。")) return;
  const btn = $("stopBtn");
  btn.disabled = true;
  try {
    const res = await postJSON("/api/stop", {
      run: state.latestRun || state.summaryRun || "",
    });
    setRunState(res.stopped ? "已停止评测" : res.reason || "停止失败", false);
  } catch (e) {
    setRunState("停止失败: " + e.message, false);
  } finally {
    btn.disabled = false;
  }
  await pollRunStatusOnce();
  await poll();
}

async function pollRunStatusOnce() {
  let s;
  try {
    s = await getJSON("/api/runstatus");
  } catch (e) {
    return;
  }
  const active = !!s.active;
  setLaunchDisabled(active);
  if (active) {
    const pn = profileText(s.profile) || s.profile;
    setRunState(`运行中: ${s.scene}${pn ? " (" + pn + ")" : ""}…`, true);
    // 跟随最新 run（刚起的那个）
    await poll();
  } else if (lastActive) {
    const code = s.returncode;
    setRunState(`已结束${code != null ? " (exit " + code + ")" : ""}`, false);
    await poll();
  } else if (s.scene) {
    setRunState(
      `上次: ${s.scene}${s.returncode != null ? " 已结束" : ""}`,
      false,
    );
  }
  lastActive = active;
}

async function pollRunStatus() {
  await pollRunStatusOnce();
  setTimeout(pollRunStatus, 2000);
}

// ---------- 已保存执行记录（规划器「保存执行记录」写入） ----------
let savedSig = null; // 记录目录集合签名；null=尚未渲染，避免每 2s 重建闪烁
async function loadSaved() {
  let data;
  try {
    data = await getJSON("/api/saved");
  } catch (e) {
    return;
  }
  const records = data.records || [];
  const sig = JSON.stringify([records, state.viewDir, profileLabels]);
  if (sig === savedSig) return; // 没有增删，不重建
  savedSig = sig;
  const box = $("savedList");
  const scrollTop = box.scrollTop;
  box.innerHTML = "";
  if (!records.length) {
    const empty = document.createElement("div");
    empty.className = "stats";
    empty.textContent = "还没有执行记录（在导航系统里点「保存执行记录」）。";
    box.appendChild(empty);
    return;
  }
  for (const r of records) {
    const div = document.createElement("div");
    div.className = "card" + (r.dir === state.viewDir ? " active" : "");
    const sr = r.sr != null ? (r.sr * 100).toFixed(0) + "%" : "—";
    const pill = r.success
      ? '<span class="pill ok">成功</span>'
      : '<span class="pill fail">未成</span>';
    const ptxt = profileText(r.planner_profile);
    const ptag = ptxt
      ? `<span class="pill model">${escapeHTML(ptxt)}</span>`
      : "";
    div.innerHTML = `<div class="row1"><span class="uuid">${escapeHTML(r.name || r.dir)}</span>
         <span class="row1-right">${ptag}${pill}<button class="card-del" aria-label="删除该记录" title="删除该记录">×</button></span></div>
       <div class="scene">${escapeHTML(r.map || "")}</div>
       <div class="meta"><span>SR ${sr}</span><span>末距 ${r.final_distance_m != null ? r.final_distance_m.toFixed(2) + "m" : "—"}</span></div>`;
    div.querySelector(".uuid").title = r.name || r.dir;
    div.querySelector(".card-del").onclick = (ev) =>
      deleteSaved(r.dir, div, ev);
    div.onclick = () => {
      viewSaved(r.dir);
      revealViewer();
    };
    box.appendChild(div);
  }
  box.scrollTop = scrollTop;
}

async function deleteSaved(dir, card, ev) {
  ev.stopPropagation();
  if (!confirm(`删除该执行记录？\n${dir}`)) return;
  card.remove(); // 先从界面移除，立刻见效（不等网络、不刷新）
  savedSig = null; // 允许随后用服务器实际结果对齐重建
  if (state.viewSaved && state.viewDir === dir) {
    clearSelection();
    setSavedMetrics(null);
  }
  try {
    await postJSON("/api/saved/delete", { dir });
  } catch (e) {
    alert("删除失败：" + e.message);
  }
  await loadSaved(); // 对齐服务器（删除失败则该卡片会重新出现）
}

async function viewSaved(dir) {
  const requestId = ++selectionRequest;
  let rec;
  try {
    rec = await getJSON(`/api/saved/traj?dir=${encodeURIComponent(dir)}`);
  } catch (e) {
    return;
  }
  if (requestId !== selectionRequest) return;
  showView("eval");
  state.selectedUuid = null;
  state.run = null;
  state.viewSaved = true;
  state.viewDir = dir;
  loadSaved();
  setViewerTitle("已保存记录: " + (rec.name || dir));
  $("reportOverview").hidden = false;
  $("viewerDetail").hidden = false;
  $("viewer").classList.add("has-episode");
  $("exportReportBtn").disabled = true;
  renderAiPanel("");
  $("reportSubtitle").textContent =
    `${escapeHTML(rec.map || "")}　/　已保存执行记录`;
  state.traj = {
    series: [
      {
        key: dir,
        label: "已保存记录",
        color: SERIES_COLORS[0],
        positions: rec.positions || [],
      },
    ],
    expert: [],
    target: null,
    start: rec.start,
    radius: null,
  };
  // 已保存记录只有轨迹+指标，没有相机帧
  refreshCamView();
  const pct = rec.sr != null ? (rec.sr * 100).toFixed(0) + "%" : "—";
  $("epStats").innerHTML =
    `<div>目标: <b>${escapeHTML(rec.target_description || "—")}</b></div>
     <div>成功: <b>${rec.success ? "是" : "否"}</b> (SR ${pct})</div>
     <div>末距离: <b>${rec.final_distance_m != null ? rec.final_distance_m.toFixed(2) + " m" : "—"}</b></div>
     <div>轨迹点: <b>${(rec.positions || []).length}</b></div>`;
  setSavedMetrics(rec);
  draw();
}

// 顶部指标改为显示所选「已保存记录」自身的值（切回历史 run 时 poll 会恢复）。
function setSavedMetrics(rec) {
  $("m-sr").textContent =
    rec?.sr != null ? (rec.sr * 100).toFixed(1) + "%" : "—";
  $("m-osr").textContent = "—";
  $("m-ne").textContent =
    rec?.final_distance_m != null ? rec.final_distance_m.toFixed(1) + "m" : "—";
  $("m-spl").textContent = "—";
}

function bindResTabs() {
  document.querySelectorAll(".res-tab").forEach((btn) => {
    btn.onclick = () => {
      const showSaved = btn.dataset.tab === "saved";
      if (state.savedTabVisible === showSaved) return;
      document.querySelectorAll(".res-tab").forEach((item) => {
        item.classList.toggle("active", item === btn);
        item.setAttribute("aria-pressed", String(item === btn));
      });
      state.savedTabVisible = showSaved;
      clearSelection();
      $("savedList").hidden = !showSaved;
      $("cards").hidden = showSaved;
      if (showSaved) {
        setSavedMetrics(null);
        loadSaved();
      } else {
        poll();
      }
    };
  });
}

async function main() {
  setPlannerLink();
  const observer = new ResizeObserver(draw);
  observer.observe($("traj3d"));
  observer.observe($("traj3dCompare"));
  bindViewTabs();
  bindDrag();
  bindCamTabs();
  bindCamImages();
  bindResTabs();
  $("batchBtn").onclick = () => startRun($("sceneSelect").value, null);
  $("stopBtn").onclick = stopRun;
  $("exportReportBtn").onclick = exportReport;
  $("viewAiBtn").onclick = () => viewSavedAi("run");
  $("viewCompareAiBtn").onclick = () => viewSavedAi("compare");
  $("aiDialogClose").onclick = () => $("aiDialog").close();
  $("aiCancelBtn").onclick = () => $("aiDialog").close();
  $("exportCompareBtn").onclick = exportComparisonPdf;
  // 用户手动选 profile 后停止自动跟随主界面当前值。
  $("modeSelect").onchange = () => {
    state.profileTouched = true;
  };
  renderDemoBoard();
  await loadDataset();
  await loadPlannerProfile();
  await poll();
  setInterval(poll, 2000);
  // 每 3s 同步一次主界面 profile（只读镜像），主界面切了这里跟着变。
  setInterval(loadPlannerProfile, 3000);
  // 「执行记录」标签可见时，每 2s 拉一次，新增/删除都自动反映（无增删则跳过多余重建）。
  setInterval(() => {
    if (state.savedTabVisible) loadSaved();
  }, 2000);
  pollRunStatus();
}

main();
