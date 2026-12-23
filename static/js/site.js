import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { Line2 } from "three/addons/lines/Line2.js";
import { LineGeometry } from "three/addons/lines/LineGeometry.js";
import { LineMaterial } from "three/addons/lines/LineMaterial.js";

const COLORS = {
  0: "#2a78d6",
  1: "#eb6834",
  2: "#1baf7a",
  3: "#eda100",
  4: "#4a3aa7",
};

const STATE_COLOR = {
  direct: "#2a78d6",
  mesh_route: "#1baf7a",
  no_link: "#c9c9c4",
  unknown: "#e8e8e4",
};

const CAD_COLORS = {
  lidar: "#2e2e33",
  cameras: "#2a78d6",
  imu: "#eb6834",
  gnss: "#1baf7a",
  radio: "#eda100",
  compute: "#4a3aa7",
  power: "#8c8c85",
  display: "#598cbf",
  enclosure: "#c7c7be",
};

const CAD_LABELS = {
  lidar: "Ouster OS1 LiDAR",
  cameras: "FLIR Blackfly S (stereo)",
  imu: "VectorNav VN-100",
  gnss: "u-blox ZED-F9T",
  radio: "Doodle Labs RM-2450",
  compute: "Jetson Orin Nano",
  power: "Power distribution",
  display: "Status display",
  enclosure: "Enclosure",
};

const CAD_EXPLODE = {
  lidar: { to: [0, 0.1, -0.36], at: [0, 0.45] },
  enclosure: { to: [0, -0.08, 0], at: [0, 0.45] },
  cameras: { to: [-0.2, 0, 0], at: [0.1, 0.55] },
  display: { to: [0.2, 0, 0], at: [0.1, 0.55] },
  power: { to: [0, 0.1, 0.24], at: [0.2, 0.65] },
  compute: { to: [0, 0.42, 0], at: [0.3, 0.8] },
  radio: { to: [0, 0.3, 0], at: [0.4, 0.88] },
  gnss: { to: [0, 0.2, 0], at: [0.5, 0.94] },
  imu: { to: [0, 0.1, 0], at: [0.55, 1] },
};

const ROBOT_PHOTOS = {
  0: { file: "static/images/robots/spot.webp?v=3", w: 257, h: 555 },
  1: { file: "static/images/robots/scout.webp?v=3", w: 436, h: 342 },
  2: { file: "static/images/robots/hunter.webp?v=3", w: 436, h: 354 },
  3: { file: "static/images/robots/go2w.webp?v=3", w: 361, h: 555 },
  4: { file: "static/images/robots/go2.webp?v=3", w: 436, h: 412 },
};

const GT_COLOR = "#9a9a94";
const TRAIL_GAP_S = 60;

async function loadJSON(path) {
  const res = await fetch(path);
  if (!res.ok) throw new Error(`Failed to load ${path}`);
  return res.json();
}

// trajectories.json holds every ground-truth pose in the campus map frame, [t, x, y, z]. The 2D map takes the same
// poses as [t, lat, lon, z], placed with the georeference stored in the file: Web Mercator metres = K * R (x, y) + t.
function geoTrajectories(traj) {
  const { R, t: [tx, ty], K } = traj.georef;
  const E = 20037508.34;
  const payloads = {};
  for (const [pid, payload] of Object.entries(traj.payloads)) {
    const points = payload.points.map(([t, x, y, z]) => {
      const mx = K * (R[0][0] * x + R[0][1] * y) + tx;
      const my = K * (R[1][0] * x + R[1][1] * y) + ty;
      return [t, (Math.atan(Math.sinh((my / E) * Math.PI)) * 180) / Math.PI, (mx / E) * 180, z];
    });
    payloads[pid] = { ...payload, points };
  }
  return { payloads };
}

// Index of the first point later than t (points sorted by time).
function countUpTo(points, t) {
  let lo = 0;
  let hi = points.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (points[mid][0] <= t) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

function fmtClock(t) {
  const d = new Date(t * 1000);
  return (
    d.toLocaleTimeString("en-US", {
      timeZone: "America/New_York",
      hour: "2-digit",
      minute: "2-digit",
      second: "2-digit",
      hour12: false,
    }) + " EST"
  );
}

function initTheme() {
  const root = document.documentElement;
  const btn = document.getElementById("themeToggle");
  const saved = localStorage.getItem("neuroam-theme");
  const preferDark = window.matchMedia("(prefers-color-scheme: dark)").matches;
  const theme = saved || (preferDark ? "dark" : "light");
  root.setAttribute("data-theme", theme);
  btn.textContent = theme === "dark" ? "Light" : "Dark";
  btn.addEventListener("click", () => {
    const next = root.getAttribute("data-theme") === "dark" ? "light" : "dark";
    root.setAttribute("data-theme", next);
    localStorage.setItem("neuroam-theme", next);
    btn.textContent = next === "dark" ? "Light" : "Dark";
    window.dispatchEvent(new CustomEvent("neuroam-theme", { detail: next }));
  });
}

function initHeroParallax() {
  const hero = document.getElementById("hero");
  if (!hero || !document.getElementById("heroParallax")) return;
  const reduce = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  if (reduce) return;

  let pointerX = 0;
  let pointerY = 0;
  let hasPointer = false;
  let currX = 0;
  let currY = 0;
  let start = performance.now();
  let visible = true;

  const tick = (now) => {
    if (!visible) {
      requestAnimationFrame(tick);
      return;
    }
    const t = (now - start) / 1000;
    const idleX = Math.sin(t * 0.35) * 0.28 + Math.sin(t * 0.11) * 0.12;
    const idleY = Math.cos(t * 0.27) * 0.22 + Math.cos(t * 0.09) * 0.1;
    const targetX = hasPointer ? pointerX * 0.85 + idleX * 0.25 : idleX;
    const targetY = hasPointer ? pointerY * 0.85 + idleY * 0.25 : idleY;
    currX += (targetX - currX) * 0.06;
    currY += (targetY - currY) * 0.06;
    hero.style.setProperty("--hero-x", currX.toFixed(4));
    hero.style.setProperty("--hero-y", currY.toFixed(4));
    requestAnimationFrame(tick);
  };
  requestAnimationFrame(tick);

  hero.addEventListener(
    "pointermove",
    (e) => {
      const r = hero.getBoundingClientRect();
      hasPointer = true;
      pointerX = ((e.clientX - r.left) / r.width) * 2 - 1;
      pointerY = ((e.clientY - r.top) / r.height) * 2 - 1;
    },
    { passive: true }
  );

  hero.addEventListener(
    "pointerleave",
    () => {
      hasPointer = false;
    },
    { passive: true }
  );

  const onScroll = () => {
    const r = hero.getBoundingClientRect();
    visible = r.bottom > 0 && r.top < window.innerHeight;
    if (!visible) return;
    const progress = 1 - Math.min(1, Math.max(0, r.bottom / (r.height + window.innerHeight * 0.35)));
    hero.style.setProperty("--hero-scroll", progress.toFixed(4));
  };
  window.addEventListener("scroll", onScroll, { passive: true });
  onScroll();
}

// Overview: the dataset totals, then one card per robot (suggested by Zihao). Clicking a card opens the platform
// table below the cards with that robot's row highlighted, and beside the table the robot's own map from the paper's
// Fig. 1, which opens larger on click.
const LOCOMOTION = { 0: "Legged", 1: "Wheeled", 2: "Wheeled", 3: "Wheel-legged", 4: "Legged" };
// tools/build_robot_maps.py: <slug>.webp beside the table, <slug>_large.webp for the larger view
const ROBOT_MAPS = {
  0: { slug: "spot", w: 960, h: 711 },
  1: { slug: "scout", w: 960, h: 784 },
  2: { slug: "hunter", w: 960, h: 760 },
  3: { slug: "go2w", w: 960, h: 808 },
  4: { slug: "go2", w: 960, h: 691 },
};
const ROBOT_MAP_DIR = "static/images/robots/maps/";
const ROBOT_MAP_V = "?v=2";

function renderOverview(platforms) {
  const totalsHost = document.getElementById("ovTotals");
  if (totalsHost) {
    const T = platforms.totals;
    totalsHost.innerHTML = [
      [T.sequences, "sequences"],
      [`${T.hours} h`, "duration"],
      [`${T.km} km`, "distance"],
      [T.floors, "floors"],
      [T.elevators, "elevator rides"],
    ]
      .map(([v, l]) => `<div><b>${v}</b><span>${l}</span></div>`)
      .join("");
  }
  const host = document.getElementById("overviewBody");
  if (!host) return;
  const P = platforms.platforms;
  const T = platforms.totals;
  const minutes = P.reduce((a, p) => a + p.duration_min, 0);
  const photo = (p) => {
    const ph = ROBOT_PHOTOS[p.id];
    return `<img src="${ph.file}" alt="P${p.id} ${p.robot} with the NeuROAM payload" width="${ph.w}" height="${ph.h}" loading="lazy">`;
  };
  host.className = "ov-pick";
  host.innerHTML = `
    <div class="ov-cards">${P.map(
      (p) => `<button type="button" class="ov-card" data-pid="${p.id}" aria-expanded="false" aria-controls="ovDrop" style="--accent:${COLORS[p.id]}">
        <span class="ov-photo">${photo(p)}</span>
        <span class="ov-cap"><span class="ov-name"><b>P${p.id}</b> ${p.robot}</span><i class="ov-chev" aria-hidden="true"></i></span>
      </button>`
    ).join("")}</div>
    <div class="ov-drop" id="ovDrop" inert>
      <div class="ov-drop-clip">
        <div class="ov-detail">
          <div class="table-wrap">
            <table class="ov-table">
              <thead><tr><th>Robot</th><th class="ov-loc">Locomotion</th><th class="num">Sequences</th><th class="num">Duration</th><th class="num">Distance</th></tr></thead>
              <tbody>${P.map(
                (p) => `<tr data-pid="${p.id}" style="--accent:${COLORS[p.id]}">
                  <td class="ov-table-name"><b>P${p.id}</b> ${p.robot}<span class="ov-inline">${LOCOMOTION[p.id]}</span></td>
                  <td class="ov-loc">${LOCOMOTION[p.id]}</td>
                  <td class="num">${p.sequences}</td>
                  <td class="num">${Math.round(p.duration_min)}&nbsp;min</td>
                  <td class="num">${p.distance_km.toFixed(2)}&nbsp;km</td>
                </tr>`
              ).join("")}</tbody>
              <tfoot><tr><td>Total</td><td class="ov-loc"></td><td class="num">${T.sequences}</td><td class="num">${Math.round(minutes)}&nbsp;min</td><td class="num">${T.km}&nbsp;km</td></tr></tfoot>
            </table>
          </div>
          <button type="button" class="ov-mapview" aria-label="Enlarge the map">
            ${P.map((p) => {
              const m = ROBOT_MAPS[p.id];
              return `<img data-src="${ROBOT_MAP_DIR}${m.slug}.webp${ROBOT_MAP_V}" alt="Point cloud map of P${p.id} ${p.robot}" width="${m.w}" height="${m.h}">`;
            }).join("")}
            <span class="ov-mapcap"><span class="ov-mapname"></span><span class="ov-maphint">Click to enlarge</span></span>
          </button>
        </div>
      </div>
    </div>`;

  const cards = [...host.querySelectorAll(".ov-card")];
  const rows = [...host.querySelectorAll("tbody tr")];
  const drop = host.querySelector(".ov-drop");
  const mapView = host.querySelector(".ov-mapview");
  const maps = [...mapView.querySelectorAll("img")];
  const mapName = mapView.querySelector(".ov-mapname");
  let selected = null;

  // The map beside the table follows the selection; each map loads the first time its robot is picked.
  const showMap = (pid) => {
    const img = maps[pid];
    if (!img.getAttribute("src")) img.src = img.dataset.src;
    maps.forEach((m, i) => m.classList.toggle("on", i === pid));
    const p = P[pid];
    mapView.style.setProperty("--accent", COLORS[pid]);
    mapView.setAttribute("aria-label", `Enlarge the map of P${p.id} ${p.robot}`);
    mapName.innerHTML = `<b>P${p.id}</b> ${p.robot}, point cloud map`;
  };

  const select = (pid) => {
    const opening = selected === null;
    selected = pid;
    drop.classList.toggle("open", pid !== null);
    drop.inert = pid === null;
    cards.forEach((c, i) => {
      c.classList.toggle("on", i === pid);
      c.setAttribute("aria-expanded", String(i === pid));
    });
    rows.forEach((r, i) => r.classList.toggle("on", i === pid));
    if (pid === null) return;
    showMap(pid);
    // Bring the table into view once it has opened, if it ended up below the fold.
    if (opening) setTimeout(() => drop.scrollIntoView({ block: "nearest", behavior: "smooth" }), 320);
  };

  cards.forEach((c, i) => c.addEventListener("click", () => select(selected === i ? null : i)));
  rows.forEach((r, i) => r.addEventListener("click", () => select(i)));
  host.addEventListener("keydown", (e) => {
    if (e.key === "Escape" && selected !== null) {
      cards[selected].focus();
      select(null);
    }
  });

  // The map opens larger in a dialog.
  const dialog = document.getElementById("mapDialog");
  if (dialog?.showModal) {
    const dImg = dialog.querySelector("img");
    const dCaption = dialog.querySelector(".clip-caption");
    mapView.addEventListener("click", () => {
      if (selected === null) return;
      const p = P[selected];
      const m = ROBOT_MAPS[p.id];
      dImg.src = `${ROBOT_MAP_DIR}${m.slug}_large.webp${ROBOT_MAP_V}`;
      dImg.alt = `Point cloud map of P${p.id} ${p.robot}`;
      dImg.style.aspectRatio = `${m.w} / ${m.h}`;
      dCaption.innerHTML = `<b style="color:${COLORS[p.id]}">P${p.id}</b> ${p.robot}, point cloud map`;
      dialog.showModal();
    });
    dialog.addEventListener("close", () => dImg.removeAttribute("src"));
    dialog.addEventListener("click", (e) => {
      if (e.target === dialog) dialog.close();
    });
    document.getElementById("mapClose")?.addEventListener("click", () => dialog.close());
  }
}

function interpolatePose(points, t) {
  if (!points.length) return null;
  if (t <= points[0][0]) return points[0];
  if (t >= points[points.length - 1][0]) return points[points.length - 1];
  let lo = 0;
  let hi = points.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (points[mid][0] <= t) lo = mid;
    else hi = mid;
  }
  const a = points[lo];
  const b = points[hi];
  if (b[0] - a[0] > TRAIL_GAP_S) return a;
  const u = (t - a[0]) / Math.max(1e-6, b[0] - a[0]);
  return [t, a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u, a[3] + (b[3] - a[3]) * u];
}

function placeAt(sequences, t) {
  for (const s of sequences) {
    if (t >= s.start && t <= s.end) return s.place;
  }
  return "—";
}

function linksAt(comm, t, node) {
  const heard = [];
  for (const link of comm.links) {
    if (t < link.t0 || t > link.t1) continue;
    if (link.a !== node && link.b !== node) continue;
    if (link.state === "no_link" || link.state === "unknown") continue;
    const other = link.a === node ? link.b : link.a;
    heard.push(`${other} (${link.state === "direct" ? "direct" : "mesh"})`);
  }
  return heard.length ? heard.join(", ") : "none";
}

function pickClip(clips, t, sequences) {
  // Prefer a clip whose payload is active and place matches.
  const active = [];
  for (let p = 0; p < 5; p++) {
    const place = placeAt(sequences.payloads[String(p)].sequences, t);
    if (place !== "—") active.push({ p, place });
  }
  if (!active.length) return clips.clips[0];
  for (const a of active) {
    const hit = clips.clips.find((c) => c.payload === a.p && c.place === a.place);
    if (hit) return hit;
  }
  const byPayload = clips.clips.find((c) => c.payload === active[0].p);
  return byPayload || clips.clips[0];
}

function linkStateAt(comm, tNow, a, b) {
  for (const l of comm.links) {
    if (tNow < l.t0 || tNow > l.t1) continue;
    if ((l.a === a && l.b === b) || (l.a === b && l.b === a)) return l;
  }
  return null;
}

// Pose at t, or null when the robot is not recording then (before its first pose, after its last, or in a gap).
function livePose(points, t) {
  if (!points.length || t < points[0][0] || t > points[points.length - 1][0]) return null;
  let lo = 0;
  let hi = points.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (points[mid][0] <= t) lo = mid;
    else hi = mid;
  }
  if (points[hi][0] - points[lo][0] > TRAIL_GAP_S) return null;
  return interpolatePose(points, t);
}

function drawLinkGraph(comm, tNow) {
  const host = document.getElementById("linkBands");
  if (!host) return;

  const robots = ["P0", "P1", "P2", "P3", "P4"];
  // In the side column beside the maps the drawing is smaller, so labels keep their size.
  const compact = host.clientWidth > 0 && host.clientWidth < 420;
  const W = compact ? 290 : 520;
  const H = compact ? 250 : 360;
  const cx = compact ? 145 : 250;
  const cy = compact ? 128 : 188;
  const R = compact ? 86 : 118;
  const pos = { BS: { x: cx, y: cy } };
  robots.forEach((id, i) => {
    const ang = -Math.PI / 2 + (i * 2 * Math.PI) / robots.length;
    pos[id] = { x: cx + Math.cos(ang) * R, y: cy + Math.sin(ang) * R };
  });

  const pairs = [];
  for (let i = 0; i < robots.length; i++) {
    for (let j = i + 1; j < robots.length; j++) pairs.push([robots[i], robots[j]]);
    pairs.push([robots[i], "BS"]);
  }

  let edges = "";
  let directN = 0;
  let meshN = 0;
  for (const [a, b] of pairs) {
    const hit = linkStateAt(comm, tNow, a, b);
    const state = hit?.state || "unknown";
    if (state === "unknown" || state === "no_link") {
      const pa = pos[a];
      const pb = pos[b];
      edges += `<line class="link-edge link-idle" x1="${pa.x}" y1="${pa.y}" x2="${pb.x}" y2="${pb.y}" />`;
      continue;
    }
    const pa = pos[a];
    const pb = pos[b];
    const cls = state === "direct" ? "link-direct" : "link-mesh";
    if (state === "direct") directN += 1;
    else meshN += 1;
    const midX = (pa.x + pb.x) / 2;
    const midY = (pa.y + pb.y) / 2;
    // slight arc so crossing edges read clearer
    const dx = pb.x - pa.x;
    const dy = pb.y - pa.y;
    const nx = -dy * 0.08;
    const ny = dx * 0.08;
    const qx = midX + nx;
    const qy = midY + ny;
    edges += `<path class="link-edge ${cls}" d="M ${pa.x} ${pa.y} Q ${qx} ${qy} ${pb.x} ${pb.y}" />`;
  }

  const nodeSvg = Object.entries(pos)
    .map(([id, p]) => {
      const isBS = id === "BS";
      const color = isBS ? "#8a8a85" : COLORS[Number(id.slice(1))];
      const robot = isBS ? "Base" : comm.meta.nodes[id]?.robot || id;
      const r = compact ? (isBS ? 12 : 13) : isBS ? 16 : 18;
      const labelY = isBS ? p.y + r + 14 : p.y + (p.y < cy ? -(r + 9) : r + 14);
      return `<g class="link-node" data-id="${id}">
        <circle cx="${p.x}" cy="${p.y}" r="${r + 5}" class="link-node-halo" style="stroke:${color}" />
        <circle cx="${p.x}" cy="${p.y}" r="${r}" fill="${color}" />
        <text x="${p.x}" y="${p.y + 4}" text-anchor="middle" class="link-node-id">${id}</text>
        <text x="${p.x}" y="${labelY}" text-anchor="middle" class="link-node-label">${robot}</text>
      </g>`;
    })
    .join("");

  host.innerHTML = `
    <div class="link-graph-head">
      <strong>Radio topology</strong>
      <span>${directN} direct · ${meshN} mesh</span>
    </div>
    <svg class="link-graph" viewBox="0 0 ${W} ${H}" role="img" aria-label="Circular radio link graph">
      <circle cx="${cx}" cy="${cy}" r="${R}" class="link-orbit" />
      ${edges}
      ${nodeSvg}
    </svg>
    <div class="link-legend">
      <span><i class="lg-direct"></i>direct</span>
      <span><i class="lg-mesh"></i>mesh route</span>
      <span><i class="lg-idle"></i>no link</span>
    </div>`;
}

function convexHull(points) {
  const uniq = [];
  const sorted = points.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  for (const p of sorted) {
    const last = uniq[uniq.length - 1];
    if (!last || last[0] !== p[0] || last[1] !== p[1]) uniq.push(p);
  }
  if (uniq.length < 3) return uniq;
  const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lower = [];
  for (const p of uniq) {
    while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], p) <= 0) {
      lower.pop();
    }
    lower.push(p);
  }
  const upper = [];
  for (let i = uniq.length - 1; i >= 0; i--) {
    const p = uniq[i];
    while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], p) <= 0) {
      upper.pop();
    }
    upper.push(p);
  }
  lower.pop();
  upper.pop();
  return lower.concat(upper);
}

function campusRing(traj) {
  const pts = [];
  for (const payload of Object.values(traj.payloads)) {
    for (const p of payload.points) pts.push([p[2], p[1]]);
  }
  const hull = convexHull(pts);
  if (hull.length < 3) return null;
  let cx = 0;
  let cy = 0;
  for (const p of hull) {
    cx += p[0];
    cy += p[1];
  }
  cx /= hull.length;
  cy /= hull.length;
  const ring = hull.map((p) => [cx + (p[0] - cx) * 1.08, cy + (p[1] - cy) * 1.08]);
  ring.push(ring[0]);
  return ring;
}

// A robot's path on the 2D map: its [lon, lat] coordinates and the index ranges between recording gaps, computed
// once. The live trail is cut from them by time and ends at the interpolated pose.
function mapPath(points) {
  const ll = points.map((p) => [p[2], p[1]]);
  const runs = [];
  let start = 0;
  for (let i = 1; i <= points.length; i++) {
    if (i === points.length || points[i][0] - points[i - 1][0] > TRAIL_GAP_S) {
      runs.push([start, i]);
      start = i;
    }
  }
  return { points, ll, runs };
}

function pathRuns(path) {
  return path.runs.filter(([a, b]) => b - a > 1).map(([a, b]) => path.ll.slice(a, b));
}

// The live trail on the 2D map is the robot's full path cut into pieces of TRAIL_PIECE poses, sent to the map once
// and switched on with feature state as the clock passes them. Moving the clock then only flips the pieces it
// crosses and resends the piece in progress (up to the interpolated pose), not the whole path.
const TRAIL_PIECE = 50;
function trailPieces(path) {
  const features = [];
  const pieces = [];
  for (const [a, b] of path.runs) {
    for (let i = a; i < b - 1; i += TRAIL_PIECE) {
      const j = Math.min(i + TRAIL_PIECE, b - 1);
      features.push({ type: "Feature", id: pieces.length, properties: {},
        geometry: { type: "LineString", coordinates: path.ll.slice(i, j + 1) } });
      pieces.push({ first: i, last: j, t0: path.points[i][0], t1: path.points[j][0] });
    }
  }
  return { features, pieces };
}

// Timeline under the maps: one row per robot with its recorded sequences (labelled with the place) and a strip of
// how many peers it could reach by radio. Each row label shows where the robot is now and its height; click or
// drag to move the clock.
function initTimeline(traj, sequences, comm, tStart, tEnd, seek) {
  const host = document.getElementById("timeline");
  const canvas = document.createElement("canvas");
  host.appendChild(canvas);
  const ctx = canvas.getContext("2d");
  const LABEL_W = 178;
  const AXIS_H = 24;
  const ROW_H = 36;
  const PAD_R = 14;
  const H = AXIS_H + ROW_H * 5 + 6;
  const BIN = comm.meta.grid_step_s || 5;
  const nb = Math.ceil((tEnd - tStart) / BIN);
  const reach = {};
  for (let p = 0; p < 5; p++) reach[`P${p}`] = { direct: new Uint8Array(nb), mesh: new Uint8Array(nb) };
  for (const l of comm.links) {
    if (l.state !== "direct" && l.state !== "mesh_route") continue;
    const i0 = Math.max(0, Math.floor((l.t0 - tStart) / BIN));
    const i1 = Math.min(nb, Math.ceil((l.t1 - tStart) / BIN));
    for (const id of [l.a, l.b]) {
      const r = reach[id];
      if (!r) continue;
      const arr = l.state === "direct" ? r.direct : r.mesh;
      for (let i = i0; i < i1; i++) arr[i] += 1;
    }
  }
  let W = 800;
  let tNow = tStart;
  let base = null;
  const xOf = (t) => LABEL_W + ((t - tStart) / (tEnd - tStart)) * (W - LABEL_W - PAD_R);
  const css = () => {
    const st = getComputedStyle(document.documentElement);
    const v = (n) => st.getPropertyValue(n).trim();
    return { ink: v("--ink"), ink2: v("--ink2"), muted: v("--muted"), rule: v("--rule"), panel: v("--panel") };
  };

  function drawBase() {
    const dpr = Math.min(devicePixelRatio || 1, 2);
    W = Math.max(host.clientWidth, 320);
    canvas.width = Math.round(W * dpr);
    canvas.height = Math.round(H * dpr);
    canvas.style.height = `${H}px`;
    base = document.createElement("canvas");
    base.width = canvas.width;
    base.height = canvas.height;
    const g = base.getContext("2d");
    g.scale(dpr, dpr);
    const c = css();
    g.font = "11px 'IBM Plex Sans', sans-serif";
    // quarter-hour grid
    const q = 900;
    for (let t = Math.ceil(tStart / q) * q; t <= tEnd; t += q) {
      const x = xOf(t);
      g.strokeStyle = c.rule;
      g.lineWidth = 1;
      g.beginPath();
      g.moveTo(x + 0.5, AXIS_H - 4);
      g.lineTo(x + 0.5, H - 4);
      g.stroke();
      g.fillStyle = c.muted;
      g.textAlign = "center";
      g.fillText(fmtClock(t).slice(0, 5), x, 14);
    }
    g.textAlign = "left";
    for (let p = 0; p < 5; p++) {
      const y = AXIS_H + p * ROW_H;
      const color = COLORS[p];
      for (const sq of sequences.payloads[String(p)].sequences) {
        const x0 = xOf(sq.start);
        const w = Math.max(1.5, xOf(sq.end) - x0);
        g.fillStyle = color;
        g.globalAlpha = sq.elevator ? 0.6 : 0.24;
        g.fillRect(x0, y + 5, w, 16);
        g.globalAlpha = 1;
        if (w > 38 && !sq.elevator) {
          g.save();
          g.beginPath();
          g.rect(x0, y + 5, w, 16);
          g.clip();
          g.fillStyle = c.ink2;
          g.font = "10px 'IBM Plex Sans', sans-serif";
          g.fillText(sq.place, x0 + 4, y + 16.5);
          g.restore();
        }
      }
      const r = reach[`P${p}`];
      const seqs = sequences.payloads[String(p)].sequences;
      for (let i = 0; i < nb; i++) {
        const n = r.direct[i] + r.mesh[i];
        const tb = tStart + (i + 0.5) * BIN;
        if (!n || !seqs.some((sq) => tb >= sq.start && tb <= sq.end)) continue;
        g.fillStyle = c.ink;
        g.globalAlpha = 0.12 + 0.16 * Math.min(n, 5);
        const x0 = xOf(tStart + i * BIN);
        g.fillRect(x0, y + 24, xOf(tStart + (i + 1) * BIN) - x0 + 0.3, 5);
      }
      g.globalAlpha = 1;
    }
  }

  function draw(t = tNow) {
    tNow = t;
    if (!base) drawBase();
    const dpr = canvas.width / W;
    const c = css();
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.drawImage(base, 0, 0);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    for (let p = 0; p < 5; p++) {
      const y = AXIS_H + p * ROW_H;
      const payload = traj.payloads[String(p)];
      const pose = livePose(payload.points, t);
      ctx.fillStyle = COLORS[p];
      ctx.font = "600 12.5px 'IBM Plex Sans', sans-serif";
      ctx.fillText(`P${p} ${payload.robot}`, 10, y + 13);
      ctx.fillStyle = c.muted;
      ctx.font = "11.5px 'IBM Plex Sans', sans-serif";
      const where = placeAt(sequences.payloads[String(p)].sequences, t);
      ctx.fillText(pose ? `${where} · ${pose[3].toFixed(1)} m` : "not recording", 10, y + 28);
    }
    const x = xOf(t);
    ctx.strokeStyle = c.ink;
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(x, AXIS_H - 6);
    ctx.lineTo(x, H - 2);
    ctx.stroke();
    ctx.fillStyle = c.ink;
    ctx.beginPath();
    ctx.moveTo(x - 5, AXIS_H - 10);
    ctx.lineTo(x + 5, AXIS_H - 10);
    ctx.lineTo(x, AXIS_H - 3);
    ctx.fill();
  }

  let dragging = false;
  const seekAt = (e) => {
    const rect = canvas.getBoundingClientRect();
    const u = (e.clientX - rect.left - LABEL_W) / (rect.width - LABEL_W - PAD_R);
    seek(tStart + Math.min(1, Math.max(0, u)) * (tEnd - tStart));
  };
  canvas.addEventListener("pointerdown", (e) => {
    dragging = true;
    canvas.setPointerCapture(e.pointerId);
    seekAt(e);
  });
  canvas.addEventListener("pointermove", (e) => dragging && seekAt(e));
  canvas.addEventListener("pointerup", () => (dragging = false));
  new ResizeObserver(() => {
    base = null;
    draw();
  }).observe(host);
  window.addEventListener("neuroam-theme", () => {
    base = null;
    draw();
  });
  draw(tStart);
  return { draw };
}

function initPlayback(traj, sequences, comm) {
  const tStart = Math.min(sequences.t_start, comm.meta.t_start);
  const tEnd = Math.max(sequences.t_end, comm.meta.t_end);
  let t = tStart;
  let playing = false;
  let raf = null;
  let lastTs = null;

  const map = new maplibregl.Map({
    container: "map",
    style: getComputedStyle(document.documentElement).getPropertyValue("--map-style").trim(),
    center: [-71.0885, 42.3395],
    zoom: 15.4,
    attributionControl: true,
  });
  map.addControl(new maplibregl.NavigationControl({ showCompass: false }), "top-right");

  const campus = campusRing(traj);
  const campusBounds = new maplibregl.LngLatBounds();
  if (campus) {
    for (const coord of campus) campusBounds.extend(coord);
  }

  function frameCampus() {
    if (!campusBounds.isEmpty()) {
      map.fitBounds(campusBounds, { padding: 42, duration: 0, maxZoom: 17 });
    }
  }

  const markers = {};
  for (const [pid, payload] of Object.entries(traj.payloads)) {
    const mEl = document.createElement("div");
    mEl.style.cssText = `width:12px;height:12px;border-radius:50%;background:${payload.color};border:2px solid #fff;box-shadow:0 0 0 1px rgba(0,0,0,.2)`;
    markers[pid] = {
      marker: new maplibregl.Marker({ element: mEl }).setLngLat([-71.0885, 42.3395]).addTo(map),
      path: mapPath(payload.points),
      color: payload.color,
      on: 0, // pieces switched on, always a prefix since pieces run in time order
    };
    markers[pid].trail = trailPieces(markers[pid].path);
  }

  function ensureLayers() {
    if (campus && !map.getSource("campus")) {
      const dark = document.documentElement.getAttribute("data-theme") === "dark";
      map.addSource("campus", {
        type: "geojson",
        data: { type: "Feature", geometry: { type: "Polygon", coordinates: [campus] } },
      });
      map.addLayer({
        id: "campus-fill",
        type: "fill",
        source: "campus",
        paint: {
          "fill-color": dark ? "#d0d0ca" : "#7a7a74",
          "fill-opacity": dark ? 0.14 : 0.18,
        },
      });
      map.addLayer({
        id: "campus-line",
        type: "line",
        source: "campus",
        paint: {
          "line-color": dark ? "#f2f2ec" : "#3c3c38",
          "line-width": 2,
          "line-opacity": 0.9,
        },
      });
    }
    for (const [pid, payload] of Object.entries(traj.payloads)) {
      const gtId = `gt-${pid}`;
      const liveId = `trail-${pid}`;
      if (!map.getSource(gtId)) {
        map.addSource(gtId, {
          type: "geojson",
          data: {
            type: "Feature",
            geometry: { type: "MultiLineString", coordinates: pathRuns(markers[pid].path) },
          },
        });
        map.addLayer({
          id: gtId,
          type: "line",
          source: gtId,
          paint: { "line-color": GT_COLOR, "line-width": 2.2, "line-opacity": 0.45 },
        });
      }
      if (!map.getSource(liveId)) {
        map.addSource(liveId, { type: "geojson", data: { type: "FeatureCollection", features: markers[pid].trail.features } });
        map.addLayer({
          id: liveId,
          type: "line",
          source: liveId,
          paint: {
            "line-color": payload.color,
            "line-width": 3,
            "line-opacity": ["case", ["boolean", ["feature-state", "on"], false], 0.92, 0],
          },
        });
        markers[pid].on = 0;
      }
      if (!map.getSource(`head-${pid}`)) {
        map.addSource(`head-${pid}`, { type: "geojson", data: { type: "Feature", geometry: { type: "LineString", coordinates: [] } } });
        map.addLayer({
          id: `head-${pid}`,
          type: "line",
          source: `head-${pid}`,
          paint: { "line-color": payload.color, "line-width": 3, "line-opacity": 0.92 },
        });
      }
    }
  }

  function update(tNow) {
    t = tNow;
    document.getElementById("clockLabel").textContent = fmtClock(tNow);
    const frac = (tNow - tStart) / (tEnd - tStart);
    document.getElementById("timeSlider").value = String(Math.round(frac * 1000));
    if (map.isStyleLoaded()) {
      ensureLayers();
      for (const [pid, state] of Object.entries(markers)) {
        // Robots that are not recording at this time are hidden.
        const pose = livePose(state.path.points, tNow);
        state.marker.getElement().style.display = pose ? "" : "none";
        if (pose) state.marker.setLngLat([pose[2], pose[1]]);
        const { pieces } = state.trail;
        let k = 0;
        for (let hi = pieces.length; k < hi; ) {
          const mid = (k + hi) >> 1;
          if (pieces[mid].t1 <= tNow) k = mid + 1;
          else hi = mid;
        }
        for (let i = state.on; i < k; i++) map.setFeatureState({ source: `trail-${pid}`, id: i }, { on: true });
        for (let i = k; i < state.on; i++) map.setFeatureState({ source: `trail-${pid}`, id: i }, { on: false });
        state.on = k;
        const piece = pieces[k];
        let head = [];
        if (piece && piece.t0 <= tNow) {
          head = state.path.ll.slice(piece.first, countUpTo(state.path.points, tNow));
          if (pose) head.push([pose[2], pose[1]]);
        }
        map.getSource(`head-${pid}`)?.setData({
          type: "Feature",
          geometry: { type: "LineString", coordinates: head.length > 1 ? head : [] },
        });
      }
    }
    drawLinkGraph(comm, tNow);
    timeline.draw(tNow);
    window.dispatchEvent(new CustomEvent("neuroam-time", { detail: tNow }));
  }

  const timeline = initTimeline(traj, sequences, comm, tStart, tEnd, (tNew) => update(tNew));

  map.on("load", () => {
    update(tStart);
    frameCampus();
  });
  new ResizeObserver(() => map.resize()).observe(document.getElementById("map"));
  document.getElementById("mapReset")?.addEventListener("click", () => frameCampus());
  document.getElementById("timeSlider").addEventListener("input", (e) => {
    const u = Number(e.target.value) / 1000;
    update(tStart + u * (tEnd - tStart));
  });

  const playBtn = document.getElementById("playBtn");
  playBtn.addEventListener("click", () => {
    playing = !playing;
    playBtn.textContent = playing ? "Pause" : "Play";
    lastTs = null;
    if (playing) {
      const loop = (ts) => {
        if (!playing) return;
        if (lastTs != null) {
          const speed = Number(document.getElementById("speedSelect").value);
          t += ((ts - lastTs) / 1000) * speed;
          if (t > tEnd) t = tStart;
          update(t);
        }
        lastTs = ts;
        raf = requestAnimationFrame(loop);
      };
      raf = requestAnimationFrame(loop);
    } else if (raf) {
      cancelAnimationFrame(raf);
    }
  });

  window.addEventListener("neuroam-theme", () => {
    const style = getComputedStyle(document.documentElement).getPropertyValue("--map-style").trim();
    map.setStyle(style);
    map.once("style.load", () => update(t));
  });

  return { tStart, tEnd };
}

function initGantt(sequences) {
  const canvas = document.getElementById("gantt");
  const ctx = canvas.getContext("2d");
  const placeColor = Object.fromEntries(sequences.places.map((p) => [p.id, p.color]));
  let currentT = sequences.t_start;

  function color() {
    const styles = getComputedStyle(document.documentElement);
    return {
      ink: styles.getPropertyValue("--ink").trim(),
      ink2: styles.getPropertyValue("--ink2").trim(),
      panel: styles.getPropertyValue("--panel").trim(),
    };
  }

  function draw(tNow = currentT) {
    currentT = tNow;
    const c = color();
    const W = canvas.width;
    const H = canvas.height;
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = c.panel;
    ctx.fillRect(0, 0, W, H);
    const left = 90;
    const top = 28;
    const rowH = 56;
    const t0 = sequences.t_start;
    const t1 = sequences.t_end;
    const span = t1 - t0;
    let isec = 0;
    let exp = 0;
    for (let p = 0; p < 5; p++) {
      const y = top + p * rowH;
      const payload = sequences.payloads[String(p)];
      ctx.fillStyle = COLORS[p];
      ctx.font = "600 13px 'IBM Plex Sans', sans-serif";
      ctx.fillText(`P${p} ${payload.robot}`, 12, y + 28);
      for (const s of payload.sequences) {
        const x = left + ((s.start - t0) / span) * (W - left - 16);
        const w = Math.max(2, ((s.end - s.start) / span) * (W - left - 16));
        ctx.fillStyle = placeColor[s.place] || "#ccc";
        ctx.fillRect(x, y + 10, w, 28);
        if (tNow >= s.start && tNow <= s.end) {
          if (s.place === "ISEC") isec += 1;
          if (s.place === "EXP") exp += 1;
        }
        const h = Math.min(10, (s.z_range_m / 30) * 10);
        ctx.fillStyle = COLORS[p];
        ctx.globalAlpha = 0.55;
        ctx.fillRect(x, y + 40, w, Math.max(1, h));
        ctx.globalAlpha = 1;
      }
    }
    const xNow = left + ((tNow - t0) / span) * (W - left - 16);
    ctx.strokeStyle = c.ink;
    ctx.beginPath();
    ctx.moveTo(xNow, 8);
    ctx.lineTo(xNow, H - 24);
    ctx.stroke();
    ctx.fillStyle = c.ink2;
    ctx.font = "12px 'IBM Plex Sans', sans-serif";
    ctx.fillText(`At playhead: ${isec} in ISEC · ${exp} in EXP`, left, H - 8);
    let lx = left;
    for (const p of sequences.places) {
      ctx.fillStyle = p.color;
      ctx.fillRect(lx, 8, 10, 10);
      ctx.fillStyle = c.ink2;
      ctx.fillText(p.id, lx + 14, 17);
      lx += ctx.measureText(p.id).width + 28;
    }
    document.getElementById("ganttNote").textContent =
      `Playhead ${fmtClock(tNow)} · ${isec} robot${isec === 1 ? "" : "s"} in ISEC, ${exp} in EXP.`;
  }

  draw(sequences.t_start);
  window.addEventListener("neuroam-time", (e) => draw(e.detail));
  window.addEventListener("neuroam-theme", () => draw(currentT));
}

function initCAD() {
  const host = document.getElementById("cad");
  document.getElementById("cadLegend").innerHTML = Object.entries(CAD_COLORS)
    .map(([k, v]) => `<span><i style="background:${v}"></i>${CAD_LABELS[k] || k}</span>`)
    .join("");

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(45, 1, 0.01, 100);
  camera.position.set(0.7, 0.45, 0.85);
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.localClippingEnabled = true;
  host.appendChild(renderer.domElement);
  renderer.domElement.style.width = "100%";
  renderer.domElement.style.height = "100%";
  renderer.domElement.style.display = "block";

  const syncBg = () => {
    const dark = document.documentElement.getAttribute("data-theme") === "dark";
    const hex = dark ? 0x242421 : 0xf0efeb;
    scene.background = new THREE.Color(hex);
    renderer.setClearColor(hex, 1);
  };
  syncBg();
  window.addEventListener("neuroam-theme", syncBg);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  scene.add(new THREE.AmbientLight(0xffffff, 0.6));
  const key = new THREE.DirectionalLight(0xffffff, 1.1);
  key.position.set(2.5, 4, 2);
  scene.add(key);
  const fill = new THREE.DirectionalLight(0xb8c4ff, 0.5);
  fill.position.set(-2, 1.5, -1);
  scene.add(fill);

  const clipPlane = new THREE.Plane(new THREE.Vector3(-1, 0, 0), 10);
  const clipHelper = new THREE.Mesh(
    new THREE.PlaneGeometry(1, 1),
    new THREE.MeshBasicMaterial({
      color: 0x2a78d6,
      transparent: true,
      opacity: 0.12,
      side: THREE.DoubleSide,
      depthWrite: false,
    })
  );
  clipHelper.visible = false;
  scene.add(clipHelper);

  const parts = []; // one entry per CAD group mesh: { obj, home, box, to, at, offset }
  let modelSize = 1;
  let baseRadius = 1;
  const explodeInput = document.getElementById("explode");
  const clipInput = document.getElementById("clip");
  let explodeTarget = Number(explodeInput.value) / 100;
  let explodeNow = 0;
  let clipU = Number(clipInput.value) / 100;
  const reduceMotion = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  const root = new THREE.Group();
  scene.add(root);

  const layout = { box: new THREE.Box3(), center: new THREE.Vector3(), radius: 1 };
  const _box = new THREE.Box3();
  const _v = new THREE.Vector3();
  const _c = new THREE.Vector3();
  const _prevCenter = new THREE.Vector3();
  const easeInOut = (x) => (x < 0.5 ? 4 * x * x * x : 1 - Math.pow(-2 * x + 2, 3) / 2);


  const leaderMat = new THREE.LineDashedMaterial({
    color: 0x8c8c85,
    dashSize: 0.012,
    gapSize: 0.008,
    transparent: true,
    opacity: 0,
    depthWrite: false,
    clippingPlanes: [clipPlane],
  });
  const leaders = new THREE.LineSegments(new THREE.BufferGeometry(), leaderMat);
  leaders.visible = false;
  scene.add(leaders);
  const syncLeaders = () => {
    const dark = document.documentElement.getAttribute("data-theme") === "dark";
    leaderMat.color.set(dark ? 0xa3a39b : 0x6f6f69);
  };
  syncLeaders();
  window.addEventListener("neuroam-theme", syncLeaders);

  function applyExplode(t) {
    layout.box.makeEmpty();
    for (const p of parts) {
      const [a, b] = p.at;
      const k = easeInOut(THREE.MathUtils.clamp((t - a) / (b - a), 0, 1));
      p.offset.copy(p.to).multiplyScalar(k * modelSize);
      p.obj.position.copy(p.home).add(p.offset);
      layout.box.union(_box.copy(p.box).translate(p.offset));
    }
    layout.box.getCenter(layout.center);
    let r = 0;
    for (const p of parts) {
      _box.copy(p.box).translate(p.offset);
      for (let i = 0; i < 8; i++) {
        _v.set(
          i & 1 ? _box.max.x : _box.min.x,
          i & 2 ? _box.max.y : _box.min.y,
          i & 4 ? _box.max.z : _box.min.z
        );
        r = Math.max(r, _v.distanceTo(layout.center));
      }
    }
    layout.radius = Math.max(r, 1e-3);
  }


  const frameScale = (r = layout.radius) => 1 + (r / baseRadius - 1) * 0.8;

  function reframe(prevCenter, prevRadius) {
    _v.subVectors(camera.position, controls.target).multiplyScalar(frameScale() / frameScale(prevRadius));
    controls.target.add(_c.subVectors(layout.center, prevCenter));
    camera.position.copy(controls.target).add(_v);
  }

  function updateClip() {
    if (!parts.length) return;
    // 0 = no clip (plane beyond +X), 1 = cut through past center toward -X
    const b = layout.box;
    const sx = b.max.x - b.min.x;
    const hi = b.max.x + sx * 0.05 + 0.02;
    const lo = b.min.x - sx * 0.05 - 0.02;
    clipPlane.constant = hi + clipU * (lo - hi);
    clipHelper.position.set(clipPlane.constant, layout.center.y, layout.center.z);
    clipHelper.scale.set((b.max.z - b.min.z) * 1.4, (b.max.y - b.min.y) * 1.4, 1);
    clipHelper.visible = clipU > 0.01;
  }

  function updateLeaders(t) {
    const pos = leaders.geometry.attributes.position;
    if (!pos) return;
    let i = 0;
    for (const p of parts) {
      if (!p.leader) continue;
      p.box.getCenter(_v);
      pos.setXYZ(i++, _v.x, _v.y, _v.z);
      _v.add(p.offset);
      pos.setXYZ(i++, _v.x, _v.y, _v.z);
    }
    pos.needsUpdate = true;
    leaders.geometry.computeBoundingSphere();
    leaders.computeLineDistances();
    leaderMat.opacity = 0.75 * THREE.MathUtils.smoothstep(t, 0.03, 0.3);
    leaders.visible = leaderMat.opacity > 0.01;
  }

  function resize() {
    const w = Math.max(host.clientWidth, 1);
    const h = Math.max(host.clientHeight, 1);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h, false);
  }
  resize();
  window.addEventListener("resize", resize);

  new GLTFLoader().load(
    "static/models/payload.glb",
    (gltf) => {
      root.clear();
      root.add(gltf.scene);
      gltf.scene.updateMatrixWorld(true);
      const box = new THREE.Box3().setFromObject(gltf.scene);
      const sizeVec = box.getSize(new THREE.Vector3());
      const size = Math.max(sizeVec.length(), 0.2);
      const center = box.getCenter(new THREE.Vector3());
      gltf.scene.position.sub(center);
      gltf.scene.updateMatrixWorld(true);
      modelSize = size;
      clipHelper.rotation.y = Math.PI / 2;
      parts.length = 0;

      gltf.scene.traverse((obj) => {
        if (!obj.isMesh) return;
        const name = (obj.name || "enclosure").toLowerCase();
        const gkey = Object.keys(CAD_COLORS).find((k) => name === k) || "enclosure";
        if (obj.geometry && !obj.geometry.attributes.normal) obj.geometry.computeVertexNormals();
        obj.material = new THREE.MeshStandardMaterial({
          color: new THREE.Color(CAD_COLORS[gkey]),
          metalness: 0.1,
          roughness: 0.48,
          side: THREE.DoubleSide,
          clippingPlanes: [clipPlane],
          clipShadows: true,
        });
        const plan = CAD_EXPLODE[gkey] || { to: [0, 0, 0], at: [0, 1] };
        parts.push({
          obj,
          home: obj.position.clone(),
          box: new THREE.Box3().setFromObject(obj),
          to: new THREE.Vector3(...plan.to),
          at: plan.at,
          offset: new THREE.Vector3(),
          leader: gkey !== "enclosure" && plan.to.some((v) => v !== 0),
        });
      });

      const nLeaders = parts.filter((p) => p.leader).length;
      leaders.geometry.setAttribute(
        "position",
        new THREE.BufferAttribute(new Float32Array(nLeaders * 2 * 3), 3)
      );
      applyExplode(0);
      baseRadius = layout.radius;
      explodeNow = 0;
      updateClip();
      updateLeaders(0);

      const dist = size * 1.35;
      camera.near = size / 200;
      camera.far = size * 40;
      camera.position.set(dist * 0.85, dist * 0.55, dist * 0.95);
      camera.updateProjectionMatrix();
      controls.target.set(0, 0, 0);
      controls.update();
      resize();
    },
    undefined,
    (err) => {
      host.insertAdjacentHTML(
        "beforeend",
        `<p class="note" style="position:absolute;left:1rem;bottom:1rem;color:#c44">CAD failed to load: ${err.message}</p>`
      );
    }
  );

  clipInput.addEventListener("input", (e) => {
    clipU = Number(e.target.value) / 100;
    updateClip();
  });

  explodeInput.addEventListener("input", (e) => {
    explodeTarget = Number(e.target.value) / 100;
  });

  function setView(name) {
    const dist = Math.max(modelSize * 1.35, 0.5) * frameScale();
    const views = {
      iso: new THREE.Vector3(0.85, 0.55, 0.95),
      front: new THREE.Vector3(0, 0.25, 1),
      side: new THREE.Vector3(1, 0.2, 0),
      top: new THREE.Vector3(0.05, 1, 0.05),
    };
    controls.target.copy(layout.center);
    camera.position.copy(views[name].normalize().multiplyScalar(dist)).add(layout.center);
    controls.update();
  }
  document.querySelectorAll(".cad-ui [data-view]").forEach((btn) => {
    btn.addEventListener("click", () => setView(btn.dataset.view));
  });

  let last = performance.now();
  (function animate(now = performance.now()) {
    requestAnimationFrame(animate);
    const dt = Math.min(Math.max((now - last) / 1000, 0), 0.1);
    last = now;
    if (parts.length && explodeNow !== explodeTarget) {
      const prevCenter = _prevCenter.copy(layout.center);
      const prevRadius = layout.radius;
      explodeNow += (explodeTarget - explodeNow) * (reduceMotion ? 1 : 1 - Math.exp(-dt * 7));
      if (Math.abs(explodeTarget - explodeNow) < 5e-4) explodeNow = explodeTarget;
      applyExplode(explodeNow);
      reframe(prevCenter, prevRadius);
      updateClip();
      updateLeaders(explodeNow);
    }
    controls.update();
    renderer.render(scene, camera);
  })();
}

// World size of a drawn point: a little over the map's 0.3 m voxel, so surfaces close up when near.
const CLOUD_POINT_M = 0.4;
// Smallest and largest point on screen, in CSS pixels: far away the map stays visible, up close points stay points.
const CLOUD_MIN_PX = 1.5;
const CLOUD_MAX_PX = 9;

// Viridis as a degree-6 polynomial per channel (fit to matplotlib's table), shared by the point shader and the
// legend. The colour scale starts at CLOUD_COLOR_LO, skipping viridis' darkest purple, which is lost on dark.
const VIRIDIS = [
  [0.2777, 0.0054, 0.3341],
  [0.105, 1.4046, 1.3846],
  [-0.3309, 0.2148, 0.0951],
  [-4.6342, -5.7991, -19.3324],
  [6.2283, 14.1799, 56.6906],
  [4.7764, -13.7451, -65.353],
  [-5.4355, 4.6459, 26.3124],
];
const CLOUD_COLOR_LO = 0.15;

function viridisCss(t) {
  const rgb = [0, 1, 2].map((k) => {
    let v = 0;
    for (let i = VIRIDIS.length - 1; i >= 0; i--) v = v * t + VIRIDIS[i][k];
    return Math.round(255 * Math.min(Math.max(v, 0), 1));
  });
  return `rgb(${rgb.join(",")})`;
}

// Height legend: the shader's colour ramp from the bottom to the top of the colour range, ticked every 10 m.
function initCloudLegend([lo, hi]) {
  const legend = document.getElementById("cloudLegend");
  if (!legend) return;
  const stops = [];
  for (let i = 0; i <= 16; i++) {
    const t = i / 16;
    stops.push(`${viridisCss(CLOUD_COLOR_LO + (1 - CLOUD_COLOR_LO) * t)} ${(100 * t).toFixed(2)}%`);
  }
  legend.querySelector(".cloud-legend-bar").style.background = `linear-gradient(to right, ${stops.join(", ")})`;
  const ticks = legend.querySelector(".cloud-legend-ticks");
  ticks.replaceChildren();
  for (let v = Math.ceil(lo / 10) * 10; v <= hi + 1e-6; v += 10) {
    const tick = document.createElement("span");
    const at = (100 * (v - lo)) / (hi - lo);
    tick.style.left = `${at}%`;
    if (at < 1) tick.className = "at-start";
    else if (at > 99) tick.className = "at-end";
    tick.textContent = v + 10 > hi + 1e-6 ? `${v} m` : `${v}`;
    ticks.appendChild(tick);
  }
  legend.hidden = false;
}

async function initCloud(traj3d) {
  const host = document.getElementById("cloudView");
  const status = document.getElementById("cloudStatus");
  if (!host) return;

  const scene = new THREE.Scene();
  // Halo behind each trajectory: white on the light page, the background colour on the dark one.
  const haloMats = [];
  const haloColor = () => (document.documentElement.getAttribute("data-theme") === "dark" ? 0x141413 : 0xffffff);
  const syncBg = () => {
    const dark = document.documentElement.getAttribute("data-theme") === "dark";
    scene.background = new THREE.Color(dark ? 0x141413 : 0xf4f3ef);
    for (const m of haloMats) m.color.set(haloColor());
    dirty = true;
  };
  let dirty = true;
  syncBg();
  window.addEventListener("neuroam-theme", syncBg);

  const camera = new THREE.PerspectiveCamera(50, 1, 0.5, 4000);
  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
  const dpr = Math.min(devicePixelRatio, 1.5);
  renderer.setPixelRatio(dpr);
  host.appendChild(renderer.domElement);
  renderer.domElement.style.width = "100%";
  renderer.domElement.style.height = "100%";
  renderer.domElement.style.display = "block";
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.rotateSpeed = 0.55;
  controls.zoomSpeed = 0.8;
  controls.zoomToCursor = true;
  controls.maxPolarAngle = Math.PI / 2 - 0.03; // stay above the ground
  controls.addEventListener("change", () => {
    dirty = true;
  });

  // Points are drawn as small shaded spheres (as with PyVista's render_points_as_spheres): each sprite is lit as
  // a ball from the upper left, which gives the map its depth without outlines. Colour is height above the
  // ground (viridis), read from the levelled world frame, so the legend can give it in metres.
  const pointMat = new THREE.ShaderMaterial({
    uniforms: {
      uSize: { value: CLOUD_POINT_M },
      uScale: { value: 1 },
      uMinPx: { value: CLOUD_MIN_PX * dpr },
      uMaxPx: { value: CLOUD_MAX_PX * dpr },
      uH: { value: new THREE.Vector2(0, 30) },
    },
    vertexShader: `
      uniform float uSize, uScale, uMinPx, uMaxPx;
      uniform vec2 uH;
      varying vec3 vColor;
      vec3 viridis(float t) {
        const vec3 c0 = vec3(${VIRIDIS[0]}), c1 = vec3(${VIRIDIS[1]}), c2 = vec3(${VIRIDIS[2]}),
          c3 = vec3(${VIRIDIS[3]}), c4 = vec3(${VIRIDIS[4]}), c5 = vec3(${VIRIDIS[5]}), c6 = vec3(${VIRIDIS[6]});
        return c0 + t * (c1 + t * (c2 + t * (c3 + t * (c4 + t * (c5 + t * c6)))));
      }
      void main() {
        float h = (modelMatrix * vec4(position, 1.0)).y;
        float t = clamp((h - uH.x) / (uH.y - uH.x), 0.0, 1.0);
        vColor = viridis(${CLOUD_COLOR_LO.toFixed(2)} + ${(1 - CLOUD_COLOR_LO).toFixed(2)} * t);
        vec4 mv = modelViewMatrix * vec4(position, 1.0);
        gl_Position = projectionMatrix * mv;
        gl_PointSize = clamp(uSize * uScale / -mv.z, uMinPx, uMaxPx);
      }`,
    fragmentShader: `
      varying vec3 vColor;
      void main() {
        vec2 p = gl_PointCoord * 2.0 - 1.0;
        p.y = -p.y;
        float r2 = dot(p, p);
        if (r2 > 1.0) discard;
        vec3 n = vec3(p, sqrt(1.0 - r2));
        vec3 l = normalize(vec3(-0.35, 0.55, 0.75));
        float diffuse = max(dot(n, l), 0.0);
        float specular = pow(max(dot(reflect(-l, n), vec3(0.0, 0.0, 1.0)), 0.0), 20.0);
        gl_FragColor = vec4(vColor * (0.32 + 0.68 * diffuse) + 0.18 * specular, 1.0);
      }`,
  });

  function resize() {
    const w = Math.max(host.clientWidth, 1);
    const h = Math.max(host.clientHeight, 1);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h, false);
    pointMat.uniforms.uScale.value = (h * dpr) / 2 / Math.tan(THREE.MathUtils.degToRad(camera.fov / 2));
    for (const m of lineMats) m.resolution.set(w, h);
    dirty = true;
  }
  const lineMats = [];
  resize();
  window.addEventListener("resize", resize);
  (function loop() {
    requestAnimationFrame(loop);
    if (!controls.update() && !dirty) return;
    dirty = false;
    renderer.render(scene, camera);
  })();

  // Ground truth on the map. The poses are in the map's own frame, so they go in the same group as the points
  // and are levelled with them. Each path is drawn three times: a halo and the robot's colour, both hidden
  // behind nearer points, then the colour faintly on top of everything, so paths inside buildings still show.
  function addCloudTrajectories(traj, mapFrame) {
    const group = new THREE.Group();
    const stroke = (flat, color, width, opacity, order, onTop) => {
      const geo = new LineGeometry();
      geo.setPositions(flat);
      const mat = new LineMaterial({
        color,
        linewidth: width,
        transparent: true,
        opacity,
        depthTest: !onTop,
        depthWrite: false,
        worldUnits: false,
      });
      mat.resolution.set(Math.max(host.clientWidth, 1), Math.max(host.clientHeight, 1));
      lineMats.push(mat);
      if (order === 1) haloMats.push(mat);
      const line = new Line2(geo, mat);
      line.computeLineDistances();
      line.renderOrder = order;
      line.frustumCulled = false;
      group.add(line);
    };
    for (const [pid, payload] of Object.entries(traj.payloads)) {
      const runs = [];
      let run = [];
      let prevT = null;
      for (const p of payload.points) {
        if (prevT != null && p[0] - prevT > TRAIL_GAP_S && run.length) {
          runs.push(run);
          run = [];
        }
        run.push(p[1], p[2], p[3]);
        prevT = p[0];
      }
      if (run.length) runs.push(run);
      const color = COLORS[pid];
      for (const flat of runs) {
        if (flat.length < 6) continue;
        stroke(flat, haloColor(), 5, 0.85, 1, false);
        stroke(flat, color, 2.4, 1, 2, false);
        stroke(flat, color, 1.6, 0.3, 3, true);
      }
    }
    mapFrame.add(group);

    const key = document.getElementById("cloudKey");
    if (key) {
      key.innerHTML = Object.entries(traj.payloads)
        .map(([pid, p]) => `<span><i style="background:${COLORS[pid]}"></i>P${pid} ${p.robot}</span>`)
        .join("");
      key.hidden = false;
    }
    const toggle = document.getElementById("cloudTraj");
    if (toggle) {
      toggle.hidden = false;
      toggle.addEventListener("click", () => {
        const on = toggle.getAttribute("aria-checked") !== "true";
        toggle.setAttribute("aria-checked", String(on));
        group.visible = on;
        if (key) key.hidden = !on;
        dirty = true;
      });
    }
    dirty = true;
  }

  try {
    const meta = await loadJSON("static/cloud/campus_meta.json?v=3");
    if (status) status.textContent = `Loading ${meta.count.toLocaleString()} points…`;
    const res = await fetch("static/cloud/campus_xyz_u16.bin?v=2");
    if (!res.ok) throw new Error("campus_xyz_u16.bin");
    const q = new Uint16Array(await res.arrayBuffer());
    // Positions stay quantized on the GPU: the shader reads them in map coordinates through the object's
    // scale and offset, which also turn the Z-up map into Three.js's Y-up frame.
    const lo = new THREE.Vector3(...meta.bbox_min);
    const range = new THREE.Vector3(...meta.bbox_max).sub(lo);
    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.BufferAttribute(q, 3, true));
    geo.boundingSphere = new THREE.Sphere(new THREE.Vector3(0.5, 0.5, 0.5), 0.9);
    const points = new THREE.Points(geo, pointMat);
    points.frustumCulled = false;
    points.scale.copy(range);
    points.position.copy(lo);
    const mapFrame = new THREE.Group();
    mapFrame.rotation.x = -Math.PI / 2;
    mapFrame.add(points);
    // The map's frame is tilted about 1.6 degrees from gravity. Level it with the fitted ground plane
    // z = a x + b y + c: turn the plane's normal to vertical and drop the plane to y = 0, so that world y is
    // height above the ground.
    const toView = (v) => new THREE.Vector3(v[0], v[2], -v[1]);
    const [ga, gb, gc] = meta.ground_plane;
    const gn = Math.hypot(ga, gb, 1);
    const level = new THREE.Group();
    level.quaternion.setFromUnitVectors(toView([-ga / gn, -gb / gn, 1 / gn]), new THREE.Vector3(0, 1, 0));
    level.position.y = -gc / gn;
    level.add(mapFrame);
    scene.add(level);
    level.updateMatrixWorld(true);
    pointMat.uniforms.uH.value.set(...meta.height_color);
    initCloudLegend(meta.height_color);
    if (traj3d) addCloudTrajectories(traj3d, mapFrame);

    const center = level.localToWorld(toView(meta.mean));
    const span = meta.view_span;
    camera.near = 0.5;
    camera.far = span * 6;
    camera.updateProjectionMatrix();
    controls.minDistance = 15;
    controls.maxDistance = span * 1.2;
    // Home view: the whole campus from the south-east, 40 degrees above the horizon.
    const az = THREE.MathUtils.degToRad(30);
    const el = THREE.MathUtils.degToRad(40);
    const dist = span * 0.72;
    const home = new THREE.Vector3(
      center.x + dist * Math.cos(el) * Math.sin(az),
      center.y + dist * Math.sin(el),
      center.z + dist * Math.cos(el) * Math.cos(az)
    );
    const resetView = () => {
      camera.position.copy(home);
      controls.target.copy(center);
      controls.update();
      dirty = true;
    };
    resetView();
    document.getElementById("cloudReset")?.addEventListener("click", resetView);

    const millions = (meta.source_points / 1e6).toFixed(0);
    const note = document.getElementById("cloudNote");
    if (note) {
      note.textContent = `${meta.count.toLocaleString()} points at ${meta.voxel_m} m from the ${millions} million of the reference map, outliers removed. Colour is height above the ground. Drag to orbit, right-drag to pan, scroll to zoom.`;
    }
    if (status) status.hidden = true;
  } catch (err) {
    console.error(err);
    if (status) status.textContent = "Point cloud failed to load.";
  }
}

// Direction of north in the ground-truth map frame, as a unit (x, y) vector: the map-frame direction that the
// georeference carries onto north (R^-1 (0, 1)).
function mapNorth(traj) {
  const R = traj.georef?.R;
  if (!R) return [0, 1];
  const det = R[0][0] * R[1][1] - R[0][1] * R[1][0];
  const v = [-R[0][1] / det, R[0][0] / det];
  const len = Math.hypot(v[0], v[1]);
  return [v[0] / len, v[1] / len];
}

function initMap3D(traj3d, groundPlane, north = [0, 1]) {
  const host = document.getElementById("map3d");
  if (!host) return;
  // Ground truth is in the campus map frame: x, y horizontal and z up, right-handed. Three.js is Y-up, so a map
  // point (x, y, z) goes to (x, z, -y); taking (x, z, y) would mirror the campus. Heights are levelled with the
  // map's ground plane (its frame is tilted about 1.6 degrees) and exaggerated 1.5x.
  const [ga, gb] = groundPlane || [0, 0];
  const Z_EXAG = 1.5;
  const scene = new THREE.Scene();
  const syncBg = () => {
    const dark = document.documentElement.getAttribute("data-theme") === "dark";
    scene.background = new THREE.Color(dark ? 0x1c1c1a : 0xf6f5f2);
  };
  syncBg();
  window.addEventListener("neuroam-theme", syncBg);

  const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 8000);
  const home = new THREE.Vector3(80, 70, 90);
  camera.position.copy(home);
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  host.appendChild(renderer.domElement);
  renderer.domElement.style.width = "100%";
  renderer.domElement.style.height = "100%";
  renderer.domElement.style.display = "block";
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  scene.add(new THREE.AmbientLight(0xffffff, 0.85));

  let cx = 0;
  let cy = 0;
  let n = 0;
  for (const payload of Object.values(traj3d.payloads)) {
    for (const p of payload.points) {
      cx += p[1];
      cy += p[2];
      n += 1;
    }
  }
  cx /= Math.max(n, 1);
  cy /= Math.max(n, 1);

  let reach = 40;
  const toScene = (p) => [p[1] - cx, (p[3] - ga * p[1] - gb * p[2]) * Z_EXAG, -(p[2] - cy)];
  for (const payload of Object.values(traj3d.payloads)) {
    for (const p of payload.points) reach = Math.max(reach, Math.hypot(...toScene(p)));
  }
  // Home view from the south, looking north, as the 2D map beside it is drawn (map south (-n) in scene coordinates
  // is (-n.x, +n.y), since scene z = -map y).
  // Narrow panes move the camera back, so the whole campus stays in the narrower horizontal field of view.
  let moved = false;
  function setHome() {
    const k = Math.max(1, 1.3 / Math.max(camera.aspect, 0.3));
    const back = reach * 1.35 * k;
    home.set(-north[0] * back, reach * 0.62 * k, north[1] * back);
  }
  setHome();
  camera.position.copy(home);
  camera.near = Math.max(0.5, reach / 500);
  camera.far = reach * 8;
  camera.updateProjectionMatrix();
  controls.target.set(0, 0, 0);
  controls.update();
  controls.addEventListener("start", () => (moved = true));

  function resetView() {
    camera.position.copy(home);
    controls.target.set(0, 0, 0);
    controls.update();
  }
  document.getElementById("map3dReset")?.addEventListener("click", resetView);

  const lineMaterials = [];
  function makeStroke(flat, color, width, opacity) {
    const geo = new LineGeometry();
    if (flat.length >= 6) geo.setPositions(flat);
    const mat = new LineMaterial({
      color,
      linewidth: width,
      transparent: opacity < 1,
      opacity,
      worldUnits: false,
    });
    mat.resolution.set(Math.max(host.clientWidth, 1), Math.max(host.clientHeight, 1));
    lineMaterials.push(mat);
    return new Line2(geo, mat);
  }

  const lineGroups = {};
  const markers = {};
  for (const [pid, payload] of Object.entries(traj3d.payloads)) {
    const runs = [];
    let run = [];
    let prevT = null;
    for (const p of payload.points) {
      if (prevT != null && p[0] - prevT > TRAIL_GAP_S && run.length) {
        runs.push(run);
        run = [];
      }
      run.push(p);
      prevT = p[0];
    }
    if (run.length) runs.push(run);

    const liveLines = runs.map((segment) => {
      const flat = [];
      for (const p of segment) flat.push(...toScene(p));
      // The coloured trail runs over the same points as the grey path: the grey writes no depth and is drawn first,
      // so it never shows through the trail.
      const gtLine = makeStroke(flat, GT_COLOR, 2, 0.55);
      gtLine.material.depthWrite = false;
      scene.add(gtLine);
      const liveLine = makeStroke(flat, payload.color, 3.5, 1);
      liveLine.material.transparent = true;
      liveLine.renderOrder = 1;
      liveLine.geometry.instanceCount = 0;
      scene.add(liveLine);
      return { points: segment, liveLine };
    });

    lineGroups[pid] = { points: payload.points, liveLines };
    const m = new THREE.Mesh(
      new THREE.SphereGeometry(1.2, 16, 16),
      new THREE.MeshStandardMaterial({ color: payload.color })
    );
    scene.add(m);
    markers[pid] = m;
  }

  function setTime(tNow) {
    for (const [pid, state] of Object.entries(lineGroups)) {
      const pose = livePose(state.points, tNow);
      markers[pid].visible = !!pose;
      if (pose) markers[pid].position.set(...toScene(pose));
      for (const run of state.liveLines) {
        run.liveLine.geometry.instanceCount = Math.max(0, countUpTo(run.points, tNow) - 1);
      }
    }
  }

  window.addEventListener("neuroam-time", (e) => setTime(e.detail));

  function resize() {
    const w = Math.max(host.clientWidth, 1);
    const h = Math.max(host.clientHeight, 1);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    setHome();
    if (!moved) resetView();
    renderer.setSize(w, h, false);
    for (const mat of lineMaterials) mat.resolution.set(w, h);
  }
  resize();
  window.addEventListener("resize", resize);
  new ResizeObserver(resize).observe(host);

  (function loop() {
    requestAnimationFrame(loop);
    controls.update();
    renderer.render(scene, camera);
  })();
}

// Robot names as in the paper: "P0 (Spot)" ... "P4 (Go2)".
const ROBOT_LABEL = (c) => `P${c.payload} (${c.robot})`;

// Scenes in motion and hard cases: grids of short clips, each one continuous shot that loops on its own. A clip loads
// and plays only while it is on screen (with reduced motion, not at all). Clicking a clip opens it larger, with
// controls and its full caption.
function initScenes(sceneClips, hardClips) {
  const reduce = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  const robot = (c) => `<b style="color:${COLORS[c.payload]}">${ROBOT_LABEL(c)}</b>`;
  const grids = [
    {
      host: document.getElementById("sceneGrid"),
      clips: sceneClips.clips || [],
      tile: (c) => `${robot(c)}<span>${c.caption}</span><em>${c.speed}</em>`,
      full: (c) => `${robot(c)}, ${c.caption}. Left camera, ${c.speed}.`,
    },
    {
      host: document.getElementById("hardGrid"),
      clips: hardClips.clips || [],
      tile: (c) => `<b>${c.caption}</b><span>${c.text}</span><em>${robot(c)}, ${c.speed}</em>`,
      full: (c) => `<b>${c.caption}.</b> ${c.text} ${robot(c)}, left camera, ${c.speed}.`,
    },
  ];

  const dialog = document.getElementById("clipDialog");
  const dVideo = dialog?.querySelector("video");
  const dCaption = dialog?.querySelector(".clip-caption");
  function openClip(c, full) {
    if (!dialog?.showModal) return;
    dVideo.poster = c.poster;
    dVideo.src = c.file;
    dCaption.innerHTML = full(c);
    dialog.showModal();
    if (!reduce) dVideo.play().catch(() => {});
  }
  if (dialog) {
    dialog.addEventListener("close", () => {
      dVideo.pause();
      dVideo.removeAttribute("src");
      dVideo.load();
    });
    dialog.addEventListener("click", (e) => {
      if (e.target === dialog) dialog.close();
    });
    document.getElementById("clipClose")?.addEventListener("click", () => dialog.close());
  }

  const videos = [];
  for (const g of grids) {
    if (!g.host || !g.clips.length) continue;
    g.host.innerHTML = g.clips
      .map(
        (c, i) => `<figure class="scene-tile" data-i="${i}" tabindex="0" role="button" aria-label="Play larger: ${c.caption}">
          <video muted playsinline loop preload="none" poster="${c.poster}" data-src="${c.file}" aria-hidden="true"></video>
          <figcaption>${g.tile(c)}</figcaption>
        </figure>`
      )
      .join("");
    const open = (e) => {
      const tile = e.target.closest(".scene-tile");
      if (tile) openClip(g.clips[Number(tile.dataset.i)], g.full);
    };
    g.host.addEventListener("click", open);
    g.host.addEventListener("keydown", (e) => {
      if (e.key === "Enter" || e.key === " ") {
        e.preventDefault();
        open(e);
      }
    });
    videos.push(...g.host.querySelectorAll("video"));
  }
  if (reduce) return;
  const load = (v) => {
    if (!v.src) v.src = v.dataset.src;
  };
  if ("IntersectionObserver" in window) {
    const io = new IntersectionObserver(
      (entries) => {
        for (const e of entries) {
          if (e.isIntersecting) {
            load(e.target);
            e.target.play().catch(() => {});
          } else {
            e.target.pause();
          }
        }
      },
      { threshold: 0.25 }
    );
    videos.forEach((v) => io.observe(v));
  } else {
    videos.forEach((v) => {
      load(v);
      v.autoplay = true;
    });
  }
}

// Ground-truth revisits: the five robots' ground truth in 3D (grey), with one dot per revisit at the middle of its
// later pass, in the robot's colour within a robot and in ink between robots. Clicking a dot draws both passes;
// the table filters the dots to one robot or one pair. Same frame, levelling and height exaggeration as the
// playback's 3D view.
function initRevisits(data, traj3d, groundPlane, north = [0, 1]) {
  const host = document.getElementById("revisit3d");
  if (!host || !data?.revisits?.length) return;
  const items = data.revisits;
  const robotName = (p) => traj3d.payloads[String(p)]?.robot || `P${p}`;
  const label = (p) => `<b style="color:${COLORS[p]}">P${p} (${robotName(p)})</b>`;
  const isDark = () => document.documentElement.getAttribute("data-theme") === "dark";
  const [ga, gb] = groundPlane || [0, 0];
  const Z_EXAG = 1.5;

  let cx = 0;
  let cy = 0;
  let n = 0;
  for (const payload of Object.values(traj3d.payloads)) {
    for (const p of payload.points) {
      cx += p[1];
      cy += p[2];
      n += 1;
    }
  }
  cx /= Math.max(n, 1);
  cy /= Math.max(n, 1);
  const toScene = (x, y, z) => [x - cx, (z - ga * x - gb * y) * Z_EXAG, -(y - cy)];

  const scene = new THREE.Scene();
  const syncBg = () => (scene.background = new THREE.Color(isDark() ? 0x1c1c1a : 0xf6f5f2));
  syncBg();
  const camera = new THREE.PerspectiveCamera(40, 1, 0.5, 8000);
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  host.appendChild(renderer.domElement);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;

  const lineMaterials = [];
  function stroke(flat, color, width, opacity, dashed = false) {
    const geo = new LineGeometry();
    geo.setPositions(flat);
    const mat = new LineMaterial({
      color,
      linewidth: width,
      transparent: opacity < 1,
      opacity,
      dashed,
      dashSize: 2.5,
      gapSize: 2,
      worldUnits: false,
    });
    mat.resolution.set(Math.max(host.clientWidth, 1), Math.max(host.clientHeight, 1));
    lineMaterials.push(mat);
    const line = new Line2(geo, mat);
    if (dashed) line.computeLineDistances();
    return line;
  }

  // Grey ground truth of all five robots.
  let reach = 40;
  for (const payload of Object.values(traj3d.payloads)) {
    let run = [];
    let prevT = null;
    const flush = () => {
      if (run.length >= 6) {
        const line = stroke(run, GT_COLOR, 1.2, 0.45);
        line.material.depthWrite = false; // never shows through the highlighted passes drawn over it
        scene.add(line);
      }
      run = [];
    };
    for (const p of payload.points) {
      if (prevT != null && p[0] - prevT > TRAIL_GAP_S) flush();
      const v = toScene(p[1], p[2], p[3]);
      reach = Math.max(reach, Math.hypot(...v));
      run.push(...v);
      prevT = p[0];
    }
    flush();
  }

  // One dot per revisit, a fixed size on screen.
  const N = items.length;
  const pos = new Float32Array(N * 3);
  const col = new Float32Array(N * 3);
  const alpha = new Float32Array(N).fill(1);
  const size = new Float32Array(N).fill(9);
  items.forEach((r, i) => pos.set(toScene(...r.at), i * 3));
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(pos, 3));
  geo.setAttribute("aColor", new THREE.BufferAttribute(col, 3));
  geo.setAttribute("aAlpha", new THREE.BufferAttribute(alpha, 1));
  geo.setAttribute("aSize", new THREE.BufferAttribute(size, 1));
  const dotMat = new THREE.ShaderMaterial({
    uniforms: { uScale: { value: renderer.getPixelRatio() }, uRing: { value: new THREE.Color() } },
    vertexShader: `
      attribute vec3 aColor;
      attribute float aAlpha;
      attribute float aSize;
      uniform float uScale;
      varying vec3 vColor;
      varying float vAlpha;
      void main() {
        vColor = aColor;
        vAlpha = aAlpha;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
        gl_PointSize = aSize * uScale;
      }`,
    fragmentShader: `
      uniform vec3 uRing;
      varying vec3 vColor;
      varying float vAlpha;
      void main() {
        float r = length(gl_PointCoord - 0.5) * 2.0;
        if (r > 1.0) discard;
        vec3 c = mix(vColor, uRing, smoothstep(0.66, 0.78, r));
        gl_FragColor = vec4(c, vAlpha * (1.0 - smoothstep(0.86, 1.0, r)));
      }`,
    transparent: true,
    depthTest: false,
  });
  const dots = new THREE.Points(geo, dotMat);
  dots.renderOrder = 2;
  scene.add(dots);
  // The dot shader writes its colour straight to the canvas, so it takes sRGB components (THREE.Color would
  // convert them to linear and darken them).
  const rgb = (hex) => [1, 3, 5].map((k) => parseInt(hex.slice(k, k + 2), 16) / 255);
  function colourDots() {
    const ink = rgb(isDark() ? "#ecece8" : "#1f1f1e");
    items.forEach((r, i) => col.set(r.kind === "intra" ? rgb(COLORS[r.p]) : ink, i * 3));
    dotMat.uniforms.uRing.value.setRGB(...rgb(isDark() ? "#1c1c1a" : "#f6f5f2"));
    geo.attributes.aColor.needsUpdate = true;
  }
  colourDots();

  // Home view from the south, as in the playback's 3D view, fitted to the revisits: the camera looks at the middle
  // of their extent across the view and stands back until every one of them sits inside 92 % of the frame.
  const viewDir = new THREE.Vector3(-north[0], 0.55, north[1]).normalize();
  const centre = new THREE.Vector3();
  const home = new THREE.Vector3();
  let moved = false;
  function setHome() {
    const right = new THREE.Vector3().crossVectors(camera.up, viewDir).normalize();
    const up = new THREE.Vector3().crossVectors(viewDir, right);
    const pts = items.map((r, i) => new THREE.Vector3().fromArray(pos, i * 3));
    const xs = pts.map((v) => v.dot(right)), ys = pts.map((v) => v.dot(up));
    const mx = (Math.min(...xs) + Math.max(...xs)) / 2, my = (Math.min(...ys) + Math.max(...ys)) / 2;
    const mid = pts.reduce((a, v) => a + v.dot(viewDir), 0) / N;
    centre.copy(right).multiplyScalar(mx).addScaledVector(up, my).addScaledVector(viewDir, mid);
    const tv = Math.tan(THREE.MathUtils.degToRad(camera.fov) / 2) * 0.92, th = tv * camera.aspect;
    let d = 20;
    for (const v of pts) {
      const rel = v.clone().sub(centre);
      d = Math.max(d, rel.dot(viewDir) + Math.abs(rel.dot(right)) / th, rel.dot(viewDir) + Math.abs(rel.dot(up)) / tv);
    }
    // Perspective makes the near side larger: project through the camera a few times, recentre and rescale.
    for (let k = 0; k < 4; k++) {
      camera.position.copy(viewDir).multiplyScalar(d).add(centre);
      camera.lookAt(centre);
      camera.updateMatrixWorld();
      let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
      for (const v of pts) {
        const q = v.clone().project(camera);
        x0 = Math.min(x0, q.x); x1 = Math.max(x1, q.x); y0 = Math.min(y0, q.y); y1 = Math.max(y1, q.y);
      }
      centre.addScaledVector(right, ((x0 + x1) / 2) * d * (th / 0.92)).addScaledVector(up, ((y0 + y1) / 2) * d * (tv / 0.92));
      d *= Math.max((x1 - x0) / 2, (y1 - y0) / 2) / 0.92;
    }
    home.copy(viewDir).multiplyScalar(d).add(centre);
  }
  function resetView() {
    setHome();
    camera.position.copy(home);
    controls.target.copy(centre);
    controls.update();
    moved = false;
  }
  camera.far = reach * 10;
  controls.addEventListener("start", () => (moved = true));
  document.getElementById("revisitReset")?.addEventListener("click", resetView);

  // State: a filter (one robot, or a pair) and a selected revisit.
  let filter = null;
  let selected = -1;
  const pairOf = (r) => [Math.max(r.p, r.q), Math.min(r.p, r.q)];
  const inFilter = (r) => !filter || (pairOf(r)[0] === filter[0] && pairOf(r)[1] === filter[1]);
  const highlight = new THREE.Group();
  highlight.renderOrder = 1;
  scene.add(highlight);
  // A pass is a time span of one robot's ground truth, drawn from its full-rate poses.
  const passFlat = (pid, [t0, t1]) => {
    const pts = traj3d.payloads[String(pid)].points;
    const flat = [];
    for (let i = countUpTo(pts, t0 - 0.005); i < pts.length && pts[i][0] <= t1 + 0.005; i++) {
      flat.push(...toScene(pts[i][1], pts[i][2], pts[i][3]));
    }
    return flat;
  };

  const info = document.getElementById("revisitInfo");
  const intra = items.filter((r) => r.kind === "intra").length;
  function describe() {
    if (selected >= 0) {
      const r = items[selected];
      const kind = r.kind === "intra" ? "intra-robot" : "inter-robot";
      return `<p><b>${r.id}</b>, ${kind}</p>
        <p>Later pass: ${label(r.p)}, ${r.seq.join(", ")}, ${r.length_m.toFixed(1)}&nbsp;m</p>
        <p>Earlier pass: ${label(r.q)}, ${r.partner_seq.join(", ")}</p>
        <p>${r.visual ? "Part of" : "Not part of"} the visual place recognition set</p>`;
    }
    if (filter) {
      const k = items.filter(inFilter).length;
      return filter[0] === filter[1]
        ? `<p>${label(filter[0])}: ${k} intra-robot revisits.</p>`
        : `<p>${label(filter[1])} and ${label(filter[0])}: ${k} inter-robot revisits.</p>`;
    }
    return `<p>All ${N} revisits: ${intra} intra-robot and ${N - intra} inter-robot.</p>`;
  }

  function apply() {
    items.forEach((r, i) => {
      const f = inFilter(r);
      alpha[i] = selected >= 0 ? (i === selected ? 1 : f ? 0.28 : 0.08) : f ? 1 : 0.1;
      size[i] = i === selected ? 15 : 9;
    });
    geo.attributes.aAlpha.needsUpdate = true;
    geo.attributes.aSize.needsUpdate = true;
    for (const child of [...highlight.children]) {
      highlight.remove(child);
      child.geometry.dispose();
      const k = lineMaterials.indexOf(child.material);
      if (k >= 0) lineMaterials.splice(k, 1);
      child.material.dispose();
    }
    if (selected >= 0) {
      const r = items[selected];
      for (const span of r.earlier) {
        const flat = passFlat(r.q, span);
        if (flat.length >= 6) highlight.add(stroke(flat, COLORS[r.q], 4, 0.9, r.kind === "intra"));
      }
      const later = passFlat(r.p, r.later);
      if (later.length >= 6) highlight.add(stroke(later, COLORS[r.p], 4.5, 1));
    }
    info.innerHTML = describe();
    matrix.querySelectorAll("button").forEach((b) => {
      const on = filter && Number(b.dataset.a) === filter[0] && Number(b.dataset.b) === filter[1];
      b.classList.toggle("is-active", !!on);
      b.setAttribute("aria-pressed", String(!!on));
    });
    requestRender();
  }

  // Table of counts: one robot on the diagonal, one pair below it.
  const matrix = document.getElementById("revisitMatrix");
  const counts = Array.from({ length: 5 }, () => new Array(5).fill(0));
  for (const r of items) {
    const [a, b] = pairOf(r);
    counts[a][b] += 1;
  }
  const maxCount = Math.max(...counts.flat());
  let table = `<table><caption>Revisits per robot and robot pair</caption><thead><tr><th></th>`;
  for (let b = 0; b < 5; b++) table += `<th scope="col" style="color:${COLORS[b]}">P${b}</th>`;
  table += `</tr></thead><tbody>`;
  for (let a = 0; a < 5; a++) {
    table += `<tr><th scope="row"><span style="color:${COLORS[a]}">P${a}</span> ${robotName(a)}</th>`;
    for (let b = 0; b < 5; b++) {
      if (b > a) {
        table += `<td></td>`;
        continue;
      }
      const k = counts[a][b];
      const tint = a === b ? COLORS[a] : "var(--ink)";
      const what = a === b ? `P${a}, intra-robot` : `P${b} and P${a}, inter-robot`;
      table += `<td><button type="button" data-a="${a}" data-b="${b}" style="--tint:${tint};--w:${(k / maxCount).toFixed(3)}" aria-label="${what}: ${k}">${k}</button></td>`;
    }
    table += `</tr>`;
  }
  matrix.innerHTML = `${table}</tbody></table>`;
  matrix.addEventListener("click", (e) => {
    const b = e.target.closest("button");
    if (!b) return;
    const pair = [Number(b.dataset.a), Number(b.dataset.b)];
    filter = filter && filter[0] === pair[0] && filter[1] === pair[1] ? null : pair;
    if (selected >= 0 && !inFilter(items[selected])) selected = -1;
    apply();
  });

  // Picking: the dot nearest the pointer on screen, within 10 px.
  const v = new THREE.Vector3();
  function nearest(e) {
    const rect = renderer.domElement.getBoundingClientRect();
    const x = e.clientX - rect.left;
    const y = e.clientY - rect.top;
    let best = -1;
    let bestD = 10;
    for (let i = 0; i < N; i++) {
      if (alpha[i] < 0.2 && i !== selected) continue;
      v.fromArray(pos, i * 3).project(camera);
      if (v.z > 1) continue;
      const d = Math.hypot(((v.x + 1) / 2) * rect.width - x, ((1 - v.y) / 2) * rect.height - y);
      if (d < bestD) {
        bestD = d;
        best = i;
      }
    }
    return best;
  }
  let down = null;
  renderer.domElement.addEventListener("pointerdown", (e) => (down = [e.clientX, e.clientY]));
  renderer.domElement.addEventListener("pointerup", (e) => {
    if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 5) return;
    selected = nearest(e);
    apply();
  });
  renderer.domElement.addEventListener("pointermove", (e) => {
    if (e.buttons) return;
    renderer.domElement.style.cursor = nearest(e) >= 0 ? "pointer" : "";
  });

  window.addEventListener("neuroam-theme", () => {
    syncBg();
    colourDots();
    requestRender();
  });

  function resize() {
    const w = Math.max(host.clientWidth, 1);
    const h = Math.max(host.clientHeight, 1);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h, false);
    for (const mat of lineMaterials) mat.resolution.set(w, h);
    if (!moved) resetView();
    requestRender();
  }

  // Render only while the view is on screen and something moves.
  let visible = false;
  let frames = 0;
  function requestRender() {
    frames = Math.max(frames, 2);
  }
  controls.addEventListener("change", requestRender);
  new IntersectionObserver(([e]) => {
    visible = e.isIntersecting;
    if (visible) requestRender();
  }).observe(host);
  (function loop() {
    requestAnimationFrame(loop);
    if (!visible) return;
    controls.update();
    if (frames > 0) {
      frames -= 1;
      renderer.render(scene, camera);
    }
  })();

  new ResizeObserver(resize).observe(host);
  resize();
  apply();
}

async function main() {
  initTheme();
  initHeroParallax();
  const [platforms, traj3d, sequences, comm, sceneClips, hardClips, cloudMeta, revisits] = await Promise.all([
    loadJSON("static/data/platforms.json"),
    loadJSON("static/data/trajectories.json?v=2"),
    loadJSON("static/data/sequences.json"),
    loadJSON("static/data/comm.json"),
    loadJSON("static/data/scene_clips.json?v=1"),
    loadJSON("static/data/hard_clips.json?v=1"),
    loadJSON("static/cloud/campus_meta.json?v=3").catch(() => ({})),
    loadJSON("static/data/revisits.json?v=2").catch(() => null),
  ]);
  const traj = geoTrajectories(traj3d);
  const north = mapNorth(traj3d);

  const steps = [
    ["overview", () => renderOverview(platforms)],
    ["playback", () => initPlayback(traj, sequences, comm)],
    ["map3d", () => initMap3D(traj3d, cloudMeta.ground_plane, north)],
    ["cloud", () => initCloud(traj3d)],
    ["revisits", () => initRevisits(revisits, traj3d, cloudMeta.ground_plane, north)],
    ["cad", () => initCAD()],
    ["scenes", () => initScenes(sceneClips, hardClips)],
  ];
  const failures = [];
  for (const [name, run] of steps) {
    try {
      run();
    } catch (err) {
      console.error(`NeuROAM init failed at ${name}:`, err);
      failures.push(`${name}: ${err.message}`);
    }
  }
  if (failures.length) {
    document.body.insertAdjacentHTML(
      "afterbegin",
      `<p style="margin:1rem;color:#c44">Some sections failed to load (${failures.join("; ")}). Hard-refresh the page (Ctrl/Cmd+Shift+R).</p>`
    );
  }
}

main().catch((err) => {
  console.error(err);
  document.body.insertAdjacentHTML(
    "afterbegin",
    `<p style="margin:1rem;color:#c44">Failed to initialize page: ${err.message}. Try a hard refresh (Ctrl/Cmd+Shift+R).</p>`
  );
});
