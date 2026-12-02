// Stand-in for roslib.js that fakes the rover, so the GUI can be looked at
// without rosbridge (index.html?demo). Same surface the GUI uses:
// ROSLIB.Ros / Topic / Message. The "rover" lives in a 12 m x 9 m two-room
// floor plan, sees it with a simulated 4 m LiDAR, plans around obstacles,
// and answers /joy, /goal_pose, /rover/toggle_explore, /rover/stop,
// /rover/headlights/cmd and /rover/maps/cmd the way rover_master_node.py and rover_web_node.py do. Any
// CompressedImage subscription gets a drawn stand-in for the camera. ROVER_DEMO_API stands in
// for rover_web_node's HTTP API (/api/status, /api/stack, ...), so starting
// and stopping the rover software works in the demo too.
(function () {
  const RES = 0.05, W = 240, H = 180, OX = -6, OY = -4.5;
  const MAX_RANGE = 4.0;
  const CLEARANCE = 0.24; // metres kept between the planned path and any wall

  // world obstacles as [x0, y0, x1, y1] in metres
  const BOXES = [
    [-6, -4.5, 6, -4.4], [-6, 4.4, 6, 4.5], [-6, -4.5, -5.9, 4.5], [5.9, -4.5, 6, 4.5],
    [0.95, -4.5, 1.05, 0.5], [0.95, 1.7, 1.05, 4.5],      // dividing wall, door at y 0.5-1.7
    [3.5, -0.55, 6, -0.45],                                 // partial wall in the right room
    [-2.5, 0.8, -1.3, 1.6],                                 // table
    [-5.5, 1.5, -4.7, 3.5],                                 // couch
    [4.0, 3.8, 5.6, 4.3],                                   // shelf
    [-1.8, -2.2, -1.5, -1.9], [3.0, 1.8, 3.3, 2.1],         // chairs
  ];
  const world = new Uint8Array(W * H);
  for (const [x0, y0, x1, y1] of BOXES) {
    for (let r = Math.floor((y0 - OY) / RES); r < Math.ceil((y1 - OY) / RES); r++)
      for (let c = Math.floor((x0 - OX) / RES); c < Math.ceil((x1 - OX) / RES); c++)
        if (r >= 0 && r < H && c >= 0 && c < W) world[r * W + c] = 1;
  }
  // cells the planner may not use: every obstacle grown by CLEARANCE
  const noGo = new Uint8Array(W * H);
  const R = Math.ceil(CLEARANCE / RES);
  for (let i = 0; i < W * H; i++) {
    if (!world[i]) continue;
    const r0 = (i / W) | 0, c0 = i % W;
    for (let dr = -R; dr <= R; dr++)
      for (let dc = -R; dc <= R; dc++) {
        const r = r0 + dr, c = c0 + dc;
        if (r >= 0 && r < H && c >= 0 && c < W && dr * dr + dc * dc <= R * R) noGo[r * W + c] = 1;
      }
  }
  let known = new Int8Array(W * H).fill(-1);

  const cell = (x, y) => {
    const c = Math.floor((x - OX) / RES), r = Math.floor((y - OY) / RES);
    return c < 0 || c >= W || r < 0 || r >= H ? -1 : r * W + c;
  };
  const centre = (i) => ({ x: OX + ((i % W) + 0.5) * RES, y: OY + (((i / W) | 0) + 0.5) * RES });
  const blocked = (x, y) => {
    for (const [dx, dy] of [[0, 0], [0.18, 0], [-0.18, 0], [0, 0.18], [0, -0.18]]) {
      const i = cell(x + dx, y + dy);
      if (i < 0 || world[i]) return true;
    }
    return false;
  };

  const START = { x: -4.2, y: -3.2, yaw: 0.3 };
  const robot = { ...START };
  const state = {
    manual: true, prevBtn: 0, joyLin: 0, joyAng: 0, lastJoy: 0, estop: false,
    exploring: false, goal: null, wp: 0, vx: 0, wz: 0,
    route: [], routeFor: null, replanAt: 0,
  };
  const LOOP = [[-4, -3], [-0.6, -3.3], [-0.4, -0.2], [-3.2, -0.3], [-3.4, 3.6], [-0.4, 3.4],
    [0.2, 1.1], [2.2, 1.1], [4.8, 2.6], [2.4, 3.6], [2.2, 1.1], [2.4, -2.0], [5.0, -3.4],
    [2.4, -3.6], [2.2, 0.0], [0.2, 1.1], [-0.5, -1.0]];

  // breadth-first search over the grid, 8-connected, avoiding noGo cells
  function plan(tx, ty) {
    let goal = cell(tx, ty);
    const start = cell(robot.x, robot.y);
    if (goal < 0 || start < 0) return [];
    if (noGo[goal]) {
      // nearest usable cell to an unreachable goal, like Nav2's goal tolerance
      const seen = new Uint8Array(W * H);
      const q = [goal];
      seen[goal] = 1;
      goal = -1;
      for (let h = 0; h < q.length && goal < 0; h++) {
        const i = q[h], r = (i / W) | 0, c = i % W;
        for (const [dr, dc] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
          const rr = r + dr, cc = c + dc, j = rr * W + cc;
          if (rr < 0 || rr >= H || cc < 0 || cc >= W || seen[j]) continue;
          seen[j] = 1;
          if (!noGo[j]) { goal = j; break; }
          q.push(j);
        }
      }
      if (goal < 0) return [];
    }
    const prev = new Int32Array(W * H).fill(-1);
    prev[start] = start;
    const q = [start];
    for (let h = 0; h < q.length; h++) {
      const i = q[h];
      if (i === goal) break;
      const r = (i / W) | 0, c = i % W;
      for (let dr = -1; dr <= 1; dr++)
        for (let dc = -1; dc <= 1; dc++) {
          if (!dr && !dc) continue;
          const rr = r + dr, cc = c + dc, j = rr * W + cc;
          if (rr < 0 || rr >= H || cc < 0 || cc >= W || prev[j] !== -1 || noGo[j]) continue;
          prev[j] = i;
          q.push(j);
        }
    }
    if (prev[goal] === -1) return [];
    const cells = [];
    for (let i = goal; i !== start; i = prev[i]) cells.push(i);
    cells.reverse();
    return cells.filter((_, k) => k % 3 === 0 || k === cells.length - 1).map(centre);
  }

  function scan() {
    for (let k = 0; k < 240; k++) {
      const a = robot.yaw + (k / 240) * Math.PI * 2;
      const ca = Math.cos(a), sa = Math.sin(a);
      for (let d = 0; d < MAX_RANGE; d += RES * 0.8) {
        const i = cell(robot.x + ca * d, robot.y + sa * d);
        if (i < 0) break;
        if (world[i]) { known[i] = 100; break; }
        known[i] = 0;
      }
    }
  }

  function steer(tx, ty, speed) {
    const dx = tx - robot.x, dy = ty - robot.y;
    const dist = Math.hypot(dx, dy);
    let err = Math.atan2(dy, dx) - robot.yaw;
    err = Math.atan2(Math.sin(err), Math.cos(err));
    state.wz = Math.max(-1.2, Math.min(1.2, err * 2.2));
    state.vx = Math.abs(err) > 0.6 ? 0 : Math.min(speed, dist);
  }

  // follow a planned route to (tx, ty); returns the distance left
  function drive(tx, ty, speed, now) {
    const key = `${tx.toFixed(2)},${ty.toFixed(2)}`;
    if (state.routeFor !== key || now > state.replanAt) {
      state.route = plan(tx, ty);
      state.routeFor = key;
      state.replanAt = now + 1000;
    }
    const route = state.route;
    while (route.length > 1 && Math.hypot(route[0].x - robot.x, route[0].y - robot.y) < 0.3) route.shift();
    if (!route.length) { state.vx = 0; state.wz = 0; return 0; }
    const end = route[route.length - 1];
    const look = route.find((p) => Math.hypot(p.x - robot.x, p.y - robot.y) > 0.35) || end;
    steer(look.x, look.y, speed);
    return Math.hypot(end.x - robot.x, end.y - robot.y);
  }

  function step(dt, now) {
    if (state.manual) {
      if (Date.now() - state.lastJoy > 500) { state.joyLin = 0; state.joyAng = 0; }
      state.vx = state.joyLin * 0.8;
      state.wz = state.joyAng * 3.5;
      state.route = [];
    } else if (state.goal) {
      if (drive(state.goal.x, state.goal.y, 0.45, now) < 0.12) {
        state.vx = 0; state.wz = 0; state.goal = null; state.route = [];
      }
    } else if (state.exploring) {
      const [tx, ty] = LOOP[state.wp % LOOP.length];
      if (drive(tx, ty, 0.5, now) < 0.3) state.wp++;
    } else {
      state.vx = 0; state.wz = 0; state.route = [];
    }
    robot.yaw += state.wz * dt;
    const nx = robot.x + Math.cos(robot.yaw) * state.vx * dt;
    const ny = robot.y + Math.sin(robot.yaw) * state.vx * dt;
    if (!blocked(nx, ny)) { robot.x = nx; robot.y = ny; } else { state.vx = 0; state.replanAt = 0; }
  }

  function costmap() {
    // breadth-first distance from every known obstacle, then Nav2-style decay
    const dist = new Float32Array(W * H).fill(1e9);
    const q = [];
    for (let i = 0; i < W * H; i++) if (known[i] === 100) { dist[i] = 0; q.push(i); }
    for (let h = 0; h < q.length; h++) {
      const i = q[h], r = (i / W) | 0, c = i % W;
      for (const [dr, dc] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
        const rr = r + dr, cc = c + dc;
        if (rr < 0 || rr >= H || cc < 0 || cc >= W) continue;
        const j = rr * W + cc;
        if (dist[j] > dist[i] + 1 && dist[i] + 1 <= 12) { dist[j] = dist[i] + 1; q.push(j); }
      }
    }
    const out = new Array(W * H);
    for (let i = 0; i < W * H; i++) {
      if (known[i] === -1) { out[i] = -1; continue; }
      const m = dist[i] * RES;
      out[i] = m <= 0.05 ? 100 : m <= 0.2 ? 99 : m < 0.6 ? Math.round(98 * Math.exp(-6 * (m - 0.2))) : 0;
    }
    return out;
  }

  const grid = (data) => ({
    header: { frame_id: 'map' },
    info: { resolution: RES, width: W, height: H, origin: { position: { x: OX, y: OY, z: 0 }, orientation: { w: 1 } } },
    data,
  });

  const subs = {};
  const emit = (name, msg) => (subs[name] || []).forEach((cb) => cb(msg));

  function planMsg() {
    if (state.manual || !(state.goal || state.exploring) || !state.route.length) return [];
    return [{ x: robot.x, y: robot.y }, ...state.route].map((p) => ({ pose: { position: { x: p.x, y: p.y } } }));
  }

  const boot = Date.now();
  const cores = [22, 35, 18, 41];
  const PROCS = ['slam_toolbox', 'controller_serve', 'planner_server', 'rover_master_no', 'rplidar_node',
    'explore', 'rosbridge_webso', 'rover_web_node', 'bt_navigator', 'joy_node'];

  function stats() {
    for (let i = 0; i < 4; i++) cores[i] = Math.max(3, Math.min(97, cores[i] + (Math.random() - 0.5) * 14));
    const avg = cores.reduce((a, b) => a + b, 0) / 4;
    const up = Math.floor((Date.now() - boot) / 1000) + 3 * 3600 + 17 * 60;
    const pad = (n) => String(n).padStart(2, '0');
    const procs = PROCS.slice(0, 8).map((cmd, k) => ({
      pid: 1200 + k * 37, user: 'rover',
      cpu: +(Math.max(0.3, cores[k % 4] / (k + 1.4) + Math.random() * 2)).toFixed(1),
      mem: +(6.2 / (k + 1) + 0.4).toFixed(1), cmd,
    })).sort((a, b) => b.cpu - a.cpu);
    const io = PROCS.slice(0, 8).map((cmd, k) => ({
      pid: 1200 + k * 37, user: 'rover', read_mb: +(48 / (k + 1)).toFixed(1),
      write_mb: +(up / 900 / (k + 1)).toFixed(1), cmd,
    }));
    return JSON.stringify({
      cpu_avg: +avg.toFixed(1), cores: cores.map((c) => +c.toFixed(1)),
      mem_used: Math.round(2380 + avg * 6), mem_total: 7820, mem_percent: +((2380 + avg * 6) / 78.2).toFixed(1),
      temp: +(51 + avg / 6).toFixed(1), load: [1.42, 1.18, 0.97], tasks: 214,
      uptime: `${pad(Math.floor(up / 3600))}:${pad(Math.floor(up / 60) % 60)}:${pad(up % 60)}`,
      procs, io_procs: io,
    });
  }

  // saved maps live in memory here; rover_web_node keeps them in ~/maps
  const saved = new Map();
  let lastMapOp = null;
  function mapsState() {
    return {
      data: JSON.stringify({
        maps: Array.from(saved.entries()).map(([name, m]) => ({ name, saved: m.saved, files: [] })),
        busy: false,
        last: lastMapOp,
      }),
    };
  }
  function mapCommand(cmd) {
    const at = Date.now() / 1000;
    if (cmd.op === 'save') {
      saved.set(cmd.name, { known: known.slice(), saved: at });
      lastMapOp = { op: 'save', name: cmd.name, ok: true, message: `saved ${cmd.name}`, at };
    } else if (cmd.op === 'locate') {
      if (saved.has(cmd.name)) {
        Object.assign(robot, { x: +cmd.x, y: +cmd.y, yaw: +cmd.yaw });
        lastMapOp = { op: 'locate', name: cmd.name, ok: true, message: `loaded ${cmd.name}, rover placed at the spot you set`, at };
      } else {
        lastMapOp = { op: 'locate', name: cmd.name, ok: false, message: `no map called ${cmd.name}`, at };
      }
    } else if (cmd.op === 'load') {
      const m = saved.get(cmd.name);
      if (m) {
        known = m.known.slice();
        Object.assign(robot, START);
        lastMapOp = { op: 'load', name: cmd.name, ok: true, message: `loaded ${cmd.name}`, at };
      } else {
        lastMapOp = { op: 'load', name: cmd.name, ok: false, message: `no map called ${cmd.name}`, at };
      }
    }
    setTimeout(() => { emit('/rover/maps/state', mapsState()); emit('/map', grid(Array.from(known))); }, 400);
  }

  const emitMode = () => emit('/rover/mode', { data: state.manual ? 'manual' : 'auto' });
  const emitSafety = () => emit('/rover/safety', { data: JSON.stringify({
    estop: state.estop, blocked: false, slowed: false, polygon: '', chain_ok: true, mode: state.manual ? 'manual' : 'auto' }) });
  // two people strolling near the start, the way the radar reports them (only while parked)
  function radarPeople() {
    const still = Math.abs(state.vx) < 0.02 && Math.abs(state.wz) < 0.03;
    const k = Date.now() / 4000;
    const poses = still ? [[-2.5 + Math.cos(k) * 0.8, -1.5 + Math.sin(k) * 0.5], [-1.0, -2.2 + Math.sin(k * 1.3) * 0.9]]
      .map(([x, y]) => ({ position: { x, y, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } })) : [];
    emit('/radar/people', { poses });
    return still;
  }

  // headlights, as the Arduino would run them: the room light drifts slowly through dark and
  // back, and AUTO switches with the same hysteresis the firmware uses
  const lights = { mode: 'auto', on: false };
  function headlightState() {
    const ldr = Math.round(520 + 330 * Math.sin(Date.now() / 9000));
    if (lights.mode === 'auto') {
      if (ldr < 300) lights.on = true;
      else if (ldr > 450) lights.on = false;
    } else lights.on = lights.mode === 'on';
    return { data: JSON.stringify({ mode: lights.mode, reported: true, on: lights.on, ldr }) };
  }

  // a stand-in camera frame: horizon, floor lines that slide with speed, and a label
  const cam = document.createElement('canvas');
  cam.width = 320; cam.height = 240;
  let floor = 0;
  function cameraFrame() {
    const g = cam.getContext('2d');
    const sky = g.createLinearGradient(0, 0, 0, 120);
    sky.addColorStop(0, '#3b4252'); sky.addColorStop(1, '#5b6474');
    g.fillStyle = sky; g.fillRect(0, 0, 320, 120);
    g.fillStyle = '#2a2d33'; g.fillRect(0, 120, 320, 120);
    floor = (floor + state.vx * 0.15) % 1;
    g.strokeStyle = 'rgba(255,255,255,0.18)';
    for (let k = 0; k < 6; k++) {
      const y = 120 + 120 * Math.pow((k + floor + 6) % 6 / 6, 2);
      g.beginPath(); g.moveTo(0, y); g.lineTo(320, y); g.stroke();
    }
    g.fillStyle = '#e8ebf0'; g.font = '600 14px system-ui, sans-serif';
    g.fillText('demo camera', 12, 24);
    g.font = '12px ui-monospace, monospace';
    g.fillText(new Date().toLocaleTimeString(), 12, 42);
    return { format: 'jpeg', data: cam.toDataURL('image/jpeg', 0.7).split(',')[1] };
  }

  function handlePublish(name, msg) {
    if (name === '/rover/joy_gui') {
      if (state.estop) return;
      state.joyAng = (msg.axes || [0, 0])[0];
      state.joyLin = (msg.axes || [0, 0])[1];
      state.lastJoy = Date.now();
    } else if (name === '/rover/set_mode') {
      const want = msg.data === 'toggle' ? !state.manual : msg.data === 'manual';
      state.manual = state.estop ? true : want;
      emitMode();
    } else if (name === '/rover/resume') {
      state.estop = false;
      emitSafety();
    } else if (name === '/joy') {
      const btn = (msg.buttons || [0])[0];
      if (btn === 1 && state.prevBtn === 0) { state.manual = !state.manual; emitMode(); }
      state.prevBtn = btn;
      state.joyAng = (msg.axes || [0, 0])[0];
      state.joyLin = (msg.axes || [0, 0])[1];
      state.lastJoy = Date.now();
    } else if (name === '/goal_pose') {
      state.goal = { x: msg.pose.position.x, y: msg.pose.position.y };
      state.routeFor = null;
      // demo: goals far outside the house can't be reached
      if (Math.hypot(state.goal.x, state.goal.y) > 9) {
        state.goal = null;
        setTimeout(() => emit('/rover/nav_event', { data: JSON.stringify({ event: 'unreachable', at: Date.now() / 1000 }) }), 1500);
      }
    } else if (name === '/rover/toggle_explore') {
      state.exploring = !!msg.data;
      state.routeFor = null;
      emit('/rover/explore_status', { data: state.exploring });
    } else if (name === '/rover/headlights/cmd') {
      if (['off', 'on', 'auto'].includes(msg.data)) lights.mode = msg.data;
      emit('/rover/headlights/state', headlightState());
    } else if (name === '/rover/stop') {
      state.estop = true; state.joyLin = 0; state.joyAng = 0;
      emitSafety();
      state.exploring = false; state.manual = true; state.goal = null; state.route = [];
      emit('/rover/explore_status', { data: false });
      emitMode();
    } else if (name === '/rover/maps/cmd') {
      try { mapCommand(JSON.parse(msg.data)); } catch (_) {}
    }
  }

  // warm up: explore for a while before the page sees anything, so the
  // first frame shows a partly mapped house rather than a blank one
  const warm = new URLSearchParams(location.search).get('warmup');
  const warmSeconds = warm === null ? 45 : +warm;
  state.manual = false; state.exploring = true;
  for (let s = 0; s < warmSeconds * 20; s++) { step(0.05, s * 50); if (s % 2 === 0) scan(); }
  state.exploring = false; state.manual = true; state.goal = null; state.route = [];
  scan();

  let started = false;
  function start() {
    if (started) return;
    started = true;
    let tick = 0, t0 = performance.now();
    setInterval(() => {
      const now = performance.now();
      if (!stackOn) { t0 = now; return; }
      step(Math.min(0.1, (now - t0) / 1000), now); t0 = now;
      tick++;
      if (tick % 2 === 0) scan();
      const q = { x: 0, y: 0, z: Math.sin(robot.yaw / 2), w: Math.cos(robot.yaw / 2) };
      emit('/odom', { pose: { pose: { position: { x: robot.x, y: robot.y, z: 0 }, orientation: q } } });
      // the rover's control loop publishes this at 20 Hz
      emit('/rover/active_cmd_vel', { linear: { x: state.vx, y: 0, z: 0 }, angular: { x: 0, y: 0, z: state.wz } });
      if (tick % 5 === 0) emit('/plan', { poses: planMsg() });
      if (tick % 2 === 0) {
        const still = radarPeople();
        if (tick % 20 === 0) emit('/radar/status', { data: JSON.stringify({ connected: true, port: '/dev/ttyUSB1', error: '', hz: 10.0, count: still ? 2 : 0, still }) });
      }
      if (tick % 4 === 0) emitSafety();
      if (tick % 20 === 0) emit('/rover/battery', { voltage: 12.4 - (Date.now() / 3.6e6) % 1, percentage: 0.72 });
      if (tick % 20 === 0) {
        emit('/map', grid(Array.from(known)));
        emit('/global_costmap/costmap', grid(costmap()));
        emit('/rover/system_stats', { data: stats() });
        emit('/rover/explore_status', { data: state.exploring });
        emit('/rover/headlights/state', headlightState());
        emitMode();
      }
      if (tick % 3 === 0 && sys.used.camera) Object.keys(subs).filter((n) => subs[n].camera).forEach((n) => emit(n, cameraFrame()));
      if (tick % 40 === 0) emit('/rover/maps/state', mapsState());
    }, 50);
    setTimeout(() => {
      emit('/map', grid(Array.from(known)));
      emit('/global_costmap/costmap', grid(costmap()));
      emit('/rover/system_stats', { data: stats() });
      emit('/rover/explore_status', { data: false });
      emit('/rover/maps/state', mapsState());
    }, 0);
  }

  // ---------- the rover software, as rover-web.service would run it ----------
  let stackOn = true;
  const rosList = [];
  const t = () => Date.now() / 1000;
  const sys = { state: 'running', since: t() - 754, exit: null, used: { use_joy: true, camera: true }, config: { use_joy: true, camera: true, autostart: true } };
  // the page's settings → computer reloads the demo with ?rover=, so the fake answers as that one
  const DEVICES = {
    pi: { kind: 'pi', model: 'Raspberry Pi 5 Model B Rev 1.0', distro: 'jazzy', name: 'lidarrover', ip: '192.168.1.74' },
    jetson: { kind: 'jetson', model: 'NVIDIA Jetson Orin Nano Developer Kit', distro: 'humble', name: 'teamrover', ip: '192.168.1.80' },
  };
  const device = DEVICES[new URLSearchParams(location.search).get('rover')] || DEVICES.pi;
  const log = [];
  const say = (line) => { log.push(line); if (log.length > 2000) log.shift(); };
  function bootLines({ use_joy: useJoy, camera }) {
    const lines = [
      `$ ros2 launch rover_bringup full_rover.launch.py use_joy:=${useJoy} camera:=${camera} web:=false rosbridge_port:=9090`,
      `[INFO] [launch]: All log files can be found below /home/${device.name}/.ros/log/2026-10-22-03-20-11`,
      '[INFO] [launch]: Default logging verbosity is set to INFO',
      useJoy && '[INFO] [joy_node-1]: process started with pid [2101]',
      '[INFO] [rplidar_composition-2]: process started with pid [2102]',
      '[INFO] [rover_master_node.py-3]: process started with pid [2103]',
      '[rover_master_node.py-3] [INFO] [rover_master_node]: Connected to Arduino Due on /dev/ttyACM0',
      '[rplidar_composition-2] [INFO] [rplidar_node]: RPLidar health status : OK.',
      camera && '[realsense2_camera_node-5] [INFO] [camera.camera]: RealSense Node Is Up!',
      '[rosbridge_websocket-6] [INFO] [rosbridge_websocket]: Rosbridge WebSocket server started on port 9090',
      '[slam_toolbox-4] [INFO] [slam_toolbox]: Using solver plugin solver_plugins::CeresSolver',
      '[controller_server-7] [INFO] [controller_server]: Activating',
      '[bt_navigator-11] [INFO] [bt_navigator]: Creating bond (bt_navigator) to lifecycle manager.',
      '[lifecycle_manager-13] [INFO] [lifecycle_manager_navigation]: Managed nodes are active',
    ];
    return lines.filter(Boolean);
  }
  bootLines(sys.used).forEach(say);

  function closeAll() {
    rosList.splice(0).forEach((r) => { if (r.isConnected) { r.isConnected = false; r.fire('close'); } });
  }
  function startStack() {
    if (sys.state === 'running' || sys.state === 'starting') return [false, 'the rover is already running'];
    sys.state = 'starting'; sys.since = t(); sys.exit = null; sys.used = { use_joy: sys.config.use_joy, camera: sys.config.camera };
    const lines = bootLines(sys.used);
    lines.forEach((line, k) => setTimeout(() => say(line), 300 + k * 320));
    setTimeout(() => { sys.state = 'running'; stackOn = true; }, 300 + lines.length * 320);
    return [true, 'starting the rover'];
  }
  function stopStack(then) {
    if (sys.state !== 'running' && sys.state !== 'starting') return [false, 'the rover is not running'];
    sys.state = 'stopping';
    say('[INFO] [launch]: user interrupted with ctrl-c (SIGINT)');
    stackOn = false;
    closeAll();
    setTimeout(() => { say('[the rover stack exited with code 0]'); sys.state = 'stopped'; sys.since = t(); sys.exit = 0; if (then) then(); }, 1500);
    return [true, 'stopping the rover'];
  }
  function status() {
    return {
      manage_stack: true,
      stack: { state: sys.state, since: sys.since, exit_code: sys.exit, options: sys.used },
      config: { ...sys.config },
      host: { name: device.name, ips: [device.ip], uptime: 5400 },
      device: { kind: device.kind, model: device.model },
      ros_distro: device.distro, camera_driver: true, can_power: false, now: t(),
    };
  }
  window.ROVER_DEMO_API = {
    async call(path, body) {
      await new Promise((r) => setTimeout(r, 120));
      if (path === '/api/status') return status();
      if (path.startsWith('/api/logs')) {
        const n = +(new URLSearchParams(path.split('?')[1] || '').get('lines') || 300);
        return { lines: log.slice(-n) };
      }
      let ok = false, message = 'no such endpoint';
      if (path === '/api/config') {
        for (const k of ['use_joy', 'camera', 'autostart']) if (k in body) sys.config[k] = !!body[k];
        ok = true; message = 'saved';
      } else if (path === '/api/stack') {
        if (body.action === 'start') [ok, message] = startStack();
        else if (body.action === 'stop') [ok, message] = stopStack();
        else if (body.action === 'restart') { [ok] = stopStack(() => startStack()); message = 'restarting the rover'; }
      } else if (path === '/api/power') {
        message = 'demo: there is nothing to restart';
      }
      return { ok, message, status: status() };
    },
  };

  class Ros {
    constructor(opts) {
      this.url = (opts && opts.url) || '';
      this.isConnected = false;
      this.handlers = {};
      rosList.push(this);
      // rosbridge only answers while the rover software runs
      setTimeout(() => {
        if (stackOn && sys.state === 'running') { this.isConnected = true; this.fire('connection'); start(); }
        else { this.fire('error'); this.fire('close'); }
      }, 120);
    }
    on(ev, cb) { (this.handlers[ev] = this.handlers[ev] || []).push(cb); return this; }
    fire(ev) { (this.handlers[ev] || []).forEach((cb) => cb()); }
    close() { this.isConnected = false; }
    // what rosapi lists: joy_node and the camera run unless the rover was started without them
    getNodes(cb) {
      const nodes = ['/rover_master_node', '/slam_toolbox', '/rosbridge_websocket', '/rosapi', '/rover_web_node'];
      if (sys.used.use_joy) nodes.push('/joy_node');
      if (sys.used.camera) nodes.push('/camera/camera');
      setTimeout(() => cb(nodes), 150);
    }
  }
  class Topic {
    constructor(opts) { Object.assign(this, opts); }
    subscribe(cb) {
      (subs[this.name] = subs[this.name] || []).push(cb);
      if (/CompressedImage/.test(this.messageType)) subs[this.name].camera = true;
    }
    unsubscribe() { delete subs[this.name]; }
    publish(msg) { handlePublish(this.name, msg); }
    advertise() {}
  }
  class Message { constructor(v) { Object.assign(this, v); } }

  window.ROSLIB = { Ros, Topic, Message, __demo: true };
})();
