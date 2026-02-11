const canvas = document.getElementById('gameCanvas');
const ctx = canvas.getContext('2d');

const hud = {
  speed: document.getElementById('speed'),
  altitude: document.getElementById('altitude'),
  throttle: document.getElementById('throttle'),
  pitch: document.getElementById('pitch'),
  roll: document.getElementById('roll'),
  yaw: document.getElementById('yaw')
};

const state = {
  speed: 60,
  altitude: 1000,
  throttle: 50,
  pitch: 0,
  roll: 0,
  yaw: 0,
  verticalSpeed: 0,
};

const input = {
  w: false,
  s: false,
  a: false,
  d: false,
  q: false,
  e: false,
  shift: false,
  ctrl: false,
};

function resizeCanvas() {
  canvas.width = window.innerWidth;
  canvas.height = window.innerHeight;
}

window.addEventListener('resize', resizeCanvas);
resizeCanvas();

window.addEventListener('keydown', (event) => {
  const key = event.key.toLowerCase();
  if (key in input) input[key] = true;
  if (event.key === 'Shift') input.shift = true;
  if (event.key === 'Control') input.ctrl = true;
  if (key === 'r') resetState();
});

window.addEventListener('keyup', (event) => {
  const key = event.key.toLowerCase();
  if (key in input) input[key] = false;
  if (event.key === 'Shift') input.shift = false;
  if (event.key === 'Control') input.ctrl = false;
});

function clamp(value, min, max) {
  return Math.max(min, Math.min(max, value));
}

function resetState() {
  state.speed = 60;
  state.altitude = 1000;
  state.throttle = 50;
  state.pitch = 0;
  state.roll = 0;
  state.yaw = 0;
  state.verticalSpeed = 0;
}

function update(dt) {
  const pitchRate = 35;
  const rollRate = 50;
  const yawRate = 20;

  if (input.w) state.pitch -= pitchRate * dt;
  if (input.s) state.pitch += pitchRate * dt;
  if (input.a) state.roll -= rollRate * dt;
  if (input.d) state.roll += rollRate * dt;
  if (input.q) state.yaw -= yawRate * dt;
  if (input.e) state.yaw += yawRate * dt;

  if (input.shift) state.throttle += 35 * dt;
  if (input.ctrl) state.throttle -= 35 * dt;

  state.pitch *= 0.985;
  state.roll *= 0.985;

  state.pitch = clamp(state.pitch, -45, 45);
  state.roll = clamp(state.roll, -70, 70);
  state.throttle = clamp(state.throttle, 0, 100);

  const targetSpeed = 20 + state.throttle * 1.9;
  state.speed += (targetSpeed - state.speed) * 0.85 * dt;

  const liftFactor = state.speed / 80;
  state.verticalSpeed = Math.sin((state.pitch * Math.PI) / 180) * state.speed * 0.35 + (liftFactor - 0.8) * 8;
  state.altitude += state.verticalSpeed * dt;
  state.altitude = Math.max(0, state.altitude);

  if (state.altitude === 0 && state.pitch > 0) {
    state.pitch *= 0.94;
  }
}

function drawSkyAndGround() {
  const cx = canvas.width / 2;
  const cy = canvas.height / 2;

  const rollRad = (state.roll * Math.PI) / 180;
  const horizonOffset = state.pitch * 7;

  ctx.save();
  ctx.translate(cx, cy);
  ctx.rotate(-rollRad);

  const skyGradient = ctx.createLinearGradient(0, -canvas.height, 0, canvas.height);
  skyGradient.addColorStop(0, '#1f6ce0');
  skyGradient.addColorStop(1, '#7cc6ff');
  ctx.fillStyle = skyGradient;
  ctx.fillRect(-canvas.width, -canvas.height * 2 + horizonOffset, canvas.width * 2, canvas.height * 2);

  const groundGradient = ctx.createLinearGradient(0, -50, 0, canvas.height);
  groundGradient.addColorStop(0, '#8d7b51');
  groundGradient.addColorStop(1, '#2e6638');
  ctx.fillStyle = groundGradient;
  ctx.fillRect(-canvas.width, horizonOffset, canvas.width * 2, canvas.height * 2);

  ctx.strokeStyle = 'rgba(255,255,255,0.8)';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(-canvas.width, horizonOffset);
  ctx.lineTo(canvas.width, horizonOffset);
  ctx.stroke();

  for (let i = -6; i <= 6; i++) {
    ctx.strokeStyle = 'rgba(255,255,255,0.15)';
    ctx.beginPath();
    ctx.moveTo(-canvas.width, horizonOffset + i * 40);
    ctx.lineTo(canvas.width, horizonOffset + i * 40);
    ctx.stroke();
  }

  ctx.restore();
}

function drawCrosshair() {
  const cx = canvas.width / 2;
  const cy = canvas.height / 2;

  ctx.strokeStyle = '#f6f8ff';
  ctx.lineWidth = 2;

  ctx.beginPath();
  ctx.moveTo(cx - 30, cy);
  ctx.lineTo(cx - 10, cy);
  ctx.moveTo(cx + 10, cy);
  ctx.lineTo(cx + 30, cy);
  ctx.moveTo(cx, cy - 20);
  ctx.lineTo(cx, cy - 5);
  ctx.moveTo(cx, cy + 5);
  ctx.lineTo(cx, cy + 20);
  ctx.stroke();
}

function drawAltitudeTape() {
  const x = canvas.width - 90;
  const y = canvas.height / 2;
  const h = 220;

  ctx.fillStyle = 'rgba(5, 9, 20, 0.55)';
  ctx.fillRect(x, y - h / 2, 70, h);
  ctx.strokeStyle = 'rgba(160,220,255,0.8)';
  ctx.strokeRect(x, y - h / 2, 70, h);

  for (let i = -4; i <= 4; i++) {
    const altMark = Math.round(state.altitude / 20) * 20 + i * 20;
    const yy = y + i * 24;
    ctx.strokeStyle = 'rgba(255,255,255,0.6)';
    ctx.beginPath();
    ctx.moveTo(x, yy);
    ctx.lineTo(x + 15, yy);
    ctx.stroke();

    ctx.fillStyle = '#d9ecff';
    ctx.font = '12px sans-serif';
    ctx.fillText(String(altMark), x + 20, yy + 4);
  }
}

function render() {
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  drawSkyAndGround();
  drawCrosshair();
  drawAltitudeTape();

  hud.speed.textContent = state.speed.toFixed(1);
  hud.altitude.textContent = state.altitude.toFixed(1);
  hud.throttle.textContent = state.throttle.toFixed(0);
  hud.pitch.textContent = state.pitch.toFixed(1);
  hud.roll.textContent = state.roll.toFixed(1);
  hud.yaw.textContent = state.yaw.toFixed(1);
}

let lastTime = performance.now();
function gameLoop(now) {
  const dt = Math.min((now - lastTime) / 1000, 0.033);
  lastTime = now;
  update(dt);
  render();
  requestAnimationFrame(gameLoop);
}

requestAnimationFrame(gameLoop);
