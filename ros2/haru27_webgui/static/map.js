// Fixed field markings from the upstream 2027 scene, in metres. No dynamic
// object positions are inferred from the counters or included in the map.
const PITCH = '#10212e', WALL = '#7c94a7', TAPE = '#acc0ce';
const ROBOT = '#52e5c3', ACTIVE = '#ffbf6e';
// The two outer trenches stop at the inside of the perimeter timber.
const LANES = [[2.519, 3.462], [.519, 1.481], [-1.481, -.519], [-3.462, -2.519]];

function drawField(ctx, width, height, scale, lane, ratio) {
  const cx = width / 2, cy = height / 2;
  const px = ratio / scale;
  ctx.fillStyle = '#0c141e';
  ctx.fillRect(0, 0, width, height);
  ctx.save();
  ctx.translate(cx, cy);
  ctx.scale(scale, -scale);
  function rect(x, y, w, h, color) {
    ctx.fillStyle = color;
    ctx.fillRect(x - w / 2, y - h / 2, w, h);
  }
  function box(x, y, w, h, color, lineWidth) {
    ctx.strokeStyle = color;
    ctx.lineWidth = lineWidth;
    ctx.strokeRect(x - w / 2, y - h / 2, w, h);
  }

  rect(0, 0, 7, 7, PITCH);
  for (let i = -6; i <= 6; i++) {
    const color = i === 0 ? '#345063' : i % 2 ? '#192e3c' : '#213949';
    rect(i / 2, 0, px, 7, color);
    rect(0, i / 2, 7, px, color);
  }

  // Timber between lanes. The end caps and the long rails differ by 19 mm.
  const timber = Math.max(.038, 1.7 * px);
  for (const y of [-2, 0, 2]) {
    rect(0, y, 3.038, 1, '#0b1721');
    ctx.save();
    ctx.beginPath();
    ctx.rect(-1.5, y - .48, 3, .96);
    ctx.clip();
    ctx.beginPath();
    for (let x = -2.5; x < 1.5; x += Math.max(.12, 8 * px)) {
      ctx.moveTo(x, y - .5);
      ctx.lineTo(x + 1, y + .5);
    }
    ctx.lineWidth = px;
    ctx.strokeStyle = '#192938';
    ctx.stroke();
    ctx.restore();
    for (const s of [-1, 1]) {
      rect(0, y + s * .5, 3.038, timber, WALL);
      rect(s * 1.519, y, timber, .962, WALL);
    }
  }

  for (let i = 0; i < LANES.length; ++i) {
    const [bottom, top] = LANES[i], y = (bottom + top) / 2, h = top - bottom;
    const target = lane === i;
    if (target) rect(0, y, 3.076, h, '#ffbf6e20');
    for (const s of [-1, 1]) {
      const tint = s < 0 ? '#fb777521' : target ? '#ffbf6e42' : '#659fff28';
      rect(s * 1.319, y, .438, h, tint);
      rect(s * 1.1, y, timber, h, target ? ACTIVE : TAPE);
    }
    rect(0, y, timber, h, target ? ACTIVE : TAPE);
    if (target) box(0, y, 3.076, h, ACTIVE, Math.max(.027, 1.8 * px));
  }

  for (const s of [-1, 1]) {
    // Starts, camp bases and the small permanent plant registration marks.
    rect(s * 3.112, 0, .7, .7, s < 0 ? '#f46b7624' : '#528be532');
    box(s * 3.112, 0, .681, .681, s < 0 ? '#fc7e84' : '#75a8f7', Math.max(.019, 1.4 * px));
    box(s * 1.713, 0, .312, .312, TAPE, timber);
    const tick = Math.max(.02, 1.6 * px);
    for (let j = -4; j <= 4; ++j) rect(s * 2.412, j * .15, tick, tick, TAPE);
    for (const x of [2.712, 3.012, 3.312])
      for (const y of [-.6, .6]) rect(s * x, y, tick, tick, TAPE);
  }
  box(0, 0, 6.962, 6.962, '#92aabe', timber);
  ctx.restore();

  // Labels in screen space remain upright as the world Y axis points up.
  const fontSize = Math.max(10 * ratio, Math.min(13 * ratio, .155 * scale));
  ctx.font = `500 ${fontSize}px ui-monospace, Consolas, monospace`;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillStyle = '#819aaa';
  for (let i = -3; i <= 3; ++i) {
    ctx.fillText(String(i), cx + i * scale, cy + 3.5 * scale + fontSize * 1.2);
    ctx.fillText(String(i), cx - 3.5 * scale - fontSize * 1.35, cy - i * scale);
  }
  ctx.fillText('m', cx + 3.42 * scale, cy + 3.5 * scale + fontSize * 1.2);
  ctx.font = `600 ${fontSize}px ui-monospace, Consolas, monospace`;
  LANES.forEach(([bottom, top], i) => {
    ctx.fillStyle = lane === i ? ACTIVE : '#95acbd';
    // Keep lane labels clear of the curved approaches on the red side.
    ctx.fillText(`L${i + 1}`, cx + 1.87 * scale, cy - scale * (bottom + top) / 2);
  });
}

function drawRobot(ctx, [x, y, yaw], px) {
  ctx.translate(x, y);
  ctx.rotate(yaw);
  // Fixed chassis footprint. The arm strokes are not part of the pose packet.
  ctx.fillStyle = '#103e3b';
  ctx.strokeStyle = ROBOT;
  ctx.lineWidth = Math.max(.019, 1.4 * px);
  ctx.beginPath();
  ctx.roundRect(-.32, -.30, .64, .60, .065);
  ctx.fill();
  ctx.stroke();
  ctx.fillStyle = ROBOT;
  for (const dx of [-.21, .21]) {
    for (const dy of [-.21, .21]) ctx.fillRect(dx - .055, dy - .022, .11, .044);
  }
  ctx.beginPath();
  ctx.moveTo(.195, 0);
  ctx.lineTo(-.125, .134);
  ctx.lineTo(-.067, 0);
  ctx.lineTo(-.125, -.134);
  ctx.closePath();
  ctx.fill();
}

export class FieldMap {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.field = document.createElement('canvas');
    this.path = new Path2D();
    this.lane = -1;
    if (typeof ResizeObserver !== 'undefined') {
      this.resize = new ResizeObserver(() => this.draw());
      this.resize.observe(canvas);
    }
    this.draw();
  }

  render({time, pose, lane}) {
    if (time < this.time) {
      this.path = new Path2D();
      this.last = null;
    }
    this.time = time;
    this.lane = Number.isInteger(lane) && lane >= 0 && lane < LANES.length ? lane : -1;
    if (pose && pose.length >= 3 && pose.every(Number.isFinite)) {
      this.pose = pose;
      const [x, y] = pose;
      if (!this.last) {
        this.path.moveTo(x, y);
        this.last = [x, y];
      } else if (Math.hypot(x - this.last[0], y - this.last[1]) >= .006) {
        this.path.lineTo(x, y);
        this.last = [x, y];
      }
    } else this.pose = null;
    this.draw();
  }

  draw() {
    const {canvas, ctx, field} = this;
    const ratio = Math.min(window.devicePixelRatio || 1, 3);
    const w = Math.round(canvas.clientWidth * ratio), h = Math.round(canvas.clientHeight * ratio);
    const scale = (Math.min(w, h) - 48 * ratio) / 7;
    if (scale <= 0) return;
    if (field.width !== w || field.height !== h || this.cachedLane !== this.lane ||
        this.ratio !== ratio) {
      canvas.width = field.width = w;
      canvas.height = field.height = h;
      this.cachedLane = this.lane;
      this.ratio = ratio;
      drawField(field.getContext('2d'), w, h, scale, this.lane, ratio);
    }
    ctx.drawImage(field, 0, 0);
    if (!this.pose) return;
    ctx.save();
    ctx.translate(w / 2, h / 2);
    ctx.scale(scale, -scale);
    ctx.lineJoin = ctx.lineCap = 'round';
    ctx.lineWidth = Math.max(.027, 1.9 * ratio / scale);
    ctx.strokeStyle = '#52e5c3cc';
    ctx.stroke(this.path);
    drawRobot(ctx, this.pose, ratio / scale);
    ctx.restore();
  }
}
