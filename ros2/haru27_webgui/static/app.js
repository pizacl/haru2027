import {Pilot} from './input.js';
import {command, decode, stages} from './protocol.js';
import {FieldMap} from './map.js';

const $ = id => document.getElementById(id);
const map = new FieldMap($('map'));
const pilot = new Pilot();
const modes = ['停止中', '手動', '自動', '', '達成', '異常停止'];
const buttons = [...document.querySelectorAll('[data-mode]')];
const campSteps = ['補給球へ移動', '把持・持ち上げ', 'キャンプへ搬送', '投下・収納'];
const deliverySteps = ['補給球を回収', '接近・把持', '持ち上げ・搬送', '投下・設置', '開放・退出'];
let ws, role = '', seq = 0, frame = {}, lastPose = 0, lastStatus = 0;
let connected = false, freshHold = false, showSticks = false, lastTree = '';
let hzStart = performance.now(), count = 0;
const canDrive = () => connected && role === 'O';
const modal = () => $('help').open || $('confirm').open;
const live = () => performance.now() - lastPose < 370 && performance.now() - lastStatus < 700
    && lastPose > 0 && lastStatus > 0 && ws?.readyState === WebSocket.OPEN;

for (const key of ['camp', 'fronts']) {
  for (let i = 0; i < 4; ++i) $(key + '-bar').append(document.createElement('i'));
}

function render() {
  const {time, mode, stage, camp, fronts, lane, pose} = frame;
  if (!pose || stage === undefined) return;
  const targeted = ((stage >= 8 && stage <= 22) || stage === 24 || stage === 25) && mode !== 4;
  map.render({pose, time, lane: targeted ? lane : -1});
  $('x').textContent = pose[0].toFixed(3);
  $('y').textContent = pose[1].toFixed(3);
  $('yaw').textContent = Math.round(pose[2] * 180 / Math.PI);
  $('time').textContent = stage === 31 ? '―' : time.toFixed(2);
  for (const key of ['camp', 'fronts']) {
    $(key).textContent = stage === 31 ? '―' : frame[key];
    [...$(key + '-bar').children].forEach((bar, i) => bar.classList.toggle('done', i < frame[key]));
  }
  $('win').textContent = stage === 31 ? '―' : mode === 4 ? '達成' : '未達成';
  $('win').classList.toggle('good', mode === 4);
  const tree = [stage, mode, lane, camp, fronts].join('/');
  if (tree === lastTree) return;
  lastTree = tree;
  const [node, action] = stages[stage] ?? ['Unknown', '工程不明'];
  const delivery = camp === 4 && ![6, 7].includes(stage);
  $('task').textContent = stage === 31 ? '―' : mode === 4 ? 'SUCCESS' : targeted ? `DeliverFront · L${lane + 1}`
    : stage === 1 || stage === 2 ? 'PAUSED' : delivery ? 'DeliverFront' : 'キャンプ収納';
  $('stage').textContent = stage === 31 ? '競技状態の受信待ち' : mode === 4 ? 'ポゼッション成立' : action;
  $('node').textContent = mode === 4 ? 'DeliverFront' : node;
  const steps = delivery ? deliverySteps : campSteps;
  let current = delivery ? stage <= 4 ? 0 : stage <= 12 ? 1 : stage <= 16 ? 2 : stage <= 20 ? 3 : 4
    : [0, -1, -1, 0, 1, 2, 3, 0][stage];
  if (stage < 3 || stage >= 23) current = -1;
  if (mode === 4) current = steps.length;
  $('steps').replaceChildren(...(stage === 31 ? [] : steps).map((label, i) => {
    const item = document.createElement('li');
    item.textContent = label;
    item.className = i === current ? 'active' : i < current ? 'done' : '';
    item.dataset.label = mode === 5 ? '失敗' : mode === 0 ? '一時停止' : '実行中';
    return item;
  }));
}

function controls() {
  const owner = canDrive(), finished = frame.mode >= 4;
  $('link').className = 'state' + (connected ? ' good' : '');
  $('link').lastElementChild.textContent = connected ? owner ? '接続中' : '閲覧中' : '接続待ち';
  $('mode').textContent = connected ? modes[frame.mode] : '待機中';
  $('claim').hidden = role !== 'F' || !connected;
  $('release').hidden = role !== 'O';
  $('reset').disabled = !owner;
  for (const button of buttons) {
    button.disabled = !owner || !freshHold || finished;
    button.setAttribute('aria-pressed', String(connected && +button.dataset.mode === frame.mode));
  }
  $('joystick').hidden = !owner || frame.mode !== 1;
  $('touch').hidden = $('joystick').hidden || !showSticks;
  const tips = !connected ? ['データ受信待ち', '受信が戻ると停止状態から操作できます']
    : !owner ? ['閲覧モード', '操作権のある画面から操作できます']
    : frame.mode === 5 ? ['競技を中断しました', $('reset').hidden ? '実機の状態と許可条件を確認してください' : 'シミュレータのログを確認し、リセットしてください']
    : frame.mode === 4 ? ['ポゼッション成立', $('reset').hidden ? '試合終了' : 'リセットで次の試合を開始できます']
    : frame.mode === 1 ? ['LB を押しながら左スティックで移動、右で旋回', '自動に戻す前にスティックと LB を離します']
    : frame.mode === 2 ? ['自動走行中', 'A で手動に切り替え、B で一時停止']
    : ['Y で自動走行、A で手動操作', 'キーボードは P で自動、M で手動、Space で停止'];
  [$('hint').textContent, $('subhint').textContent] = tips;
}

function send(input) {
  if (role !== 'O' || ws?.readyState !== WebSocket.OPEN || ws.bufferedAmount) return;
  ws.send(command(input, seq++));
  if (input.mode === 0) freshHold = true;
}

pilot.onStop = () => {
  clearSticks();
  if (connected) send({mode: 0});
};
function disarm() {
  freshHold = false;
  pilot.stop();
  controls();
}

function connect() {
  ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws.binaryType = 'arraybuffer';
  ws.onclose = () => {
    connected = false;
    role = '';
    lastStatus = lastPose = 0;
    frame = {};
    disarm();
    setTimeout(connect, 1000);
  };
  ws.onmessage = ({data}) => {
    if (typeof data === 'string') {
      if (data === 'H') {
        $('reset').hidden = true;
        $('mode-guide').textContent = '実機接続中。停止時は走行指令を止めます。非常時は機体の非常停止を使用してください。';
      } else if (data === 'D') disarm();
      else if (role !== data) {
        role = data;
        disarm();
      }
      return;
    }
    const update = decode(data);
    if (!update) return;
    if (update.pose) lastPose = performance.now();
    else {
      lastStatus = performance.now();
      // Never connect the previous match's final pose to the new start.
      if (update.time < frame.time) delete frame.pose;
    }
    Object.assign(frame, update);
    count++;
    if (!connected && live()) {
      connected = true;
      disarm();
    }
    if (frame.mode >= 4 && pilot.mode !== 0 && pilot.mode !== 3) pilot.stop();
    render();
    controls();
  };
}

setInterval(() => {
  if (connected && !live()) {
    connected = false;
    disarm();
  }
  const input = pilot.sample();
  $('pad').classList.toggle('good', !!input.gamepad);
  $('pad').lastElementChild.textContent = input.gamepad ? 'パッド接続済み' : 'パッド未接続';
  if (!canDrive() || modal() || !freshHold || (frame.mode >= 4 && input.mode !== 3)) {
    if (input.mode) pilot.stop();
    if (canDrive()) send({mode: 0});
  } else {
    send(input);
  }
  const now = performance.now();
  if (now - hzStart >= 1000) {
    $('hz').textContent = connected ? Math.round(count * 1000 / (now - hzStart)) + ' Hz' : '';
    count = 0;
    hzStart = now;
  }
}, 50);

for (const button of buttons) button.onclick = () => {
  button.blur();
  if (canDrive()) {
    showSticks = button.id === 'manual';
    pilot.setMode(+button.dataset.mode);
  }
};
window.addEventListener('keydown', e => {
  if (e.code === 'Space' && !modal() && pilot.mode) {
    e.preventDefault();
    pilot.stop();
  }
}, true);
$('guide').onclick = () => { pilot.stop(); $('help').showModal(); };
$('reset').onclick = () => { pilot.stop(); $('confirm').showModal(); };
$('do-reset').onclick = () => {
  $('confirm').close();
  if (canDrive()) pilot.setMode(3);
};
for (const button of document.querySelectorAll('.close')) {
  button.onclick = () => button.closest('dialog').close();
}
for (const dialog of document.querySelectorAll('dialog')) {
  dialog.addEventListener('close', () => { if (pilot.mode !== 3) pilot.stop(); });
}
$('release').onclick = () => { pilot.stop(); ws.send('R'); $('help').close(); };
$('claim').onclick = () => ws.send('C');
$('joystick').onclick = () => { showSticks = !showSticks; clearSticks(); controls(); };

const sticks = [$('move'), $('turn')];
function updateSticks() {
  const [move, turn] = sticks;
  pilot.setTouch(-(move.y || 0), -(move.x || 0), -(turn.x || 0), sticks.some(s => s.pointer != null));
}
function clearSticks() {
  for (const s of sticks) {
    s.pointer = null;
    s.x = s.y = 0;
    s.firstElementChild.style.transform = '';
  }
  updateSticks();
}
for (const stick of sticks) {
  stick.onpointerdown = event => {
    if (stick.pointer != null) return;
    stick.pointer = event.pointerId;
    stick.setPointerCapture(event.pointerId);
    stick.onpointermove(event);
  };
  stick.onpointermove = event => {
    if (stick.pointer !== event.pointerId) return;
    const box = stick.getBoundingClientRect(), r = box.width * .31;
    const dx = event.clientX - box.left - box.width / 2;
    const dy = stick === $('turn') ? 0 : event.clientY - box.top - box.height / 2;
    const length = Math.max(r, Math.hypot(dx, dy));
    stick.x = dx / length;
    stick.y = dy / length;
    stick.firstElementChild.style.transform = `translate(${stick.x*r}px,${stick.y*r}px)`;
    updateSticks();
  };
  stick.onlostpointercapture = () => {
    stick.pointer = null;
    stick.x = stick.y = 0;
    stick.firstElementChild.style.transform = '';
    updateSticks();
  };
}
connect();
