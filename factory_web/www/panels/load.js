/* 하중 패널: 연결은 index.html이 만들고, 이 패널은 구독해서 보여 주기만 한다 (D-130). */
const PANEL = `
<style>
  :host { display: block; color: #edf3fb; font: 14px/1.5 system-ui, sans-serif; }
  * { box-sizing: border-box; }
  section { background: #101a29; border: 1px solid #2b3a4e; border-radius: 16px; padding: 18px; }
  h2, p, dl, dd { margin: 0; }
  h2 { font-size: 1.12rem; }
  header, dl > div { display: flex; align-items: baseline; justify-content: space-between; gap: 12px; }
  [data-state] { padding: 4px 10px; border-radius: 999px; background: #273649; color: #dce7f6; font-weight: 650; }
  [data-state="empty"] { background: #153a35; color: #8ef4d0; }
  [data-state="loaded"] { background: #1c3a5e; color: #a9d2ff; }
  [data-state="unknown"] { background: #49351a; color: #ffdd99; }
  [data-kg] { margin-top: 14px; font-size: 2.6rem; font-weight: 650; line-height: 1.2; font-variant-numeric: tabular-nums; }
  [data-reason] { min-height: 1.5em; margin-bottom: 10px; color: #ffdd99; }
  dl > div { border-top: 1px solid #2b3a4e; padding: 8px 0; }
  dt { color: #aabbd0; }
  dd { text-align: right; overflow-wrap: anywhere; }
</style>
<section aria-label="지게차 하중">
  <header><h2>하중</h2><span data-state="waiting" role="status"></span></header>
  <p data-kg></p>
  <p data-reason></p>
  <dl>
    <div><dt>팔레트</dt><dd data-pallet></dd></div>
    <div><dt>하중에 따른 제한</dt><dd data-load-limit></dd></div>
    <div><dt>적용 제한 (사람 감지와 합침)</dt><dd data-applied-limit></dd></div>
  </dl>
</section>`;

const EXPIRE_MS = 1000;   // INTERFACES 6.4: 마지막 수신 후 1초
const STATES = [['empty', '빈차'], ['loaded', '적재'], ['unknown', '측정 불가']];   // LoadState.STATE_* 순서

function limitText(message) {
    if (!message) return '수신 없음';
    if (message.speed_limit === 0) return '제한 없음';
    return `${Math.round(message.speed_limit)} ${message.percentage ? '%' : 'm/s'}`;
}

export function mountLoadPanel({ container, ros, ROSLIB }) {
    const host = document.createElement('div');
    const root = host.attachShadow({ mode: 'open' });
    root.innerHTML = PANEL;
    container.replaceChildren(host);
    const el = (name) => root.querySelector(`[data-${name}]`);
    const stateEl = el('state');

    const latest = {};     // 토픽 이름 → 1초 안에 받은 메시지
    let received = false;  // 연결된 뒤 하중을 한 번이라도 받았는지

    function render() {
        const load = latest['/forklift/load'];
        const [state, label] = load ? STATES[load.state]
            : ['waiting', !ros.isConnected ? 'ROS 연결 끊김' : received ? '하중 수신 끊김' : '하중 수신 대기'];
        stateEl.dataset.state = state;
        if (stateEl.textContent !== label) stateEl.textContent = label;   // 같은 상태를 화면 낭독기가 반복하지 않게
        el('kg').textContent = load && state !== 'unknown' ? `${load.load_kg.toFixed(1)} kg` : '— kg';
        el('reason').textContent = load?.reason ?? '';
        el('pallet').textContent = load?.pallet || '—';
        el('load-limit').textContent = limitText(latest['/forklift/limit/load']);
        el('applied-limit').textContent = limitText(latest['/speed_limit']);
    }

    for (const [name, messageType] of [
        ['/forklift/load', 'factory_interfaces/msg/LoadState'],
        ['/forklift/limit/load', 'nav2_msgs/msg/SpeedLimit'],
        ['/speed_limit', 'nav2_msgs/msg/SpeedLimit'],   // merge_speed_limits:=true일 때만 cmd_vel_gate가 2 Hz로 보냄
    ]) {
        let timer;
        new ROSLIB.Topic({ ros, name, messageType }).subscribe((message) => {
            latest[name] = message;
            if (name === '/forklift/load') received = true;
            clearTimeout(timer);
            timer = setTimeout(() => { delete latest[name]; render(); }, EXPIRE_MS);
            render();
        });
    }
    ros.on('connection', () => { received = false; render(); });
    ros.on('close', () => { for (const name in latest) delete latest[name]; render(); });
    render();
}
