/* The dashboard owns the ROS connection. The panel only subscribes and renders. */
const PANEL = `
<style>
  :host { display: block; color: var(--person-text, #edf3fb); font: 14px/1.5 system-ui, sans-serif; }
  * { box-sizing: border-box; }
  [hidden] { display: none !important; }
  section { background: var(--person-surface, #101a29); border: 1px solid #2b3a4e; border-radius: 16px; padding: 18px; }
  h2, h3, p { margin: 0; }
  h2 { font-size: 1.12rem; }
  h3 { font-size: .88rem; color: #aabbd0; margin-bottom: 8px; }
  header, .facts, li { display: flex; align-items: center; justify-content: space-between; gap: 12px; }
  header { margin-bottom: 14px; }
  [data-state] { padding: 4px 10px; border-radius: 999px; background: #273649; color: #dce7f6; font-weight: 650; white-space: nowrap; }
  [data-state="clear"] { background: #153a35; color: #8ef4d0; }
  [data-state="slow"] { background: #49351a; color: #ffdd99; }
  [data-state="stop"] { background: #4b2430; color: #ffb5c3; }
  .video { position: relative; background: #080e17; aspect-ratio: 4 / 3; display: grid; place-items: center; overflow: hidden; border-radius: 10px; }
  .video img { width: 100%; height: 100%; object-fit: contain; }
  .video p { position: absolute; inset: auto 0 0; background: #080e17e8; padding: 12px; text-align: center; }
  .facts { align-items: flex-start; justify-content: flex-start; flex-wrap: wrap; margin: 14px 0; }
  .facts > div { flex: 1 1 140px; }
  .label, time, .empty { color: #aabbd0; }
  .distance { font-size: 1.45rem; font-weight: 650; }
  .alert { overflow-wrap: anywhere; }
  ol { list-style: none; padding: 0; margin: 0; }
  li { align-items: baseline; border-top: 1px solid #2b3a4e; padding: 7px 0; overflow-wrap: anywhere; }
  time { white-space: nowrap; font-variant-numeric: tabular-nums; }
</style>
<section aria-label="지게차 사람 감지">
  <header><h2>사람 감지</h2><span data-state="waiting" role="status">정지 상태 수신 대기</span></header>
  <div class="video">
    <img alt="지게차 전방 사람 검출 영상" hidden>
    <p data-video role="status">검출 영상 수신 대기</p>
  </div>
  <div class="facts">
    <div><p class="label">최근 경보 당시 거리</p><p class="distance" data-distance>—</p></div>
    <div><p class="label">최근 경보</p><p class="alert" data-alert>수신 대기</p><time data-time></time></div>
  </div>
  <h3>경보 이력</h3>
  <p class="empty" data-empty>수신한 경보 없음</p>
  <ol data-history aria-label="최근 경보 이력"></ol>
</section>`;

const IMAGE_TOPIC = '/safety/pose_image';
const PROBE_INTERVAL_MS = 2500;
const PROBE_TIMEOUT_MS = 2500;
const HISTORY_LIMIT = 6;
const timestamp = new Intl.DateTimeFormat('ko-KR', { hour: '2-digit', minute: '2-digit', second: '2-digit' });

/**
 * Mount in the shared dashboard with { container, ros, ROSLIB, videoBaseUrl }.
 * Without ros the returned display callbacks can be driven by fixture data.
 */
export function mountPersonPanel({ container, ros, ROSLIB = globalThis.ROSLIB, videoBaseUrl } = {}) {
    if (!(container instanceof HTMLElement)) throw new TypeError('사람 감지 패널을 넣을 요소가 필요합니다.');
    if (ros && (!ROSLIB?.Topic || !videoBaseUrl)) {
        throw new TypeError('ROS 모드에는 ROSLIB.Topic과 영상 서버 주소가 필요합니다.');
    }

    const host = document.createElement('div');
    const root = host.attachShadow({ mode: 'open' });
    root.innerHTML = PANEL;
    container.replaceChildren(host);

    const stateEl = root.querySelector('[data-state]');
    const distanceEl = root.querySelector('[data-distance]');
    const alertEl = root.querySelector('[data-alert]');
    const timeEl = root.querySelector('[data-time]');
    const historyEl = root.querySelector('[data-history]');
    const emptyEl = root.querySelector('[data-empty]');
    const image = root.querySelector('img');
    const videoStatus = root.querySelector('[data-video]');
    let connected = !ros || ros.isConnected === true;
    let stopped = null;
    let recentLevel = null;
    let disposed = false;
    let videoUnavailable = false;

    function renderState() {
        if (!connected) {
            stateEl.dataset.state = 'waiting';
            stateEl.textContent = 'ROS 연결 끊김';
        } else if (videoUnavailable) {
            stateEl.dataset.state = 'waiting';
            stateEl.textContent = '안전 상태 확인 불가';
        } else if (stopped === true) {
            stateEl.dataset.state = 'stop';
            stateEl.textContent = '정지 요청 켜짐';
        } else if (recentLevel === 1) {
            stateEl.dataset.state = 'slow';
            stateEl.textContent = '감속 경보 수신';
        } else if (stopped === false) {
            stateEl.dataset.state = 'clear';
            stateEl.textContent = '정지 요청 해제';
        } else {
            stateEl.dataset.state = 'waiting';
            stateEl.textContent = '정지 상태 수신 대기';
        }
    }

    function updateStop(message) {
        if (disposed || typeof message.data !== 'boolean') return;
        // When stop is released, leave the previous stop in the history only.
        if (stopped === true && message.data === false) recentLevel = null;
        stopped = message.data;
        renderState();
    }

    function receiveAlert(message) {
        if (disposed) return;
        recentLevel = message.level;
        const summary = message.message || message.type || '경보 수신';
        const received = new Date();
        const time = timestamp.format(received);
        alertEl.textContent = summary;
        distanceEl.textContent = Number.isFinite(message.distance) && message.distance >= 0
            ? `${message.distance.toFixed(2)} m` : '거리 확인 불가';
        timeEl.dateTime = received.toISOString();
        timeEl.textContent = `수신 ${time}`;
        const item = document.createElement('li');
        const heading = document.createElement('span');
        heading.textContent = summary;
        const itemTime = document.createElement('time');
        itemTime.dateTime = received.toISOString();
        itemTime.textContent = time;
        item.append(heading, itemTime);
        historyEl.prepend(item);
        if (historyEl.children.length > HISTORY_LIMIT) historyEl.lastElementChild.remove();
        emptyEl.hidden = true;
        renderState();
    }

    function showVideo(status, url) {
        if (disposed) return;
        if (url) {
            image.src = url;
            image.hidden = false;
        }
        videoStatus.hidden = status === '';
        videoStatus.textContent = status;
        videoUnavailable = status === '영상 수신 끊김'
            || (videoUnavailable && status === '검출 영상 재연결 중');
        renderState();
    }

    function renderConnection(value) {
        connected = value;
        stopped = null;
        recentLevel = null;
        renderState();
    }

    const subscriptions = [];
    let probeTimer;
    let pendingProbe;
    let probeTimeout;
    let streamBroken = false;
    let checkedVideo = false;
    let hasFrame = false;
    const onConnection = () => renderConnection(true);
    const onClose = () => renderConnection(false);
    const onImageLoad = () => {
        hasFrame = true;
        if (!streamBroken && checkedVideo) showVideo('');
    };
    const onImageError = () => {
        streamBroken = true;
        hasFrame = false;
        showVideo('영상 수신 끊김');
    };

    if (ros) {
        const base = new URL(videoBaseUrl, document.baseURI);
        const stream = new URL('/stream', base);
        // web_video_server Jazzy passes the raw topic parameter to ROS.
        stream.search = `topic=${IMAGE_TOPIC}&type=mjpeg`;
        const snapshot = new URL('/snapshot', base);
        snapshot.search = `topic=${IMAGE_TOPIC}&type=jpeg&width=160`;
        image.addEventListener('load', onImageLoad);
        image.addEventListener('error', onImageError);
        showVideo('검출 영상 수신 대기', stream.href);
        ros.on('connection', onConnection);
        ros.on('close', onClose);

        for (const [name, messageType, handler] of [
            ['/safety/alert', 'factory_interfaces/msg/SafetyAlert', receiveAlert],
            ['/safety/stop', 'std_msgs/msg/Bool', updateStop],
        ]) {
            const topic = new ROSLIB.Topic({ ros, name, messageType });
            topic.subscribe(handler);
            subscriptions.push([topic, handler]);
        }

        function probeVideo() {
            // MJPEG <img> does not report each frame. Probe a small, uncached snapshot
            // to catch an idle image topic without sending raw frames through rosbridge.
            pendingProbe = new Image();
            const probe = pendingProbe;
            function finish(ok) {
                if (disposed || pendingProbe !== probe) return;
                clearTimeout(probeTimeout);
                probe.onload = probe.onerror = null;
                probe.removeAttribute('src');
                pendingProbe = null;
                if (ok) {
                    const recover = streamBroken || (checkedVideo && !hasFrame);
                    checkedVideo = true;
                    streamBroken = false;
                    if (recover) {
                        hasFrame = false;
                        showVideo('검출 영상 재연결 중', `${stream.href}&_=${Date.now()}`);
                    } else if (hasFrame) {
                        showVideo('');
                    }
                } else {
                    checkedVideo = true;
                    streamBroken = true;
                    showVideo('영상 수신 끊김');
                }
                probeTimer = setTimeout(probeVideo, PROBE_INTERVAL_MS);
            }
            probe.onload = () => finish(true);
            probe.onerror = () => finish(false);
            probeTimeout = setTimeout(() => finish(false), PROBE_TIMEOUT_MS);
            probe.src = `${snapshot.href}&_=${Date.now()}`;
        }
        probeVideo();
    }

    renderState();

    function destroy() {
        disposed = true;
        clearTimeout(probeTimer);
        clearTimeout(probeTimeout);
        if (pendingProbe) {
            pendingProbe.onload = pendingProbe.onerror = null;
            pendingProbe.removeAttribute('src');
            pendingProbe = null;
        }
        for (const [topic, handler] of subscriptions) topic.unsubscribe(handler);
        if (ros) {
            ros.off('connection', onConnection);
            ros.off('close', onClose);
            image.removeEventListener('load', onImageLoad);
            image.removeEventListener('error', onImageError);
            image.removeAttribute('src');
        }
        host.remove();
    }

    return { receiveAlert, updateStop, showVideo, destroy };
}
