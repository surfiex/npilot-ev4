// nPilot EV4 Control Center — Modular 5-Tab SPA Controller
// Warm Graphite (#080707) + Warm Alabaster (#F5F3EF) + Carrot Ember (#F0823E)
// In-place DOM patching for live telemetry (zero innerHTML teardown on polls).

import { icon, brandEmblemSvg } from './icons.js';
import {
  escapeHtml,
  fmtNum,
  apiGet,
  apiPost,
  showToast,
  openDialog,
  confirmAction,
  createNumberField,
  createSwitch,
  PollManager,
  LocalStore,
  openCommandPalette,
  renderSkeletonCards,
} from './ui.js';

// ============================================================================
// Application State
// ============================================================================
const S = {
  tab: 'drive',          // drive | logs | settings | system | terminal
  driveSub: 'hud',       // hud | battery | live
  logsSub: 'advisor',    // advisor | trips
  tripDetail: null,
  settingsCat: null,     // null (category hub) | category id
  settingsFilter: 'all', // all | fav | mod
  settingsQuery: '',
  systemView: null,      // null (system hub) | update | storage | backup | calibration | obd | can_agy | ssh
  state: null,           // /api/state payload
  hud: null,             // /api/hud payload
  battery: null,         // /api/battery payload
  summaries: null,       // /api/drive_summary payload
  advisor: null,         // /api/tune_advisor payload
  advisorScope: 'multi',
  storage: null,         // /api/storage/breakdown payload
  obd: null,             // /api/obd/status payload
  ssh: null,             // /api/ssh_keys payload
  term: null,            // /api/terminal/state payload
  termLastSeq: 0,
  termHistory: [],
  termHistIdx: -1,
  hudLiveStream: false,
  hudPreviewTs: 0,
  hudBrightnessDragging: false,
  stateEpoch: 0,
  hudEpoch: 0,
  pendingSaves: new Set(),
  pendingSaveCounts: new Map(),
  pendingOriginals: new Map(),
  deferredPwaPrompt: null,
  alerts: [],
};

const NAV_TABS = [
  { id: 'drive', label: '주행', ic: 'drive' },
  { id: 'logs', label: '로그', ic: 'log' },
  { id: 'settings', label: '설정', ic: 'settings' },
  { id: 'system', label: '시스템', ic: 'system' },
  { id: 'terminal', label: '터미널', ic: 'terminal' },
];

const HUD_PAGES = [
  { id: 1, label: '1 주행' },
  { id: 2, label: '2 조향' },
  { id: 3, label: '3 가감속' },
  { id: 4, label: '4 리포트' },
  { id: 5, label: '5 배터리' },
  { id: 6, label: '6 93S셀' },
];

const PRESETS = [
  {
    id: 'balanced',
    name: '순정 균형',
    desc: 'EV4 기본 추천 튜닝 균형값',
    changes: { scc_v3: { curveSpeedFactor: 1.0, stopDistance: 5.0 } },
  },
  {
    id: 'comfort',
    name: '부드러운 승차감',
    desc: '여유로운 정차거리와 미리 감속하는 완만한 커브',
    changes: { scc_v3: { curveSpeedFactor: 1.15, stopDistance: 5.5 } },
  },
  {
    id: 'highway',
    name: '고속 안정',
    desc: '밀착 정차거리와 경쾌한 고속 커브 추종',
    changes: { scc_v3: { curveSpeedFactor: 0.95, stopDistance: 4.5 } },
  },
];

const SOUND_PREVIEWS = [
  { id: 'hkmc_cutin_left', label: '끼어들기 (ccNC 톤)' },
  { id: 'chime_cutin_left', label: '끼어들기 (차임음)' },
  { id: 'chime_atc_left', label: 'ATC 차선변경·회전' },
  { id: 'chime_overtake_start', label: '스마트 추월 안내' },
  { id: 'chime_cits_red', label: 'C-ITS 적신호 정지' },
  { id: 'chime_speed_bump', label: '과속방지턱 알림' },
];

const poll = new PollManager({
  onOnlineChange(ok) {
    const b = document.getElementById('offline-banner');
    if (b) b.hidden = ok;
    updateTopbarStatus();
  },
});

// ============================================================================
// Theme, Contrast, Dev Keys & PWA
// ============================================================================
function getThemeMode() {
  return localStorage.getItem('npilot_theme') || 'dark';
}

function applyTheme(mode) {
  localStorage.setItem('npilot_theme', mode);
  const resolved = mode === 'auto'
    ? (window.matchMedia?.('(prefers-color-scheme: light)').matches ? 'light' : 'dark')
    : (mode === 'light' ? 'light' : 'dark');
  document.documentElement.setAttribute('data-theme', resolved);
  document.documentElement.setAttribute('data-theme-mode', mode);
  const meta = document.querySelector('meta[name="theme-color"]');
  if (meta) meta.setAttribute('content', resolved === 'light' ? '#f5f3ef' : '#080707');
}

function cycleTheme() {
  const cur = getThemeMode();
  const next = cur === 'dark' ? 'light' : (cur === 'light' ? 'auto' : 'dark');
  applyTheme(next);
  const names = { dark: '다크 (Warm Graphite)', light: '라이트 (Warm Alabaster)', auto: '시스템 자동' };
  showToast(`테마 변경: ${names[next]}`, 'info');
}

function toggleContrast() {
  const cur = localStorage.getItem('npilot_contrast') || 'normal';
  const next = cur === 'high' ? 'normal' : 'high';
  localStorage.setItem('npilot_contrast', next);
  document.documentElement.setAttribute('data-contrast', next);
  showToast(next === 'high' ? '고대비 모드 켜짐' : '고대비 모드 꺼짐', 'info');
}

function toggleDevKeys() {
  const cur = localStorage.getItem('npilot_dev_keys') === '1';
  const next = !cur;
  localStorage.setItem('npilot_dev_keys', next ? '1' : '0');
  document.documentElement.classList.toggle('hide-dev-keys', !next);
  showToast(next ? '개발자 파라미터 키 표시' : '개발자 파라미터 키 숨김', 'info');
}

window.cycleTheme = cycleTheme;
window.matchMedia?.('(prefers-color-scheme: light)').addEventListener?.('change', () => {
  if (getThemeMode() === 'auto') applyTheme('auto');
});
window.addEventListener('beforeinstallprompt', (e) => {
  e.preventDefault();
  S.deferredPwaPrompt = e;
});

// ============================================================================
// Topbar, Navigation, Popovers & Notifications
// ============================================================================
function computeAlerts() {
  const alerts = [];
  const st = S.state;
  if (!st) return alerts;
  const git = st.system?.git || {};
  const gu = st.system?.git_updater || {};
  const guBehind = Number(gu.status?.behind ?? gu.behind ?? git.behind ?? 0);
  if (guBehind > 0) {
    const cnt = guBehind;
    alerts.push({
      id: 'update',
      kind: 'accent',
      title: `새 소프트웨어 업데이트 (${cnt}개 커밋)`,
      sub: '시스템 → 업데이트에서 확인하고 적용할 수 있습니다.',
      action: () => { S.tab = 'system'; S.systemView = 'update'; renderCurrentView(); },
    });
  }
  const sto = st.system?.storage || {};
  if (sto.free_gb != null && sto.free_gb < 12) {
    alerts.push({
      id: 'disk',
      kind: 'warn',
      title: `저장 공간 부족 (${sto.free_gb} GB 남음)`,
      sub: '캐시·로그 또는 오래된 주행 영상을 정리하세요.',
      action: () => { S.tab = 'system'; S.systemView = 'storage'; renderCurrentView(); },
    });
  }
  if (st.device?.onroad) {
    alerts.push({
      id: 'onroad',
      kind: 'ok',
      title: '주행 중 (Onroad) 안전 잠금 활성',
      sub: '재부팅 필요 설정 및 위험 유지보수 작업이 보호됩니다.',
      action: () => { S.tab = 'drive'; renderCurrentView(); },
    });
  }
  if (S.battery?.aux_12v != null && S.battery.aux_12v > 5 && S.battery.aux_12v <= 11.5) {
    alerts.push({
      id: 'aux12v',
      kind: 'danger',
      title: `12V 보조배터리 전압 낮음 (${S.battery.aux_12v.toFixed(1)}V)`,
      sub: '배터리 상태를 점검하세요.',
      action: () => { S.tab = 'drive'; S.driveSub = 'battery'; renderCurrentView(); },
    });
  }
  return alerts;
}

function updateTopbarStatus() {
  const el = document.getElementById('brand-status');
  const dev = S.state?.device;
  if (el) {
    if (!poll.isOnline) {
      el.textContent = '오프라인';
      el.dataset.state = 'offline';
    } else if (!dev) {
      el.textContent = '연결 중...';
      el.dataset.state = 'offroad';
    } else if (dev.onroad) {
      const spd = Math.round(Number(dev.v_kph || 0));
      const dcActive = Boolean(dev.dashcam?.active);
      el.textContent = dcActive
        ? `대시캠 모드 · ${spd} km/h`
        : `${dev.engaged ? '주행 보조 중' : '주행 중'} · ${spd} km/h`;
      el.dataset.state = 'onroad';
    } else {
      const car = (dev.selected_car || 'EV4').replace(/^(KIA|HYUNDAI|GENESIS)\s+/i, '').slice(0, 14);
      el.textContent = dev.dashcam?.enabled ? `${car} · 대시캠 모드` : `${car} · 대기 중`;
      el.dataset.state = 'offroad';
    }
  }

  S.alerts = computeAlerts();
  const badge = document.getElementById('bell-badge');
  if (badge) {
    badge.textContent = String(S.alerts.length);
    badge.hidden = S.alerts.length === 0;
  }

  const sto = S.state?.system?.storage;
  const lowBanner = document.getElementById('low-disk-banner');
  const lowMsg = document.getElementById('low-disk-msg');
  if (lowBanner && sto && sto.free_gb != null) {
    const isLow = Number(sto.free_gb) < 10;
    lowBanner.hidden = !isLow;
    if (isLow && lowMsg) {
      lowMsg.textContent = `저장 공간 여유가 ${sto.free_gb} GB로 부족합니다.`;
    }
  }
}

function renderNav() {
  const nav = document.getElementById('bottom-nav');
  if (!nav) return;
  nav.innerHTML = NAV_TABS.map((t) => `
    <button type="button" class="np-nav-btn" data-tab="${t.id}"
            aria-current="${S.tab === t.id ? 'page' : 'false'}">
      ${icon(t.ic, 20)}
      <span>${t.label}</span>
    </button>
  `).join('');
  nav.querySelectorAll('.np-nav-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      const next = btn.dataset.tab;
      if (S.tab === next) {
        // Re-tapping active tab pops drilldown back to root
        S.settingsCat = null;
        S.systemView = null;
        S.tripDetail = null;
      }
      S.tab = next;
      closePopovers();
      renderCurrentView();
    });
  });
}

function closePopovers() {
  const pb = document.getElementById('popover-bell');
  const pm = document.getElementById('popover-more');
  if (pb) pb.hidden = true;
  if (pm) pm.hidden = true;
  document.getElementById('btn-bell')?.setAttribute('aria-expanded', 'false');
  document.getElementById('btn-more')?.setAttribute('aria-expanded', 'false');
}

function toggleBellPopover() {
  const pb = document.getElementById('popover-bell');
  const pm = document.getElementById('popover-more');
  if (!pb) return;
  const willOpen = pb.hidden;
  if (pm) pm.hidden = true;
  pb.hidden = !willOpen;
  document.getElementById('btn-bell')?.setAttribute('aria-expanded', String(willOpen));
  document.getElementById('btn-more')?.setAttribute('aria-expanded', 'false');
  if (!willOpen) return;

  if (!S.alerts.length) {
    pb.innerHTML = `
      <div class="np-card-pad" style="text-align:center;color:var(--fg-muted);font-size:var(--text-sm);">
        새로운 시스템 알림이 없습니다.
      </div>`;
    return;
  }
  pb.innerHTML = `
    <div class="np-card-title">알림 (${S.alerts.length})</div>
    <ul class="np-list">
      ${S.alerts.map((a, i) => `
        <li>
          <button type="button" class="np-row" data-alert-idx="${i}">
            <div class="np-row-main">
              <div class="np-row-label">${escapeHtml(a.title)}</div>
              <div class="np-row-desc">${escapeHtml(a.sub)}</div>
            </div>
            <span class="np-row-chevron">${icon('chevronRight', 18)}</span>
          </button>
        </li>
      `).join('')}
    </ul>`;
  pb.querySelectorAll('[data-alert-idx]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const al = S.alerts[Number(btn.dataset.alertIdx)];
      closePopovers();
      al?.action?.();
    });
  });
}

function toggleMorePopover() {
  const pm = document.getElementById('popover-more');
  const pb = document.getElementById('popover-bell');
  if (!pm) return;
  const willOpen = pm.hidden;
  if (pb) pb.hidden = true;
  pm.hidden = !willOpen;
  document.getElementById('btn-more')?.setAttribute('aria-expanded', String(willOpen));
  document.getElementById('btn-bell')?.setAttribute('aria-expanded', 'false');
  if (!willOpen) return;

  const tMode = getThemeMode();
  const tLbl = { dark: '다크', light: '라이트', auto: '자동' }[tMode] || '다크';
  const highC = (localStorage.getItem('npilot_contrast') || 'normal') === 'high';
  const devK = localStorage.getItem('npilot_dev_keys') === '1';

  pm.innerHTML = `
    <ul class="np-list">
      <li><button type="button" class="np-row" id="m-theme">
        <div class="np-row-main"><div class="np-row-label">${icon(tMode === 'light' ? 'sun' : 'moon', 18)} 테마</div></div>
        <span class="np-row-end"><span class="np-row-value">${tLbl}</span></span>
      </button></li>
      <li><button type="button" class="np-row" id="m-contrast">
        <div class="np-row-main"><div class="np-row-label">${icon('contrast', 18)} 고대비 모드</div></div>
        <span class="np-row-end"><span class="np-row-value">${highC ? '켜짐' : '꺼짐'}</span></span>
      </button></li>
      <li><button type="button" class="np-row" id="m-devkeys">
        <div class="np-row-main"><div class="np-row-label">${icon('settings', 18)} 파라미터 키 표시</div></div>
        <span class="np-row-end"><span class="np-row-value">${devK ? '켜짐' : '꺼짐'}</span></span>
      </button></li>
      <li><button type="button" class="np-row" id="btn-pwa-install">
        <div class="np-row-main"><div class="np-row-label">${icon('download', 18)} 홈 화면에 앱 설치</div></div>
        <span class="np-row-chevron">${icon('chevronRight', 18)}</span>
      </button></li>
      <li><a class="np-row" href="/hud" target="_blank" rel="noopener">
        <div class="np-row-main"><div class="np-row-label">${icon('hud', 18)} 무선 HUD 전체화면</div></div>
        <span class="np-row-chevron">${icon('external', 16)}</span>
      </a></li>
      <li><a class="np-row" href="/recovery">
        <div class="np-row-main"><div class="np-row-label">${icon('warning', 18)} 비상 복구 콘솔</div></div>
        <span class="np-row-chevron">${icon('chevronRight', 18)}</span>
      </a></li>
    </ul>`;

  pm.querySelector('#m-theme')?.addEventListener('click', () => { cycleTheme(); closePopovers(); });
  pm.querySelector('#m-contrast')?.addEventListener('click', () => { toggleContrast(); closePopovers(); });
  pm.querySelector('#m-devkeys')?.addEventListener('click', () => { toggleDevKeys(); closePopovers(); });
  pm.querySelector('#btn-pwa-install')?.addEventListener('click', async () => {
    closePopovers();
    if (S.deferredPwaPrompt) {
      S.deferredPwaPrompt.prompt();
      await S.deferredPwaPrompt.userChoice.catch(() => {});
      S.deferredPwaPrompt = null;
    } else {
      showToast('브라우저 메뉴에서 "홈 화면에 추가"를 선택하세요.', 'info', 3400);
    }
  });
}

function buildSearchItems() {
  const items = [
    { title: '주행 · 외장 HUD 미리보기', sub: 'TURZX 9.2" 실시간 화면 및 설정', tag: '주행', action: () => { S.tab = 'drive'; S.driveSub = 'hud'; renderCurrentView(); } },
    { title: '주행 · EV4 93S 고전압 배터리', sub: 'SOC, 주행가능거리, 93셀 밸런스', tag: '배터리', action: () => { S.tab = 'drive'; S.driveSub = 'battery'; renderCurrentView(); } },
    { title: '로그 · 튜닝 어드바이저', sub: '주행 데이터 기반 자동 튜닝 제안', tag: '로그', action: () => { S.tab = 'logs'; S.logsSub = 'advisor'; renderCurrentView(); } },
    { title: '시스템 · 업데이트', sub: 'Git 브랜치, 커밋 확인 및 자동 업데이트', tag: '시스템', action: () => { S.tab = 'system'; S.systemView = 'update'; renderCurrentView(); } },
    { title: '시스템 · 설치 각도 (3D 보정)', sub: '카메라 피치/수평/좌우 각도 및 3D 뷰어', tag: '시스템', action: () => { S.tab = 'system'; S.systemView = 'calibration'; renderCurrentView(); } },
    { title: '시스템 · 저장 공간 관리', sub: '주행 영상, 캐시, 로그 정리', tag: '시스템', action: () => { S.tab = 'system'; S.systemView = 'storage'; renderCurrentView(); } },
    { title: '시스템 · EV4 OBD 진단', sub: 'OBD 상태, 수동 폴링, ECU 스캔', tag: '진단', action: () => { S.tab = 'system'; S.systemView = 'obd'; renderCurrentView(); } },
    { title: '시스템 · SSH 키', sub: 'GitHub 공개키 등록 및 SSH 제어', tag: '시스템', action: () => { S.tab = 'system'; S.systemView = 'ssh'; renderCurrentView(); } },
    { title: '터미널 콘솔', sub: 'npilot CLI 및 오프로드 셸 실행', tag: '터미널', action: () => { S.tab = 'terminal'; renderCurrentView(); } },
    { title: '테마 전환 (다크 / 라이트 / 자동)', sub: 'Warm Graphite ↔ Warm Alabaster', tag: '화면', action: cycleTheme },
    { title: '고대비 모드 전환', sub: '강한 햇빛 가독성 향상', tag: '화면', action: toggleContrast },
  ];

  // Index all nTune schema settings
  const schema = S.state?.schema || {};
  const groups = S.state?.groups || [];
  const groupMap = Object.fromEntries(groups.map((g) => [g.id, g.title || g.id]));
  for (const [gid, fields] of Object.entries(schema)) {
    if (!Array.isArray(fields)) continue;
    fields.forEach((f) => {
      items.push({
        title: f.label || f.key,
        sub: `${groupMap[gid] || gid} · ${f.key}`,
        keywords: `${f.desc || ''} ${f.key} ${gid}`,
        tag: 'nTune',
        action: () => {
          S.tab = 'settings';
          S.settingsCat = classifySettingCategory(gid, f.key);
          S.settingsFilter = 'all';
          S.settingsQuery = f.label || f.key;
          renderCurrentView();
        },
      });
    });
  }
  const pSchema = S.state?.params_schema || [];
  pSchema.forEach((p) => {
    items.push({
      title: p.label || p.key,
      sub: `기본 설정 · ${p.key}`,
      keywords: `${p.desc || ''} ${p.key}`,
      tag: 'Param',
      action: () => {
        S.tab = 'settings';
        S.settingsCat = classifyParamCategory(p);
        S.settingsFilter = 'all';
        S.settingsQuery = p.label || p.key;
        renderCurrentView();
      },
    });
  });
  return items;
}

// ============================================================================
// Data Mutations (nTune, Params, HUD) with History & Optimistic UI
// ============================================================================
const _saveQueues = new Map();

function hasPendingStateSave() {
  for (const id of S.pendingSaves) {
    if (!id.startsWith('hud:')) return true;
  }
  return false;
}

function hasPendingHudSave() {
  for (const id of S.pendingSaves) {
    if (id.startsWith('hud:')) return true;
  }
  return false;
}

function hasOtherPendingStateSave(excludeSaveId = null) {
  for (const id of S.pendingSaves) {
    if (id.startsWith('hud:')) continue;
    if (excludeSaveId && id === excludeSaveId) continue;
    return true;
  }
  return false;
}

function hasPendingSettingSave() {
  for (const id of S.pendingSaves) {
    if (id.startsWith('ntune:') || id.startsWith('param:') || id.startsWith('param_cancel:')) return true;
  }
  return false;
}

function _mergePendingRebootParams(serverMap, ownedKeys, epBefore, saveId) {
  if (!S.state || !serverMap || typeof serverMap !== 'object') return;
  if (S.stateEpoch === epBefore && !hasOtherPendingStateSave(saveId)) {
    S.state.pending_reboot_params = serverMap;
    return;
  }
  if (!S.state.pending_reboot_params || typeof S.state.pending_reboot_params !== 'object') {
    S.state.pending_reboot_params = {};
  }
  for (const k of ownedKeys) {
    if (k in serverMap) S.state.pending_reboot_params[k] = serverMap[k];
    else delete S.state.pending_reboot_params[k];
  }
}

async function _refreshStateGuarded() {
  const ep = S.stateEpoch;
  const fresh = await apiGet('/api/state');
  if (S.stateEpoch === ep && !hasPendingStateSave()) {
    S.state = fresh;
    return true;
  }
  return false;
}

function _beginPendingSave(saveId, originalVal) {
  if (saveId.startsWith('hud:')) S.hudEpoch += 1;
  else S.stateEpoch += 1;
  const prevCount = S.pendingSaveCounts.get(saveId) || 0;
  if (prevCount === 0 && originalVal !== undefined) {
    S.pendingOriginals.set(saveId, originalVal);
  }
  S.pendingSaveCounts.set(saveId, prevCount + 1);
  S.pendingSaves.add(saveId);
}

function _endPendingSave(saveId) {
  const cur = S.pendingSaveCounts.get(saveId) || 0;
  if (cur <= 1) {
    S.pendingSaveCounts.delete(saveId);
    S.pendingSaves.delete(saveId);
    S.pendingOriginals.delete(saveId);
  } else {
    S.pendingSaveCounts.set(saveId, cur - 1);
  }
  if (saveId.startsWith('hud:')) S.hudEpoch += 1;
  else S.stateEpoch += 1;
}

function _enqueueSave(queueKey, task) {
  const prev = _saveQueues.get(queueKey) || Promise.resolve();
  const run = prev.catch(() => {}).then(task);
  const cleanup = run.finally(() => {
    if (_saveQueues.get(queueKey) === run) _saveQueues.delete(queueKey);
  });
  _saveQueues.set(queueKey, run);
  cleanup.catch(() => {});
  return run;
}

async function saveNtuneValue(group, key, value, label = key) {
  const saveId = `ntune:${group}:${key}`;
  const currentVal = S.state?.ntune?.[group]?.[key];
  _beginPendingSave(saveId, currentVal);
  if (S.state?.ntune?.[group]) S.state.ntune[group][key] = value;
  return _enqueueSave(`ntune:${group}`, async () => {
    try {
      const epBefore = S.stateEpoch;
      const res = await apiPost('/api/ntune', { group, values: { [key]: value } });
      const hasNewerForKey = (S.pendingSaveCounts.get(saveId) || 0) > 1;
      const committedBefore = S.pendingOriginals.get(saveId);
      if (res.values && S.state?.ntune) {
        if (!S.state.ntune[group]) S.state.ntune[group] = {};
        for (const [rk, rv] of Object.entries(res.values)) {
          if (rk === key && hasNewerForKey) continue;
          if (rk !== key && S.pendingSaves.has(`ntune:${group}:${rk}`)) continue;
          S.state.ntune[group][rk] = rv;
        }
        if (key in res.values) S.pendingOriginals.set(saveId, res.values[key]);
      } else {
        S.pendingOriginals.set(saveId, value);
      }
      if (res.pending_reboot_params) {
        const ownedPending = (group === 'scc_v3' && key === 'sccBusMode') ? ['SccOnBus2'] : [];
        _mergePendingRebootParams(res.pending_reboot_params, ownedPending, epBefore, saveId);
      }
      if (res.params_patch && S.state?.params) {
        for (const [pk, pv] of Object.entries(res.params_patch)) {
          if (S.pendingSaves.has(`param:${pk}`)) continue;
          S.state.params[pk] = pv;
        }
      }
      LocalStore.pushHistory({ id: `${group}.${key}`, label, before: committedBefore, after: value, kind: 'ntune', group, key });
      showToast(`${label} 저장됨`, 'ok', 1600);
    } catch (e) {
      const hasNewer = () => (S.pendingSaveCounts.get(saveId) || 0) > 1;
      const rollbackVal = S.pendingOriginals.get(saveId);
      const isNetworkOr5xx = (!e.status || e.status >= 500 || e.name === 'TypeError');
      if (isNetworkOr5xx) {
        // Outcome uncertain: reconcile authoritative state without clobbering concurrent saves
        const sy = window.scrollY;
        let reconciled = false;
        let skippedByNewer = hasNewer();
        if (!skippedByNewer) {
          const ep = S.stateEpoch;
          try {
            const fresh = await apiGet('/api/state');
            if (hasNewer()) {
              skippedByNewer = true;
            } else if (fresh?.ntune) {
              if (S.stateEpoch === ep && !hasOtherPendingStateSave(saveId)) {
                S.state = fresh;
              } else if (S.state?.ntune?.[group]) {
                const fv = fresh.ntune?.[group]?.[key];
                if (fv !== undefined) S.state.ntune[group][key] = fv;
                else if (rollbackVal !== undefined) S.state.ntune[group][key] = rollbackVal;
                if (group === 'common' && (key === 'screenMode' || key === 'screenOffOnroad')) {
                  const partner = key === 'screenMode' ? 'screenOffOnroad' : 'screenMode';
                  if (!S.pendingSaves.has(`ntune:common:${partner}`)) {
                    const pfv = fresh.ntune?.common?.[partner];
                    if (pfv !== undefined) S.state.ntune.common[partner] = pfv;
                  }
                }
                if (
                  group === 'scc_v3' && key === 'sccBusMode'
                  && !S.pendingSaves.has('param:SccOnBus2')
                  && !S.pendingSaves.has('param_cancel:SccOnBus2')
                ) {
                  if (S.state.params && fresh.params && 'SccOnBus2' in fresh.params) {
                    S.state.params.SccOnBus2 = fresh.params.SccOnBus2;
                  }
                  if (S.state.pending_reboot_params) {
                    if (fresh.pending_reboot_params && 'SccOnBus2' in fresh.pending_reboot_params) {
                      S.state.pending_reboot_params.SccOnBus2 = fresh.pending_reboot_params.SccOnBus2;
                    } else {
                      delete S.state.pending_reboot_params.SccOnBus2;
                    }
                  }
                }
              }
              reconciled = true;
            }
          } catch (_) {
            if (hasNewer()) skippedByNewer = true;
            else if (S.state?.ntune?.[group] && rollbackVal !== undefined) S.state.ntune[group][key] = rollbackVal;
          }
        }
        if (!skippedByNewer) {
          showToast(
            reconciled
              ? `통신 불안정: 서버 상태 재확인됨 (${e.message})`
              : `통신 끊김: 변경이 반영되지 않았을 수 있어 복원됨 (${e.message})`,
            'warn', 3200
          );
          if (S.tab === 'settings') window.scrollTo({ top: sy });
        }
      } else {
        if (!hasNewer() && S.state?.ntune?.[group] && rollbackVal !== undefined) {
          S.state.ntune[group][key] = rollbackVal;
        }
        showToast(`저장 거절: ${e.message}`, 'danger', 3200);
      }
      throw e;
    } finally {
      _endPendingSave(saveId);
    }
  });
}

async function saveParamValue(key, value, label = key) {
  const saveId = `param:${key}`;
  const currentVal = S.state?.params?.[key];
  _beginPendingSave(saveId, currentVal);
  if (S.state?.params) S.state.params[key] = value;
  return _enqueueSave(`param:${key}`, async () => {
    try {
      const epBefore = S.stateEpoch;
      const res = await apiPost('/api/params', { key, value });
      const hasNewerForKey = (S.pendingSaveCounts.get(saveId) || 0) > 1;
      const committedBefore = S.pendingOriginals.get(saveId);
      if (res.pending_reboot_params) {
        _mergePendingRebootParams(res.pending_reboot_params, [key], epBefore, saveId);
      }
      if (res.queued) {
        if (!hasNewerForKey && S.state?.params && committedBefore !== undefined) S.state.params[key] = committedBefore;
        showToast(`${label} → 다음 재부팅 시 적용 예약됨`, 'ok', 2600);
      } else if (res.unchanged) {
        if ('value' in res) {
          S.pendingOriginals.set(saveId, res.value);
          if (!hasNewerForKey && S.state?.params) S.state.params[key] = res.value;
        }
        showToast(
          res.cancelled ? `${label} 현재 적용값과 동일해 재부팅 예약 취소됨` : `${label} 이미 현재 적용값과 동일함`,
          'ok', 2000
        );
      } else {
        const appliedVal = ('value' in res) ? res.value : value;
        S.pendingOriginals.set(saveId, appliedVal);
        if (!hasNewerForKey && S.state?.params) S.state.params[key] = appliedVal;
        LocalStore.pushHistory({ id: `param.${key}`, label, before: committedBefore, after: appliedVal, kind: 'param', key });
        showToast(res.requires_reboot ? `${label} 저장됨 (재부팅 시 반영)` : `${label} 저장됨`, 'ok', 1800);
      }
    } catch (e) {
      const hasNewer = () => (S.pendingSaveCounts.get(saveId) || 0) > 1;
      const rollbackVal = S.pendingOriginals.get(saveId);
      const isNetworkOr5xx = (!e.status || e.status >= 500 || e.name === 'TypeError');
      if (isNetworkOr5xx) {
        const sy = window.scrollY;
        let reconciled = false;
        let skippedByNewer = hasNewer();
        if (!skippedByNewer) {
          const ep = S.stateEpoch;
          try {
            const fresh = await apiGet('/api/state');
            if (hasNewer()) {
              skippedByNewer = true;
            } else if (fresh?.params) {
              if (S.stateEpoch === ep && !hasOtherPendingStateSave(saveId)) {
                S.state = fresh;
              } else if (S.state?.params) {
                if (key in fresh.params) S.state.params[key] = fresh.params[key];
                else if (rollbackVal !== undefined) S.state.params[key] = rollbackVal;
                if (S.state.pending_reboot_params) {
                  if (fresh.pending_reboot_params && key in fresh.pending_reboot_params) {
                    S.state.pending_reboot_params[key] = fresh.pending_reboot_params[key];
                  } else {
                    delete S.state.pending_reboot_params[key];
                  }
                }
              }
              reconciled = true;
            }
          } catch (_) {
            if (hasNewer()) skippedByNewer = true;
            else if (S.state?.params && rollbackVal !== undefined) S.state.params[key] = rollbackVal;
          }
        }
        if (!skippedByNewer) {
          showToast(
            reconciled
              ? `통신 불안정: 서버 상태 재확인됨 (${e.message})`
              : `통신 끊김: 변경이 반영되지 않았을 수 있어 복원됨 (${e.message})`,
            'warn', 3200
          );
          if (S.tab === 'settings') window.scrollTo({ top: sy });
        }
      } else {
        if (!hasNewer() && S.state?.params && rollbackVal !== undefined) S.state.params[key] = rollbackVal;
        showToast(`변경 거절: ${e.message}`, 'danger', 3200);
      }
      throw e;
    } finally {
      _endPendingSave(saveId);
    }
  });
}

async function cancelPendingRebootParam(key, label = key) {
  const saveId = `param_cancel:${key}`;
  _beginPendingSave(saveId);
  return _enqueueSave(`param:${key}`, async () => {
    try {
      const epBefore = S.stateEpoch;
      const res = await apiPost('/api/params/pending/cancel', { key });
      _mergePendingRebootParams(res.pending_reboot_params || {}, [key], epBefore, saveId);
      showToast(`${label} 재부팅 예약 취소됨`, 'ok', 1800);
    } catch (e) {
      showToast(`예약 취소 실패: ${e.message}`, 'danger', 2800);
    } finally {
      _endPendingSave(saveId);
    }
  });
}

async function saveHudConfig(patch, toastLabel = '') {
  const keys = Object.keys(patch);
  keys.forEach((k) => _beginPendingSave(`hud:${k}`));
  return _enqueueSave('hud', async () => {
    try {
      const res = await apiPost('/api/hud', patch);
      S.hud = { config: res.config, status: res.status };
      if (toastLabel) showToast(toastLabel, 'ok', 1500);
      refreshHudPreviewImage();
    } catch (e) {
      showToast(`HUD 설정 오류: ${e.message}`, 'danger', 3000);
    } finally {
      keys.forEach((k) => _endPendingSave(`hud:${k}`));
      patchHudLiveMetrics();
    }
  });
}

function dashcamBadgeMeta(dc, onroad) {
  const d = dc || {};
  const enabled = Boolean(d.enabled);
  const active = d.active != null ? Boolean(d.active) : enabled;
  const switching = Boolean(d.switching);
  const canToggle = d.can_toggle !== false;
  const blockedReason = String(d.blocked_reason || '');
  let badgeCls = 'np-badge np-badge-ok';
  let badgeText = '오픈파일럿 활성';
  if (switching) {
    badgeCls = 'np-badge np-badge-warn';
    badgeText = '전환 중...';
  } else if (onroad ? active : enabled) {
    badgeCls = 'np-badge np-badge-accent';
    badgeText = '대시캠 모드 ON';
  }
  const baseDesc = onroad
    ? 'ON 시 순정 ADAS + 녹화 전용 (정차 중 재부팅 없이 ~3초 전환 · 핸들 CANCEL 5회 연동)'
    : 'ON 시 다음 시동부터 순정 ADAS + 녹화 전용으로 동작 (재부팅 불필요)';
  const desc = (!canToggle && blockedReason) ? blockedReason : baseDesc;
  return { enabled, active, switching, canToggle, badgeCls, badgeText, desc };
}

function patchDashcamAndSccLive() {
  const dev = S.state?.device || {};
  const onroad = Boolean(dev.onroad);
  const meta = dashcamBadgeMeta(dev.dashcam, onroad);
  const sccSummary = String(dev.scc_bus?.summary || '자동 감지 대기');

  const applyDc = (prefix) => {
    const b = document.getElementById(`${prefix}-dc-badge`);
    if (b) {
      b.className = meta.badgeCls;
      b.textContent = meta.badgeText;
    }
    const d = document.getElementById(`${prefix}-dc-desc`);
    if (d) d.textContent = meta.desc;
    const sw = document.getElementById(`${prefix}-dc-sw`);
    if (sw && !S.pendingSaves.has('dashcam')) {
      if (typeof sw.setChecked === 'function') sw.setChecked(meta.enabled);
      else sw.setAttribute('aria-checked', String(meta.enabled));
      sw.disabled = !meta.canToggle;
    }
    const sccEl = document.getElementById(`${prefix}-scc-bus`);
    if (sccEl) sccEl.textContent = sccSummary;
  };
  applyDc('lv');
  applyDc('sys');
}

async function toggleDashcamMode(nextEnabled, swBtn) {
  if (S.pendingSaves.has('dashcam')) return;
  _beginPendingSave('dashcam');
  if (swBtn) swBtn.disabled = true;
  try {
    const epBefore = S.stateEpoch;
    const res = await apiPost('/api/dashcam', { enabled: Boolean(nextEnabled) });
    if (S.state?.device) {
      S.state.device.dashcam = res.dashcam || {
        ...(S.state.device.dashcam || {}),
        enabled: Boolean(res.dashcam_mode),
      };
    }
    if (S.state?.params) {
      S.state.params.OpenpilotEnabledToggle = !Boolean(res.dashcam_mode);
    }
    if (res.pending_reboot_params) {
      _mergePendingRebootParams(res.pending_reboot_params, ['OpenpilotEnabledToggle'], epBefore, 'dashcam');
    }
    updateTopbarStatus();
    showToast(res.message || (res.dashcam_mode ? '대시캠 모드 ON' : '대시캠 모드 OFF'), 'ok', 2800);
  } catch (e) {
    if (swBtn) {
      if (typeof swBtn.setChecked === 'function') swBtn.setChecked(!Boolean(nextEnabled));
      else swBtn.setAttribute('aria-checked', String(!Boolean(nextEnabled)));
    }
    showToast(`전환 실패: ${e.message}`, 'danger', 3400);
  } finally {
    _endPendingSave('dashcam');
    patchDashcamAndSccLive();
  }
}

// ============================================================================
// TAB 1: 주행 (Drive — HUD / EV4 Battery / Live)
// ============================================================================
function renderDriveSubBar() {
  const bar = document.getElementById('drive-sub-bar');
  if (!bar) return;
  if (S.tab !== 'drive') {
    bar.hidden = true;
    bar.innerHTML = '';
    return;
  }
  bar.hidden = false;
  const subs = [
    { id: 'hud', label: '외장 HUD' },
    { id: 'battery', label: 'EV4 배터리' },
    { id: 'live', label: '주행 상태' },
  ];
  bar.innerHTML = `
    <div class="np-seg" role="tablist" aria-label="주행 하위 화면">
      ${subs.map((x) => `
        <button type="button" class="np-seg-btn ${S.driveSub === x.id ? 'active' : ''}"
                role="tab" aria-selected="${S.driveSub === x.id}" data-dsub="${x.id}">
          ${x.label}
        </button>
      `).join('')}
    </div>
    <a class="np-btn np-btn-sm" href="/hud" target="_blank" rel="noopener">
      ${icon('external', 15)} 무선 HUD 키오스크
    </a>`;
  bar.querySelectorAll('[data-dsub]').forEach((b) => {
    b.addEventListener('click', () => {
      S.driveSub = b.dataset.dsub;
      renderCurrentView();
    });
  });
}

function detachHudStreamImg() {
  const prevImg = document.getElementById('hud-preview-img');
  if (prevImg && prevImg.src && prevImg.src.includes('/api/hud/stream.mjpg')) {
    prevImg.src = '';
  }
}

function refreshHudPreviewImage(forceReconnect = false) {
  const img = document.getElementById('hud-preview-img');
  if (!img) return;
  if (S.hudLiveStream) {
    if (forceReconnect || !img.src.includes('/api/hud/stream.mjpg')) {
      img.src = '';
      img.src = `/api/hud/stream.mjpg?fps=8&q=72&w=960&t=${Date.now()}`;
    }
  } else {
    img.src = `/api/hud/preview.jpg?t=${Date.now()}`;
  }
}

function patchHudLiveMetrics() {
  const st = S.hud?.status;
  const cfg = S.hud?.config;
  if (!st || !cfg) return;
  const setT = (id, v) => { const n = document.getElementById(id); if (n) n.textContent = v; };
  setT('hm-conn', st.connected ? (st.product_name || st.product || 'USB 연결됨') : 'USB 미연결 (미리보기)');
  setT('hm-fps', `${Number(st.live_fps ?? st.fps ?? 0).toFixed(1)} FPS`);
  setT('hm-render', `${Number(st.render_ms || 0).toFixed(1)} ms`);
  setT('hm-usb', `${Number(st.usb_ms || 0).toFixed(1)} ms`);
  setT('hm-mode', st.pacing_mode || (st.connected ? 'LOCKSTEP' : '대기'));
  const arLabel = cfg.center_mode === 'camera_ar'
    ? (st.camera_ar_active ? '실차 카메라 AR 동작중' : (st.camera_ar_fallback_reason || '카메라 AR (주행 시 활성)'))
    : ((cfg.hud_style || 'ffsd') === 'ffsd' ? 'FFSD 3D (2× SSAA)' : '클래식 BEV 3D');
  setT('hm-err', st.last_error || arLabel);

  const ff = st.ffsd || {};
  if (ff.osm_enabled === false) {
    setT('hm-osm', '꺼짐 (합성맵)');
  } else if (ff.osm_loaded) {
    const mb = Number(ff.osm_db_mb || 0) > 0 ? `${Number(ff.osm_db_mb).toFixed(0)}MB` : 'OSM';
    const rc = Number(ff.osm_roads_cnt || 0);
    const bc = Number(ff.osm_buildings_cnt || 0);
    setT('hm-osm', (rc > 0 || bc > 0) ? `${mb} · 도로 ${rc} · 건물 ${bc}` : `${mb} 로드됨 (주행 대기)`);
  } else {
    setT('hm-osm', 'DB 미설치 (합성맵)');
  }

  const srcMap = { ev4_can: 'EV4 CAN', ublox_ext: 'u-blox 10Hz', ublox: 'u-blox', dr: '터널 DR' };
  const gMode = String(ff.gps_match_mode || 'idle');
  const gSrc = srcMap[ff.gps_match_source] || 'GPS';
  const gRoad = String(ff.gps_match_road || '').trim();
  if (gMode === 'gps_lock') {
    setT('hm-gps', `${gSrc} · LOCK${gRoad ? ' ' + gRoad : ''} (${Number(ff.gps_match_dist_m || 0).toFixed(1)}m)`);
  } else if (gMode === 'dr_tunnel') {
    setT('hm-gps', `터널 DR · ${Math.round(Number(ff.gps_match_dr_m || 0))}m${gRoad ? ' (' + gRoad + ')' : ''}`);
  } else if (gMode === 'dr_interp') {
    setT('hm-gps', `보간 DR · ${Math.round(Number(ff.gps_match_dr_m || 0))}m`);
  } else if (gMode === 'disabled') {
    setT('hm-gps', '꺼짐');
  } else if (gMode === 'lost') {
    setT('hm-gps', '신호 탐색 중');
  } else {
    setT('hm-gps', 'GPS 대기');
  }

  const visMap = {
    active: '2Hz 동작 중 (코어 0·5 격리)',
    toll_hipass_cam: '톨게이트 하이패스 감지 중',
    highway_sleep: '고속 슬립 (>70km/h)',
    sleep_speed: '고속 슬립 (>70km/h)',
    thermal_paused: '발열 차단 (≥68°C)',
    sleep_temp: '발열 차단 (≥68°C)',
    disabled: '꺼짐',
    idle: '대기',
  };
  let vTxt = ff.vision_enabled === false ? '꺼짐' : (visMap[ff.vision_state] || String(ff.vision_state || '대기'));
  if (Number(ff.vision_objects_cnt || 0) > 0) vTxt += ` · 객체 ${ff.vision_objects_cnt}`;
  if (ff.lead_source) vTxt += ` · 앞차[${ff.lead_source}]`;
  const hp = ff.hipass || {};
  if (hp.active) {
    const hpMap = { ego: '하이패스 차로', left: '좌측 하이패스', right: '우측 하이패스', approach: '톨게이트 접근' };
    const hpSrc = Array.isArray(hp.sources) && hp.sources.length ? `[${hp.sources.join('·')}]` : '';
    vTxt += ` · ${hpMap[hp.state] || hp.state}${hpSrc}`;
  }
  setT('hm-vis', vTxt);

  const diagBox = document.getElementById('hud-diag-log');
  if (diagBox) {
    const evs = Array.isArray(ff.diag_events) ? ff.diag_events : [];
    if (evs.length > 0) {
      diagBox.style.display = 'block';
      diagBox.innerHTML = `<div style="font-size:11px;font-weight:700;color:var(--fg-muted);margin-bottom:4px;">실차 블랙박스 진단 (최근 ${evs.length}건 · 이벤트 전용)</div>` +
        evs.slice().reverse().slice(0, 6).map((e) => (
          `<div style="font-size:11px;font-family:var(--font-mono,monospace);color:var(--fg);padding:2px 0;border-top:1px solid var(--border,rgba(148,163,184,0.16));">` +
          `<span style="color:var(--fg-muted);margin-right:6px;">${escapeHtml(e.ts || '')}</span>${escapeHtml(e.msg || '')}</div>`
        )).join('');
    } else {
      diagBox.style.display = 'none';
    }
  }

  if (!S.hudBrightnessDragging && !S.pendingSaves.has('hud:brightness')) {
    const sl = document.getElementById('hud-br-slider');
    const lbl = document.getElementById('hud-br-val');
    if (sl && Number(sl.value) !== Number(cfg.brightness)) sl.value = String(cfg.brightness ?? 78);
    if (lbl) lbl.textContent = `${cfg.brightness ?? 78}%`;
  }
  if (!S.pendingSaves.has('hud:page') && cfg.page != null) {
    document.querySelectorAll('[data-hud-page]').forEach((b) => {
      const on = Number(b.dataset.hudPage) === Number(cfg.page);
      b.classList.toggle('active', on);
      b.setAttribute('aria-pressed', String(on));
    });
  }
  document.querySelectorAll('#hud-ctrl-list [role="switch"][data-hud-key]').forEach((sw) => {
    const k = sw.dataset.hudKey;
    if (!k || S.pendingSaves.has(`hud:${k}`) || !(k in cfg)) return;
    const want = Boolean(cfg[k]);
    if (typeof sw.setChecked === 'function') sw.setChecked(want);
    else sw.setAttribute('aria-checked', String(want));
  });
  document.querySelectorAll('#hud-ctrl-list select[data-hud-key]').forEach((sel) => {
    const k = sel.dataset.hudKey;
    if (!k || S.pendingSaves.has(`hud:${k}`) || !(k in cfg)) return;
    const want = String(cfg[k]);
    if (sel.value !== want) sel.value = want;
  });
}

function renderDriveHud(root) {
  detachHudStreamImg();
  const cfg = S.hud?.config || {
    enabled: true, page: 1, theme: 'auto', brightness: 80, fps: 15,
    rotate_180: false, tpms_always: true, auto_dim: true, auto_park_summary: true,
    center_mode: 'bev', hud_style: 'ffsd', ffsd_osm_map: true, ffsd_vision: true, ffsd_telemetry_dock: true,
  };

  root.innerHTML = `
    <section class="np-card np-card-pad">
      <div style="display:flex;align-items:center;justify-content:space-between;gap:8px;margin-bottom:12px;flex-wrap:wrap;">
        <div>
          <h1 style="margin:0;font-size:var(--text-lg);font-weight:750;">TURZX 9.2" 외장 HUD</h1>
          <div style="font-size:var(--text-xs);color:var(--fg-muted);">1920×462 EV4 3-Zone 실시간 화면</div>
        </div>
        <div style="display:flex;gap:8px;align-items:center;">
          <button type="button" id="btn-hud-stream" class="np-btn np-btn-sm ${S.hudLiveStream ? 'np-btn-primary' : ''}">
            ${S.hudLiveStream ? '실시간 스트림 중' : '라이브 스트림'}
          </button>
          <button type="button" id="btn-hud-snap" class="np-btn np-btn-sm" aria-label="화면 새로고침">
            ${icon('refresh', 16)}
          </button>
        </div>
      </div>

      <div class="np-hud-stage">
        <img id="hud-preview-img" src="${S.hudLiveStream ? '/api/hud/stream.mjpg?fps=8&q=72&w=960&t=' + Date.now() : '/api/hud/preview.jpg?t=' + Date.now()}" alt="TURZX 외장 HUD 실시간 미리보기">
      </div>

      <div class="np-chips" style="margin-top:12px;margin-bottom:0;" role="group" aria-label="HUD 페이지 선택">
        ${HUD_PAGES.map((p) => `
          <button type="button" class="np-chip ${Number(cfg.page) === p.id ? 'active' : ''}"
                  aria-pressed="${Number(cfg.page) === p.id}" data-hud-page="${p.id}">
            ${p.label}
          </button>
        `).join('')}
      </div>

      <div class="np-hud-meta" aria-label="HUD 실시간 진단 정보">
        <div class="hud-meta-line">연결 상태<strong id="hm-conn">—</strong></div>
        <div class="hud-meta-line">출력 FPS<strong id="hm-fps">—</strong></div>
        <div class="hud-meta-line">렌더 시간<strong id="hm-render">—</strong></div>
        <div class="hud-meta-line">USB 전송<strong id="hm-usb">—</strong></div>
        <div class="hud-meta-line">페이싱<strong id="hm-mode">—</strong></div>
        <div class="hud-meta-line">진단 메시지<strong id="hm-err">정상</strong></div>
        <div class="hud-meta-line">전국 OSM DB<strong id="hm-osm">—</strong></div>
        <div class="hud-meta-line">5단계 GPS 매칭<strong id="hm-gps">—</strong></div>
        <div class="hud-meta-line">비전 · 감지<strong id="hm-vis">—</strong></div>
      </div>
      <div id="hud-diag-log" style="display:none;margin-top:10px;padding:8px 10px;border-radius:10px;background:rgba(15,23,42,0.06);"></div>
    </section>

    <section class="np-card">
      <h2 class="np-card-title">외장 HUD 제어</h2>
      <ul class="np-list" id="hud-ctrl-list"></ul>
    </section>
  `;

  const hudImg = root.querySelector('#hud-preview-img');
  if (hudImg) {
    hudImg.addEventListener('error', () => {
      if (!S.hudLiveStream) return;
      setTimeout(() => {
        if (S.hudLiveStream && document.getElementById('hud-preview-img') === hudImg) {
          refreshHudPreviewImage(true);
        }
      }, 1500);
    });
  }
  root.querySelector('#btn-hud-snap')?.addEventListener('click', () => refreshHudPreviewImage(true));
  root.querySelector('#btn-hud-stream')?.addEventListener('click', () => {
    S.hudLiveStream = !S.hudLiveStream;
    const btn = root.querySelector('#btn-hud-stream');
    if (btn) {
      btn.textContent = S.hudLiveStream ? '실시간 스트림 중' : '라이브 스트림';
      btn.classList.toggle('np-btn-primary', S.hudLiveStream);
    }
    detachHudStreamImg();
    refreshHudPreviewImage(true);
    patchHudLiveMetrics();
  });
  root.querySelectorAll('[data-hud-page]').forEach((btn) => {
    btn.addEventListener('click', async () => {
      const pg = Number(btn.dataset.hudPage);
      root.querySelectorAll('[data-hud-page]').forEach((b) => {
        const on = Number(b.dataset.hudPage) === pg;
        b.classList.toggle('active', on);
        b.setAttribute('aria-pressed', String(on));
      });
      await saveHudConfig({ page: pg }, `HUD ${pg}페이지로 전환`);
    });
  });

  const list = root.querySelector('#hud-ctrl-list');
  const addSwitchRow = (key, title, desc, val) => {
    const li = document.createElement('li');
    li.className = 'np-row';
    li.innerHTML = `<div class="np-row-main"><div class="np-row-label">${escapeHtml(title)}</div><div class="np-row-desc">${escapeHtml(desc)}</div></div>`;
    const sw = createSwitch({
      label: title,
      checked: Boolean(val),
      onChange: (next) => saveHudConfig({ [key]: next }, `${title}: ${next ? '켜짐' : '꺼짐'}`),
    });
    sw.dataset.hudKey = key;
    li.appendChild(sw);
    list.appendChild(li);
  };

  addSwitchRow('enabled', '외장 HUD 출력', 'USB 연결 시 TURZX 9.2" 화면 자동 구동', cfg.enabled);
  addSwitchRow('auto_dim', '자동 밝기 디밍 (야간·터널)', '조도·터널 상태에 따라 USB 백라이트를 부드럽게 조절합니다.', cfg.auto_dim ?? true);
  addSwitchRow('tpms_always', 'TPMS 타이어 수치 상시 표시', '끄면 평상시 수치를 숨기고 저압·과열 시에만 자동으로 강조 표시합니다.', cfg.tpms_always ?? true);
  addSwitchRow('ffsd_osm_map', '오프라인 한국 OSM 미니맵 · 횡단보도', '전국 주요도로 SQLite DB로 우측 2.5D 실제 도로망과 횡단보도를 표시합니다 (CPU <0.5%).', cfg.ffsd_osm_map ?? true);
  addSwitchRow('ffsd_vision', '보행자 · 트럭 카메라 비전 (CPU 전용)', '시내 ≤62km/h 저속 2Hz(정차 1.5Hz) · 코어 0·5 엄격 격리 · GPU 0% · 고속 슬립 · 68°C 자동 차단.', cfg.ffsd_vision ?? true);
  addSwitchRow('ffsd_telemetry_dock', 'FFSD 하단 TPMS · 콤마4 수치 도크', '우측 미니맵 하단에 4륜 TPMS 공기압과 콤마4 CPU·온도·RAM·12V 수치를 상시 표시합니다.', cfg.ffsd_telemetry_dock ?? true);
  addSwitchRow('rotate_180', '화면 180° 회전', '거치 방향에 맞춰 상하 반전 출력', cfg.rotate_180);

  // Brightness slider row
  const liBr = document.createElement('li');
  liBr.className = 'np-row';
  liBr.style.flexDirection = 'column';
  liBr.style.alignItems = 'stretch';
  liBr.innerHTML = `
    <div style="display:flex;justify-content:space-between;align-items:center;">
      <span class="np-row-label">기준 밝기</span>
      <strong id="hud-br-val" class="mono">${cfg.brightness ?? 78}%</strong>
    </div>
    <input id="hud-br-slider" class="np-range" type="range" min="15" max="100" step="1" value="${cfg.brightness ?? 78}" aria-label="외장 HUD 밝기">
  `;
  const brSlider = liBr.querySelector('#hud-br-slider');
  const brVal = liBr.querySelector('#hud-br-val');
  const endBrDrag = () => { S.hudBrightnessDragging = false; };
  brSlider.addEventListener('input', () => {
    S.hudBrightnessDragging = true;
    brVal.textContent = `${brSlider.value}%`;
  });
  brSlider.addEventListener('pointerup', endBrDrag);
  brSlider.addEventListener('pointercancel', endBrDrag);
  brSlider.addEventListener('touchend', endBrDrag);
  brSlider.addEventListener('touchcancel', endBrDrag);
  brSlider.addEventListener('blur', endBrDrag);
  brSlider.addEventListener('change', () => {
    S.hudBrightnessDragging = false;
    saveHudConfig({ brightness: Number(brSlider.value) }, `밝기 ${brSlider.value}%`);
  });
  list.appendChild(liBr);

  // Theme & FPS select rows
  const addSelectRow = (key, title, val, opts) => {
    const li = document.createElement('li');
    li.className = 'np-row np-setting-row';
    li.innerHTML = `<div class="np-row-main"><div class="np-row-label">${escapeHtml(title)}</div></div>`;
    const end = document.createElement('div');
    end.className = 'np-row-end';
    const sel = document.createElement('select');
    sel.className = 'np-select';
    sel.style.width = '164px';
    sel.dataset.hudKey = key;
    sel.setAttribute('aria-label', title);
    opts.forEach(([v, lbl]) => {
      const o = document.createElement('option');
      o.value = String(v);
      o.textContent = lbl;
      if (String(val) === String(v)) o.selected = true;
      sel.appendChild(o);
    });
    sel.addEventListener('change', () => {
      const parsed = key === 'fps' ? Number(sel.value) : sel.value;
      saveHudConfig({ [key]: parsed }, `${title} 변경됨`);
    });
    end.appendChild(sel);
    li.appendChild(end);
    list.appendChild(li);
  };
  addSelectRow('hud_style', 'HUD 디자인 스타일', cfg.hud_style || 'ffsd', [
    ['ffsd', 'FFSD 미니멀 3D (기본)'],
    ['classic', '클래식 EV4 계기판'],
  ]);
  addSelectRow('center_mode', '주행 중앙 화면 (75°C↑ 자동 BEV)', cfg.center_mode || 'bev', [
    ['bev', 'BEV 3D (기본)'],
    ['camera_ar', '실차 카메라 AR (레이더·BSD·TBT)'],
  ]);
  addSelectRow('theme', 'HUD 테마', cfg.theme || 'auto', [['auto', '자동 (조도/터널)'], ['dark', '다크 (EV4 나이트)'], ['light', '주간 저눈부심']]);
  addSelectRow('fps', '목표 프레임 (FPS)', cfg.fps ?? 12, [[0, '자동 (최대 24)'], [10, '10 FPS'], [12, '12 FPS'], [15, '15 FPS'], [20, '20 FPS']]);

  patchHudLiveMetrics();
}

function patchBatteryLive() {
  const b = S.battery;
  if (!b) return;
  const setT = (id, v) => { const n = document.getElementById(id); if (n) n.textContent = v; };
  setT('bm-soc', b.soc_pct != null ? `${Number(b.soc_pct).toFixed(1)}%` : '—');
  setT('bm-dte', b.dte_km != null ? `${Math.round(b.dte_km)} km` : '—');
  setT('bm-kw', b.power_kw != null ? `${Number(b.power_kw) >= 0 ? '+' : ''}${Number(b.power_kw).toFixed(1)} kW` : '—');
  setT('bm-pack', b.pack_v != null ? `${Number(b.pack_v).toFixed(1)}V · ${Number(b.current_a || 0).toFixed(1)}A` : '—');
  setT('bm-diff', b.cell_diff_mv != null ? `${b.cell_diff_mv} mV` : '—');
  setT('bm-temp', b.temp_min_c != null ? `${b.temp_min_c}~${b.temp_max_c}°C` : '—');
  setT('bm-12v', b.aux_12v_fine_v != null ? `${Number(b.aux_12v_fine_v).toFixed(3)}V` : (b.aux_12v != null ? `${Number(b.aux_12v).toFixed(2)}V` : '—'));
  setT('bm-soh', b.soh_pct != null ? `${Number(b.soh_pct).toFixed(1)}%` : (b.uds_status || '주차 조회'));
  const hIn = b.hvac_indoor_c != null ? `${Number(b.hvac_indoor_c).toFixed(1)}°C` : '—';
  const hOut = b.hvac_outdoor_c != null ? `${Number(b.hvac_outdoor_c).toFixed(1)}°C` : '—';
  setT('bm-hvac', `${hIn} / ${hOut}`);
  const qc = b.quick_charge_count != null ? `${b.quick_charge_count}회` : '—';
  const nc = b.normal_charge_count != null ? `${b.normal_charge_count}회` : '—';
  setT('bm-chg', `급속 ${qc} · 완속 ${nc}`);
  const effParts = [];
  if (b.cluster_eff_km_kwh != null && b.cluster_eff_km_kwh > 0) effParts.push(`${Number(b.cluster_eff_km_kwh).toFixed(1)} km/kWh`);
  else if (b.est_eff_km_per_kwh != null) effParts.push(`${Number(b.est_eff_km_per_kwh).toFixed(1)} km/kWh`);
  if (b.pack_throughput_kwh != null) effParts.push(`누적 ${Math.round(Number(b.pack_throughput_kwh)).toLocaleString()} kWh`);
  setT('bm-eff', effParts.length ? effParts.join(' · ') : '—');
  if (Number(b.chg_state) === 1 || (b.chg_remain_min != null && Number(b.chg_remain_min) > 0)) {
    const cp = b.chg_power_kw != null ? `${Number(b.chg_power_kw).toFixed(0)}kW` : '충전중';
    const cv = b.chg_voltage_v != null && b.chg_current_a != null ? ` (${Number(b.chg_voltage_v).toFixed(0)}V/${Number(b.chg_current_a).toFixed(1)}A)` : '';
    const cm = b.chg_remain_min != null && Number(b.chg_remain_min) > 0 ? ` · 잔여 ${Math.round(Number(b.chg_remain_min))}분` : '';
    setT('bm-chg-live', `${cp}${cv}${cm}`);
  } else {
    setT('bm-chg-live', b.illumination_raw != null ? `충전 대기 · 조도 ${b.illumination_raw}` : '충전 대기');
  }

  const chart = document.getElementById('bm-cells');
  const cells = Array.isArray(b.cells_mv) ? b.cells_mv.filter((v) => v > 0) : [];
  if (chart && cells.length) {
    const mn = Math.min(...cells);
    const mx = Math.max(...cells);
    const span = Math.max(20, mx - mn);
    if (chart.childElementCount !== cells.length) {
      chart.innerHTML = cells.map(() => '<span class="np-cell-bar"></span>').join('');
    }
    const bars = chart.children;
    for (let i = 0; i < cells.length; i++) {
      const pct = 28 + Math.round(((cells[i] - mn) / span) * 68);
      bars[i].style.height = `${pct}%`;
      bars[i].className = cells[i] === mn ? 'np-cell-bar min' : (cells[i] === mx ? 'np-cell-bar max' : 'np-cell-bar');
      bars[i].title = `Cell #${i + 1}: ${(cells[i] / 1000).toFixed(3)}V`;
    }
  }
}

function renderDriveBattery(root) {
  root.innerHTML = `
    <section class="np-card np-card-pad">
      <div style="display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:14px;flex-wrap:wrap;">
        <div>
          <h1 style="margin:0;font-size:var(--text-lg);font-weight:750;">EV4 93S 고전압 배터리 (BMS)</h1>
          <div style="font-size:var(--text-xs);color:var(--fg-muted);">실시간 CAN Bus 0 패시브 + UDS 93셀 텔레메트리</div>
        </div>
        <button type="button" id="btn-uds-ref" class="np-btn np-btn-sm">${icon('refresh', 15)} UDS/SOH 조회</button>
      </div>
      <div class="np-metrics-grid">
        <div class="np-metric-box"><div class="np-metric-lbl">배터리 잔량 (SOC)</div><div class="np-metric-val" id="bm-soc" style="color:var(--ok);">—</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">주행가능 거리</div><div class="np-metric-val" id="bm-dte">—</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">실시간 전력</div><div class="np-metric-val" id="bm-kw" style="color:var(--accent);">—</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">팩 전압 · 전류</div><div class="np-metric-val" id="bm-pack">—</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">셀 편차 (ΔV)</div><div class="np-metric-val" id="bm-diff">—</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">배터리 온도</div><div class="np-metric-val" id="bm-temp">—</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">12V 보조배터리</div><div class="np-metric-val" id="bm-12v">—</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">건강도 (SOH)</div><div class="np-metric-val" id="bm-soh">—</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">실내 / 외기 온도 (0x31A·0x2B0 / OBD)</div><div class="np-metric-val" id="bm-hvac">—</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">충전 횟수 (급속 · 완속)</div><div class="np-metric-val" id="bm-chg">—</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">실시간 전비 · 누적 전력량 (0x2B5·0x4FA)</div><div class="np-metric-val" id="bm-eff">—</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">실시간 충전 · 실내 조도 (0x33A·0x1F5·0x41C)</div><div class="np-metric-val" id="bm-chg-live">—</div></div>
      </div>
    </section>

    <section class="np-card np-card-pad">
      <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:10px;">
        <h2 style="margin:0;font-size:var(--text-base);font-weight:700;">93S 셀 전압 밸런스</h2>
        <span style="font-size:var(--text-xs);color:var(--fg-muted);">노랑 최저 · 오렌지 최고</span>
      </div>
      <div id="bm-cells" class="np-cells-chart" aria-label="93셀 전압 막대 그래프"></div>
    </section>
  `;
  root.querySelector('#btn-uds-ref')?.addEventListener('click', async () => {
    try {
      await apiPost('/api/battery/uds_refresh', {});
      showToast('BMS UDS 조회를 요청했습니다 (주차 상태에서 갱신).', 'ok');
    } catch (e) {
      showToast(`조회 요청 실패: ${e.message}`, 'danger');
    }
  });
  patchBatteryLive();
}

function renderDriveLive(root) {
  const dev = S.state?.device || {};
  const cal = S.state?.system?.calibration || {};
  const health = S.state?.system?.health || {};
  const ns = S.hud?.status?.navi_source || {};
  const tbt = ns.tbt || {};
  const tbtTxt = tbt.active
    ? `${tbt.label || tbt.dir} · ${tbt.dist_m || 0}m (${tbt.source || '외부'})`
    : '대기 (경로 안내 시 표시)';
  const routeState = ns.route_listening
    ? `리슨중 · ${ns.route_rx_packets || 0}pkt${ns.route_remote_ip ? ` (${ns.route_remote_ip})` : ''}`
    : (ns.route_last_error || '대기');
  const ndaState = `${ns.nda_rx_packets || 0}pkt${ns.nda_remote_ip ? ` (${ns.nda_remote_ip})` : ''}`;
  const carrotState = `${ns.carrot_rx_packets || 0}pkt${ns.carrot_remote_ip ? ` (${ns.carrot_remote_ip})` : ''}`;
  const lg = ns.lane_guidance || {};
  const rc = ns.route_curve || {};
  const recTxt = (lg.active && Array.isArray(lg.recommended_lanes) && lg.recommended_lanes.length)
    ? ` · 추천 ${lg.recommended_lanes.join(',')} / ${lg.count || 0}차로`
    : '';
  const crvTxt = (rc.active && rc.target_speed_kph > 0)
    ? ` · 커브 ${Math.round(rc.target_speed_kph)}kph`
    : (rc.points_count > 0 ? ` · 경로 ${rc.points_count}점` : '');
  const carrotV2State = ns.carrot_v2_connected
    ? `연결됨${ns.carrot_v2_app_version ? ` v${ns.carrot_v2_app_version}` : ''} · ${ns.carrot_v2_rx_packets || 0}pkt${ns.carrot_v2_remote_ip ? ` (${ns.carrot_v2_remote_ip})` : ''}${recTxt}${crvTxt}`
    : (ns.carrot_v2_listening ? `리슨중 · 대기${ns.carrot_v2_rx_packets ? ` (${ns.carrot_v2_rx_packets}pkt)` : ''}` : (ns.carrot_v2_last_error || '대기'));
  const rawKeys = [...(ns.route_last_raw_keys || []), ...(ns.last_raw_keys || [])].slice(0, 10).join(', ') || '미수신';
  const dcMeta = dashcamBadgeMeta(dev.dashcam, Boolean(dev.onroad));
  const sccSummary = String(dev.scc_bus?.summary || '자동 감지 대기');

  root.innerHTML = `
    <section class="np-card np-card-pad">
      <h1 style="margin:0 0 14px;font-size:var(--text-lg);font-weight:750;">실시간 차량 및 장치 상태</h1>
      <div class="np-metrics-grid">
        <div class="np-metric-box"><div class="np-metric-lbl">현재 속도</div><div class="np-metric-val" id="lv-spd">${Math.round(dev.v_kph || 0)} km/h</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">기어 · 제어</div><div class="np-metric-val" id="lv-gear">${escapeHtml(dev.gear || 'P')} · ${dev.engaged ? 'ON' : 'OFF'}</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">장치 온도</div><div class="np-metric-val" id="lv-temp">${(health.cpu_temp_c ?? health.max_temp_c) ?? '—'}°C</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">메모리 사용</div><div class="np-metric-val" id="lv-mem">${(health.mem?.used_pct ?? health.mem_used_pct) ?? '—'}%</div></div>
      </div>
    </section>
    <section class="np-card">
      <ul class="np-list">
        <li class="np-row" style="min-height:64px;">
          <div class="np-row-main">
            <div class="np-row-label" style="display:flex;align-items:center;gap:8px;flex-wrap:wrap;">
              <span>대시캠 모드</span>
              <span id="lv-dc-badge" class="${dcMeta.badgeCls}">${escapeHtml(dcMeta.badgeText)}</span>
            </div>
            <div class="np-row-desc" id="lv-dc-desc">${escapeHtml(dcMeta.desc)}</div>
          </div>
          <div class="np-row-end" id="lv-dc-sw-host"></div>
        </li>
      </ul>
    </section>
    <section class="np-card np-card-pad">
      <div style="display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:10px;">
        <h2 style="margin:0;font-size:var(--text-base);font-weight:700;">내비 · TBT · C-ITS 실시간 수신 진단</h2>
        <button type="button" id="btn-navi-ref" class="np-btn np-btn-sm">${icon('refresh', 14)} 갱신</button>
      </div>
      <ul class="np-list">
        <li class="np-row np-kv-row"><div class="np-row-main"><div class="np-row-label">활성 내비 소스</div></div><span class="np-row-value" id="lv-navi-src">${escapeHtml(ns.label || '미수신')}</span></li>
        <li class="np-row np-kv-row"><div class="np-row-main"><div class="np-row-label">활성 TBT 안내</div></div><span class="np-row-value" id="lv-navi-tbt">${escapeHtml(tbtTxt)}</span></li>
        <li class="np-row np-kv-row"><div class="np-row-main"><div class="np-row-label">nMirrorOS TBT (TCP 2845)</div></div><span class="np-row-value mono" id="lv-navi-2845">${escapeHtml(routeState)}</span></li>
        <li class="np-row np-kv-row"><div class="np-row-main"><div class="np-row-label">NDA · C-ITS (UDP 3843)</div></div><span class="np-row-value mono" id="lv-navi-3843">${escapeHtml(ndaState)}</span></li>
        <li class="np-row np-kv-row"><div class="np-row-main"><div class="np-row-label">CarrotLink (UDP 7706)</div></div><span class="np-row-value mono" id="lv-navi-7706">${escapeHtml(carrotState)}</span></li>
        <li class="np-row np-kv-row"><div class="np-row-main"><div class="np-row-label">CarrotNavi v2 (TCP 7714)</div></div><span class="np-row-value mono" id="lv-navi-7714">${escapeHtml(carrotV2State)}</span></li>
        <li class="np-row np-kv-row"><div class="np-row-main"><div class="np-row-label">최근 수신 패킷 키</div></div><span class="np-row-value mono" style="font-size:11px;max-width:60%;overflow:hidden;text-overflow:ellipsis;" id="lv-navi-keys">${escapeHtml(rawKeys)}</span></li>
      </ul>
    </section>
    <section class="np-card">
      <ul class="np-list">
        <li class="np-row np-kv-row"><div class="np-row-main"><div class="np-row-label">선택 차량</div></div><span class="np-row-value">${escapeHtml(dev.selected_car || 'KIA EV4')}</span></li>
        <li class="np-row np-kv-row"><div class="np-row-main"><div class="np-row-label">SCC CAN 버스</div></div><span class="np-row-value" id="lv-scc-bus">${escapeHtml(sccSummary)}</span></li>
        <li class="np-row np-kv-row"><div class="np-row-main"><div class="np-row-label">캘리브레이션</div></div><span class="np-row-value">${escapeHtml(cal.summary || '—')}</span></li>
        <li class="np-row np-kv-row"><div class="np-row-main"><div class="np-row-label">네트워크 주소</div></div><span class="np-row-value mono">${escapeHtml(dev.ip || '—')}:${dev.port || 8080}</span></li>
      </ul>
    </section>
  `;
  const lvDcHost = root.querySelector('#lv-dc-sw-host');
  if (lvDcHost) {
    const lvSw = createSwitch({
      label: '대시캠 모드 전환',
      checked: dcMeta.enabled,
      disabled: !dcMeta.canToggle,
      onChange: (next) => toggleDashcamMode(next, lvSw),
    });
    lvSw.id = 'lv-dc-sw';
    lvDcHost.appendChild(lvSw);
  }
  root.querySelector('#btn-navi-ref')?.addEventListener('click', async (e) => {
    const btn = e.currentTarget;
    try {
      const ep = S.hudEpoch;
      const fresh = await apiGet('/api/hud');
      if (S.hudEpoch === ep && !hasPendingHudSave()) S.hud = fresh;
      if (S.tab === 'drive' && S.driveSub === 'live' && btn.isConnected) {
        renderDriveLive(root);
      }
      showToast('내비·TBT 수신 상태를 갱신했습니다.', 'ok');
    } catch (err) {
      showToast(`갱신 실패: ${err.message}`, 'danger');
    }
  });
}

// ============================================================================
// TAB 2: 로그 (Logs — Tuning Advisor & Saved Trips)
// ============================================================================
let _advisorReqSeq = 0;

async function renderLogsTab(root) {
  if (S.tripDetail) {
    renderTripDetail(root, S.tripDetail);
    return;
  }
  root.innerHTML = `
    <h1 class="np-page-title">로그</h1>
    <div class="np-subbar">
      <div class="np-seg" role="tablist">
        <button type="button" class="np-seg-btn ${S.logsSub === 'advisor' ? 'active' : ''}" data-lsub="advisor">튜닝 어드바이저</button>
        <button type="button" class="np-seg-btn ${S.logsSub === 'trips' ? 'active' : ''}" data-lsub="trips">저장된 주행</button>
      </div>
      <button type="button" id="btn-snap-trip" class="np-btn np-btn-sm">현재 세션 저장</button>
    </div>
    <div id="logs-body">${renderSkeletonCards(2)}</div>
  `;
  root.querySelectorAll('[data-lsub]').forEach((b) => {
    b.addEventListener('click', () => {
      S.logsSub = b.dataset.lsub;
      renderLogsTab(root);
    });
  });
  root.querySelector('#btn-snap-trip')?.addEventListener('click', async (e) => {
    const btn = e.currentTarget;
    try {
      await apiPost('/api/drive_summary/snapshot', {});
      showToast('현재 주행 세션을 저장했습니다.', 'ok');
      S.summaries = await apiGet('/api/drive_summary');
      if (S.tab === 'logs' && !S.tripDetail && btn.isConnected) renderLogsTab(root);
    } catch (err) {
      showToast(err.message, 'warn');
    }
  });

  const host = root.querySelector('#logs-body');
  if (S.logsSub === 'advisor') {
    const reqSeq = ++_advisorReqSeq;
    try {
      const adv = await apiGet(`/api/tune_advisor?scope=${S.advisorScope}&max_trips=5`);
      if (reqSeq !== _advisorReqSeq || S.tab !== 'logs' || S.logsSub !== 'advisor' || !host.isConnected) return;
      S.advisor = adv;
      renderAdvisorBody(host);
    } catch (e) {
      if (reqSeq !== _advisorReqSeq || S.tab !== 'logs' || S.logsSub !== 'advisor' || !host.isConnected) return;
      host.innerHTML = `<div class="np-card np-card-pad" style="color:var(--danger);">어드바이저 로드 실패: ${escapeHtml(e.message)}</div>`;
    }
  } else {
    try {
      const sums = await apiGet('/api/drive_summary');
      if (!host.isConnected) return;
      S.summaries = sums;
      renderTripsBody(host);
    } catch (e) {
      if (!host.isConnected) return;
      host.innerHTML = `<div class="np-card np-card-pad" style="color:var(--danger);">주행 기록 로드 실패: ${escapeHtml(e.message)}</div>`;
    }
  }
}

function renderAdvisorBody(host) {
  const adv = S.advisor || {};
  const recs = Array.isArray(adv.recommendations) ? adv.recommendations : [];
  const readyObj = (adv.readiness && typeof adv.readiness === 'object') ? adv.readiness : null;
  const isReady = Boolean(adv.ready || readyObj?.level === 'ready');
  const subtitle = adv.summary || readyObj?.label || adv.readiness_reason || '최근 주행 데이터를 종합 분석합니다.';
  const tripsAnalyzed = adv.trips_analyzed ?? adv.trip_count ?? 0;
  host.innerHTML = `
    <section class="np-card np-card-pad">
      <div style="display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:10px;flex-wrap:wrap;">
        <div>
          <strong style="font-size:var(--text-base);">데이터 기반 튜닝 진단</strong>
          <div style="font-size:var(--text-xs);color:var(--fg-muted);">${escapeHtml(subtitle)}</div>
        </div>
        <div class="np-seg">
          <button type="button" class="np-seg-btn ${S.advisorScope === 'multi' ? 'active' : ''}" data-sc="multi">최근 5주행</button>
          <button type="button" class="np-seg-btn ${S.advisorScope === 'live' ? 'active' : ''}" data-sc="live">실시간</button>
        </div>
      </div>
      <div class="np-chips" style="margin-bottom:0;">
        <span class="np-badge ${isReady ? 'np-badge-ok' : 'np-badge-warn'}">${isReady ? '분석 준비 완료' : '데이터 수집 중'}</span>
        <span class="np-badge">분석 주행 ${tripsAnalyzed}건</span>
        <span class="np-badge">추천 항목 ${recs.length}개</span>
      </div>
    </section>

    <section class="np-card">
      <h2 class="np-card-title">추천 조정 항목</h2>
      ${recs.length ? `
        <ul class="np-list">
          ${recs.map((r, i) => {
            const recVal = r.recommended ?? r.suggested;
            return `
            <li class="np-row np-setting-row">
              <div class="np-row-main">
                <div class="np-row-label">${escapeHtml(r.title || r.key || '추천 항목')}</div>
                <div class="np-row-desc">${escapeHtml(r.reason || r.detail || '')}</div>
                ${r.current != null && recVal != null ? `<div class="np-row-key" style="display:block;">${escapeHtml(r.group || '')}.${escapeHtml(r.key || '')}: ${r.current} → <strong style="color:var(--accent);">${recVal}</strong></div>` : ''}
              </div>
              <div class="np-row-end">
                ${r.group && r.key && recVal != null ? `<button type="button" class="np-btn np-btn-sm np-btn-primary" data-rec-apply="${i}">적용</button>` : ''}
              </div>
            </li>
          `;
          }).join('')}
        </ul>
      ` : '<div class="np-card-pad" style="color:var(--fg-muted);font-size:var(--text-sm);">현재 파라미터 상태가 양호합니다. 추가 조정이 필요하지 않습니다.</div>'}
    </section>
  `;
  host.querySelectorAll('[data-sc]').forEach((b) => {
    b.addEventListener('click', async () => {
      const reqSeq = ++_advisorReqSeq;
      const prevScope = S.advisorScope;
      const nextScope = b.dataset.sc;
      S.advisorScope = nextScope;
      host.querySelectorAll('[data-sc]').forEach((btn) => btn.classList.toggle('active', btn.dataset.sc === nextScope));
      try {
        const adv = await apiGet(`/api/tune_advisor?scope=${nextScope}&max_trips=5`);
        if (reqSeq !== _advisorReqSeq || S.tab !== 'logs' || S.logsSub !== 'advisor' || !host.isConnected) return;
        S.advisor = adv;
        renderAdvisorBody(host);
      } catch (e) {
        if (reqSeq !== _advisorReqSeq) return;
        S.advisorScope = prevScope;
        if (S.tab === 'logs' && S.logsSub === 'advisor' && host.isConnected) renderAdvisorBody(host);
        showToast(`어드바이저 조회 실패: ${e.message}`, 'danger');
      }
    });
  });
  host.querySelectorAll('[data-rec-apply]').forEach((b) => {
    b.addEventListener('click', async () => {
      const r = recs[Number(b.dataset.recApply)];
      if (!r) return;
      const recVal = r.recommended ?? r.suggested;
      if (recVal == null) return;
      b.disabled = true;
      try {
        await saveNtuneValue(r.group, r.key, recVal, r.title || r.key);
        if (b.isConnected) b.textContent = '적용됨';
      } catch (_) {
        if (b.isConnected) b.disabled = false;
      }
    });
  });
}

function renderTripsBody(host) {
  const list = S.summaries?.summaries || [];
  if (!list.length) {
    host.innerHTML = '<div class="np-card np-card-pad" style="color:var(--fg-muted);">저장된 주행 리포트가 아직 없습니다.</div>';
    return;
  }
  host.innerHTML = `
    <section class="np-card">
      <h2 class="np-card-title">저장된 주행 기록 (${list.length})</h2>
      <ul class="np-list">
        ${list.map((t) => {
          const engPct = t.engaged_pct != null
            ? Number(t.engaged_pct)
            : (t.engaged_ratio != null ? Number(t.engaged_ratio) * 100 : null);
          return `
          <li>
            <button type="button" class="np-row" data-trip="${escapeHtml(t.name)}">
              <div class="np-row-main">
                <div class="np-row-label">${escapeHtml(t.started_at || t.name)}</div>
                <div class="np-row-desc">${t.distance_km != null ? `${Number(t.distance_km).toFixed(1)} km` : ''} · ${(t.duration_s != null ? `${Math.round(t.duration_s / 60)}분` : (t.duration_min != null ? `${Math.round(t.duration_min)}분` : '—'))} · 오토파일럿 ${engPct != null ? `${Math.round(engPct)}%` : '—'}</div>
              </div>
              <span class="np-row-end"><span class="np-row-chevron">${icon('chevronRight', 18)}</span></span>
            </button>
          </li>
        `;
        }).join('')}
      </ul>
    </section>
  `;
  host.querySelectorAll('[data-trip]').forEach((b) => {
    b.addEventListener('click', async () => {
      try {
        const data = await apiGet(`/api/drive_summary/item?name=${encodeURIComponent(b.dataset.trip)}`);
        if (S.tab !== 'logs' || !b.isConnected) return;
        S.tripDetail = { name: b.dataset.trip, data };
        renderLogsTab(document.getElementById('view-root'));
      } catch (e) {
        showToast(`리포트 열기 실패: ${e.message}`, 'danger');
      }
    });
  });
}

function renderTripDetail(root, trip) {
  const d = trip.data || {};
  const meta = d.meta || d;
  const distKm = meta.distance_km ?? d.distance_km;
  const durS = meta.duration_s ?? d.duration_s;
  const engPct = d.engaged_pct ?? (meta.engaged_ratio != null ? meta.engaged_ratio * 100 : null);
  const ovr = d.lateral?.driver_steer_overrides ?? d.steer_overrides;
  root.innerHTML = `
    <div class="np-subhead">
      <div class="np-subhead-left">
        <button type="button" class="np-back-btn" id="btn-trip-back">${icon('chevronLeft', 22)} 주행 상세</button>
      </div>
      <button type="button" class="np-btn np-btn-sm np-btn-danger" id="btn-trip-del">삭제</button>
    </div>
    <section class="np-card np-card-pad">
      <div class="np-metrics-grid">
        <div class="np-metric-box"><div class="np-metric-lbl">주행 거리</div><div class="np-metric-val">${distKm != null ? Number(distKm).toFixed(1) + ' km' : '—'}</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">주행 시간</div><div class="np-metric-val">${durS != null ? Math.round(durS / 60) + '분' : '—'}</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">오토파일럿 비율</div><div class="np-metric-val" style="color:var(--ok);">${engPct != null ? Math.round(engPct) + '%' : '—'}</div></div>
        <div class="np-metric-box"><div class="np-metric-lbl">조향 개입</div><div class="np-metric-val">${ovr ?? '—'}회</div></div>
      </div>
    </section>
    <section class="np-card np-card-pad">
      <h2 style="margin:0 0 8px;font-size:var(--text-base);font-weight:700;">원시 요약 데이터</h2>
      <pre class="mono" style="margin:0;font-size:12px;overflow:auto;max-height:320px;color:var(--fg-muted);">${escapeHtml(JSON.stringify(d, null, 2))}</pre>
    </section>
  `;
  root.querySelector('#btn-trip-back')?.addEventListener('click', () => { S.tripDetail = null; renderLogsTab(root); });
  root.querySelector('#btn-trip-del')?.addEventListener('click', async (e) => {
    const btn = e.currentTarget;
    const ok = await confirmAction({
      title: '주행 리포트 삭제',
      message: `${trip.name} 기록을 삭제하시겠습니까?`,
      confirmLabel: '삭제',
      danger: true,
    });
    if (!ok) return;
    try {
      await apiPost('/api/drive_summary/delete', { name: trip.name });
      showToast('리포트를 삭제했습니다.', 'ok');
      S.tripDetail = null;
      if (S.tab === 'logs' && btn.isConnected) renderLogsTab(root);
    } catch (err) {
      showToast(`삭제 실패: ${err.message}`, 'danger');
    }
  });
}

// ============================================================================
// TAB 3: 설정 (Settings — Categorized List Hub + L1 Drilldown + Profiles + Undo)
// ============================================================================
const SETTING_CATEGORIES = [
  { id: 'lane', title: '차선 · 추월 · ATC', desc: '차선 변경, 고속도로 분기, 추월 및 회피' },
  { id: 'long', title: '가감속 · 안전 (SCC)', desc: '정차 거리, 차간 간격, 커브 감속, C-ITS' },
  { id: 'steer', title: '조향 · 차선 중앙', desc: '조향비, 조향 반응성, 차선 오프셋, 토크' },
  { id: 'comfort', title: '소리 · 화면 · 편의', desc: '경고음 크기·미리듣기, 화면 밝기, HUD 연동' },
  { id: 'base', title: '기본 설정 · 차량 선택', desc: '차량 모델 및 시스템 기본 파라미터' },
];

function classifySettingCategory(groupId, key) {
  if (key === 'sccBusMode') return 'base';
  const k = `${groupId} ${key}`.toLowerCase();
  if (groupId === 'scc_v3' || k.includes('scc') || k.includes('curve') || k.includes('stop') || k.includes('accel') || k.includes('decel') || k.includes('cits') || k.includes('cutin') || k.includes('tsr')) return 'long';
  if (k.includes('atc') || k.includes('lane') || k.includes('overtake') || k.includes('alc') || k.includes('shy') || k.includes('solid')) return 'lane';
  if (groupId.includes('lqr') || groupId.includes('torque') || groupId.includes('angle') || k.includes('steer') || k.includes('lat') || k.includes('pid')) return 'steer';
  if (k.includes('sound') || k.includes('vol') || k.includes('hud') || k.includes('ui') || k.includes('bright')) return 'comfort';
  return 'base';
}

function classifyParamCategory(p) {
  if (p.key === 'SccOnBus2') return 'base';
  const k = `${p.group || ''} ${p.key || ''} ${p.label || ''}`.toLowerCase();
  if (k.includes('sound') || k.includes('vol') || k.includes('경고음') || k.includes('음량') || k.includes('화면') || k.includes('mici')) return 'comfort';
  if (k.includes('lane') || k.includes('차선') || k.includes('atc')) return 'lane';
  if (k.includes('scc') || k.includes('감속') || k.includes('가감속')) return 'long';
  if (k.includes('steer') || k.includes('조향')) return 'steer';
  return 'base';
}

function collectAllSettings() {
  const out = [];
  const schema = S.state?.schema || {};
  const ntune = S.state?.ntune || {};
  for (const [gid, fields] of Object.entries(schema)) {
    if (!Array.isArray(fields)) continue;
    fields.forEach((f) => {
      const val = ntune?.[gid]?.[f.key] ?? f.default;
      const def = f.default;
      const modified = def != null && Math.abs(Number(val) - Number(def)) > 1e-6;
      const ntuneKind = f.kind || 'float';
      out.push({
        id: `${gid}.${f.key}`,
        kind: 'ntune',
        ntuneKind,
        choices: Array.isArray(f.choices) ? f.choices : null,
        choiceLabels: Array.isArray(f.labels) ? f.labels : null,
        group: gid,
        key: f.key,
        label: f.label || f.key,
        desc: f.desc || '',
        value: val,
        defaultVal: def,
        min: Number(f.min ?? -999),
        max: Number(f.max ?? 999),
        step: Number(f.step ?? 0.01),
        unit: f.unit || '',
        modified,
        cat: classifySettingCategory(gid, f.key),
        isBool: ntuneKind === 'bool' || (ntuneKind !== 'choice' && Number(f.min) === 0 && Number(f.max) === 1 && Number(f.step) === 1),
      });
    });
  }
  const pSchema = S.state?.params_schema || [];
  const params = S.state?.params || {};
  pSchema.forEach((p) => {
    const val = params[p.key];
    out.push({
      id: `param.${p.key}`,
      kind: 'param',
      key: p.key,
      label: p.label || p.key,
      desc: p.desc || '',
      value: val,
      defaultVal: p.default,
      paramKind: p.kind,
      choices: p.choices || null,
      choiceLabels: Array.isArray(p.labels) ? p.labels : (p.choice_labels || null),
      min: Number(p.min ?? 0),
      max: Number(p.max ?? 100),
      step: Number(p.step ?? 1),
      unit: p.unit || '',
      requiresReboot: Boolean(p.requires_reboot),
      modified: p.default != null && String(val) !== String(p.default),
      cat: classifyParamCategory(p),
    });
  });
  return out;
}

function formatSettingValue(item, rawVal) {
  if (item.kind === 'ntune' && item.ntuneKind === 'choice' && Array.isArray(item.choices)) {
    const idx = item.choices.findIndex((c) => Math.abs(Number(c) - Number(rawVal)) < 1e-6);
    if (idx >= 0 && Array.isArray(item.choiceLabels) && item.choiceLabels[idx] != null) {
      return `${item.choiceLabels[idx]} (${rawVal})`;
    }
  }
  if (item.kind === 'param' && item.paramKind === 'car_select' && (rawVal === '' || rawVal == null)) {
    return '자동 인식 (기본)';
  }
  if (item.kind === 'param' && item.paramKind === 'choice_int' && Array.isArray(item.choices)) {
    const idx = item.choices.findIndex((c) => Number(c) === Number(rawVal));
    const lbl = Array.isArray(item.choiceLabels)
      ? (idx >= 0 ? item.choiceLabels[idx] : null)
      : (item.choiceLabels?.[String(rawVal)] ?? null);
    if (lbl != null) return `${lbl} (${rawVal})`;
  }
  return String(rawVal ?? '—');
}

function openSettingDetailDialog(item, onUpdated) {
  const hist = LocalStore.getHistory(item.id).slice(0, 6);
  const body = document.createElement('div');
  body.innerHTML = `
    <p style="margin:0 0 12px;color:var(--fg-muted);font-size:var(--text-sm);line-height:1.55;">
      ${escapeHtml(item.desc || '세부 설명이 등록되지 않은 항목입니다.')}
    </p>
    <div class="np-card" style="margin-bottom:12px;">
      <ul class="np-list">
        <li class="np-row np-kv-row"><span class="np-row-label">파라미터 키</span><span class="np-row-value mono">${escapeHtml(item.key)}</span></li>
        <li class="np-row np-kv-row"><span class="np-row-label">현재 값</span><span class="np-row-value mono">${escapeHtml(formatSettingValue(item, item.value))}</span></li>
        ${item.defaultVal != null ? `<li class="np-row np-kv-row"><span class="np-row-label">기본값</span><span class="np-row-value mono">${escapeHtml(formatSettingValue(item, item.defaultVal))}</span></li>` : ''}
        ${item.kind === 'ntune' ? `<li class="np-row np-kv-row"><span class="np-row-label">범위 / 단위</span><span class="np-row-value mono">${item.min} ~ ${item.max} (step ${item.step})</span></li>` : ''}
      </ul>
    </div>
    <div style="font-size:var(--text-sm);font-weight:700;margin-bottom:6px;">최근 변경 기록</div>
    ${hist.length ? `
      <ul class="np-list" style="border:1px solid var(--border);border-radius:var(--radius-md);">
        ${hist.map((h, i) => `
          <li class="np-row" style="min-height:46px;padding:8px 12px;">
            <div class="np-row-main">
              <div class="mono" style="font-size:13px;">${escapeHtml(String(h.before))} → <strong style="color:var(--accent);">${escapeHtml(String(h.after))}</strong></div>
              <div style="font-size:11px;color:var(--fg-muted);">${new Date(h.ts).toLocaleString('ko-KR')}</div>
            </div>
            <button type="button" class="np-btn np-btn-sm" data-undo-idx="${i}">${icon('undo', 14)} 되돌리기</button>
          </li>
        `).join('')}
      </ul>
    ` : '<div style="font-size:var(--text-xs);color:var(--fg-muted);">아직 변경 이력이 없습니다.</div>'}
  `;

  openDialog({
    title: item.label,
    bodyEl: body,
    footerButtons: [
      ...(item.defaultVal != null ? [{
        label: '기본값 복원',
        onClick: async () => {
          try {
            if (item.kind === 'ntune') await saveNtuneValue(item.group, item.key, item.defaultVal, item.label);
            else await saveParamValue(item.key, item.defaultVal, item.label);
          } catch (_) {
            // toast already shown by saveNtuneValue / saveParamValue
          }
          if (!hasPendingSettingSave()) onUpdated();
        },
      }] : []),
      { label: '닫기', variant: 'primary' },
    ],
    onMount: ({ dlg, close }) => {
      dlg.querySelectorAll('[data-undo-idx]').forEach((b) => {
        b.addEventListener('click', async () => {
          const h = hist[Number(b.dataset.undoIdx)];
          if (!h) return;
          b.disabled = true;
          try {
            if (h.kind === 'ntune') await saveNtuneValue(h.group, h.key, h.before, h.label);
            else await saveParamValue(h.key, h.before, h.label);
          } catch (_) {
            // toast already shown by saveNtuneValue / saveParamValue
          }
          close();
          if (!hasPendingSettingSave()) onUpdated();
        });
      });
    },
  });
}

function openProfilesDialog() {
  const renderBody = (host, close) => {
    const profiles = LocalStore.getProfiles();
    host.innerHTML = `
      <div style="display:flex;gap:8px;margin-bottom:14px;">
        <input id="prof-name-in" class="np-input" type="text" placeholder="새 프로필 이름 (예: 고속도로 야간)">
        <button type="button" id="prof-save-btn" class="np-btn np-btn-primary">현재 저장</button>
      </div>
      ${profiles.length ? `
        <ul class="np-list" style="border:1px solid var(--border);border-radius:var(--radius-md);">
          ${profiles.map((p, i) => `
            <li class="np-row">
              <div class="np-row-main">
                <div class="np-row-label">${escapeHtml(p.name)}</div>
                <div class="np-row-desc">${new Date(p.ts).toLocaleString('ko-KR')}</div>
              </div>
              <div class="np-row-end">
                <button type="button" class="np-btn np-btn-sm np-btn-primary" data-pa="${i}">적용</button>
                <button type="button" class="np-btn np-btn-sm np-btn-danger" data-pd="${i}">삭제</button>
              </div>
            </li>
          `).join('')}
        </ul>
      ` : '<div style="font-size:var(--text-sm);color:var(--fg-muted);text-align:center;padding:18px 0;">저장된 튜닝 프로필이 없습니다.</div>'}
    `;
    host.querySelector('#prof-save-btn')?.addEventListener('click', () => {
      const name = (host.querySelector('#prof-name-in')?.value || '').trim();
      if (!name) { showToast('프로필 이름을 입력하세요.', 'warn'); return; }
      LocalStore.saveProfile(name, structuredClone(S.state?.ntune || {}));
      showToast(`프로필 "${name}" 저장 완료`, 'ok');
      renderBody(host, close);
    });
    host.querySelectorAll('[data-pa]').forEach((b) => {
      b.addEventListener('click', async () => {
        const p = profiles[Number(b.dataset.pa)];
        if (!p) return;
        try {
          await apiPost('/api/ntune/import', { ntune: p.ntune });
          S.stateEpoch += 1;
          await _refreshStateGuarded().catch(() => {});
          updateTopbarStatus();
          showToast(`프로필 "${p.name}" 적용 완료`, 'ok');
          close();
          if (!hasPendingStateSave()) renderCurrentView();
        } catch (err) {
          showToast(`프로필 적용 실패: ${err.message}`, 'danger');
        }
      });
    });
    host.querySelectorAll('[data-pd]').forEach((b) => {
      b.addEventListener('click', () => {
        const p = profiles[Number(b.dataset.pd)];
        if (!p) return;
        LocalStore.deleteProfile(p.name);
        renderBody(host, close);
      });
    });
  };
  const body = document.createElement('div');
  openDialog({
    title: '튜닝 프로필 관리',
    bodyEl: body,
    footerButtons: [{ label: '닫기' }],
    onMount: ({ bodyHost, close }) => renderBody(bodyHost, close),
  });
}

const SETTINGS_ALIASES = {
  '핸들': '조향',
  '조향': '핸들',
  '깜빡이': '방향지시등',
  '방향지시등': '깜빡이',
  '차선': '차로',
  '차로': '차선',
  '브레이크': '감속',
  '감속': '브레이크',
  '신호': '초록불',
  '초록불': '신호',
  '구간': '평균속도',
  '밝기': '화면',
  '회생': '감속',
  '크루즈': 'scc',
};

function matchesSettingQuery(it, rawQ) {
  const q = String(rawQ || '').normalize('NFKC').trim().toLowerCase();
  if (!q) return true;
  const hay = `${it.label} ${it.desc} ${it.key}`.normalize('NFKC').toLowerCase();
  if (hay.includes(q)) return true;
  for (const [k, v] of Object.entries(SETTINGS_ALIASES)) {
    if (q.includes(k) && hay.includes(q.replaceAll(k, v))) return true;
  }
  return false;
}

function _refreshSettingsView(root) {
  if (S.tab !== 'settings') return;
  const ul = root.querySelector('#set-items-list');
  if (ul) {
    const qNow = S.settingsQuery.trim().toLowerCase();
    const all = collectAllSettings();
    const favs = LocalStore.getFavorites();
    const filtered = all.filter((it) => {
      if (S.settingsCat && it.cat !== S.settingsCat) return false;
      if (S.settingsFilter === 'fav' && !favs.has(it.id)) return false;
      if (S.settingsFilter === 'mod' && !it.modified) return false;
      if (qNow && !matchesSettingQuery(it, qNow)) return false;
      return true;
    });
    const meta = root.querySelector('.np-subhead-meta');
    if (meta) meta.textContent = `${filtered.length}개`;
    _renderSettingsRows(ul, filtered, favs, qNow, root);
    return;
  }
  renderSettingsTab(root);
}

function _renderSettingsRows(ul, filtered, favs, q, root) {
  ul.innerHTML = '';
  if (!filtered.length) {
    ul.innerHTML = '<li class="np-row"><div class="np-row-desc">표시할 설정 항목이 없습니다.</div></li>';
    return;
  }
  const runSave = async (fn) => {
    const sy = window.scrollY;
    try {
      await fn();
    } catch (_) {
      // toast already shown by saveNtuneValue / saveParamValue
    }
    if (!hasPendingSettingSave()) {
      _refreshSettingsView(root);
      if (S.tab === 'settings') window.scrollTo({ top: sy });
    }
  };
  const onroad = Boolean(S.state?.device?.onroad);
  const pendingReboot = S.state?.pending_reboot_params || {};
  filtered.forEach((it) => {
    const li = document.createElement('li');
    li.className = 'np-row np-setting-row';
    li.dataset.settingId = it.id;
    const isFav = favs.has(it.id);
    const locked = Boolean(it.requiresReboot && onroad);
    const queuedEntry = (it.kind === 'param') ? pendingReboot[it.key] : null;
    const queuedValText = queuedEntry
      ? ((it.paramKind === 'car_select' && (queuedEntry.value === '' || queuedEntry.value == null))
          ? '자동 인식'
          : formatSettingValue(it, queuedEntry.value))
      : '';
    const queuedLabel = queuedEntry ? `재부팅 예약됨 (${escapeHtml(queuedValText)})` : '';

    const main = document.createElement('div');
    main.className = 'np-row-main';
    main.innerHTML = `
      <div class="np-row-label">
        <button type="button" class="np-icon-btn" data-fav-btn style="min-width:30px;min-height:30px;color:${isFav ? 'var(--accent)' : 'var(--fg-subtle)'};" aria-label="즐겨찾기 토글">
          ${icon(isFav ? 'starFilled' : 'star', 16)}
        </button>
        <button type="button" data-detail-btn style="border:none;background:none;padding:0;text-align:left;cursor:pointer;font-weight:650;color:var(--fg);">
          ${escapeHtml(it.label)}
        </button>
        ${it.modified ? '<span class="np-badge np-badge-accent">수정</span>' : ''}
        ${queuedEntry ? `<span class="np-badge np-badge-accent">${queuedLabel}</span>` : (locked ? '<span class="np-badge np-badge-warn">재부팅 예약</span>' : '')}
        ${(!S.settingsCat && q && it.cat) ? `<button type="button" class="np-chip" data-jump-cat="${escapeHtml(it.cat)}" style="font-size:11px;padding:1px 6px;">→ 원래 위치</button>` : ''}
        ${queuedEntry ? `<button type="button" class="np-chip" data-cancel-pending="${escapeHtml(it.key)}" style="font-size:11px;padding:1px 6px;">예약 취소</button>` : ''}
      </div>
      ${it.desc ? `<div class="np-row-desc">${escapeHtml(it.desc)}</div>` : ''}
      <div class="np-row-key">${escapeHtml(it.id)}</div>
    `;
    main.querySelector('[data-jump-cat]')?.addEventListener('click', () => {
      S.settingsCat = it.cat;
      S.settingsFilter = 'all';
      S.settingsQuery = '';
      renderSettingsTab(root);
      const targetRow = root.querySelector(`[data-setting-id="${CSS.escape(it.id)}"]`);
      targetRow?.scrollIntoView({ block: 'center' });
    });
    main.querySelector('[data-cancel-pending]')?.addEventListener('click', () => {
      runSave(() => cancelPendingRebootParam(it.key, it.label));
    });
    main.querySelector('[data-fav-btn]')?.addEventListener('click', () => {
      LocalStore.toggleFavorite(it.id);
      renderSettingsTab(root);
    });
    main.querySelector('[data-detail-btn]')?.addEventListener('click', () => {
      openSettingDetailDialog(it, () => _refreshSettingsView(root));
    });

    const end = document.createElement('div');
    end.className = 'np-row-end';
    if (it.kind === 'ntune' && it.isBool) {
      end.appendChild(createSwitch({
        label: it.label,
        checked: Number(it.value) >= 0.5,
        onChange: (next) => runSave(() => saveNtuneValue(it.group, it.key, next ? 1 : 0, it.label)),
      }));
    } else if (it.kind === 'ntune' && it.ntuneKind === 'choice' && Array.isArray(it.choices) && it.choices.length) {
      const sel = document.createElement('select');
      sel.className = 'np-select';
      sel.style.width = '190px';
      sel.setAttribute('aria-label', it.label);
      it.choices.forEach((cVal, idx) => {
        const o = document.createElement('option');
        o.value = String(cVal);
        o.textContent = (Array.isArray(it.choiceLabels) && it.choiceLabels[idx] != null) ? it.choiceLabels[idx] : String(cVal);
        if (Math.abs(Number(it.value) - Number(cVal)) < 1e-6) o.selected = true;
        sel.appendChild(o);
      });
      sel.addEventListener('change', () => {
        runSave(() => saveNtuneValue(it.group, it.key, Number(sel.value), it.label));
      });
      end.appendChild(sel);
    } else if (it.kind === 'ntune') {
      end.appendChild(createNumberField({
        label: it.label,
        value: it.value,
        min: it.min,
        max: it.max,
        step: it.step,
        unit: it.unit,
        defaultVal: it.defaultVal,
        onChange: (next) => runSave(() => saveNtuneValue(it.group, it.key, next, it.label)),
      }));
    } else if (it.paramKind === 'bool') {
      end.appendChild(createSwitch({
        label: it.label,
        checked: Boolean(it.value),
        onChange: (next) => runSave(() => saveParamValue(it.key, next, it.label)),
      }));
    } else if (it.paramKind === 'choice_int' || it.paramKind === 'car_select') {
      const sel = document.createElement('select');
      sel.className = 'np-select';
      sel.style.width = '180px';
      sel.setAttribute('aria-label', it.label);
      const opts = it.paramKind === 'car_select'
        ? [['', '자동 인식 (기본)'], ...(S.state?.car_options || []).filter((c) => String(c) !== '').map((c) => [c, c])]
        : (it.choices || []).map((c, idx) => [
            c,
            Array.isArray(it.choiceLabels)
              ? (it.choiceLabels[idx] ?? String(c))
              : (it.choiceLabels?.[String(c)] ?? String(c)),
          ]);
      opts.forEach(([v, lbl]) => {
        const o = document.createElement('option');
        o.value = String(v);
        o.textContent = lbl;
        if (String(it.value ?? '') === String(v)) o.selected = true;
        sel.appendChild(o);
      });
      sel.addEventListener('change', () => {
        const next = it.paramKind === 'choice_int' ? Number(sel.value) : sel.value;
        runSave(() => saveParamValue(it.key, next, it.label));
      });
      end.appendChild(sel);
    } else {
      end.appendChild(createNumberField({
        label: it.label,
        value: Number(it.value ?? it.min),
        min: it.min,
        max: it.max,
        step: it.step,
        unit: it.unit,
        defaultVal: it.defaultVal,
        onChange: (next) => runSave(() => saveParamValue(it.key, next, it.label)),
      }));
    }

    li.append(main, end);
    ul.appendChild(li);
  });
}

function attachImeSafeSearch(inp, root) {
  if (!inp) return;
  let composing = false;
  const apply = () => {
    if (S.tab !== 'settings' || !inp.isConnected) return;
    S.settingsQuery = inp.value;
    const ul = root.querySelector('#set-items-list');
    const qNow = S.settingsQuery.trim().toLowerCase();
    // Keep #set-search-in mounted when already inside L1 list view so continuous Korean IME is never disrupted
    if (ul && (S.settingsCat || S.settingsFilter !== 'all' || qNow)) {
      const all = collectAllSettings();
      const favs = LocalStore.getFavorites();
      const filtered = all.filter((it) => {
        if (S.settingsCat && it.cat !== S.settingsCat) return false;
        if (S.settingsFilter === 'fav' && !favs.has(it.id)) return false;
        if (S.settingsFilter === 'mod' && !it.modified) return false;
        if (qNow && !matchesSettingQuery(it, qNow)) return false;
        return true;
      });
      const meta = root.querySelector('.np-subhead-meta');
      if (meta) meta.textContent = `${filtered.length}개`;
      _renderSettingsRows(ul, filtered, favs, qNow, root);
      return;
    }
    const pos = inp.selectionStart ?? inp.value.length;
    renderSettingsTab(root);
    const nextInp = document.getElementById('set-search-in');
    if (nextInp) {
      nextInp.focus();
      try { nextInp.setSelectionRange(pos, pos); } catch (_) {}
    }
  };
  inp.addEventListener('compositionstart', () => { composing = true; });
  inp.addEventListener('compositionend', () => { composing = false; apply(); });
  inp.addEventListener('input', (e) => {
    if (composing || e.isComposing) {
      S.settingsQuery = inp.value;
      return;
    }
    apply();
  });
  inp.addEventListener('keydown', (e) => {
    if (e.key === 'Escape' && inp.value) {
      inp.value = '';
      apply();
    }
  });
}

function renderSettingsTab(root) {
  const all = collectAllSettings();
  const favs = LocalStore.getFavorites();
  const q = S.settingsQuery.trim().toLowerCase();
  const filtered = all.filter((it) => {
    if (S.settingsCat && it.cat !== S.settingsCat) return false;
    if (S.settingsFilter === 'fav' && !favs.has(it.id)) return false;
    if (S.settingsFilter === 'mod' && !it.modified) return false;
    if (q && !matchesSettingQuery(it, q)) return false;
    return true;
  });

  // L0 Settings Hub (grouped category cards like Screenshot #2!)
  if (!S.settingsCat && S.settingsFilter === 'all' && !q) {
    root.innerHTML = `
      <div style="display:flex;align-items:center;justify-content:space-between;gap:8px;margin-bottom:var(--sp-4);">
        <h1 class="np-page-title" style="margin:0;">설정</h1>
        <button type="button" id="btn-open-profiles" class="np-btn np-btn-sm">프로필 (${LocalStore.getProfiles().length})</button>
      </div>

      <div style="margin-bottom:var(--sp-3);">
        <input id="set-search-in" class="np-input" type="search" placeholder="설정 이름 또는 키 검색..." value="${escapeHtml(S.settingsQuery)}">
      </div>

      <div class="np-chips">
        <button type="button" class="np-chip active" data-sflt="all">전체 (${all.length})</button>
        <button type="button" class="np-chip" data-sflt="fav">${icon('starFilled', 14)} 즐겨찾기 (${favs.size})</button>
        <button type="button" class="np-chip" data-sflt="mod">수정됨 (${all.filter((x) => x.modified).length})</button>
      </div>

      <section class="np-card">
        <h2 class="np-card-title">카테고리</h2>
        <ul class="np-list">
          ${SETTING_CATEGORIES.map((c) => {
            const cItems = all.filter((x) => x.cat === c.id);
            const modN = cItems.filter((x) => x.modified).length;
            return `
              <li>
                <button type="button" class="np-row" data-scat="${c.id}">
                  <div class="np-row-main">
                    <div class="np-row-label">${c.title}</div>
                    <div class="np-row-desc">${c.desc}</div>
                  </div>
                  <span class="np-row-end">
                    <span class="${modN ? 'np-badge np-badge-accent' : 'np-row-value-muted'}">${modN ? `수정 ${modN}` : `${cItems.length}개`}</span>
                    <span class="np-row-chevron">${icon('chevronRight', 18)}</span>
                  </span>
                </button>
              </li>`;
          }).join('')}
        </ul>
      </section>

      <section class="np-card">
        <h2 class="np-card-title">빠른 프리셋</h2>
        <ul class="np-list">
          ${PRESETS.map((p, i) => `
            <li class="np-row">
              <div class="np-row-main">
                <div class="np-row-label">${p.name}</div>
                <div class="np-row-desc">${p.desc}</div>
              </div>
              <button type="button" class="np-btn np-btn-sm" data-preset="${i}">적용</button>
            </li>
          `).join('')}
        </ul>
      </section>
    `;

    root.querySelector('#btn-open-profiles')?.addEventListener('click', openProfilesDialog);
    attachImeSafeSearch(root.querySelector('#set-search-in'), root);
    root.querySelectorAll('[data-sflt]').forEach((b) => {
      b.addEventListener('click', () => { S.settingsFilter = b.dataset.sflt; renderSettingsTab(root); });
    });
    root.querySelectorAll('[data-scat]').forEach((b) => {
      b.addEventListener('click', () => { S.settingsCat = b.dataset.scat; renderSettingsTab(root); });
    });
    root.querySelectorAll('[data-preset]').forEach((b) => {
      b.addEventListener('click', async () => {
        const pr = PRESETS[Number(b.dataset.preset)];
        const ok = await confirmAction({
          title: `"${pr.name}" 프리셋 적용`,
          message: `${pr.desc}\n관련 SCC/커브 파라미터를 적용하시겠습니까?`,
          confirmLabel: '적용',
        });
        if (!ok) return;
        b.disabled = true;
        let failed = false;
        try {
          for (const [grp, vals] of Object.entries(pr.changes)) {
            for (const [k, v] of Object.entries(vals)) {
              await saveNtuneValue(grp, k, v, `${pr.name} · ${k}`);
            }
          }
        } catch (_) {
          failed = true;
        } finally {
          if (b.isConnected) b.disabled = false;
        }
        if (!failed) {
          showToast(`"${pr.name}" 프리셋을 적용했습니다.`, 'ok');
        }
        if (S.tab === 'settings' && !hasPendingSettingSave()) {
          const sy = window.scrollY;
          _refreshSettingsView(root);
          window.scrollTo(0, sy);
        }
      });
    });
    return;
  }

  // L1 Setting List Drilldown
  const catMeta = SETTING_CATEGORIES.find((c) => c.id === S.settingsCat);
  const title = catMeta ? catMeta.title : (S.settingsFilter === 'fav' ? '즐겨찾기 설정' : (S.settingsFilter === 'mod' ? '수정된 설정' : '검색 결과'));
  root.innerHTML = `
    <div class="np-subhead">
      <div class="np-subhead-left">
        <button type="button" class="np-back-btn" id="btn-set-back">${icon('chevronLeft', 22)} ${escapeHtml(title)}</button>
      </div>
      <span class="np-subhead-meta">${filtered.length}개</span>
    </div>
    <div style="margin-bottom:var(--sp-3);">
      <input id="set-search-in" class="np-input" type="search" placeholder="이 목록에서 필터..." value="${escapeHtml(S.settingsQuery)}">
    </div>
    ${S.settingsCat === 'base' ? `
      <section class="np-card">
        <ul class="np-list">
          <li class="np-row np-kv-row">
            <div class="np-row-main">
              <div class="np-row-label">SCC CAN 버스 상태</div>
              <div class="np-row-desc">시동 시 실제 CAN 신호(0x1A0 / 0x420) 기준으로 SCC0/SCC2를 자동 감지합니다.</div>
            </div>
            <span class="np-badge np-badge-accent">${escapeHtml(S.state?.device?.scc_bus?.summary || '자동 감지 대기')}</span>
          </li>
        </ul>
      </section>
    ` : ''}
    ${S.settingsCat === 'comfort' ? `
      <section class="np-card np-card-pad">
        <div style="font-size:var(--text-sm);font-weight:700;margin-bottom:8px;">${icon('volume', 16)} 경고음 미리듣기</div>
        <div class="np-chips" style="margin-bottom:0;">
          ${SOUND_PREVIEWS.map((s) => `<button type="button" class="np-chip" data-snd="${s.id}">${s.label}</button>`).join('')}
        </div>
      </section>
    ` : ''}
    <section class="np-card"><ul class="np-list" id="set-items-list"></ul></section>
  `;

  root.querySelector('#btn-set-back')?.addEventListener('click', () => {
    S.settingsCat = null;
    S.settingsFilter = 'all';
    S.settingsQuery = '';
    renderSettingsTab(root);
  });
  attachImeSafeSearch(root.querySelector('#set-search-in'), root);
  root.querySelectorAll('[data-snd]').forEach((b) => {
    b.addEventListener('click', async () => {
      try {
        await apiPost('/api/sound/preview', { keys: [b.dataset.snd] });
        showToast(`소리 미리듣기: ${b.textContent}`, 'ok', 1500);
      } catch (e) {
        showToast(`미리듣기 오류: ${e.message}`, 'warn');
      }
    });
  });

  const ul = root.querySelector('#set-items-list');
  _renderSettingsRows(ul, filtered, favs, q, root);
}

// ============================================================================
// TAB 4: 시스템 (System — Matches User's 3 Screenshots: Hub, < 업데이트, < 설치 각도!)
// ============================================================================
function renderSystemTab(root) {
  if (S.systemView === 'update') { renderSystemUpdate(root); return; }
  if (S.systemView === 'calibration') { renderSystemCalibration(root); return; }
  if (S.systemView === 'storage') { renderSystemStorage(root); return; }
  if (S.systemView === 'backup') { renderSystemBackup(root); return; }
  if (S.systemView === 'obd') { renderSystemObd(root); return; }
  if (S.systemView === 'can_agy') { renderSystemCanAgy(root); return; }
  if (S.systemView === 'ssh') { renderSystemSsh(root); return; }

  const st = S.state || {};
  const dev = st.device || {};
  const git = st.system?.git || {};
  const sto = st.system?.storage || {};
  const cal = st.system?.calibration || {};
  const health = st.system?.health || {};
  const commitShort = (git.commit || '—').slice(0, 8);
  const carShort = (dev.selected_car || 'KIA EV4').replace(/^(KIA|HYUNDAI|GENESIS)\s+/i, '');
  const dcMeta = dashcamBadgeMeta(dev.dashcam, Boolean(dev.onroad));
  const sccSummary = String(dev.scc_bus?.summary || '자동 감지 대기');

  root.innerHTML = `
    <h1 class="np-page-title">시스템</h1>

    <!-- Top Summary Card (Screenshot #2 DNA) -->
    <section class="np-card">
      <ul class="np-list">
        <li class="np-row" style="min-height:64px;">
          <div class="np-row-main">
            <div class="np-row-label" style="display:flex;align-items:center;gap:8px;flex-wrap:wrap;">
              <span>대시캠 모드</span>
              <span id="sys-dc-badge" class="${dcMeta.badgeCls}">${escapeHtml(dcMeta.badgeText)}</span>
            </div>
            <div class="np-row-desc" id="sys-dc-desc">${escapeHtml(dcMeta.desc)}</div>
          </div>
          <div class="np-row-end" id="sys-dc-sw-host"></div>
        </li>
        <li class="np-row np-kv-row">
          <div class="np-row-main"><div class="np-row-label">SCC CAN 버스</div></div>
          <span class="np-row-value" id="sys-scc-bus">${escapeHtml(sccSummary)}</span>
        </li>
        <li class="np-row np-kv-row">
          <div class="np-row-main"><div class="np-row-label">소프트웨어</div></div>
          <span class="np-row-value mono">${escapeHtml(commitShort)}</span>
        </li>
        <li>
          <button type="button" class="np-row np-kv-row" data-sys-go="calibration">
            <div class="np-row-main"><div class="np-row-label">차량 · 캘리브레이션</div></div>
            <span class="np-row-end">
              <span class="np-row-value">${escapeHtml(carShort)}</span>
              <span class="np-row-chevron">${icon('chevronRight', 18)}</span>
            </span>
          </button>
        </li>
        <li class="np-row np-kv-row">
          <div class="np-row-main"><div class="np-row-label">장치 상태</div></div>
          <span class="np-row-value tnum">${(health.cpu_temp_c ?? health.max_temp_c) ?? '—'}°C · RAM ${(health.mem?.used_pct ?? health.mem_used_pct) ?? '—'}%</span>
        </li>
      </ul>
    </section>

    <div class="np-grid-2">
      <!-- 유지 · 관리 (Screenshot #2) -->
      <section class="np-card">
        <h2 class="np-card-title">유지·관리</h2>
        <ul class="np-list">
          <li>
            <button type="button" class="np-row" data-sys-go="update">
              <div class="np-row-main">
                <div class="np-row-label">업데이트</div>
                <div class="np-row-desc">릴리스 확인과 Git 브랜치 관리</div>
              </div>
              <span class="np-row-end">
                <span class="np-row-value-muted mono">${escapeHtml(commitShort)}</span>
                <span class="np-row-chevron">${icon('chevronRight', 18)}</span>
              </span>
            </button>
          </li>
          <li>
            <button type="button" class="np-row" data-sys-go="storage">
              <div class="np-row-main">
                <div class="np-row-label">저장 공간</div>
                <div class="np-row-desc">주행 영상 · 캐시 · 로그 정리</div>
              </div>
              <span class="np-row-end">
                <span class="np-row-value-muted tnum">${sto.free_gb != null ? `여유 ${sto.free_gb} GB` : '—'}</span>
                <span class="np-row-chevron">${icon('chevronRight', 18)}</span>
              </span>
            </button>
          </li>
          <li>
            <button type="button" class="np-row" data-sys-go="backup">
              <div class="np-row-main">
                <div class="np-row-label">백업·복원</div>
                <div class="np-row-desc">설정 파일 JSON 백업과 프로필 복원</div>
              </div>
              <span class="np-row-end"><span class="np-row-chevron">${icon('chevronRight', 18)}</span></span>
            </button>
          </li>
        </ul>
      </section>

      <!-- 진단 · 지원 (Screenshot #1 + EV4 Tools) -->
      <section class="np-card">
        <h2 class="np-card-title">진단·지원</h2>
        <ul class="np-list">
          <li>
            <button type="button" class="np-row" data-sys-go="calibration">
              <div class="np-row-main">
                <div class="np-row-label">설치 각도</div>
                <div class="np-row-desc">3D 카메라 장착 각도와 보정 상태</div>
              </div>
              <span class="np-row-end">
                <span class="${cal.calibrated ? 'np-badge np-badge-ok' : 'np-row-value-muted'}">${cal.calibrated ? '보정 완료' : '미보정'}</span>
                <span class="np-row-chevron">${icon('chevronRight', 18)}</span>
              </span>
            </button>
          </li>
          <li>
            <button type="button" class="np-row" data-sys-go="obd">
              <div class="np-row-main">
                <div class="np-row-label">EV4 OBD 진단</div>
                <div class="np-row-desc">실시간 폴링, ECU 스캔, 진단 로그</div>
              </div>
              <span class="np-row-end"><span class="np-row-chevron">${icon('chevronRight', 18)}</span></span>
            </button>
          </li>
          <li>
            <button type="button" class="np-row" data-sys-go="can_agy">
              <div class="np-row-main">
                <div class="np-row-label">CAN 분석 · AGY</div>
                <div class="np-row-desc">CAN 신호 탐색 및 라이브 튜닝 연동</div>
              </div>
              <span class="np-row-end"><span class="np-row-chevron">${icon('chevronRight', 18)}</span></span>
            </button>
          </li>
          <li>
            <button type="button" class="np-row" data-sys-go="ssh">
              <div class="np-row-main">
                <div class="np-row-label">진단·연결 (SSH)</div>
                <div class="np-row-desc">GitHub 공개키 등록 및 SSH 제어</div>
              </div>
              <span class="np-row-end"><span class="np-row-chevron">${icon('chevronRight', 18)}</span></span>
            </button>
          </li>
        </ul>
      </section>
    </div>

    <!-- 전원 · 초기화 -->
    <section class="np-card" style="margin-top:var(--sp-4);">
      <h2 class="np-card-title">전원·초기화</h2>
      <ul class="np-list">
        <li>
          <button type="button" class="np-row" id="act-reset-cal">
            <div class="np-row-main">
              <div class="np-row-label">캘리브레이션 초기화</div>
              <div class="np-row-desc">카메라 보정 및 조향·토크 학습값 초기화 (오프로드 전용)</div>
            </div>
            <span class="np-row-chevron">${icon('chevronRight', 18)}</span>
          </button>
        </li>
        <li>
          <button type="button" class="np-row" id="act-reboot">
            <div class="np-row-main">
              <div class="np-row-label">콤마4 재부팅</div>
              <div class="np-row-desc">주행 리포트 저장 후 장치를 재시작합니다.</div>
            </div>
            <span class="np-row-chevron">${icon('chevronRight', 18)}</span>
          </button>
        </li>
        <li>
          <button type="button" class="np-row" id="act-poweroff">
            <div class="np-row-main">
              <div class="np-row-label" style="color:var(--danger);">콤마4 전원 종료</div>
              <div class="np-row-desc">오프로드 상태에서 안전하게 전원을 종료합니다.</div>
            </div>
            <span class="np-row-chevron">${icon('chevronRight', 18)}</span>
          </button>
        </li>
        <li>
          <a class="np-row" href="/recovery">
            <div class="np-row-main">
              <div class="np-row-label">비상 복구 콘솔 (/recovery)</div>
              <div class="np-row-desc">독립 복구 페이지 열기</div>
            </div>
            <span class="np-row-chevron">${icon('external', 16)}</span>
          </a>
        </li>
      </ul>
    </section>
  `;

  const sysDcHost = root.querySelector('#sys-dc-sw-host');
  if (sysDcHost) {
    const sysSw = createSwitch({
      label: '대시캠 모드 전환',
      checked: dcMeta.enabled,
      disabled: !dcMeta.canToggle,
      onChange: (next) => toggleDashcamMode(next, sysSw),
    });
    sysSw.id = 'sys-dc-sw';
    sysDcHost.appendChild(sysSw);
  }
  root.querySelectorAll('[data-sys-go]').forEach((b) => {
    b.addEventListener('click', () => { S.systemView = b.dataset.sysGo; renderSystemTab(root); });
  });
  root.querySelector('#act-reset-cal')?.addEventListener('click', () => runDangerousAction('reset_calibration', '캘리브레이션 초기화', '카메라 보정과 조향·토크 학습값이 모두 초기화됩니다. 계속하시겠습니까?'));
  root.querySelector('#act-reboot')?.addEventListener('click', () => runDangerousAction('reboot', '콤마4 재부팅', '지금 콤마4를 재부팅하시겠습니까?'));
  root.querySelector('#act-poweroff')?.addEventListener('click', () => runDangerousAction('poweroff', '콤마4 전원 종료', '콤마4 전원을 완전히 종료합니다. 다시 켜려면 전원 케이블을 재연결해야 합니다.', '전원종료'));
}

async function runDangerousAction(action, title, message, typedPhrase = '') {
  const ok = await confirmAction({ title, message, confirmLabel: '실행', danger: true, typedPhrase });
  if (!ok) return;
  try {
    const res = await apiPost('/api/action', { action });
    showToast(res.message || '작업을 완료했습니다.', 'ok', 3200);
    S.stateEpoch += 1;
    await _refreshStateGuarded().catch(() => {});
    updateTopbarStatus();
    if (!hasPendingStateSave()) renderCurrentView();
  } catch (e) {
    showToast(e.message, 'danger', 3600);
  }
}

// --- L1 Drilldown: < 업데이트 (Exact match to Screenshot #3!) ---
function renderSystemUpdate(root) {
  const git = S.state?.system?.git || {};
  const gu = S.state?.system?.git_updater || {};
  const cfg = gu.config || gu;
  const commitShort = (git.commit || '—').slice(0, 8);
  const branch = git.branch || 'hkg_mici';
  const behind = Number(gu.status?.behind ?? gu.behind ?? git.behind ?? 0);

  root.innerHTML = `
    <div class="np-subhead">
      <div class="np-subhead-left">
        <button type="button" class="np-back-btn" id="btn-sys-back">${icon('chevronLeft', 22)} 업데이트</button>
      </div>
    </div>

    <section class="np-card np-card-pad">
      <div style="font-size:var(--text-lg);font-weight:750;margin-bottom:14px;">현재 커밋 <span class="mono">${escapeHtml(commitShort)}</span></div>
      ${behind > 0 ? `<div class="np-banner" style="margin-bottom:12px;"><span>새 커밋 ${behind}개가 대기 중입니다.</span></div>` : ''}
      <div style="display:grid;gap:10px;">
        <button type="button" id="btn-git-check" class="np-btn np-btn-block">업데이트 확인</button>
        <button type="button" id="btn-git-pull" class="np-btn np-btn-primary np-btn-block">지금 업데이트 (Git Pull)</button>
      </div>
      <div id="git-out" style="margin-top:10px;font-size:var(--text-xs);color:var(--fg-muted);"></div>
    </section>

    <section class="np-card">
      <ul class="np-list">
        <li class="np-row np-kv-row">
          <div class="np-row-main"><div class="np-row-label">브랜치</div></div>
          <span class="np-row-value-muted mono">origin/${escapeHtml(branch)}</span>
        </li>
        <li class="np-row np-kv-row">
          <div class="np-row-main"><div class="np-row-label">커밋 기록</div></div>
          <span class="np-row-value-muted mono">${escapeHtml(commitShort)}</span>
        </li>
        <li class="np-row np-kv-row">
          <div class="np-row-main"><div class="np-row-label">원격 상태</div></div>
          <span class="np-row-value-muted">${behind > 0 ? `${behind} 커밋 뒤처짐` : '최신 상태'}</span>
        </li>
      </ul>
    </section>

    <section class="np-card">
      <ul class="np-list">
        <li class="np-row" id="row-auto-upd">
          <div class="np-row-main">
            <div class="np-row-label">자동 업데이트</div>
            <div class="np-row-desc">기기가 준비되고 네트워크가 연결되면 자동으로 최신 버전을 받습니다.</div>
          </div>
        </li>
        <li class="np-row" style="flex-direction:column;align-items:stretch;gap:10px;">
          <div class="np-row-label">업데이트 후 자동 재부팅</div>
          <select id="sel-auto-reboot" class="np-select" aria-label="업데이트 후 자동 재부팅">
            <option value="0" ${!cfg.auto_reboot_park ? 'selected' : ''}>재부팅 안 함</option>
            <option value="1" ${cfg.auto_reboot_park ? 'selected' : ''}>P단 정차 시 자동 재부팅</option>
          </select>
        </li>
      </ul>
    </section>
  `;

  root.querySelector('#btn-sys-back')?.addEventListener('click', () => { S.systemView = null; renderSystemTab(root); });
  const swAuto = createSwitch({
    label: '자동 업데이트',
    checked: Boolean(cfg.auto_pull ?? cfg.enabled),
    onChange: async (next, btn) => {
      if (btn) btn.disabled = true;
      S.stateEpoch += 1;
      try {
        const r = await apiPost('/api/git_updater', { auto_pull: next });
        if (S.state?.system && r?.git_updater) S.state.system.git_updater = r.git_updater;
        S.stateEpoch += 1;
        updateTopbarStatus();
        showToast(next ? '자동 업데이트 켜짐' : '자동 업데이트 꺼짐', 'ok');
      } catch (e) {
        if (btn?.setChecked) btn.setChecked(!next);
        showToast(e.message, 'danger');
      } finally {
        if (btn && btn.isConnected) btn.disabled = false;
      }
    },
  });
  root.querySelector('#row-auto-upd')?.appendChild(swAuto);

  root.querySelector('#sel-auto-reboot')?.addEventListener('change', async (e) => {
    const sel = e.target;
    const nextVal = sel.value === '1';
    const prevVal = nextVal ? '0' : '1';
    sel.disabled = true;
    S.stateEpoch += 1;
    try {
      const r = await apiPost('/api/git_updater', { auto_reboot_park: nextVal });
      if (S.state?.system && r?.git_updater) S.state.system.git_updater = r.git_updater;
      S.stateEpoch += 1;
      updateTopbarStatus();
      showToast('재부팅 정책을 저장했습니다.', 'ok');
    } catch (err) {
      sel.value = prevVal;
      showToast(err.message, 'danger');
    } finally {
      if (sel.isConnected) sel.disabled = false;
    }
  });

  const out = root.querySelector('#git-out');
  root.querySelector('#btn-git-check')?.addEventListener('click', async (e) => {
    const btn = e.currentTarget;
    btn.disabled = true;
    if (out && out.isConnected) out.textContent = '원격 저장소 확인 중...';
    try {
      const r = await apiPost('/api/action', { action: 'git_check' });
      const msg = r.message || (r.behind ? `${r.behind}개 새 커밋 발견` : '이미 최신 버전입니다.');
      S.stateEpoch += 1;
      const ep = S.stateEpoch;
      const fresh = await apiGet('/api/state');
      if (S.stateEpoch === ep && !hasPendingStateSave()) S.state = fresh;
      updateTopbarStatus();
      if (S.tab === 'system' && S.systemView === 'update' && btn.isConnected) {
        renderSystemUpdate(root);
        const freshOut = root.querySelector('#git-out');
        if (freshOut) freshOut.textContent = msg;
      }
    } catch (err) {
      if (S.tab === 'system' && S.systemView === 'update' && out && out.isConnected) {
        out.textContent = `확인 실패: ${err.message}`;
      }
    } finally {
      if (btn.isConnected) btn.disabled = false;
    }
  });
  root.querySelector('#btn-git-pull')?.addEventListener('click', async (e) => {
    const btn = e.currentTarget;
    const ok = await confirmAction({ title: '최신 버전 업데이트', message: '원격 브랜치의 최신 커밋을 가져옵니다. 계속하시겠습니까?', confirmLabel: '업데이트' });
    if (!ok) return;
    btn.disabled = true;
    if (out && out.isConnected) out.textContent = 'Git Pull 진행 중...';
    try {
      const r = await apiPost('/api/action', { action: 'git_pull' });
      const msg = r.message || '업데이트 완료';
      showToast('업데이트 완료', 'ok');
      S.stateEpoch += 1;
      await _refreshStateGuarded().catch(() => {});
      updateTopbarStatus();
      if (S.tab === 'system' && S.systemView === 'update' && btn.isConnected) {
        renderSystemUpdate(root);
        const freshOut = root.querySelector('#git-out');
        if (freshOut) freshOut.textContent = msg;
      }
    } catch (err) {
      if (S.tab === 'system' && S.systemView === 'update' && out && out.isConnected) {
        out.textContent = `업데이트 실패: ${err.message}`;
      }
      showToast(`업데이트 실패: ${err.message}`, 'danger');
    } finally {
      if (btn.isConnected) btn.disabled = false;
    }
  });
}

// --- L1 Drilldown: < 설치 각도 (Exact match to Screenshot #1 with 3D Wireframe SVG!) ---
function renderSystemCalibration(root) {
  const cal = S.state?.system?.calibration || {};
  const pitch = cal.pitch_deg;
  const roll = cal.roll_deg;
  const yaw = cal.yaw_deg;

  const fmtDeg = (v) => (v == null || Number.isNaN(Number(v)) ? '—' : `${Math.abs(Number(v)).toFixed(1)}°`);
  const degState = (v, limOk = 3.0, limWarn = 5.0) => {
    if (v == null || Number.isNaN(Number(v))) return 'none';
    const a = Math.abs(Number(v));
    return a <= limOk ? 'ok' : (a <= limWarn ? 'warn' : 'danger');
  };

  const pSt = degState(pitch);
  const rSt = degState(roll);
  const ySt = degState(yaw, 4.0, 6.0);
  const allGood = (pSt === 'ok' || pSt === 'none') && (rSt === 'ok' || rSt === 'none');
  const strokeCol = allGood ? '#5ad4a0' : '#f5c84c';

  // Compute dynamic 3D tilt offsets for the wireframe camera projection
  const pTilt = Math.max(-22, Math.min(22, Number(pitch || 0) * 4.5));
  const rTilt = Math.max(-16, Math.min(16, Number(roll || 0) * 3.5));
  const yShift = Math.max(-28, Math.min(28, Number(yaw || 0) * 4.5));

  // Projected inner frame corners on target windshield plane
  const tL = { x: 88 + yShift, y: 82 + pTilt - rTilt * 0.6 };
  const tR = { x: 312 + yShift, y: 66 + pTilt + rTilt * 0.6 };
  const bR = { x: 312 + yShift, y: 158 + pTilt + rTilt * 0.6 };
  const bL = { x: 88 + yShift, y: 174 + pTilt - rTilt * 0.6 };

  // Device bezel corners in foreground
  const dTL = { x: 118, y: 248 - rTilt * 0.5 };
  const dTR = { x: 344, y: 230 + rTilt * 0.5 };
  const dBR = { x: 344, y: 318 + rTilt * 0.5 };
  const dBL = { x: 118, y: 336 - rTilt * 0.5 };

  root.innerHTML = `
    <div class="np-subhead">
      <div class="np-subhead-left">
        <button type="button" class="np-back-btn" id="btn-sys-back">${icon('chevronLeft', 22)} 설치 각도</button>
      </div>
      <span class="np-subhead-meta" style="color:${allGood ? 'var(--ok)' : 'var(--warn)'};">${allGood ? '달아도 됩니다' : '각도 조정 권장'}</span>
    </div>

    <div class="np-calib-triple" aria-label="설치 각도 측정값">
      <div class="np-calib-col">
        <div class="np-calib-k">위아래</div>
        <div class="np-calib-v ${pSt}">${fmtDeg(pitch)}${pSt === 'ok' ? icon('check', 18) : ''}</div>
      </div>
      <div class="np-calib-col">
        <div class="np-calib-k">수평</div>
        <div class="np-calib-v ${rSt}">${fmtDeg(roll)}${rSt === 'ok' ? icon('check', 18) : ''}</div>
      </div>
      <div class="np-calib-col">
        <div class="np-calib-k">좌우</div>
        <div class="np-calib-v ${ySt}">${fmtDeg(yaw)}${ySt === 'ok' ? icon('check', 18) : ''}</div>
      </div>
    </div>

    <p style="margin:0 2px var(--sp-3);font-size:var(--text-sm);color:var(--fg-muted);">
      평지에서 맞춰 주세요. 좌우는 주행하면 나옵니다.
      ${cal.summary ? `<br><span style="font-size:var(--text-xs);color:var(--fg-subtle);">${escapeHtml(cal.summary)}</span>` : ''}
    </p>

    <div class="np-calib-stage">
      <svg class="np-calib-svg" viewBox="0 0 420 390" fill="none" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="3D 카메라 설치 각도 시각화">
        <defs>
          <linearGradient id="cg-plane" x1="0" y1="0" x2="0" y2="1">
            <stop offset="0%" stop-color="#c94b5a" stop-opacity="0.22"/>
            <stop offset="45%" stop-color="#42c285" stop-opacity="0.14"/>
            <stop offset="100%" stop-color="#42c285" stop-opacity="0.06"/>
          </linearGradient>
          <linearGradient id="cg-dev" x1="0" y1="0" x2="1" y2="1">
            <stop offset="0%" stop-color="#35463e"/>
            <stop offset="100%" stop-color="#1c2722"/>
          </linearGradient>
        </defs>

        <!-- Perspective 3D reference grid floor -->
        <g stroke="#ffffff" stroke-opacity="0.08" stroke-width="1">
          <path d="M24 358 396 312M24 316 396 270M24 274 396 228M24 232 396 186M24 190 396 144M24 148 396 102"/>
          <path d="M40 120 96 376M106 112 162 368M172 104 228 360M238 96 294 352M304 88 360 344M366 80 412 320"/>
        </g>

        <!-- Outer tolerance plane -->
        <polygon points="48,54 344,32 344,166 48,188" fill="url(#cg-plane)" stroke="#9e6d74" stroke-opacity="0.55" stroke-width="1.4"/>

        <!-- Projected target rectangle -->
        <polygon points="${tL.x},${tL.y} ${tR.x},${tR.y} ${bR.x},${bR.y} ${bL.x},${bL.y}"
                 fill="${strokeCol}" fill-opacity="0.14" stroke="${strokeCol}" stroke-width="2"/>

        <!-- Dashed 3D frustum projection rays -->
        <g stroke="#d4cec6" stroke-opacity="0.45" stroke-width="1.2" stroke-dasharray="6 6">
          <line x1="${dTL.x}" y1="${dTL.y}" x2="${tL.x}" y2="${tL.y}"/>
          <line x1="${dTR.x}" y1="${dTR.y}" x2="${tR.x}" y2="${tR.y}"/>
          <line x1="${dBL.x}" y1="${dBL.y}" x2="${bL.x}" y2="${bL.y}"/>
          <line x1="${dBR.x}" y1="${dBR.y}" x2="${bR.x}" y2="${bR.y}"/>
        </g>

        <!-- 3D Comma Device Housing (tilts with roll) -->
        <g transform="rotate(${(rTilt * 0.45).toFixed(1)} 232 290)">
          <path d="M126 244 Q126 232 138 231 L344 214 Q358 213 358 227 L358 312 Q358 325 344 326 L284 331 Q264 333 254 345 Q240 358 222 347 Q210 338 192 339 L138 344 Q126 345 126 332 Z"
                fill="url(#cg-dev)" stroke="${strokeCol}" stroke-width="4.5" stroke-linejoin="round"/>
          <path d="M138 245 L334 229 L334 313 L138 329 Z" fill="#18221e" stroke="#4d685c" stroke-width="1.5"/>
          <circle cx="242" cy="336" r="8.5" fill="#111614" stroke="#64796f" stroke-width="1.5"/>
        </g>
      </svg>
    </div>

    <div style="margin-top:var(--sp-4);display:flex;gap:10px;flex-wrap:wrap;">
      <button type="button" id="btn-cal-refresh" class="np-btn">${icon('refresh', 16)} 각도 새로고침</button>
      <button type="button" id="btn-cal-reset" class="np-btn np-btn-danger">보정 초기화</button>
    </div>
  `;

  root.querySelector('#btn-sys-back')?.addEventListener('click', () => { S.systemView = null; renderSystemTab(root); });
  root.querySelector('#btn-cal-refresh')?.addEventListener('click', async (e) => {
    const btn = e.currentTarget;
    btn.disabled = true;
    try {
      await _refreshStateGuarded();
      updateTopbarStatus();
      if (S.tab === 'system' && S.systemView === 'calibration' && btn.isConnected) {
        renderSystemCalibration(root);
      }
      showToast('설치 각도를 갱신했습니다.', 'ok', 1400);
    } catch (err) {
      showToast(`갱신 실패: ${err.message}`, 'danger');
    } finally {
      if (btn.isConnected) btn.disabled = false;
    }
  });
  root.querySelector('#btn-cal-reset')?.addEventListener('click', () => {
    runDangerousAction('reset_calibration', '설치 각도 보정 초기화', '현재 카메라 보정값을 삭제하고 다시 보정을 시작합니다. 오프로드에서만 실행됩니다.');
  });
}

// --- L1 Drilldown: < 저장 공간 ---
async function renderSystemStorage(root) {
  root.innerHTML = `
    <div class="np-subhead"><div class="np-subhead-left"><button type="button" class="np-back-btn" id="btn-sys-back">${icon('chevronLeft', 22)} 저장 공간</button></div></div>
    <div id="sto-body">${renderSkeletonCards(2)}</div>
  `;
  root.querySelector('#btn-sys-back')?.addEventListener('click', () => { S.systemView = null; renderSystemTab(root); });
  const host = root.querySelector('#sto-body');
  try {
    const stoData = await apiGet('/api/storage/breakdown');
    if (!host.isConnected) return;
    S.storage = stoData;
    const items = S.storage.items || [];
    const sto = S.state?.system?.storage || {};
    host.innerHTML = `
      <section class="np-card np-card-pad">
        <div class="np-metrics-grid">
          <div class="np-metric-box"><div class="np-metric-lbl">여유 공간</div><div class="np-metric-val" style="color:var(--ok);">${sto.free_gb ?? '—'} GB</div></div>
          <div class="np-metric-box"><div class="np-metric-lbl">전체 용량</div><div class="np-metric-val">${sto.total_gb ?? '—'} GB</div></div>
        </div>
        <div style="display:flex;gap:8px;flex-wrap:wrap;margin-top:14px;">
          <button type="button" id="btn-clean-cache" class="np-btn np-btn-primary">캐시 · 로그 정리</button>
          <button type="button" id="btn-clean-routes" class="np-btn np-btn-danger">오래된 주행 영상 정리</button>
        </div>
      </section>
      <section class="np-card">
        <h2 class="np-card-title">항목별 사용량</h2>
        <ul class="np-list">
          ${items.map((it) => {
            const gb = it.gb ?? it.size_gb;
            const mb = it.mb ?? it.size_mb;
            return `
            <li class="np-row np-kv-row">
              <div class="np-row-main"><div class="np-row-label">${escapeHtml(it.label || it.id)}</div></div>
              <span class="np-row-value mono">${gb != null && gb >= 0.5 ? `${Number(gb).toFixed(2)} GB` : `${Number(mb || 0).toFixed(1)} MB`}</span>
            </li>
          `;
          }).join('')}
        </ul>
      </section>
    `;
    host.querySelector('#btn-clean-cache')?.addEventListener('click', () => runDangerousAction('cleanup_caches', '캐시·로그 정리', '임시 캐시와 오래된 에러 로그를 정리합니다. 주행 중에도 안전합니다.'));
    host.querySelector('#btn-clean-routes')?.addEventListener('click', () => runDangerousAction('cleanup_old_routes', '오래된 주행 영상 정리', '최근 40개 세그먼트를 제외한 오래된 주행 영상을 삭제합니다 (오프로드 전용).'));
  } catch (e) {
    if (!host.isConnected) return;
    host.innerHTML = `<div class="np-card np-card-pad" style="color:var(--danger);">로드 실패: ${escapeHtml(e.message)}</div>`;
  }
}

// --- L1 Drilldown: < 백업 · 복원 ---
function renderSystemBackup(root) {
  root.innerHTML = `
    <div class="np-subhead"><div class="np-subhead-left"><button type="button" class="np-back-btn" id="btn-sys-back">${icon('chevronLeft', 22)} 백업·복원</button></div></div>
    <section class="np-card np-card-pad">
      <div style="display:grid;gap:10px;">
        <button type="button" id="btn-exp-json" class="np-btn np-btn-primary np-btn-block">${icon('download', 16)} nTune 설정 JSON 백업 다운로드</button>
        <label class="np-btn np-btn-block" style="cursor:pointer;">
          ${icon('upload', 16)} JSON 백업 파일에서 복원
          <input id="inp-imp-json" type="file" accept="application/json,.json" hidden>
        </label>
        <button type="button" id="btn-prof-mgr" class="np-btn np-btn-block">로컬 튜닝 프로필 관리 (${LocalStore.getProfiles().length})</button>
      </div>
    </section>
  `;
  root.querySelector('#btn-sys-back')?.addEventListener('click', () => { S.systemView = null; renderSystemTab(root); });
  root.querySelector('#btn-prof-mgr')?.addEventListener('click', openProfilesDialog);
  root.querySelector('#btn-exp-json')?.addEventListener('click', () => {
    const blob = new Blob([JSON.stringify({ exported_at: new Date().toISOString(), ntune: S.state?.ntune || {} }, null, 2)], { type: 'application/json' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = `npilot-ntune-backup-${new Date().toISOString().slice(0, 10)}.json`;
    a.click();
    URL.revokeObjectURL(a.href);
    showToast('백업 JSON 파일을 다운로드했습니다.', 'ok');
  });
  root.querySelector('#inp-imp-json')?.addEventListener('change', async (e) => {
    const file = e.target.files?.[0];
    if (!file) return;
    S.stateEpoch += 1;
    try {
      const parsed = JSON.parse(await file.text());
      const payload = parsed.ntune ? { ntune: parsed.ntune } : { ntune: parsed };
      await apiPost('/api/ntune/import', payload);
      S.stateEpoch += 1;
      const ep = S.stateEpoch;
      const fresh = await apiGet('/api/state');
      if (S.stateEpoch === ep && !hasPendingStateSave()) S.state = fresh;
      updateTopbarStatus();
      showToast('백업 설정을 성공적으로 복원했습니다.', 'ok');
    } catch (err) {
      showToast(`복원 실패: ${err.message}`, 'danger');
    }
  });
}

// --- L1 Drilldown: < EV4 OBD 진단 ---
async function renderSystemObd(root) {
  root.innerHTML = `
    <div class="np-subhead"><div class="np-subhead-left"><button type="button" class="np-back-btn" id="btn-sys-back">${icon('chevronLeft', 22)} EV4 OBD 진단</button></div></div>
    <div id="obd-body">${renderSkeletonCards(2)}</div>
  `;
  root.querySelector('#btn-sys-back')?.addEventListener('click', () => { S.systemView = null; renderSystemTab(root); });
  const host = root.querySelector('#obd-body');
  try {
    S.obd = await apiGet('/api/obd/status');
    if (S.tab !== 'system' || S.systemView !== 'obd' || !host.isConnected) return;
    const st = S.obd || {};
    host.innerHTML = `
      <section class="np-card np-card-pad">
        <div style="display:flex;gap:8px;flex-wrap:wrap;margin-bottom:12px;">
          <button type="button" id="btn-obd-poll" class="np-btn np-btn-primary">수동 OBD 조회</button>
          <button type="button" id="btn-obd-ref" class="np-btn">${icon('refresh', 16)} 빠른 갱신</button>
        </div>
        <pre class="mono" style="margin:0;font-size:12px;color:var(--fg-muted);overflow:auto;max-height:360px;">${escapeHtml(JSON.stringify(st, null, 2))}</pre>
      </section>
    `;
    host.querySelector('#btn-obd-poll')?.addEventListener('click', async (e) => {
      const btn = e.currentTarget;
      btn.disabled = true;
      try {
        const res = await apiPost('/api/obd/poll', {});
        if (res?.ok === false) showToast(res.error || 'OBD 조회 불가', 'warn', 3000);
        else showToast('OBD 수동 조회 요청 완료', 'ok');
        if (S.tab === 'system' && S.systemView === 'obd' && host.isConnected) renderSystemObd(root);
      } catch (err) {
        showToast(err.message, 'danger');
      } finally {
        if (btn.isConnected) btn.disabled = false;
      }
    });
    host.querySelector('#btn-obd-ref')?.addEventListener('click', async (e) => {
      const btn = e.currentTarget;
      btn.disabled = true;
      try {
        const refreshed = await apiGet('/api/obd/status?refresh=1');
        if (refreshed?.poll_result?.ok === false) showToast(refreshed.poll_result.error || 'OBD 갱신 불가', 'warn', 3000);
        else showToast('OBD 빠른 폴링 트리거됨', 'ok');
        if (S.tab !== 'system' || S.systemView !== 'obd' || !host.isConnected) return;
        S.obd = refreshed;
        const pre = host.querySelector('pre');
        if (pre) pre.textContent = JSON.stringify(refreshed || {}, null, 2);
      } catch (err) {
        showToast(err.message, 'danger');
      } finally {
        if (btn.isConnected) btn.disabled = false;
      }
    });
  } catch (e) {
    if (S.tab !== 'system' || S.systemView !== 'obd' || !host.isConnected) return;
    host.innerHTML = `<div class="np-card np-card-pad" style="color:var(--danger);">OBD 조회 실패: ${escapeHtml(e.message)}</div>`;
  }
}

// --- L1 Drilldown: < CAN 분석 · AGY ---
async function renderSystemCanAgy(root) {
  const agy = S.state?.system?.agy_live || {};
  root.innerHTML = `
    <div class="np-subhead"><div class="np-subhead-left"><button type="button" class="np-back-btn" id="btn-sys-back">${icon('chevronLeft', 22)} CAN 분석 · AGY</button></div></div>
    <section class="np-card np-card-pad">
      <h2 style="margin:0 0 10px;font-size:var(--text-base);font-weight:700;">AGY 라이브 튜닝 브릿지</h2>
      <div id="row-agy-en" style="display:flex;justify-content:space-between;align-items:center;margin-bottom:10px;">
        <span style="font-size:var(--text-sm);font-weight:600;">AGY 실시간 연동 활성화</span>
      </div>
      <div style="display:flex;gap:8px;margin-bottom:10px;">
        <input id="agy-url-in" class="np-input mono" type="url" value="${escapeHtml(agy.server_url || '')}" placeholder="http://100.x.x.x:8090">
        <button type="button" id="btn-agy-save" class="np-btn np-btn-primary">저장</button>
      </div>
      <div style="display:flex;gap:8px;flex-wrap:wrap;">
        <button type="button" id="btn-agy-ping" class="np-btn np-btn-sm">AGY 상태 확인</button>
        <button type="button" id="btn-can-st" class="np-btn np-btn-sm">CAN Lab 상태 조회</button>
      </div>
      <pre id="can-agy-out" class="mono" style="margin:12px 0 0;font-size:12px;color:var(--fg-muted);overflow:auto;max-height:300px;"></pre>
    </section>
  `;
  root.querySelector('#btn-sys-back')?.addEventListener('click', () => { S.systemView = null; renderSystemTab(root); });
  const out = root.querySelector('#can-agy-out');
  root.querySelector('#row-agy-en')?.appendChild(createSwitch({
    label: 'AGY 실시간 연동 활성화',
    checked: Boolean(agy.enabled),
    onChange: async (next, btn) => {
      if (btn) btn.disabled = true;
      S.stateEpoch += 1;
      try {
        const r = await apiPost('/api/agy/config', { enabled: next, server_url: root.querySelector('#agy-url-in')?.value?.trim() || '' });
        if (S.state?.system) S.state.system.agy_live = r.config || { ...agy, enabled: next };
        S.stateEpoch += 1;
        if (out && out.isConnected) out.textContent = JSON.stringify(r, null, 2);
        showToast(next ? 'AGY 연동 활성화됨' : 'AGY 연동 비활성화됨', 'ok');
      } catch (e) {
        if (btn?.setChecked) btn.setChecked(!next);
        showToast(e.message, 'danger');
      } finally {
        if (btn && btn.isConnected) btn.disabled = false;
      }
    },
  }));
  root.querySelector('#btn-agy-save')?.addEventListener('click', async () => {
    S.stateEpoch += 1;
    try {
      const r = await apiPost('/api/agy/config', { server_url: root.querySelector('#agy-url-in')?.value?.trim() || '' });
      if (S.state?.system && r.config) S.state.system.agy_live = r.config;
      S.stateEpoch += 1;
      if (out && out.isConnected) out.textContent = JSON.stringify(r, null, 2);
      showToast('AGY 서버 설정 저장됨', 'ok');
    } catch (e) { showToast(e.message, 'danger'); }
  });
  root.querySelector('#btn-agy-ping')?.addEventListener('click', async () => {
    try { out.textContent = JSON.stringify(await apiGet('/api/agy/status'), null, 2); }
    catch (e) { out.textContent = e.message; }
  });
  root.querySelector('#btn-can-st')?.addEventListener('click', async () => {
    try { out.textContent = JSON.stringify(await apiGet('/api/can_lab/status'), null, 2); }
    catch (e) { out.textContent = e.message; }
  });
}

// --- L1 Drilldown: < SSH 키 ---
async function renderSystemSsh(root) {
  root.innerHTML = `
    <div class="np-subhead"><div class="np-subhead-left"><button type="button" class="np-back-btn" id="btn-sys-back">${icon('chevronLeft', 22)} SSH 키</button></div></div>
    <div id="ssh-body">${renderSkeletonCards(1)}</div>
  `;
  root.querySelector('#btn-sys-back')?.addEventListener('click', () => { S.systemView = null; renderSystemTab(root); });
  const host = root.querySelector('#ssh-body');
  try {
    const sshData = await apiGet('/api/ssh_keys');
    if (!host.isConnected) return;
    S.ssh = sshData;
    const sk = S.ssh || {};
    host.innerHTML = `
      <section class="np-card">
        <ul class="np-list">
          <li class="np-row" id="row-ssh-on">
            <div class="np-row-main">
              <div class="np-row-label">SSH 접속 허용</div>
              <div class="np-row-desc">등록된 키 ${sk.key_count || 0}개 ${sk.username ? `(@${escapeHtml(sk.username)})` : ''}</div>
            </div>
          </li>
          <li class="np-row" style="flex-direction:column;align-items:stretch;gap:10px;">
            <div class="np-row-label">GitHub 사용자명으로 공개키 가져오기</div>
            <div style="display:flex;gap:8px;">
              <input id="ssh-user-in" class="np-input" type="text" value="${escapeHtml(sk.username || '')}" placeholder="GitHub username">
              <button type="button" id="btn-ssh-add" class="np-btn np-btn-primary">등록</button>
            </div>
            ${sk.key_count ? '<button type="button" id="btn-ssh-rm" class="np-btn np-btn-danger np-btn-sm">등록된 키 모두 삭제</button>' : ''}
          </li>
        </ul>
      </section>
    `;
    host.querySelector('#row-ssh-on')?.appendChild(createSwitch({
      label: 'SSH 접속 허용',
      checked: Boolean(sk.ssh_enabled),
      onChange: async (next) => {
        try {
          await apiPost('/api/ssh_keys', { action: 'toggle', enabled: next });
          showToast(next ? 'SSH 활성화됨' : 'SSH 비활성화됨', 'ok');
        } catch (err) {
          showToast(err.message, 'danger');
          if (S.tab === 'system' && S.systemView === 'ssh' && host.isConnected) renderSystemSsh(root);
        }
      },
    }));
    host.querySelector('#btn-ssh-add')?.addEventListener('click', async () => {
      const uname = host.querySelector('#ssh-user-in').value.trim();
      if (!uname) { showToast('GitHub 사용자명을 입력하세요.', 'warn'); return; }
      try {
        await apiPost('/api/ssh_keys', { action: 'add', username: uname });
        showToast(`@${uname} SSH 키를 등록했습니다.`, 'ok');
        if (S.tab === 'system' && S.systemView === 'ssh' && host.isConnected) renderSystemSsh(root);
      } catch (e) { showToast(e.message, 'danger'); }
    });
    host.querySelector('#btn-ssh-rm')?.addEventListener('click', async () => {
      const ok = await confirmAction({ title: 'SSH 키 삭제', message: '등록된 SSH 공개키를 모두 삭제하시겠습니까?', confirmLabel: '삭제', danger: true });
      if (!ok) return;
      try {
        await apiPost('/api/ssh_keys', { action: 'remove' });
        showToast('SSH 키가 삭제되었습니다.', 'ok');
        if (S.tab === 'system' && S.systemView === 'ssh' && host.isConnected) renderSystemSsh(root);
      } catch (e) { showToast(e.message, 'danger'); }
    });
  } catch (e) {
    if (!host.isConnected) return;
    host.innerHTML = `<div class="np-card np-card-pad" style="color:var(--danger);">${escapeHtml(e.message)}</div>`;
  }
}

// ============================================================================
// TAB 5: 터미널 (Terminal — In-place Line Append, Zero Input Focus Loss!)
// ============================================================================
function patchTerminalEntries(st) {
  const out = document.getElementById('term-out');
  if (!out || !st) return;
  const entries = Array.isArray(st.entries) ? st.entries : [];
  if (!entries.length) {
    out.innerHTML = '';
    S.termLastSeq = 0;
  } else {
    const firstSeq = Number(entries[0]?.seq ?? 1);
    const lastSeq = Number(entries[entries.length - 1]?.seq ?? entries.length);
    if (lastSeq !== S.termLastSeq) {
      const fullReset = (
        S.termLastSeq === 0
        || lastSeq < S.termLastSeq
        || firstSeq > S.termLastSeq + 1
        || entries.length < out.childElementCount
      );
      const frag = document.createDocumentFragment();
      if (fullReset) {
        out.innerHTML = '';
        entries.forEach((e) => {
          const div = document.createElement('div');
          div.className = 'np-term-line';
          div.dataset.kind = e.kind || 'out';
          div.textContent = e.text ?? '';
          frag.appendChild(div);
        });
      } else {
        entries.forEach((e, idx) => {
          const seq = Number(e?.seq ?? (idx + 1));
          if (seq <= S.termLastSeq) return;
          const div = document.createElement('div');
          div.className = 'np-term-line';
          div.dataset.kind = e.kind || 'out';
          div.textContent = e.text ?? '';
          frag.appendChild(div);
        });
      }
      out.appendChild(frag);
      while (out.childElementCount > entries.length) {
        out.removeChild(out.firstChild);
      }
      out.scrollTop = out.scrollHeight;
      S.termLastSeq = lastSeq;
    }
  }
  const guard = document.getElementById('term-onroad-guard');
  if (guard) guard.hidden = !st.is_onroad;
}

function renderTerminalTab(root) {
  S.termLastSeq = 0;
  const quickCmds = ['help', 'status', 'disk', 'obd', 'logs', 'git'];
  root.innerHTML = `
    <h1 class="np-page-title">터미널</h1>
    <div id="term-onroad-guard" class="np-banner" hidden>
      <span>주행 중(Onroad)에는 읽기 전용 npilot 명령만 실행할 수 있습니다.</span>
    </div>
    <div class="np-chips">
      ${quickCmds.map((c) => `<button type="button" class="np-chip mono" data-tcmd="${c}">npilot ${c}</button>`).join('')}
      <button type="button" class="np-chip" id="btn-term-tmux">tmux 화면</button>
      <button type="button" class="np-chip" id="btn-term-int">중단 (Ctrl+C)</button>
      <button type="button" class="np-chip" id="btn-term-clr">지우기</button>
    </div>
    <div class="np-term-shell">
      <div id="term-out" class="np-term-out" role="log" aria-live="off" aria-label="터미널 출력"></div>
      <form id="term-form" class="np-term-bar">
        <input id="term-in" class="np-term-input" type="text" placeholder="명령 입력 (예: npilot status)" autocomplete="off" spellcheck="false" aria-label="터미널 명령 입력">
        <button type="submit" class="np-btn np-btn-primary">실행</button>
      </form>
    </div>
  `;

  const inp = root.querySelector('#term-in');
  const syncTerm = async () => {
    try {
      const st = await apiGet('/api/terminal/state');
      S.term = st;
      patchTerminalEntries(st);
    } catch {}
  };

  root.querySelector('#term-form')?.addEventListener('submit', async (e) => {
    e.preventDefault();
    const cmd = inp.value.trim();
    if (!cmd) return;
    S.termHistory.unshift(cmd);
    S.termHistIdx = -1;
    inp.value = '';
    try {
      await apiPost('/api/terminal/exec', { command: cmd });
    } catch (err) {
      showToast(err.message, 'warn', 2800);
    }
    await syncTerm();
    inp.focus();
  });

  inp?.addEventListener('keydown', (e) => {
    if (e.key === 'ArrowUp' && S.termHistory.length) {
      e.preventDefault();
      S.termHistIdx = Math.min(S.termHistory.length - 1, S.termHistIdx + 1);
      inp.value = S.termHistory[S.termHistIdx];
    } else if (e.key === 'ArrowDown') {
      e.preventDefault();
      S.termHistIdx = Math.max(-1, S.termHistIdx - 1);
      inp.value = S.termHistIdx >= 0 ? S.termHistory[S.termHistIdx] : '';
    } else if (e.ctrlKey && e.key.toLowerCase() === 'c') {
      apiPost('/api/terminal/interrupt', {}).then(syncTerm).catch(() => {});
    }
  });

  root.querySelectorAll('[data-tcmd]').forEach((b) => {
    b.addEventListener('click', async () => {
      try {
        await apiPost('/api/terminal/command', { command: b.dataset.tcmd, args: [] });
        await syncTerm();
      } catch (err) { showToast(err.message, 'warn'); }
    });
  });
  root.querySelector('#btn-term-tmux')?.addEventListener('click', async () => {
    await apiPost('/api/terminal/tmux', { session: 'comma' }).catch(() => {});
    await syncTerm();
  });
  root.querySelector('#btn-term-int')?.addEventListener('click', async () => {
    await apiPost('/api/terminal/interrupt', {}).catch(() => {});
    await syncTerm();
  });
  root.querySelector('#btn-term-clr')?.addEventListener('click', async () => {
    await apiPost('/api/terminal/clear', {}).catch(() => {});
    await syncTerm();
  });

  syncTerm();
}
window.renderTerminalTab = renderTerminalTab;

// ============================================================================
// Main View Router & Live Polling Registration
// ============================================================================
function configurePollsForCurrentTab() {
  poll.stopAllExcept(new Set(['state']));
  if (S.tab === 'drive' && S.driveSub === 'hud') {
    poll.register('hud', async () => {
      if (hasPendingHudSave()) return;
      const ep = S.hudEpoch;
      const fresh = await apiGet('/api/hud');
      if (S.hudEpoch !== ep || hasPendingHudSave()) return;
      S.hud = fresh;
      patchHudLiveMetrics();
      if (!S.hudLiveStream) refreshHudPreviewImage();
    }, 1800);
  } else if (S.tab === 'drive' && S.driveSub === 'battery') {
    poll.register('battery', async () => {
      S.battery = await apiGet('/api/battery');
      patchBatteryLive();
      updateTopbarStatus();
    }, 1500);
  } else if (S.tab === 'terminal') {
    poll.register('terminal', async () => {
      const st = await apiGet('/api/terminal/state');
      S.term = st;
      patchTerminalEntries(st);
    }, 900);
  }
}

function renderCurrentView() {
  detachHudStreamImg();
  S.hudBrightnessDragging = false;
  renderNav();
  renderDriveSubBar();
  const root = document.getElementById('view-root');
  if (!root) return;

  if (!S.state) {
    root.innerHTML = renderSkeletonCards(3);
    return;
  }

  if (S.tab === 'drive') {
    if (S.driveSub === 'hud') renderDriveHud(root);
    else if (S.driveSub === 'battery') renderDriveBattery(root);
    else renderDriveLive(root);
  } else if (S.tab === 'logs') {
    renderLogsTab(root);
  } else if (S.tab === 'settings') {
    renderSettingsTab(root);
  } else if (S.tab === 'system') {
    renderSystemTab(root);
  } else if (S.tab === 'terminal') {
    renderTerminalTab(root);
  }
  configurePollsForCurrentTab();
}

// ============================================================================
// Bootstrap
// ============================================================================
function applyInitialUrlParams() {
  try {
    const qp = new URLSearchParams(window.location.search);
    const th = qp.get('theme');
    if (th === 'light' || th === 'dark' || th === 'auto') applyTheme(th);
    const tab = qp.get('tab');
    if (tab && NAV_TABS.some((t) => t.id === tab)) S.tab = tab;
    const sub = qp.get('sub');
    if (sub) {
      if (S.tab === 'drive') S.driveSub = sub;
      else if (S.tab === 'logs') S.logsSub = sub;
      else if (S.tab === 'system') S.systemView = sub;
    }
    const cat = qp.get('cat');
    if (cat && S.tab === 'settings') S.settingsCat = cat;
  } catch {}
}

async function boot() {
  applyInitialUrlParams();
  document.getElementById('brand-logo').innerHTML = brandEmblemSvg();
  document.getElementById('icon-bell').innerHTML = icon('bell', 20);
  document.getElementById('icon-search').innerHTML = icon('search', 20);
  document.getElementById('icon-more').innerHTML = icon('more', 20);

  document.getElementById('btn-bell')?.addEventListener('click', (e) => { e.stopPropagation(); toggleBellPopover(); });
  document.getElementById('btn-more')?.addEventListener('click', (e) => { e.stopPropagation(); toggleMorePopover(); });
  document.getElementById('btn-search')?.addEventListener('click', () => { closePopovers(); openCommandPalette(buildSearchItems()); });
  document.getElementById('btn-low-disk-open')?.addEventListener('click', () => { S.tab = 'system'; S.systemView = 'storage'; renderCurrentView(); });
  document.getElementById('btn-retry-conn')?.addEventListener('click', () => initialFetch());

  document.addEventListener('click', (e) => {
    const pb = document.getElementById('popover-bell');
    const pm = document.getElementById('popover-more');
    if (pb && !pb.hidden && !pb.contains(e.target)) pb.hidden = true;
    if (pm && !pm.hidden && !pm.contains(e.target)) pm.hidden = true;
  });

  document.addEventListener('keydown', (e) => {
    if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'k') {
      e.preventDefault();
      closePopovers();
      openCommandPalette(buildSearchItems());
    } else if (e.key === 'Escape') {
      closePopovers();
    }
  });

  renderNav();
  document.getElementById('view-root').innerHTML = renderSkeletonCards(3);

  await initialFetch();

  // Global background state poll (in-place topbar update ONLY — never re-renders active form!)
  poll.register('state', async () => {
    if (hasPendingStateSave()) return;
    const epoch = S.stateEpoch;
    const fresh = await apiGet('/api/state');
    if (S.stateEpoch !== epoch || hasPendingStateSave()) return;
    const wasBootOffline = !S.state;
    S.state = fresh;
    if (wasBootOffline) {
      const hudEp = S.hudEpoch;
      const [hud, battery] = await Promise.all([
        apiGet('/api/hud').catch(() => null),
        apiGet('/api/battery').catch(() => null),
      ]);
      if (hud && S.hudEpoch === hudEp && !hasPendingHudSave()) S.hud = hud;
      if (battery) S.battery = battery;
      updateTopbarStatus();
      renderCurrentView();
      return;
    }
    updateTopbarStatus();
    patchDashcamAndSccLive();
    if (S.tab === 'drive' && S.driveSub === 'live') {
      const dev = S.state?.device || {};
      const health = S.state?.system?.health || {};
      const setT = (id, v) => { const n = document.getElementById(id); if (n) n.textContent = v; };
      setT('lv-spd', `${Math.round(dev.v_kph || 0)} km/h`);
      setT('lv-gear', `${dev.gear || 'P'} · ${dev.engaged ? 'ON' : 'OFF'}`);
      setT('lv-temp', `${(health.cpu_temp_c ?? health.max_temp_c) ?? '—'}°C`);
      setT('lv-mem', `${(health.mem?.used_pct ?? health.mem_used_pct) ?? '—'}%`);
    }
  }, 5000);

  if ('serviceWorker' in navigator) {
    navigator.serviceWorker.register('/sw.js').catch(() => {});
  }
}

let _initialFetching = false;
async function initialFetch() {
  if (_initialFetching) return;
  _initialFetching = true;
  const ep = S.stateEpoch;
  const hudEp = S.hudEpoch;
  try {
    const [state, hud, battery] = await Promise.all([
      apiGet('/api/state'),
      apiGet('/api/hud').catch(() => null),
      apiGet('/api/battery').catch(() => null),
    ]);
    const stillBootOffline = !S.state;
    const stateApplied = stillBootOffline || (S.stateEpoch === ep && !hasPendingStateSave());
    if (stateApplied) S.state = state;
    if (hud && S.hudEpoch === hudEp && !hasPendingHudSave()) S.hud = hud;
    if (battery) S.battery = battery;
    if (typeof poll._setOnline === 'function') poll._setOnline(true);
    if (poll.jobs) {
      poll.jobs.forEach((job) => {
        if (job.active) {
          job.fails = 0;
          if (!job.running && typeof poll._schedule === 'function') {
            poll._schedule(job, job.intervalMs);
          }
        }
      });
    }
    updateTopbarStatus();
    if (stillBootOffline || (stateApplied && S.hudEpoch === hudEp && !hasPendingStateSave() && !hasPendingHudSave() && !S.hudBrightnessDragging)) {
      renderCurrentView();
    }
  } catch (e) {
    if (S.state !== null) {
      showToast(`재연결 실패: ${e.message}`, 'danger', 3000);
      return;
    }
    const root = document.getElementById('view-root');
    if (root) {
      root.innerHTML = `
        <section class="np-card np-card-pad" style="text-align:center;">
          <h2 style="margin:0 0 8px;">장치에 연결할 수 없습니다</h2>
          <p style="margin:0 0 14px;color:var(--fg-muted);font-size:var(--text-sm);">${escapeHtml(e.message)}</p>
          <div style="display:flex;justify-content:center;gap:10px;">
            <button type="button" id="btn-boot-retry" class="np-btn np-btn-primary">다시 시도</button>
            <a class="np-btn" href="/recovery">복구 콘솔</a>
          </div>
        </section>`;
      root.querySelector('#btn-boot-retry')?.addEventListener('click', initialFetch);
    }
  } finally {
    _initialFetching = false;
  }
}

boot();
