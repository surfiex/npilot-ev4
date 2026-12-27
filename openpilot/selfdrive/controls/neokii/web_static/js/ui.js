// nPilot EV4 Control Center — Reusable Accessible UI Primitives & PollManager
import { icon } from './icons.js';

export function escapeHtml(str) {
  return String(str ?? '')
    .replaceAll('&', '&amp;')
    .replaceAll('<', '&lt;')
    .replaceAll('>', '&gt;')
    .replaceAll('"', '&quot;')
    .replaceAll("'", '&#39;');
}

export function fmtNum(val, step = 1) {
  const n = Number(val);
  if (!Number.isFinite(n)) return '—';
  const s = String(step ?? 1);
  const dec = s.includes('.') ? Math.min(4, s.split('.')[1].length) : 0;
  return dec > 0 ? n.toFixed(dec) : String(Math.round(n));
}

export function clampStep(val, min, max, step = 1) {
  let n = Number(val);
  if (!Number.isFinite(n)) n = min;
  if (Number.isFinite(min)) n = Math.max(min, n);
  if (Number.isFinite(max)) n = Math.min(max, n);
  const s = String(step ?? 1);
  const dec = s.includes('.') ? Math.min(4, s.split('.')[1].length) : 0;
  return Number(n.toFixed(dec));
}

// --- API Helpers with Consistent Error Handling ---
export async function apiGet(url, timeoutMs = 10000) {
  const ctrl = new AbortController();
  const tid = setTimeout(() => ctrl.abort(), timeoutMs);
  try {
    const resp = await fetch(url, { cache: 'no-store', signal: ctrl.signal });
    const text = await resp.text();
    let data = {};
    try { data = text ? JSON.parse(text) : {}; } catch { data = { raw: text }; }
    if (!resp.ok) {
      const err = new Error(data.error || `HTTP ${resp.status}`);
      err.status = resp.status;
      err.payload = data;
      throw err;
    }
    return data;
  } finally {
    clearTimeout(tid);
  }
}

export async function apiPost(url, body = {}, timeoutMs = 15000) {
  const ctrl = new AbortController();
  const tid = setTimeout(() => ctrl.abort(), timeoutMs);
  try {
    const resp = await fetch(url, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body),
      signal: ctrl.signal,
    });
    const text = await resp.text();
    let data = {};
    try { data = text ? JSON.parse(text) : {}; } catch { data = { raw: text }; }
    if (!resp.ok) {
      const err = new Error(data.error || `HTTP ${resp.status}`);
      err.status = resp.status;
      err.payload = data;
      throw err;
    }
    return data;
  } finally {
    clearTimeout(tid);
  }
}

// --- Toast Notification (aria-live="polite") ---
let _toastTimer = null;
export function showToast(msg, kind = 'info', durationMs = 2600) {
  const node = document.getElementById('toast');
  if (!node) return;
  node.textContent = String(msg || '');
  node.dataset.kind = kind;
  node.classList.add('show');
  if (_toastTimer) clearTimeout(_toastTimer);
  _toastTimer = setTimeout(() => node.classList.remove('show'), durationMs);
}

// --- Native <dialog> Modal Host (Focus-trapped, ESC-closable, backdrop-closable) ---
export function openDialog({ title, bodyHtml, bodyEl, footerButtons = [], onClose = null, onMount = null }) {
  const dlg = document.getElementById('np-dialog');
  if (!dlg) return { close: () => {} };
  if (dlg.open) dlg.close();

  dlg.innerHTML = `
    <div class="np-dialog-head">
      <h2 class="np-dialog-title">${escapeHtml(title)}</h2>
      <button type="button" class="np-icon-btn" data-dlg-close aria-label="닫기">${icon('close', 20)}</button>
    </div>
    <div class="np-dialog-body" id="np-dialog-body"></div>
    ${footerButtons.length ? '<div class="np-dialog-foot" id="np-dialog-foot"></div>' : ''}
  `;

  const bodyHost = dlg.querySelector('#np-dialog-body');
  if (bodyEl) bodyHost.appendChild(bodyEl);
  else if (bodyHtml) bodyHost.innerHTML = bodyHtml;

  const footHost = dlg.querySelector('#np-dialog-foot');
  const close = (result = null) => {
    if (dlg.open) dlg.close(result == null ? '' : String(result));
  };

  if (footHost) {
    footerButtons.forEach((btnSpec) => {
      const b = document.createElement('button');
      b.type = 'button';
      b.className = `np-btn ${btnSpec.variant ? `np-btn-${btnSpec.variant}` : ''}`;
      b.textContent = btnSpec.label;
      if (btnSpec.id) b.id = btnSpec.id;
      if (btnSpec.disabled) b.disabled = true;
      b.addEventListener('click', async () => {
        if (btnSpec.onClick) {
          const keep = await btnSpec.onClick({ dlg, close, button: b });
          if (keep === false) return;
        }
        close(btnSpec.value ?? btnSpec.label);
      });
      footHost.appendChild(b);
    });
  }

  dlg.querySelector('[data-dlg-close]')?.addEventListener('click', () => close(null));
  const onBackdrop = (ev) => {
    if (ev.target === dlg) close(null);
  };
  dlg.addEventListener('click', onBackdrop);
  const cleanup = () => {
    dlg.removeEventListener('click', onBackdrop);
    dlg.removeEventListener('close', cleanup);
    if (onClose) onClose(dlg.returnValue);
  };
  dlg.addEventListener('close', cleanup);

  dlg.showModal();
  if (onMount) onMount({ dlg, bodyHost, footHost, close });
  return { dlg, close };
}

export function confirmAction({
  title,
  message,
  confirmLabel = '확인',
  cancelLabel = '취소',
  danger = false,
  typedPhrase = '',
}) {
  return new Promise((resolve) => {
    let resolved = false;
    const done = (v) => {
      if (!resolved) {
        resolved = true;
        resolve(v);
      }
    };
    const wrap = document.createElement('div');
    const p = document.createElement('p');
    p.style.margin = '0 0 12px';
    p.style.lineHeight = '1.55';
    p.style.color = 'var(--fg-muted)';
    p.textContent = message;
    wrap.appendChild(p);

    let phraseInput = null;
    if (typedPhrase) {
      const lbl = document.createElement('label');
      lbl.style.display = 'block';
      lbl.style.fontSize = 'var(--text-sm)';
      lbl.style.marginBottom = '6px';
      lbl.innerHTML = `계속하려면 <strong class="mono">${escapeHtml(typedPhrase)}</strong> 를 입력하세요`;
      phraseInput = document.createElement('input');
      phraseInput.type = 'text';
      phraseInput.className = 'np-input mono';
      phraseInput.placeholder = typedPhrase;
      phraseInput.autocomplete = 'off';
      wrap.appendChild(lbl);
      wrap.appendChild(phraseInput);
    }

    openDialog({
      title,
      bodyEl: wrap,
      footerButtons: [
        { label: cancelLabel, onClick: () => { done(false); } },
        {
          id: 'np-confirm-ok',
          label: confirmLabel,
          variant: danger ? 'danger-solid' : 'primary',
          disabled: Boolean(typedPhrase),
          onClick: () => { done(true); },
        },
      ],
      onClose: () => done(false),
      onMount: ({ dlg }) => {
        if (phraseInput) {
          const okBtn = dlg.querySelector('#np-confirm-ok');
          phraseInput.addEventListener('input', () => {
            if (okBtn) okBtn.disabled = phraseInput.value.trim() !== typedPhrase;
          });
          phraseInput.focus();
        }
      },
    });
  });
}

// --- Direct Numeric Input Dialog for NumberField ---
export function openNumericInputDialog({ label, value, min, max, step = 1, unit = '', defaultVal = null, onApply }) {
  const wrap = document.createElement('div');
  const rangeStr = `${fmtNum(min, step)} ~ ${fmtNum(max, step)}${unit ? ' ' + unit : ''}`;
  wrap.innerHTML = `
    <div style="font-size:var(--text-sm);color:var(--fg-muted);margin-bottom:10px;">
      허용 범위: <strong class="mono">${escapeHtml(rangeStr)}</strong>
      ${defaultVal != null ? ` · 기본값 <strong class="mono">${escapeHtml(fmtNum(defaultVal, step))}</strong>` : ''}
    </div>
    <input id="np-num-dlg-in" class="np-input mono" type="number" inputmode="decimal"
           step="any" value="${escapeHtml(fmtNum(value, step))}" aria-label="${escapeHtml(label)} 값 입력">
  `;
  openDialog({
    title: label,
    bodyEl: wrap,
    footerButtons: [
      ...(defaultVal != null ? [{
        label: '기본값',
        onClick: ({ dlg }) => {
          const inp = dlg.querySelector('#np-num-dlg-in');
          if (inp) inp.value = fmtNum(defaultVal, step);
          return false;
        },
      }] : []),
      { label: '취소' },
      {
        label: '적용',
        variant: 'primary',
        onClick: ({ dlg }) => {
          const inp = dlg.querySelector('#np-num-dlg-in');
          const raw = parseFloat(inp ? inp.value : String(value));
          if (!Number.isFinite(raw)) {
            showToast('유효한 숫자를 입력하세요.', 'warn');
            return false;
          }
          const next = clampStep(raw, min, max, step);
          onApply(next);
        },
      },
    ],
    onMount: ({ dlg }) => {
      const inp = dlg.querySelector('#np-num-dlg-in');
      if (inp) {
        inp.focus();
        inp.select();
        inp.addEventListener('keydown', (e) => {
          if (e.key === 'Enter') {
            e.preventDefault();
            dlg.querySelector('.np-btn-primary')?.click();
          }
        });
      }
    },
  });
}

// --- Tactile NumberField Builder (- [tap-to-edit] + and single 44px x1/x5/x10 toggle) ---
export function createNumberField({ label, value, min, max, step = 1, unit = '', defaultVal = null, disabled = false, onChange }) {
  let current = Number(value);
  let mult = 1;
  const root = document.createElement('div');
  root.className = 'np-numfield';

  const stepper = document.createElement('div');
  stepper.className = 'np-num-stepper';

  const btnDec = document.createElement('button');
  btnDec.type = 'button';
  btnDec.className = 'np-num-btn';
  btnDec.setAttribute('aria-label', `${label} 감소`);
  btnDec.textContent = '−';
  btnDec.disabled = disabled;

  const btnVal = document.createElement('button');
  btnVal.type = 'button';
  btnVal.className = 'np-num-val';
  btnVal.title = '탭하여 직접 숫자 입력';
  btnVal.disabled = disabled;

  const btnInc = document.createElement('button');
  btnInc.type = 'button';
  btnInc.className = 'np-num-btn';
  btnInc.setAttribute('aria-label', `${label} 증가`);
  btnInc.textContent = '+';
  btnInc.disabled = disabled;

  const btnMult = document.createElement('button');
  btnMult.type = 'button';
  btnMult.className = 'np-num-mult';
  btnMult.textContent = '×1';
  btnMult.dataset.mult = '1';
  btnMult.setAttribute('aria-label', `${label} 증감 배율 변경`);
  btnMult.disabled = disabled;

  const updateView = (v) => {
    current = Number(v);
    btnVal.textContent = `${fmtNum(current, step)}${unit ? '' : ''}`;
    btnDec.disabled = disabled || (Number.isFinite(min) && current <= min);
    btnInc.disabled = disabled || (Number.isFinite(max) && current >= max);
  };
  updateView(current);

  const commit = (next) => {
    const clamped = clampStep(next, min, max, step);
    if (clamped === current) return;
    updateView(clamped);
    onChange(clamped);
  };

  btnDec.addEventListener('click', () => commit(current - step * mult));
  btnInc.addEventListener('click', () => commit(current + step * mult));
  btnMult.addEventListener('click', () => {
    mult = mult === 1 ? 5 : (mult === 5 ? 10 : 1);
    btnMult.textContent = `×${mult}`;
    btnMult.dataset.mult = String(mult);
  });
  btnVal.addEventListener('click', () => {
    openNumericInputDialog({
      label,
      value: current,
      min,
      max,
      step,
      unit,
      defaultVal,
      onApply: (v) => commit(v),
    });
  });

  stepper.append(btnDec, btnVal, btnInc);
  root.append(stepper, btnMult);
  root.setValue = updateView;
  return root;
}

// --- Accessible Switch Builder ---
export function createSwitch({ label, checked, disabled = false, onChange }) {
  const btn = document.createElement('button');
  btn.type = 'button';
  btn.role = 'switch';
  btn.className = 'np-switch';
  btn.setAttribute('aria-label', label);
  btn.setAttribute('aria-checked', checked ? 'true' : 'false');
  btn.disabled = disabled;
  btn.addEventListener('click', () => {
    const next = btn.getAttribute('aria-checked') !== 'true';
    btn.setAttribute('aria-checked', next ? 'true' : 'false');
    onChange(next, btn);
  });
  btn.setChecked = (v) => btn.setAttribute('aria-checked', v ? 'true' : 'false');
  return btn;
}

// --- Centralized PollManager (visibilitychange pause + offline exponential backoff) ---
export class PollManager {
  constructor({ onOnlineChange = null } = {}) {
    this.jobs = new Map();
    this.onOnlineChange = onOnlineChange;
    this.isOnline = true;
    document.addEventListener('visibilitychange', () => {
      if (!document.hidden) {
        this.jobs.forEach((job) => {
          if (job.active) this._schedule(job, 120);
        });
      }
    });
  }

  register(name, fn, intervalMs) {
    this.stop(name);
    const job = { name, fn, intervalMs, timer: null, active: true, fails: 0, running: false };
    this.jobs.set(name, job);
    this._schedule(job, intervalMs);
  }

  stop(name) {
    const job = this.jobs.get(name);
    if (job) {
      job.active = false;
      if (job.timer) clearTimeout(job.timer);
      this.jobs.delete(name);
    }
  }

  stopAllExcept(keepSet = new Set()) {
    for (const name of [...this.jobs.keys()]) {
      if (!keepSet.has(name)) this.stop(name);
    }
  }

  _setOnline(ok) {
    if (this.isOnline !== ok) {
      this.isOnline = ok;
      if (this.onOnlineChange) this.onOnlineChange(ok);
    }
  }

  _schedule(job, delayMs) {
    if (!job.active) return;
    if (job.timer) clearTimeout(job.timer);
    job.timer = setTimeout(async () => {
      if (!job.active) return;
      if (document.hidden) {
        this._schedule(job, job.intervalMs);
        return;
      }
      if (job.running) {
        this._schedule(job, job.intervalMs);
        return;
      }
      job.running = true;
      try {
        await job.fn();
        job.fails = 0;
        this._setOnline(true);
      } catch {
        job.fails = Math.min(5, job.fails + 1);
        if (job.fails >= 2) this._setOnline(false);
      } finally {
        job.running = false;
        if (job.active) {
          const backoff = job.fails > 0 ? Math.min(30000, job.intervalMs * Math.pow(1.8, job.fails)) : job.intervalMs;
          this._schedule(job, backoff);
        }
      }
    }, delayMs);
  }
}

// --- Local Storage Store (Favorites, History for Undo, Profiles) ---
const LS_FAVS = 'npilot_favs_v2';
const LS_HIST = 'npilot_hist_v2';
const LS_PROFILES = 'npilot_profiles_v2';

function _readJson(key, fallback) {
  try {
    const raw = localStorage.getItem(key);
    return raw ? JSON.parse(raw) : fallback;
  } catch {
    return fallback;
  }
}
function _writeJson(key, val) {
  try { localStorage.setItem(key, JSON.stringify(val)); } catch {}
}

export const LocalStore = {
  getFavorites() {
    return new Set(_readJson(LS_FAVS, []));
  },
  toggleFavorite(id) {
    const set = this.getFavorites();
    if (set.has(id)) set.delete(id);
    else set.add(id);
    _writeJson(LS_FAVS, [...set]);
    return set.has(id);
  },
  getHistory(id = null) {
    const all = _readJson(LS_HIST, []);
    return id ? all.filter((x) => x.id === id) : all;
  },
  pushHistory({ id, label, before, after, kind, group, key }) {
    const all = _readJson(LS_HIST, []);
    all.unshift({ id, label, before, after, kind, group, key, ts: Date.now() });
    _writeJson(LS_HIST, all.slice(0, 80));
  },
  getProfiles() {
    return _readJson(LS_PROFILES, []);
  },
  saveProfile(name, ntuneSnapshot) {
    const list = this.getProfiles().filter((p) => p.name !== name);
    list.unshift({ name, ntune: ntuneSnapshot, ts: Date.now() });
    _writeJson(LS_PROFILES, list.slice(0, 20));
    return list;
  },
  deleteProfile(name) {
    const list = this.getProfiles().filter((p) => p.name !== name);
    _writeJson(LS_PROFILES, list);
    return list;
  },
};

// --- Command Palette (Ctrl/Cmd + K) ---
export function openCommandPalette(items) {
  const wrap = document.createElement('div');
  wrap.innerHTML = `
    <input id="np-cmd-in" class="np-input" type="search" placeholder="설정, 탭, 명령 검색 (예: 커브, 업데이트, 재부팅)..." autocomplete="off">
    <ul id="np-cmd-list" class="np-cmd-list" role="listbox"></ul>
  `;
  let activeIdx = 0;
  let filtered = items.slice(0, 30);

  openDialog({
    title: '빠른 검색 (Ctrl+K)',
    bodyEl: wrap,
    onMount: ({ dlg, close }) => {
      const inp = dlg.querySelector('#np-cmd-in');
      const ul = dlg.querySelector('#np-cmd-list');
      const renderList = () => {
        if (!filtered.length) {
          ul.innerHTML = '<li style="padding:18px;text-align:center;color:var(--fg-muted);font-size:var(--text-sm);">일치하는 항목이 없습니다.</li>';
          return;
        }
        ul.innerHTML = filtered.map((it, i) => `
          <li>
            <button type="button" class="np-cmd-item" role="option" data-idx="${i}" aria-selected="${i === activeIdx ? 'true' : 'false'}">
              <span>
                <strong style="display:block;font-size:var(--text-sm);">${escapeHtml(it.title)}</strong>
                ${it.sub ? `<span style="font-size:var(--text-xs);color:var(--fg-muted);">${escapeHtml(it.sub)}</span>` : ''}
              </span>
              <span class="np-badge">${escapeHtml(it.tag || '')}</span>
            </button>
          </li>
        `).join('');
        ul.querySelectorAll('.np-cmd-item').forEach((btn) => {
          btn.addEventListener('click', () => {
            const idx = Number(btn.dataset.idx);
            const chosen = filtered[idx];
            close('pick');
            if (chosen && chosen.action) chosen.action();
          });
        });
      };

      inp.addEventListener('input', () => {
        const q = inp.value.trim().toLowerCase();
        filtered = q
          ? items.filter((it) => `${it.title} ${it.sub || ''} ${it.keywords || ''}`.toLowerCase().includes(q)).slice(0, 30)
          : items.slice(0, 30);
        activeIdx = 0;
        renderList();
      });

      inp.addEventListener('keydown', (e) => {
        if (e.key === 'ArrowDown') {
          e.preventDefault();
          activeIdx = Math.min(filtered.length - 1, activeIdx + 1);
          renderList();
        } else if (e.key === 'ArrowUp') {
          e.preventDefault();
          activeIdx = Math.max(0, activeIdx - 1);
          renderList();
        } else if (e.key === 'Enter' && filtered[activeIdx]) {
          e.preventDefault();
          const chosen = filtered[activeIdx];
          close('pick');
          if (chosen.action) chosen.action();
        }
      });
      renderList();
      inp.focus();
    },
  });
}

export function renderSkeletonCards(count = 3) {
  return Array.from({ length: count }).map(() => `
    <div class="np-card np-card-pad" aria-busy="true">
      <div class="np-skel" style="width:38%;height:18px;margin-bottom:12px;"></div>
      <div class="np-skel" style="width:82%;margin-bottom:8px;"></div>
      <div class="np-skel" style="width:64%;"></div>
    </div>
  `).join('');
}
