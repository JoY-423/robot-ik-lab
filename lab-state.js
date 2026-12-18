/* Cross-workbench state serialization, theme persistence, and handoff helpers. */
const LabState = (() => {
  const THEME_KEY = 'robolab-theme-v1';
  const STORAGE_KEY = 'robolab-shared-arm-v1';

  function encodePayload(data) {
    const json = JSON.stringify(data);
    if (typeof btoa === 'function') {
      const bytes = new TextEncoder().encode(json);
      let binary = '';
      bytes.forEach(b => { binary += String.fromCharCode(b); });
      return btoa(binary).replace(/\+/g, '-').replace(/\//g, '_').replace(/=+$/, '');
    }
    return Buffer.from(json, 'utf8').toString('base64url');
  }

  function decodePayload(token) {
    if (!token || typeof token !== 'string') return null;
    try {
      let json;
      if (typeof atob === 'function') {
        const padded = token.replace(/-/g, '+').replace(/_/g, '/') + '==='.slice((token.length + 3) % 4);
        const binary = atob(padded);
        const bytes = Uint8Array.from(binary, ch => ch.charCodeAt(0));
        json = new TextDecoder().decode(bytes);
      } else {
        json = Buffer.from(token, 'base64url').toString('utf8');
      }
      return JSON.parse(json);
    } catch {
      return null;
    }
  }

  function buildHandoffUrl(targetPage, payload) {
    const encoded = encodePayload(payload);
    return `${targetPage}#arm=${encoded}`;
  }

  function readHashPayload(hashString) {
    const raw = hashString ?? (typeof location !== 'undefined' ? location.hash : '');
    const match = raw.match(/#(?:.*&)?arm=([A-Za-z0-9_-]+)/);
    const arm = match ? decodePayload(match[1]) : null;
    if (!Array.isArray(arm?.lengths) || !arm.lengths.length || !arm.lengths.every(Number.isFinite)
        || !Array.isArray(arm.axes) || arm.axes.length !== arm.lengths.length
        || !arm.axes.every(axis => ['X', 'Y', 'Z'].includes(axis))
        || (arm.linkAxes !== undefined && (!Array.isArray(arm.linkAxes)
          || arm.linkAxes.length !== arm.lengths.length
          || !arm.linkAxes.every(axis => ['X', 'Y', 'Z'].includes(axis))))
        || !Array.isArray(arm.anglesDeg) || arm.anglesDeg.length !== arm.lengths.length
        || !arm.anglesDeg.every(Number.isFinite)) return null;
    return arm;
  }

  function saveSharedArm(payload) {
    try {
      if (typeof localStorage !== 'undefined') {
        localStorage.setItem(STORAGE_KEY, JSON.stringify(payload));
      }
    } catch { /* ignore storage quota errors */ }
  }

  function loadSharedArm() {
    try {
      if (typeof localStorage !== 'undefined') {
        const raw = localStorage.getItem(STORAGE_KEY);
        return raw ? JSON.parse(raw) : null;
      }
    } catch { /* ignore */ }
    return null;
  }

  function getTheme() {
    try {
      if (typeof localStorage !== 'undefined') {
        const saved = localStorage.getItem(THEME_KEY);
        if (saved === 'light' || saved === 'dark') return saved;
      }
    } catch { /* ignore */ }
    return 'dark';
  }

  function applyTheme(theme) {
    const resolved = theme === 'light' ? 'light' : 'dark';
    if (typeof document !== 'undefined') {
      document.documentElement.dataset.theme = resolved;
      const meta = document.querySelector('meta[name="theme-color"]');
      if (meta) meta.setAttribute('content', resolved === 'light' ? '#f4f7fa' : '#0b141e');
    }
    try {
      if (typeof localStorage !== 'undefined') localStorage.setItem(THEME_KEY, resolved);
    } catch { /* ignore */ }
    return resolved;
  }

  function initThemeToggle(button, onChange) {
    let current = applyTheme(getTheme());
    const sync = () => {
      if (!button) return;
      button.textContent = current === 'light' ? '深空暗色' : '出版白底';
      button.setAttribute('aria-pressed', String(current === 'light'));
    };
    sync();
    if (button) {
      button.addEventListener('click', () => {
        current = applyTheme(current === 'light' ? 'dark' : 'light');
        sync();
        if (typeof onChange === 'function') onChange(current);
      });
    }
    return current;
  }

  return {
    encodePayload,
    decodePayload,
    buildHandoffUrl,
    readHashPayload,
    saveSharedArm,
    loadSharedArm,
    getTheme,
    applyTheme,
    initThemeToggle
  };
})();
if (typeof module !== 'undefined' && module.exports) module.exports = LabState;
