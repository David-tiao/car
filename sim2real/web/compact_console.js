/* Progressive disclosure only: preserve original nodes, IDs, listeners and safety controls. */
(() => {
  'use strict';
  const q = (selector, root = document) => root.querySelector(selector);
  const all = (selector, root = document) => Array.from(root.querySelectorAll(selector));
  const node = (tag, cls, label) => {
    const e = document.createElement(tag);
    if (cls) e.className = cls;
    if (label) e.textContent = label;
    return e;
  };
  function fold(target, label, open = false) {
    if (!target || target.closest('.compact-fold')) return null;
    const wrapper = node('details', 'compact-fold');
    wrapper.open = open;
    wrapper.append(node('summary', 'compact-fold-title', label));
    target.before(wrapper);
    wrapper.append(target);
    return wrapper;
  }
  function help(target, label = '查看说明') {
    // Never move an interactive control, live value, or warning into help.
    if (!target || target.closest('.compact-help') ||
        target.matches('[id], [role="alert"], [aria-live], .ros-warn, .keyboard-caution') ||
        q('button,input,select,textarea,details,[id],[aria-live],[role="alert"]', target)) return;
    const wrapper = node('details', 'compact-help');
    const summary = node('summary', '', 'i');
    summary.setAttribute('aria-label', label);
    summary.title = label;
    const body = node('div', 'compact-help-body');
    target.before(wrapper);
    wrapper.append(summary, body);
    body.append(target);
  }
  function reveal(target) {
    if (!target) return;
    for (let p = target.parentElement; p; p = p.parentElement) {
      if (p.tagName === 'DETAILS') p.open = true;
    }
  }
  function mount() {
    if (document.body.classList.contains('compact-console')) return;
    document.body.classList.add('compact-console');
    const map = q('.map-panel');
    if (!map) {
      // Old direct keyboard.html feedback view (the /keyboard route uses index.html).
      help(q('header > p'), '只读键盘反馈说明');
      return;
    }
    const nav = q('#carModeSwitch');
    if (nav) {
      const links = q('.car-mode-links', nav);
      const rl = q('a[href="/rl_compare.html"]', nav);
      if (links && rl) links.append(rl);
      help(q('.car-mode-caption', nav), '当前运行模式与数据来源');
    }
    help(q('.release-banner'), '版本与场地规划说明');
    help(q('.map-panel .panel-heading > div > p'), '地图交互规则');
    // Existing static explanations: preserve the actual text and links.
    for (const p of all('.settings-view-head > p, .settings-directory > .directory-description, .settings-view .microcopy, .settings-view .field-note, .directory-footer, .ros-dashboard > p.ros-muted, .camera-note, .ops-callout, .ops-micro, .ops-keycard > p, #carV4QrLab > p:first-of-type, #carTestMissionReplay > p:first-of-type')) {
      help(p);
    }
    const main = q('.maincol');
    const metrics = q('.metric-row');
    if (main && metrics) main.prepend(metrics);
    fold(q('.handling-panel'), '物料流转与任务过程');
    fold(q('.route-panel'), '规划结果与行驶阶段');
    const sidebar = q('.sidebar');
    const settings = fold(sidebar, '参数与设置');
    if (settings) {
      settings.id = 'compactSettings';
      const actions = q('.map-actions', map);
      if (actions) {
        const btn = node('button', 'btn btn-secondary compact-settings-button', '参数设置');
        btn.type = 'button';
        btn.setAttribute('aria-controls', settings.id);
        btn.addEventListener('click', () => {
          settings.open = !settings.open;
          if (settings.open) settings.scrollIntoView({block:'start', behavior:'smooth'});
        });
        actions.append(btn);
        const sync = () => btn.setAttribute('aria-expanded', String(settings.open));
        settings.addEventListener('toggle', sync);
        sync();
      }
    }
    for (const [id, label] of [
      ['carTestPanel','TEST · 通信与诊断'],
      ['carTestMissionReplay','TEST · 比赛任务回放'],
      ['carV4QrLab','TEST · V4 二维码协议'],
      ['carTestStm32Workbench','TEST · STM32 状态机实验']
    ]) fold(document.getElementById(id), label);
    // Keep keyboard activation, speed tuning, status, stop and fault warnings visible.
    const keyboard = q('#carKeyboardMapping');
    if (keyboard) {
      help(q('.keyboard-notice', keyboard), '键盘使用说明');
      fold(q('.keyboard-metrics', keyboard), '详细反馈指标');
      fold(q('.keyboard-graph', keyboard), '速度曲线');
      fold(q('.keyboard-pipeline', keyboard), '通信链路详情');
    }
    // Existing quick links and ROS2 settings button must open the folded directory.
    document.addEventListener('click', event => {
      const trigger = event.target.closest('[data-settings-tab], #rosOpenSettings');
      if (trigger && settings) settings.open = true;
      for (const info of all('.compact-help[open]')) {
        if (!info.contains(event.target)) info.open = false;
      }
    }, true);
    document.addEventListener('keydown', event => {
      if (event.key !== 'Escape') return;
      for (const info of all('.compact-help[open]')) {
        info.open = false;
        q('summary', info)?.focus();
      }
    });
    // Preserve anchor navigation into collapsed modules.
    const showHash = () => {
      const id = location.hash.slice(1);
      if (id) reveal(document.getElementById(id));
    };
    window.addEventListener('hashchange', showHash);
    showHash();
  }
  // Loaded after the mode-specific scripts; their DOMContentLoaded callbacks run first.
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', mount);
  else mount();
})();
