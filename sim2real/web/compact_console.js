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
    return wrapper;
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
    const version = help(q('.release-banner'), '版本与场地规划说明');
    if (version && nav) (q('.car-mode-title', nav) || nav).append(version);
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
      ['carV4QrLab','TEST · V4 二维码协议']
    ]) fold(document.getElementById(id), label);
    // Desktop workbench: visual surfaces on the left, data and controls on the right.
    // Move existing nodes only. Never duplicate controls or change command handlers.
    const dashboard = q('main.dashboard');
    const workspace = node('div', 'compact-workspace');
    const visual = node('section', 'compact-visual');
    visual.setAttribute('aria-label', '图像与场地');
    const data = node('section', 'compact-data');
    data.setAttribute('aria-label', '状态、操作与数据');
    map.before(workspace);
    workspace.append(visual, data);
    visual.append(map);
    if (dashboard) data.append(dashboard);
    for (const id of ['rosPanel', 'cameraDashboard']) {
      const panel = document.getElementById(id);
      if (panel) { panel.open = false; visual.append(panel); }
    }
    // Move test and keyboard slots out of the map's original grid.
    for (const id of ['fieldKeyboardSlot', 'fieldWorkbenchSlot']) {
      const slot = document.getElementById(id);
      if (slot) {
        slot.parentElement.classList.remove('has-keyboard', 'has-workbench');
        data.prepend(slot);
      }
    }
    const test = q('#carTestStm32Workbench');
    if (test) {
      if (!test.closest('#fieldWorkbenchSlot')) data.prepend(test);
      help(q('.cfsm-heading > p', test), 'STM32 模拟实验说明');
      help(q('.cfsm-notice', test), '双引擎数据来源');
      fold(q('.cfsm-fields', test), '二维码、出发区与故障参数');
      fold(q('.cfsm-log', test), '事件与回执日志');
      // Controls including stop/reset and active fault status remain outside any fold.
    }
    for (const id of ['carTestPanel','carTestMissionReplay','carV4QrLab']) {
      const panel = document.getElementById(id);
      if (panel) data.append(panel.closest('.compact-fold') || panel);
    }
    const keyboard = q('#carKeyboardMapping');
    if (keyboard) {
      if (!keyboard.closest('#fieldKeyboardSlot')) data.prepend(keyboard);
      const heading = q('.keyboard-heading', keyboard);
      const intro = help(q('.keyboard-heading > p', keyboard), '键盘映射与 MOCK 边界');
      if (intro && heading) heading.append(intro);
      const usage = help(q('.keyboard-notice', keyboard), '键盘使用说明');
      if (usage && heading) heading.append(usage);
      // Show the key controls, safety state and primary feedback without scrolling.
      const controls = q('.keyboard-actions', keyboard);
      const grid = q('.keyboard-keygrid', keyboard);
      if (controls && grid) grid.before(controls);
      const stats = q('.keyboard-metrics', keyboard);
      if (stats) {
        const advanced = node('div', 'keyboard-metrics compact-extra-metrics');
        for (const card of all('.keyboard-metric', stats)) {
          if (!['desired','ros_observed','ros_delta','ros_latency'].includes(card.dataset.metric)) advanced.append(card);
        }
        stats.after(advanced);
        fold(advanced, '实车反馈与扩展指标');
      }
      const graph = q('.keyboard-graph', keyboard);
      if (graph) { visual.append(graph); fold(graph, '速度与误差曲线'); }
      const twin = q('.keyboard-twin-panel', keyboard);
      if (twin) help(q('.keyboard-note', twin), 'MOCK 位姿积分说明');
      const mechanism = q('#carKeyboardMechanismPreview', keyboard);
      if (mechanism) {
        const figure = q('.keyboard-mechanism-figure', mechanism);
        if (figure) { visual.append(figure); fold(figure, '机构俯视 / 侧视图 · MOCK'); }
        // Preserve all sliders, presets, shortcut state and reset in a separate disclosure.
        fold(mechanism, '机构模拟控制 · MOCK');
      }
      fold(q('.keyboard-pipeline', keyboard), '通信链路详情');
      help(q('.keyboard-note', keyboard), '实测反馈与预览的区别');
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
