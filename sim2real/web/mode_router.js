/* Five fixed web entry points, sharing the original Sim2Real V13 dashboard.
   This script never sends motor commands.  Pages are intentionally isolated. */
(() => {
  'use strict';
  const known = ['sim', 'test', 'real', 'keyboard', 'rl'];
  const requested = location.pathname.replace(/^\/+|\/+$/g, '');
  const mode = known.includes(requested) ? requested : 'sim';
  const channel = mode === 'keyboard' ? 'real' : mode === 'rl' ? null : mode;
  const descriptions = {
    sim: ['纯模拟集', 'SIM', '网页本地运动仿真；不使用 ROS 2 或实体底盘反馈'],
    test: ['测试集', 'TEST', '模拟 MCU → 伪串口 → CAR-LINK → ROS 2 → 网页'],
    real: ['运行集', 'REAL', '真实 STM32 → ROS 2 → 网页；仅监控，不发控制指令'],
    rl: ['强化学习集', 'RL / MUJOCO', '本机 MuJoCo 训练、评估与回放；不连接 ROS 2 或实体底盘'],
    keyboard: ['映射集', 'DIRECT ROS2', 'WASDQE 直接映射 PC ROS2→网页，无遮挡/无任务 FSM；Pi→STM32 链路单独预留'],
  };
  const config = Object.freeze({
    mode, channel,
    runSource: mode === 'rl' ? 'rl' : mode === 'sim' ? 'simulation' : 'live',
    telemetryUrl: ['sim', 'rl'].includes(mode) ? null : '/api/' + channel + '/telemetry',
    rosUrl: ['sim', 'rl'].includes(mode) ? null : '/api/' + channel + '/ros',
  });
  window.CarWebMode = config;

  function mount() {
    const sheet = document.createElement('style');
    sheet.textContent = `
      #carModeSwitch {margin:14px auto 18px;max-width:1500px;padding:12px 18px;border:1px solid #35516b;
        background:#10263a;color:#ecf7ff;border-radius:14px;font:14px/1.5 system-ui,sans-serif;}
      #carModeSwitch .car-mode-title {display:flex;gap:10px;align-items:center;justify-content:space-between;flex-wrap:wrap;margin-bottom:10px;}
      #carModeSwitch .car-mode-links {display:grid;grid-template-columns:repeat(5,minmax(0,1fr));gap:8px;}
      #carModeSwitch a {color:#d7e7fa;text-decoration:none;display:block;border:1px solid #466079;border-radius:9px;
        padding:10px;min-width:0;background:#193148;}
      #carModeSwitch a:hover, #carModeSwitch a:focus {border-color:#63d5e8;outline-offset:3px;}
      #carModeSwitch a[aria-current=page] {background:#144e5a;border-color:#65e5d1;color:white;}
      #carModeSwitch a strong,#carModeSwitch a small {display:block;}
      #carModeSwitch a small {font-size:11px;opacity:.82;margin-top:3px;}
      #carModeSwitch .car-mode-caption {margin:8px 0 0;font-size:12px;color:#b6d0df;}
      body .run-mode-bar {display:none!important;}
      @media(max-width:700px){#carModeSwitch .car-mode-links{grid-template-columns:repeat(2,minmax(0,1fr))}}
    `;
    document.head.append(sheet);
    const nav = document.createElement('nav');
    nav.id = 'carModeSwitch';
    nav.setAttribute('aria-label', '五套运行模式');
    const top = document.createElement('div');
    top.className = 'car-mode-title';
    const title = document.createElement('strong');
    title.textContent = '工创智能搬运 · 五模式控制台';
    const status = document.createElement('span');
    status.id = 'carModeDataStatus';
    status.textContent = descriptions[mode][1] + ' · 等待检查';
    top.append(title, status);
    const links = document.createElement('div');
    links.className = 'car-mode-links';
    for (const key of known) {
      const a = document.createElement('a');
      a.href = '/' + key;
      a.setAttribute('aria-label', descriptions[key][0]);
      if (mode === key) a.setAttribute('aria-current', 'page');
      const strong = document.createElement('strong');
      strong.textContent = descriptions[key][0];
      const small = document.createElement('small');
      small.textContent = descriptions[key][1];
      a.append(strong, small);
      links.append(a);
    }
    const note = document.createElement('p');
    note.className = 'car-mode-caption';
    note.textContent = descriptions[mode][2];
    const compareLink = document.createElement('a');
    compareLink.href = '/rl_compare.html';
    compareLink.textContent = 'Car RL Studio · 导航策略对比';
    compareLink.style.marginTop = '8px';
    nav.append(top, links, compareLink, note);
    if (mode !== 'sim') {
      for (const element of document.querySelectorAll('#manualHub button, #manualHub input')) {
        element.disabled = true;
      }
    }
    const insertion = document.querySelector('.release-banner') || document.querySelector('main');
    if (insertion) insertion.before(nav);
    else document.body.prepend(nav);

    if (mode === 'keyboard') {
      const tip = document.createElement('p');
      tip.style.cssText = 'margin:6px 0;color:#ffc39c;font-weight:700';
      tip.textContent = '本机映射：直接按 WASDQE，电脑 ROS2 回环驱动紫色网页小车，无 Shift 和场地运动状态机；实体 STM32 控制仍禁用。';
      nav.append(tip);
    }

    async function refresh() {
      if (mode === 'rl') {
        status.textContent = 'RL · 本机离线仿真';
        return;
      }
      if (mode === 'sim') {
        status.textContent = 'SIM · 浏览器本地模拟（不依赖 ROS 2）';
        return;
      }
      if (mode === 'keyboard') {
        try {
          const response = await fetch('/api/keyboard/status', {cache:'no-store'});
          if (!response.ok) throw Error('HTTP ' + response.status);
          const data = await response.json();
          const label = data.route_mode === 'local_ros2' ?
            '本机 ROS2 回环' : '树莓派候选链路';
          let autostart = '';
          try {
            const report = await fetch('/api/keyboard/autostart', {cache:'no-store'});
            if (report.ok) {
              const info = await report.json();
              autostart = info.running ? ' · 本机ROS2节点运行中'
                : info.message ? ' · 启动失败（见键盘反馈日志）'
                : ' · 等待本机打开映射集';
            }
          } catch (_) {}
          status.textContent = 'MAPPING · ' + label + ' · ' +
            (data.ros2_feedback?.online ? '话题已收到' : '等待 ROS2 话题') +
            autostart + ' · 电机未连接';
        } catch (_) {
          status.textContent = 'MAPPING · 本机映射接口不可用 / 电机未连接';
        }
        return;
      }
      try {
        const response = await fetch('/api/mode/status', {cache: 'no-store'});
        if (!response.ok) throw Error('HTTP ' + response.status);
        const data = await response.json();
        const feed = data.channels?.[channel];
        const connected = !!feed?.telemetry_online;
        status.textContent = (mode === 'test' ? 'TEST · ' : mode === 'real' ? 'REAL · ' : 'KEYBOARD · ') +
          (connected ? '收到对应通道里程计' : '对应通道离线 / 等待数据') +
          (mode === 'keyboard' ? ' · ROS2 候选模式（实体电机未连接）' : '');
      } catch (_) {
        status.textContent = descriptions[mode][1] + ' · 接口不可用';
      }
    }
    refresh();
    setInterval(refresh, 1200);
  }
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', mount);
  else mount();
})();
