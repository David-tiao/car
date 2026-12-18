/* Shared navigation and design-system layout; no requests or command handlers. */
(() => {
  'use strict';
  const entries = [
    ['/sim','仿真','M3 5h10v10H3z M6 8h4v4H6z'],
    ['/test','测试','M6 2v5L3 13q0 2 2 2h6q2 0 2-2L10 7V2 M5 2h6 M5 11h6'],
    ['/real','实车监控','M1 8h3l2-5 4 10 2-5h3'],
    ['/keyboard','键盘映射','M2 4h12v8H2z M5 7h.1 M8 7h.1 M11 7h.1 M5 9h6'],
    ['/rl','MuJoCo 强化学习','M3 3h10v10H3z M5 10l3-5 3 5z'],
    ['/rl_compare.html','导航策略对比','M3 13V8 M8 13V3 M13 13V5'],
    ['/bluetooth.html','蓝牙调试','M8 1v14l4-4-8-6 M8 1l4 4-8 6']
  ];
  function el(tag, cls, text) {
    const n=document.createElement(tag);
    if(cls)n.className=cls;
    if(text)n.textContent=text;
    return n;
  }
  function mount(){
    const body=document.body;
    if(body.classList.contains('car-studio'))return;
    const shell=document.querySelector('.app-shell, .studio');
    if(!shell)return;
    const isRL=!!shell.matches('.studio');
    const isMujoco=shell.dataset.workspace==='mujoco';
    // Legacy direct keyboard.html is a separate feedback-only tool.
    if(!isRL&&!isMujoco&&!document.querySelector('.compact-workspace'))return;
    body.classList.add('car-studio');
    const current=isMujoco?'/rl':shell.dataset.workspace==='bluetooth'?'/bluetooth.html':isRL?'/rl_compare.html':'/'+(window.CarWebMode?.mode||'sim');
    const rail=el('nav','cs-rail');rail.setAttribute('aria-label','Car Studio 工作区');
    const brand=el('div','cs-brand');brand.append(el('span','cs-logo','CS'),el('span','','Car Studio'));
    const group=el('div','');group.append(el('div','cs-nav-label','工作区'));
    const links=el('div','cs-links');
    const existing=document.getElementById('carModeSwitch');
    for(const [href,label,path] of entries){
      // New navigation links only; original mode status is still updated by mode_router.
      const a=el('a','');a.href=href;
      if(href===current)a.setAttribute('aria-current','page');
      const svg=document.createElementNS('http://www.w3.org/2000/svg','svg');
      svg.setAttribute('viewBox','0 0 16 16');svg.setAttribute('class','cs-icon');svg.setAttribute('aria-hidden','true');
      const p=document.createElementNS(svg.namespaceURI,'path');p.setAttribute('d',path);svg.append(p);
      a.append(svg,el('span','',label));links.append(a);
    }
    group.append(links);rail.append(brand,group,el('div','cs-rail-footer','本地研发工作区'));
    body.prepend(rail);
    if(existing){
      const oldLinks=existing.querySelector('.car-mode-links');
      if(oldLinks)oldLinks.hidden=true;
      const title=existing.querySelector('.car-mode-title>strong');
      if(title)title.textContent='数据来源';
    }
    if(isRL){
      const workspace=shell.querySelector('.workspace'),metrics=shell.querySelector('.metrics');
      if(workspace&&metrics){
        const grid=el('div','cs-rl-grid'),inspector=el('aside','cs-rl-inspector');
        inspector.setAttribute('aria-label','实验数据与详情');
        workspace.before(grid);grid.append(workspace,inspector);inspector.append(metrics);
        for(const panel of shell.querySelectorAll('.standalone'))inspector.append(panel);
      }
    }
  }
  if(document.readyState==='loading')document.addEventListener('DOMContentLoaded',mount);
  else mount();
})();
