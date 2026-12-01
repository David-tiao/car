/* Original presentation-only effects. No controller state or live values are modified. */
(() => {
  "use strict";
  const KEY = "car-studio.motion.v1";
  const passive = ".map-stage, .map-frame, .studio .view, .studio .metric, .bt-wheel";
  function mount() {
    const body = document.body;
    const rail = document.querySelector(".cs-rail");
    if (!body.classList.contains("car-studio") || !rail || document.getElementById("cs-motion-toggle")) return;
    const reduce = window.matchMedia("(prefers-reduced-motion: reduce)");
    const hover = window.matchMedia("(hover: hover) and (pointer: fine)");
    let preferred = true;
    try { preferred = localStorage.getItem(KEY) !== "off"; } catch (_) {}
    const button = document.createElement("button");
    button.type = "button";
    button.id = "cs-motion-toggle";
    button.className = "cs-motion-toggle";
    const footer = rail.querySelector(".cs-rail-footer");
    if (footer) footer.before(button); else rail.append(button);
    function apply() {
      const enabled = preferred && !reduce.matches;
      body.classList.toggle("cs-motion", enabled);
      body.classList.toggle("cs-motion-off", !enabled);
      button.textContent = reduce.matches ? "动效 · 系统已减少" : enabled ? "动效 V2 · 开" : "动效 V2 · 关";
      button.setAttribute("aria-pressed", String(enabled));
      button.disabled = reduce.matches;
      button.title = "仅界面视觉效果，不影响实验、控制和安全状态";
    }
    button.addEventListener("click", () => {
      preferred = !preferred;
      try { localStorage.setItem(KEY, preferred ? "on" : "off"); } catch (_) {}
      apply();
    });
    if (reduce.addEventListener) reduce.addEventListener("change", apply);
    else if (reduce.addListener) reduce.addListener(apply);
    // Passive display areas only; do not animate physical control buttons,
    // numeric readings, geometry or safety warnings.
    for (const card of document.querySelectorAll(passive)) {
      card.classList.add("cs-glow");
      card.addEventListener("pointermove", e => {
        if (!body.classList.contains("cs-motion") || !hover.matches || e.pointerType === "touch") return;
        const r = card.getBoundingClientRect();
        if (r.width <= 0 || r.height <= 0) return;
        const x = Math.max(0, Math.min(100, (e.clientX-r.left)/r.width*100));
        const y = Math.max(0, Math.min(100, (e.clientY-r.top)/r.height*100));
        card.style.setProperty("--cs-glow-x", x.toFixed(1)+"%");
        card.style.setProperty("--cs-glow-y", y.toFixed(1)+"%");
        card.classList.add("cs-glow-active");
      }, {passive:true});
      card.addEventListener("pointerleave", () => card.classList.remove("cs-glow-active"), {passive:true});
    }
    apply();
  }
  if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", mount);
  else mount();
})();
