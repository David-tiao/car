# Car Studio UI design system

## Visual reference

User selected Linear's Triage interface and design language. References:
- https://linear.app/docs/triage
- https://linear.app/now/behind-the-latest-design-refresh (2026-03-12)

Borrow the principles, not proprietary code, logo or brand: lower contrast navigation, compact typography, fewer separators, neutral warmer grey, and focus on the main content. Car Studio is an original implementation; it does not use the Linear app or require a Linear account.

## Layout and tokens

Shared `sim2real/web/studio_theme.css` and `studio_shell.js` for /sim, /test, /real, /keyboard and /rl_compare.html. Desktop navigation rail 184px; below 900px switches to compact horizontal navigation and stacked content. Main scene left, inspector/control data right; RL paired scenes left, metric inspector right. Base #171719, navigation #121214, panel #1c1c1f, text #e8e8eb, muted #a2a2ac, line #303035, accent #a4a8ef. Green/amber/red retain semantic status. System font stack with Inter only if installed; no CDN or third-party runtime dependency. Subtle 1px separators and 6–7px radii, no decorative glows. Map geometry and its semantic colors remain untouched. Preserve accessible focus, original controls, data, feedback, warnings, stop/reset outside newly folded groups. Existing native disclosures and info controls remain.

Default desktop target: primary map, current state, and controls within one viewport where practical; at most two viewport heights as a design goal, not a measured guarantee. Expanded diagnostics may scroll. No hiding/clipping critical controls to meet this target. Test each mode at 1366x768 and 1440x900, check offline/online warning states, keyboard stop and test reset, settings and all collapsible plots, RL dropdown/playback and mobile stacking. Direct legacy keyboard.html and standalone ULog43 debugger are outside this increment.

Implementation: append shared theme after legacy styles, progressively enhance the existing DOM, no duplicate command handlers, no backend changes. Preserve original script/load ordering. No external design assets imported; no new dependencies or licenses. Actual full browser and ROS/hardware checks remain NOT_RUN until verified.

## Motion reference collection (2026-12-02)

- [Codrops Creative Hub](https://tympanus.net/codrops/hub/): interactive art, transitions and visualization demos.
- [Motion examples](https://motion.dev/examples): layout transitions and micro-interactions.
- [Robotics Dashboard](https://dribbble.com/shots/26648629-Robotics-Dashboard-Design-Real-Time-Flow-Visualization): robot telemetry motion and high-contrast hierarchy.
- [Concept E](https://stealthis.dev/r/lg-25-concept-future-dashboard/): futuristic telemetry intro.
- [Layerwise design](https://layerwise.app/design): motion and UI effects gallery.

Linear remains navigation/layout base; BT10 adds violet/mint indicators, actual-data bars, active receive pulse, hover and disclosure transitions. No simulated live values; prefers-reduced-motion supported. Original CSS/Canvas, no external dependencies or artwork copied. Other workspaces unchanged in this increment.

## Selected Bento + Motion visual direction (2026-12-02)

- [BentoGlow Grid](https://www.framer.com/marketplace/components/bentoglow-grid/): responsive unequal tiles, cursor spotlight and proximity glow; marketplace specifies Limited License, design reference only.
- [Sesami Dashboard](https://dribbble.com/shots/26240695-Sesami-Dashboard): dashboard hierarchy reference (listing verified; full page not retrievable during review).
- [BuildWithAngga Bento Grid article](https://buildwithangga.com/tips/5-tren-bento-grid-layout-2026-untuk-graphic-designer-indonesia): asymmetry, premium dark mode, micro-interactions.
- [Motion examples](https://motion.dev/examples): interaction, navigation and layout transition patterns; no premium source copied.

Shared `studio_motion.css/js` extends the six canonical workspaces while retaining Linear navigation and existing left visual / right data layout. Passive map frames, RL views/metrics and BT10 wheel cards get bounded pointer spotlight; informational disclosures fade, navigation has restrained transitions, and existing BT10 bars/pulse remain data driven. No geometry or numeric animation, moving control targets, new data, external runtime, third-party component copy, or changes to control/safety logic. Motion can be disabled in the rail, saved per browser origin; OS reduced-motion takes precedence, touch does not activate pointer glow. Default page height target unchanged. Actual desktop/mobile visual and hardware regression pending.

## Motion V2: visible ambient motion

User screenshot confirmed V1 loaded but effects were too weak. Add continuous violet/cyan ambient gradient, header light travel, selected navigation gradient and breathing perimeter on passive map/plot/wheel cards. Pointer glow is confined to perimeter for map and numeric cards. No moving control targets, no fabricated telemetry; off and system reduced-motion remain supported. Separate effects stylesheet loaded after the existing layer in all three entry pages; V2 label identifies fresh JS. Default layout and data/control logic unchanged.

## Creative Engine v1 (Codrops-inspired)

References: [Codrops Creative Hub](https://tympanus.net/codrops/hub/), [Twisted Colorful Spheres](https://tympanus.net/codrops/2021/01/26/twisted-colorful-spheres-with-three-js/), [Polyrhythmic Rings](https://peerlist.io/bikidas/project/polyrhythmic-rings). Original Canvas 2D projected geometry, not imported Three.js/WebGL or third-party assets. Decorative sidebar scene offers particle sphere (360 samples with sine deformation), six orbital rings and spiral galaxy; local pointer response, three-state button, 24 fps maximum drawing cadence. Clearly labelled non-telemetry. Existing V2 aurora and perimeter effects retained. Scene stops when global motion is off, OS requests reduced motion, document hidden, or viewport <=900px width / <680px height; narrow/short viewport hides art, not controls. No device data, simulation truth, network or command handlers. Existing map semantics, navigation and control positions unchanged by design. No external dependencies.

## Engineering Motion v3 (supersedes Creative Engine and ambient V2)

User rejected unrelated sidebar art. Remove Creative Engine assets and continuous ambient effects; animation must convey engineering state. SIM: cumulative planned-leg distance, excludes station alignment and is not measured travel. KEYBOARD: illustrative direction vector from validated local ROS2 MOCK subscribed velocity, with 300 ms receipt-age display cutoff; arrow uses body forward/up and left/left, not braking distance or a new predicted trajectory. RL: recorded trajectory cumulative distance, remaining goal distance and independent per-episode step progress; no additional samples or interpolation. BT10: signed mini-plots for each wheel's latest 48 samples, independent vertical axes, gap breaks, explicit selected-stream freshness and cache/replay labels. Existing TEST and REAL state visualization is retained. Motion switch controls visual transitions, not engineering data. No new animation loop, network requests, dependencies or changes to control logic. Linear layout and Bento grouping retained. All future visual additions must explain a real engineering state, metric or operation; ornamental art is excluded from operational pages.
