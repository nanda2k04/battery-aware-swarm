# Dashboard readability: research notes and a checklist

Target: `src/battery_swarm/battery_swarm/web/index.html`. This is a single file of vanilla JS
with a canvas. It polls `GET /api/state` every 300 ms and shows 18 robots, 3 bases with bays,
tasks (four kinds coming: pick, transport pickup→drop-off, inventory scan, restock), tables,
an event log, KPI tiles and controls.

Research date: 2026-11-27. Every claim below links to its source. Where a vendor's docs say
nothing on a point, these notes say so instead of guessing.

---

## 0. Audit of the current page (measured, not opinion)

Found by reading `index.html` and computing WCAG contrast ratios with the standard relative-luminance formula:

| # | Issue | Evidence |
|---|---|---|
| A | **Green and amber each mean two things.** The robot fill uses green/amber/red for battery (>50 / 25–50 / <25). The ring uses green = IDLE and amber = RETURNING/CHARGING. Tasks use green = Assigned and amber = waiting. | `col()`, `ring()`, task colours in `draw()` |
| B | **The battery bands don't match the model's thresholds.** The legend splits at 50 % and 25 %, but the system acts at 35 % (`low_battery_return`), 20 % (`reserve`), 5 % (`safety_floor`) and 80 % (`resume_charge`). | `core/config.py` lines 14–18 |
| C | **The design relies on red vs green**, the most common colour-vision deficiency (about 8 % of men, [NEI](https://www.nei.nih.gov/learn-about-eye-health/eye-conditions-and-diseases/color-blindness)). Nothing else (shape, icon, text) carries battery state on the map. | legend line 45 |
| D | **Blue working ring on green battery fill is 1.32:1.** WCAG 1.4.11 asks for ≥3:1 for graphical objects ([non-text contrast](https://www.w3.org/WAI/WCAG21/Understanding/non-text-contrast.html)). The DEAD fill `#555` on the map background is 2.51:1. | computed |
| E | **The canvas is not DPR-scaled.** It has a fixed 1000×600 backing store and CSS `width:100%`. It blurs on Retina, and all canvas text is shrunk. On a 1440 px window the map card is about 740 px wide, so scale ≈ 0.74: the 10 px task labels render at **≈7.4 px** and the 13 px robot IDs at ≈9.6 px. | `canvas{width:100%}` + `width="1000"` |
| F | **Light mode is half-broken.** CSS vars switch but the canvas colours are hard-coded for dark. The white selection ring is invisible on a light background, and amber `#f5a623` on `#f4f6fa` is 1.87:1. | `@media (prefers-color-scheme: light)` |
| G | **Tables and the log are rebuilt with `innerHTML` every 300 ms.** This kills hover state, resets the log's scroll position, and makes text impossible to select or copy. | `render()`, `tick()` |
| H | **A silent `catch(e){}`.** If the ROS side dies, the page freezes with stale data that looks live. | `tick()` |
| I | **The event log has no timestamps or severity icon,** even though `dashboard_node.py` already sends `t` (sim seconds) and `kind`. | `dashboard_node.py` line 76–78 |
| J | **The tasks table shows the first 40 by id** (oldest first), so new open tasks drop out of view. | `render()` |
| K | **Number columns are left-aligned** (`td,th{text-align:left}`), although tabular numerals are already on (good). | CSS line 16 |
| L | **KPI tiles have no context.** "avg battery 62 %" doesn't say if that is good, what the minimum is, how many robots are charging, or whether any are lost. | header |

What is already good: tabular numerals in tables, hover tooltip, click-to-select synced
between map and table, Escape to deselect, muted secondary text at 5.5–6.2:1 (passes AA), a single-screen layout.

---

## 1. What real fleet managers show

### Open-RMF `rmf-web` (the ROS-native reference)
- Built from **micro-apps**: Robots, Map, Doors, Lifts, Mutex Groups, Tasks, Beacons, Robot Info,
  Task Details, Task Logs. These apps share events: selecting a task in the Tasks app centres the Map
  on the assigned robot. [rmf-dashboard-framework](https://open-rmf.github.io/rmf-web/packages/rmf-dashboard-framework)
- **Robots table columns** (source): Name, Fleet, Est. Task Finish Time, Level, Battery (%),
  **Last Updated**, Status. Status is coloured text: error = red, charging = info/blue,
  working = green, offline/uninitialised/decommissioned = disabled grey, anything else = warning.
  [robot-table-datagrid.tsx](https://github.com/open-rmf/rmf-web/blob/main/packages/rmf-dashboard-framework/src/components/robots/robot-table-datagrid.tsx)
- **Tasks table columns**: Date, Requester, **Pickup**, **Destination**, Robot, Start Time, End Time, State.
  State is a filled cell: underway = success-light, completed = info-light, cancelled = grey,
  failed = red, queued = light grey. A task whose data is **outdated** is shown in the warning colour.
  This is an explicit staleness signal. [task-table-datagrid.tsx](https://github.com/open-rmf/rmf-web/blob/main/packages/rmf-dashboard-framework/src/components/tasks/task-table-datagrid.tsx)
- **Map layers are toggleable.** By default, robot, waypoint, door and pickup/drop-off **labels are hidden**,
  and markers and trajectories are shown. Trajectories are drawn as green paths, and conflicts use a dedicated
  highlight red (`#f44336`). [map.tsx](https://github.com/open-rmf/rmf-web/blob/main/packages/rmf-dashboard-framework/src/components/map/map.tsx),
  [layers-controller.tsx](https://github.com/open-rmf/rmf-web/blob/main/packages/rmf-dashboard-framework/src/components/map/layers-controller.tsx),
  [color-manager.ts](https://github.com/open-rmf/rmf-web/blob/main/packages/rmf-dashboard-framework/src/services/color-manager.ts)

### InOrbit
- The **Fleet view** is a grid with one column per robot and rows of status characteristics (Battery, Disk,
  RAM, Diagnostics, Localization, ROS status, …). Cells are colour-coded: red = error, yellow = warning,
  **blue = OK** (blue rather than green for OK). The **default sort is by status, so robots with
  errors and warnings come first.** [InOrbit docs](https://www.inorbit.ai/docs)
- **Mode** (idle / charging / on mission / …) appears under each robot's name as a coloured block.
  Modes are mutually exclusive, and unknown values show as "Other". The view can group and filter by mode.
- A **Summary view** replaces the per-robot rows with a bar of error / warning / OK counts.
  Clicking a segment filters to those robots. This is overview first, then drill down.
- The robot dashboard has Map, Vitals, Modes & tags, Diagnostics, Locations and Actions widgets.

### Formant
- Groups of devices get dashboards with a **map view + list view + device cards**, updating in near real time.
  Health covers battery, hardware usage and temperature. Events are condition-triggered.
  [Formant fleet observability](https://docs.formant.io/docs/fleet-observability),
  [Formant manage fleets](https://formant.io/features/manage-fleets/)

### MiR Fleet
- Dashboards are built from widgets: a **fleet map widget**, a **robot map widget** that keeps the selected robot centred, and a
  **mission queue widget**. Status colours on the robot itself come from its LED bands.
  The public pages I could reach don't document a colour legend for the map.
  [MiR Fleet manual (DE)](https://jk.solemedia.de/fileadmin/daten/Downloads/Intralogistik/MiR_Transportsystem/MiR_Fleet/MiRFleet-Betriebsanleitung.pdf),
  [MiR250 light indicators](https://mirsupport.netlify.app/manuals/mir250/manual/usage/light_indicators_and_speaker_deckload)

### Locus Robotics / warehouse RCS
- LocusView/LocusOne list a **Robot Dashboard** (current location and status of all robots), a
  **Pick Map** (robots, associates and picks), an **Open-Work Heat Map** (busiest areas by open picks),
  **charging status** and KPI dashboards (units/hour, picks/hour, bot productivity).
  [Locus warehouse monitoring](https://locusrobotics.com/locusone/ai-business-intelligence/warehouse-monitoring-dashboard-and-reporting),
  [archived management portal page](https://webcf.waybackmachine.org/web/20220522230921/https://locusrobotics.com/features/warehouse-kpi-business-intelligence)
- Geek+ RMS shows live robot, container and equipment status plus **task progress**, and has an **alerts
  workbench** (acknowledge, assign, track). [Geek+ software](https://www.geekplus.com/software),
  [Geek+ RMS upgrade](https://www.geekplus.com/resources/robotics-blogs/geek-rms-major-upgrade-redefine-flexibility-safety-and-ease-of-use)
- I found no public UI documentation for 6 River Systems or Freedom Robotics. Don't claim their layouts.

**Common pattern:** (1) a fleet health summary (counts by status); (2) a map with markers and
optional paths and labels; (3) a robots table sortable by severity, with battery, mode, task and **last-update**;
(4) a tasks/mission queue with pickup → destination, robot, state and times; (5) alerts/events
with severity and acknowledgement; (6) per-robot detail on selection. Status uses a few
semantic colours (OK / warning / error / charging-info / offline-grey).

---

## 2. Visual encoding on the map

**Separate channels by data type.**
- Quantities (battery %) → **length or position**. Categories (state, task kind) → **hue or shape**.
  NN/g: use length and 2D position for quantities, don't use colour for magnitude, and pair colour with
  shape, borders or placement. [NN/g preattentive dashboards](https://www.nngroup.com/articles/dashboards-preattentive/)
- Hue is perceived ahead of shape: colour variation interferes with shape patterns but not the
  reverse. A target defined by a *conjunction* (e.g. "amber AND ring") is not preattentive and needs a slow
  serial search. Give the one thing that must pop out (critical robot) a **unique** feature.
  [Healey, Perception in Visualization](https://www.csc2.ncsu.edu/faculty/healey/PP/)

**Colour count and semantics.**
- About seven categorical colours is a sensible maximum. Test them for colour blindness.
  [EU data-vis guide: colour for categories](https://data.europa.eu/apps/data-visualisation-guide/colour-for-categories)
- Okabe–Ito is a CVD-safe 8-colour set: `#E69F00 #56B4E9 #009E73 #F0E442 #0072B2 #D55E00 #CC79A7` (+ black).
  [Okabe & Ito, Color Universal Design](https://jfly.uni-koeln.de/color/)
- **Astro UXDS** (built for space/satellite operations consoles) defines six statuses on a temperature
  scale, each pairing colour with a **distinct shape** for colour-blind users. On dark: Critical `#FF3838`,
  Serious `#FFB302`, Caution `#FCE83A`, Normal `#56F000`, Standby `#2DCCFF`, Off `#A4ABB6`. Reserve red
  for urgent states, roll mixed statuses up to the most severe, and don't invent extra colours.
  [Astro status system](https://www.astrouxds.com/patterns/status-system/) (the page renders client-side; the text is mirrored in
  [this markdown copy](https://github.com/wkbrd/astro-www/blob/main/src/pages/patterns/status-system.md)),
  [Astro status symbol](https://astrouxds.com/components/status-symbol)
- **IBM Carbon** says to use at least two of colour / shape / symbol, keep ≥3:1 contrast, check that statuses still
  differ in greyscale, and avoid more than 5–6 indicator types. Its mapping is red = error, orange = serious, yellow = warning,
  green = success, blue = in progress or info, grey = not started or draft, purple = undefined.
  [Carbon status indicators](https://carbondesignsystem.com/patterns/status-indicator-pattern/)
- **High-performance HMI (ISA-101)** practice: keep the normal state neutral or grey and use saturated
  colour only for abnormal or alarm states, so alarms stand out. (These are secondary summaries; the standard is paywalled.)
  [ISA blog: the high-performance HMI](https://blog.isa.org/the-high-performance-hmi),
  [Yokogawa on ISA-101](https://yokogawa.com/us/library/resources/media-publications/isa-101-toward-a-more-effective-hmi-strategy)
- WCAG 1.4.1: colour must not be the only way information is conveyed.
  [Use of Color](https://www.w3.org/WAI/WCAG21/Understanding/use-of-color.html)

**Clutter control with many agents.**
- Shneiderman's mantra is "overview first, zoom and filter, then details on demand".
  [Shneiderman 1996](https://www.cs.umd.edu/~ben/papers/Shneiderman1996eyes.pdf). Progressive disclosure: [NN/g](https://www.nngroup.com/articles/progressive-disclosure/)
- rmf-web hides labels by default and lets users toggle layers (see §1). With 18 robots, IDs are
  still useful. Keep them small with a halo, and hide task IDs unless hovered or selected.
- Few: the monitoring flow is overview → spot what needs attention → look closer → get details.
  Colour only the item that needs attention and keep everything else grey.
  [Few, Why Most Dashboards Fail](https://blogs.ischool.berkeley.edu/i247s13/files/2013/02/WhyMostDashboardsFail.pdf)

**Paths and routes.** Use a solid line with an arrowhead for the committed pickup → drop-off leg, a dashed
line for robot → current target, and a dotted line for the predicted return-to-base leg. Draw the full route
only for the selected robot, with a faint hint for the others. (Pattern: rmf-web trajectory layer, §1.)

**Battery glyph and progress on markers.** An arc around the marker, sweeping clockwise from 12 o'clock,
encodes battery by length. Angle is read less precisely than a straight bar (NN/g), so keep the exact
number in the table, tooltip and detail panel. In tables use a **bullet-graph-style** bar with tick marks at
the decision thresholds (35 %, 80 %). [Few, Bullet Graph Design Spec](https://www.perceptualedge.com/articles/misc/Bullet_Graph_Design_Spec.pdf)

---

## 3. Dashboard readability principles

- **One screen, operational.** The most important information should be visible at a glance.
  [NN/g](https://www.nngroup.com/articles/dashboards-preattentive/), [Few](https://blogs.ischool.berkeley.edu/i247s13/files/2013/02/WhyMostDashboardsFail.pdf)
- **KPI tiles need context.** A bare number doesn't say good or bad. Add a comparison: a target,
  a range, a trend sparkline or a count of exceptions (Few, same paper, on gauges vs bullet graphs and sparklines).
- **Tables:** right-align numbers, left-align text, align each header with its data, keep
  decimals consistent, use tabular lining figures, keep rules faint, use few or no stripes, highlight with symbols
  rather than background colour, and put the unit once in the header.
  [Matthew Ström, Design better data tables](https://mattstromawn.com/writing/tables/),
  [A List Apart, web typography for tables](https://alistapart.com/article/web-typography-tables/),
  [MDN font-variant-numeric](https://developer.mozilla.org/en-US/docs/Web/CSS/font-variant-numeric)
- **Contrast:** at least 4.5:1 for normal text and 3:1 for large text
  ([1.4.3](https://www.w3.org/WAI/WCAG21/Understanding/contrast-minimum.html)), and 3:1 for icons, rings and markers
  that carry meaning ([1.4.11](https://www.w3.org/WAI/WCAG21/Understanding/non-text-contrast.html)).
  Checker: [WebAIM](https://webaim.org/resources/contrastchecker/).
- **Dark theme:** use dark grey rather than black (Material's base is `#121212`). Lighter surfaces mean higher elevation.
  Use **desaturated** accent colours on dark backgrounds. [Material dark theme](https://m2.material.io/design/color/dark-theme.html).
  A dark theme is fine for a demo or control room. ISA-101 practice actually prefers mid-grey, low-contrast
  backgrounds. Either way, the rule that carries over is that normal is neutral and colour means attention.
- **Grouping (Gestalt proximity):** related items sit close together, and unrelated groups get whitespace
  rather than more borders. [NN/g proximity](https://www.nngroup.com/articles/gestalt-proximity/)
- **Avoid chartjunk and decoration:** remove ink that carries no data.
  [Chartjunk (Tufte)](https://en.wikipedia.org/wiki/Chartjunk)
- **Event log:** always timestamp, mark severity with the status-symbol set, put the newest at the top, and allow
  filtering. [Astro Log](https://astrouxds.com/components/log). Accessibility: give the log `role="log"`
  ([MDN](https://developer.mozilla.org/en-US/docs/Web/Accessibility/ARIA/Reference/Roles/log_role)).
  Alarm workflows let operators acknowledge alerts ([Geek+ alerts workbench](https://www.geekplus.com/software)).
- **Staleness is a status.** Show when data was last updated, and switch to a warning look when it is old
  (rmf-web's "Last Updated" column and outdated-task warning, §1).
- **Motion:** no flashing more than 3 times per second ([WCAG 2.3.1](https://www.w3.org/WAI/WCAG21/Understanding/three-flashes-or-below-threshold.html)),
  and honour [`prefers-reduced-motion`](https://developer.mozilla.org/en-US/docs/Web/CSS/@media/prefers-reduced-motion).
- **Legend:** draw the legend with the same glyphs as the map, grouped by channel
  (Robot state · Battery · Task kind · Task status). Don't explain the encoding in prose.

---

## 4. Canvas rendering tips (vanilla JS)

### 4.1 Crisp at any DPR, logical 1000×600 coordinates kept
Source: [MDN devicePixelRatio](https://developer.mozilla.org/en-US/docs/Web/API/Window/devicePixelRatio)
```js
const W = 1000, H = 600, cv = $('map'), g = cv.getContext('2d');
let scale = 1;                                   // CSS px per map unit
function fit() {
  const cssW = cv.clientWidth, dpr = window.devicePixelRatio || 1;
  scale = cssW / W;
  cv.width = Math.round(cssW * dpr);             // backing store in device px
  cv.height = Math.round(cssW * H / W * dpr);
  g.setTransform(dpr * scale, 0, 0, dpr * scale, 0, 0);  // draw in map units
}
new ResizeObserver(fit).observe(cv);             // also fires on DPR/zoom changes in most browsers
// CSS: canvas{width:100%;aspect-ratio:1000/600;height:auto}
```
Because drawing happens in map units, **text and line widths must be divided by `scale`** to stay
at a true CSS size: `g.font = `600 ${12/scale}px system-ui``, `g.lineWidth = 1.5/scale`.
The existing `mapPos()` hit-testing (1000 / rect.width) needs no change.

### 4.2 Text halos
Stroke under the fill with round joins, and keep the halo at ≤ ¼ of the font size (Mapbox's cap).
[EU guide: text halos](https://data.europa.eu/apps/data-visualisation-guide/text-halos),
[Mapbox text-halo-width](https://docs.mapbox.com/android/maps/api/11.2.0/mapbox-maps-android/com.mapbox.maps.plugin.annotation.generated/-point-annotation-options/text-halo-width.html),
[MDN strokeText](https://developer.mozilla.org/docs/Web/API/CanvasRenderingContext2D/strokeText)
```js
// FG / BG = theme colours read once via getComputedStyle(document.documentElement)
function label(txt, x, y, px = 11, fg = FG, halo = BG) {
  g.font = `600 ${px/scale}px system-ui, sans-serif`;
  g.lineJoin = 'round'; g.lineWidth = (px * 0.25 * 2)/scale;   // stroke is centred → ×2
  g.strokeStyle = halo; g.strokeText(txt, x, y);
  g.fillStyle = fg;     g.fillText(txt, x, y);
}
```

### 4.3 Z-order (back → front)
1. Static layer: base pads, bays, any grid. Pre-render this to an offscreen canvas once, or to a second stacked
   canvas, and redraw only on resize.
   [MDN Optimizing canvas](https://developer.mozilla.org/en-US/docs/Web/API/Canvas_API/Tutorial/Optimizing_canvas)
2. Faint route hints (non-selected robots), at low alpha.
3. Task markers (by kind), then pickup → drop-off arrows.
4. Robots that are not selected.
5. The selected robot's full route (target, drop-off, return-to-base), then the selected robot and its selection ring.
6. **All text last**, so labels are never covered by another robot's body.
7. Hover tooltip as a DOM element (already done).

### 4.4 Smooth motion between 300 ms polls
Keep the previous and current positions per robot and interpolate in a `requestAnimationFrame` loop,
instead of redrawing only when data arrives. MDN recommends rAF over `setInterval` for drawing.
[MDN rAF](https://developer.mozilla.org/en-US/docs/Web/API/Window/requestAnimationFrame)

### 4.5 Arrowheads
```js
function arrow(x1,y1,x2,y2,head=8/scale){const a=Math.atan2(y2-y1,x2-x1);
  g.beginPath();g.moveTo(x1,y1);g.lineTo(x2,y2);
  g.lineTo(x2-head*Math.cos(a-0.45),y2-head*Math.sin(a-0.45));
  g.moveTo(x2,y2);g.lineTo(x2-head*Math.cos(a+0.45),y2-head*Math.sin(a+0.45));g.stroke()}
```

---

## 5. Proposed encoding for this dashboard

The point is that **each visual channel means exactly one thing.**

| Element | Channel | Encoding |
|---|---|---|
| Robot **state** | body fill (hue) + **inner glyph** | IDLE = hollow/grey body (standby). EXECUTING = blue + ▶ heading chevron. WORKING = blue + ● pulse-free dot. RETURNING = teal + ↩. CHARGING = teal + ⚡. DEAD = red ✕ on dark body. That is 4 hues; the glyph makes it CVD-safe. |
| Robot **battery** | **arc length** around the body (12 o'clock, clockwise) | Neutral light-grey arc when ≥35 %. Amber when 20–35 % (below `low_battery_return`). Red when <20 % (below `reserve`). A tiny tick at 80 % (`resume_charge`) is optional. Exact % in the tooltip, table and detail panel. |
| Robot **ID** | text next to the marker (top-right), 11 px CSS with halo | Always on for 18 robots. A "labels" toggle can hide them. |
| Selection | white or accent outer ring, 2 px CSS, plus the full route | The row is highlighted in the table too. |
| Task **kind** | **shape** | Pick ● circle · Transport ◆ diamond at pickup → ■ small square at drop-off, joined by a solid arrow · Inventory scan ▲ triangle (or hexagon) · Restock ✚ plus/square. Four shapes, one per kind. |
| Task **status** | fill vs outline | Waiting = hollow outline · Assigned or in progress = filled neutral · Deferred = dashed outline · Infeasible = red with ✕. |
| Task **priority** | size in at most 3 steps, or a small numeral on hover | Size reads poorly for exact values, so put the number in the table. |
| Work progress (optional) | arc around the task marker | Only if the API exposes progress. |
| Bases | neutral pad, faint bays | Labels with halo. Colour is reserved for robots and tasks. |
| Routes | dash style | Robot → target dashed. Pickup → drop-off solid with arrow. Target → nearest base (the reserve leg of `mission_energy`) dotted, **selected robot only**. This draws the three energy-model terms on the map. |

Status colours map onto Astro/Carbon semantics: normal = neutral or blue (InOrbit uses blue for OK),
caution = amber, serious/critical = red, standby/off = grey. Charging takes teal or cyan ("info", like rmf-web).

---

## 6. Prioritised checklist (22 items)

P1 = fixes a misreading or real bug · P2 = a clear readability gain · P3 = polish.

| # | Pri | Change | Why | Source |
|---|---|---|---|---|
| 1 | P1 | **Give each channel one meaning.** Battery becomes arc length around the robot. State becomes body hue + glyph. Stop reusing green/amber for state, battery and task status. | Today "green" means idle, good battery and assigned at once (audit A). Use length for quantities and hue or shape for categories. | [NN/g](https://www.nngroup.com/articles/dashboards-preattentive/), [Healey](https://www.csc2.ncsu.edu/faculty/healey/PP/) |
| 2 | P1 | **Add a redundant shape or glyph to every colour-coded status** (robot state glyphs, task-kind shapes, ✕ for DEAD and infeasible). | About 8 % of men have red–green CVD. WCAG 1.4.1 forbids colour-only meaning. | [WCAG 1.4.1](https://www.w3.org/WAI/WCAG21/Understanding/use-of-color.html), [Carbon](https://carbondesignsystem.com/patterns/status-indicator-pattern/), [NEI](https://www.nei.nih.gov/learn-about-eye-health/eye-conditions-and-diseases/color-blindness) |
| 3 | P1 | **Align battery colour bands with the model's thresholds** (35 / 20 / 5, 80 rejoin) and read them from `stats` or config rather than hard-coding. | The legend's 50/25 split doesn't match when robots actually act (audit B). | [Few bullet graph](https://www.perceptualedge.com/articles/misc/Bullet_Graph_Design_Spec.pdf) |
| 4 | P1 | **Scale the canvas for devicePixelRatio, and size text and lines in CSS px** (`/scale`). Minimum 11 px CSS on the map. | Labels currently render at ≈7–10 px and blur on Retina (audit E). | [MDN devicePixelRatio](https://developer.mozilla.org/en-US/docs/Web/API/Window/devicePixelRatio) |
| 5 | P1 | **Add a connection and staleness indicator** ("live · 0.3 s"; amber > 2 s; red "disconnected" > 5 s), and dim the map when stale. | A silent `catch` makes a dead backend look live (audit H). rmf-web shows Last Updated and flags outdated tasks. | [rmf-web robot table](https://github.com/open-rmf/rmf-web/blob/main/packages/rmf-dashboard-framework/src/components/robots/robot-table-datagrid.tsx), [task table](https://github.com/open-rmf/rmf-web/blob/main/packages/rmf-dashboard-framework/src/components/tasks/task-table-datagrid.tsx) |
| 6 | P1 | **Reserve saturated red for the truly abnormal** (DEAD, infeasible, battery < reserve). Keep normal states neutral. | Alarms only pop out if colour is rare. | [ISA-101 summary](https://blog.isa.org/the-high-performance-hmi), [Astro](https://github.com/wkbrd/astro-www/blob/main/src/pages/patterns/status-system.md) |
| 7 | P1 | **Fix non-text contrast:** marker ring vs fill ≥3:1, and replace the DEAD `#555` with a light ✕ on a dark body or a red outline. Add a 1 px dark outline to markers. | Measured 1.32:1 (blue on green) and 2.51:1 (DEAD) (audit D). | [WCAG 1.4.11](https://www.w3.org/WAI/WCAG21/Understanding/non-text-contrast.html) |
| 8 | P1 | **Stop rebuilding tables and the log with innerHTML every tick.** Keep row elements keyed by id and update cell text only, and prepend new log lines. | Rebuilding resets hover, scroll and selection (audit G). | [MDN Optimizing canvas](https://developer.mozilla.org/en-US/docs/Web/API/Canvas_API/Tutorial/Optimizing_canvas) (same principle: don't redo unchanged work) |
| 9 | P2 | **Task kinds as shapes** (pick ●, transport ◆→■ with arrow, scan ▲, restock ✚) plus a "kind" column with the same glyph in the tasks table. | Four kinds fit within the 5–6 indicator limit, and shape survives CVD. | [Carbon](https://carbondesignsystem.com/patterns/status-indicator-pattern/), [EU colour for categories](https://data.europa.eu/apps/data-visualisation-guide/colour-for-categories) |
| 10 | P2 | **Routes by dash style.** Solid arrow for pickup → drop-off, dashed for robot → target, dotted for target → base on the selected robot only. Other robots' lines at about 25 % alpha. | Shows the mission legs (and the energy model) without spaghetti. | rmf-web trajectory layer ([map.tsx](https://github.com/open-rmf/rmf-web/blob/main/packages/rmf-dashboard-framework/src/components/map/map.tsx)), [Shneiderman](https://www.cs.umd.edu/~ben/papers/Shneiderman1996eyes.pdf) |
| 11 | P2 | **Text halos on all map labels**, drawn last in the z-order. | Keeps IDs readable over lines, bays and other robots. | [EU text halos](https://data.europa.eu/apps/data-visualisation-guide/text-halos), [Mapbox halo width](https://docs.mapbox.com/android/maps/api/11.2.0/mapbox-maps-android/com.mapbox.maps.plugin.annotation.generated/-point-annotation-options/text-halo-width.html) |
| 12 | P2 | **Level of detail:** task IDs only on hover or select, and a "labels" toggle for robot IDs. Show the full route only for the selected robot. | rmf-web hides labels by default and offers layer toggles. Details on demand. | [rmf-web layers](https://github.com/open-rmf/rmf-web/blob/main/packages/rmf-dashboard-framework/src/components/map/layers-controller.tsx), [NN/g progressive disclosure](https://www.nngroup.com/articles/progressive-disclosure/) |
| 13 | P2 | **KPI tiles with context:** "Fleet 18 (3 charging · 0 lost)", "Avg battery 62 % · min 18 %", "Open 7 (2 deferred)", "Completed 412 · 2.8/s", "Handoffs 1". Put a **Lost/DEAD** tile in red only when > 0. | Numbers need comparison or exception context. | [Few](https://blogs.ischool.berkeley.edu/i247s13/files/2013/02/WhyMostDashboardsFail.pdf), [InOrbit summary view](https://www.inorbit.ai/docs) |
| 14 | P2 | **Event log:** show the sim-time `t` (already in the API), a severity glyph and colour (handoff = caution, infeasible = serious, dead = critical, deferred = standby), and filter chips by kind. Keep newest on top. Add `role="log"`. | Logs need timestamps and scannable severity. | [Astro Log](https://astrouxds.com/components/log), [MDN role=log](https://developer.mozilla.org/en-US/docs/Web/Accessibility/ARIA/Reference/Roles/log_role) |
| 15 | P2 | **Tables:** right-align numeric columns (battery, done, prio, cost), put the unit in the header ("battery %"), fix decimals, keep rules very faint, and use a tighter row height. | Standard table typography. | [Ström](https://mattstromawn.com/writing/tables/), [MDN font-variant-numeric](https://developer.mozilla.org/en-US/docs/Web/CSS/font-variant-numeric) |
| 16 | P2 | **Robots table sort option "by attention"** (DEAD → low battery → returning → working → idle), with id order as the default toggle. | InOrbit sorts errors and warnings first by default. | [InOrbit docs](https://www.inorbit.ai/docs) |
| 17 | P2 | **Tasks table: open tasks first** (in progress, waiting, deferred, infeasible). Collapse completed tasks to a count or the last N. Add columns: kind · pickup → drop-off · robot · status · age. | Today the oldest 40 hide new work (audit J). rmf-web shows Pickup and Destination columns. | [rmf-web task table](https://github.com/open-rmf/rmf-web/blob/main/packages/rmf-dashboard-framework/src/components/tasks/task-table-datagrid.tsx) |
| 18 | P2 | **Battery bar in table as a mini bullet graph:** a neutral bar with ticks at 35 % and 80 %, coloured only when below a threshold. | It shows the quantity and the decision thresholds in a small space. | [Few bullet graph](https://www.perceptualedge.com/articles/misc/Bullet_Graph_Design_Spec.pdf) |
| 19 | P2 | **Two-way selection:** clicking a task row highlights the task and its robot on the map, and selecting a robot highlights its task row. | rmf-web micro-apps share selection events. | [rmf-dashboard-framework](https://open-rmf.github.io/rmf-web/packages/rmf-dashboard-framework) |
| 20 | P3 | **Theme tokens for canvas:** read colours from CSS vars with `getComputedStyle` so light mode works, or pin the page to dark. Desaturate accents for dark. | Light mode currently fails contrast (audit F). | [Material dark theme](https://m2.material.io/design/color/dark-theme.html), [WCAG 1.4.3](https://www.w3.org/WAI/WCAG21/Understanding/contrast-minimum.html) |
| 21 | P3 | **Regroup controls by Gestalt proximity.** Put simulation controls (speed, auto tasks) in one group, operator actions (add task, force battery) in a separate "Operator" card, and the selected-robot panel directly beside the map. | Related things together, unrelated things separated by space. | [NN/g proximity](https://www.nngroup.com/articles/gestalt-proximity/) |
| 22 | P3 | **Glyph legend** drawn with the real canvas glyphs, grouped by channel. Move it to a compact strip under the map. | The current prose legend is long and mixes meanings. | [Astro status system](https://github.com/wkbrd/astro-www/blob/main/src/pages/patterns/status-system.md) |
| 23 | P3 | **Static layer cache plus rAF interpolation** of robot positions between 300 ms polls. | Smoother motion with less redraw. | [MDN Optimizing canvas](https://developer.mozilla.org/en-US/docs/Web/API/Canvas_API/Tutorial/Optimizing_canvas), [MDN rAF](https://developer.mozilla.org/en-US/docs/Web/API/Window/requestAnimationFrame) |
| 24 | P3 | **No blinking alarms.** Use a single 600 ms highlight when a new critical event arrives, and skip it under `prefers-reduced-motion`. | Flashing limits and motion sensitivity. | [WCAG 2.3.1](https://www.w3.org/WAI/WCAG21/Understanding/three-flashes-or-below-threshold.html), [MDN reduced motion](https://developer.mozilla.org/en-US/docs/Web/CSS/@media/prefers-reduced-motion) |

### Suggested order of work
1. Items 4 + 11 (DPR and halos). These are mechanical and make every later change visible.
2. Items 1, 2, 3, 6, 7 together (the encoding redesign), with the new glyph legend (22).
3. Item 9 + 10, when the four task kinds land in the API (`kind`, `pickup`, `dropoff` fields).
4. Items 5, 8, 14 (live-ops robustness: staleness, no full re-render, log).
5. Items 13, 15–19 (tiles and tables), then the rest.

---

## 7. Notes on honesty for the presentation and paper
- Say "follows WCAG 2.1 contrast guidance for text and markers" only after re-measuring with WebAIM.
- The vendor descriptions here (InOrbit, Locus, Geek+, Formant) come from their docs or marketing pages. Use
  "similar to" rather than "same as".
- rmf-web details are from its source on `main` as of this date and may change.

## Sources (all accessed 2026-11-27)
- Open-RMF rmf-web: https://open-rmf.github.io/rmf-web/packages/rmf-dashboard-framework ·
  https://github.com/open-rmf/rmf-web (robot-table-datagrid.tsx, task-table-datagrid.tsx, map.tsx, layers-controller.tsx, color-manager.ts)
- InOrbit docs: https://www.inorbit.ai/docs
- Formant: https://docs.formant.io/docs/fleet-observability · https://formant.io/features/manage-fleets/
- MiR: https://jk.solemedia.de/fileadmin/daten/Downloads/Intralogistik/MiR_Transportsystem/MiR_Fleet/MiRFleet-Betriebsanleitung.pdf · https://mirsupport.netlify.app/manuals/mir250/manual/usage/light_indicators_and_speaker_deckload
- Locus: https://locusrobotics.com/locusone/ai-business-intelligence/warehouse-monitoring-dashboard-and-reporting
- Geek+: https://www.geekplus.com/software
- Astro UXDS: https://www.astrouxds.com/patterns/status-system/ · https://astrouxds.com/components/log
- IBM Carbon status indicators: https://carbondesignsystem.com/patterns/status-indicator-pattern/
- NN/g: https://www.nngroup.com/articles/dashboards-preattentive/ · https://www.nngroup.com/articles/gestalt-proximity/ · https://www.nngroup.com/articles/progressive-disclosure/
- Healey, perception: https://www.csc2.ncsu.edu/faculty/healey/PP/
- Few: https://blogs.ischool.berkeley.edu/i247s13/files/2013/02/WhyMostDashboardsFail.pdf · https://www.perceptualedge.com/articles/misc/Bullet_Graph_Design_Spec.pdf
- Shneiderman 1996: https://www.cs.umd.edu/~ben/papers/Shneiderman1996eyes.pdf
- WCAG 2.1: use-of-color, contrast-minimum, non-text-contrast, three-flashes (w3.org/WAI/WCAG21/Understanding/…)
- Colour: https://jfly.uni-koeln.de/color/ · https://data.europa.eu/apps/data-visualisation-guide/colour-for-categories · https://www.nei.nih.gov/learn-about-eye-health/eye-conditions-and-diseases/color-blindness
- ISA-101 summaries: https://blog.isa.org/the-high-performance-hmi · https://yokogawa.com/us/library/resources/media-publications/isa-101-toward-a-more-effective-hmi-strategy
- Material dark theme: https://m2.material.io/design/color/dark-theme.html
- Tables: https://mattstromawn.com/writing/tables/ · https://alistapart.com/article/web-typography-tables/
- Canvas: https://developer.mozilla.org/en-US/docs/Web/API/Window/devicePixelRatio · https://developer.mozilla.org/en-US/docs/Web/API/Canvas_API/Tutorial/Optimizing_canvas · https://data.europa.eu/apps/data-visualisation-guide/text-halos
