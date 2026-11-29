const pptxgen = require('pptxgenjs');
const React = require('react');
const RDS = require('react-dom/server');
const sharp = require('sharp');
const fa = require('react-icons/fa');
const path = require('path');
// Build:  cd docs/presentation && npm i pptxgenjs@3.12.0 react@18.3.1 react-dom@18.3.1 react-icons@5.3.0 sharp
//         PPTX_SKILL_DIR=/path/to/pptx-skill NODE_PATH=$PWD/node_modules node build_deck.js
// PPTX_SKILL_DIR (optional): the Claude `pptx` skill, used to write theme colours into the deck.
// All numbers on the slides come from docs/results/*.txt and docs/STUDY_GUIDE.md.
const SKILL = process.env.PPTX_SKILL_DIR;
const OUT = path.join(__dirname, 'Battery_Swarm_Presentation.pptx');

const THEME = {
  name: 'Battery Swarm',
  headFontFace: 'Cambria', bodyFontFace: 'Calibri',
  colors: { dk1: '0B1F2A', lt1: 'FFFFFF', dk2: '15384A', lt2: 'EAF4F2',
    accent1: '1FB6A6', accent2: 'F5A623', accent3: '3D8BFD', accent4: 'E5484D',
    accent5: '2FB872', accent6: '7A8A96', hlink: '3D8BFD', folHlink: '7A8A96' },
};
const HEX = THEME.colors;

const pres = new pptxgen();
pres.layout = 'LAYOUT_16x9';           // 10 x 5.625
pres.title = 'Battery-Aware Robot Swarm';
pres.author = 'Hari Shankar N';
pres.theme = { headFontFace: THEME.headFontFace, bodyFontFace: THEME.bodyFontFace };
const C = pres.SchemeColor;

pres.defineSlideMaster({
  title: 'DARK', background: { color: C.text1 },
  objects: [],
  slideNumber: { x: 9.2, y: 5.2, w: 0.5, h: 0.3, color: C.accent6, fontSize: 10 },
});
pres.defineSlideMaster({
  title: 'LIGHT', background: { color: C.background1 },
  objects: [],
  slideNumber: { x: 9.2, y: 5.2, w: 0.5, h: 0.3, color: C.accent6, fontSize: 10 },
});

async function icon(Comp, color) {
  const svg = RDS.renderToStaticMarkup(React.createElement(Comp, { color: '#' + color, size: 256 }));
  const buf = await sharp(Buffer.from(svg)).png().toBuffer();
  return 'image/png;base64,' + buf.toString('base64');
}

function title(slide, text, dark) {
  slide.addText(text, { x: 0.5, y: 0.3, w: 9, h: 0.8, fontFace: 'Cambria', fontSize: 32, bold: true,
    color: dark ? C.background1 : C.text1, margin: 0, isTextBox: true, objectName: 'Title' });
}
function arrow(slide, x, y, w, h, color, opts = {}) {
  slide.addShape(pres.ShapeType.line, { x, y, w, h, flipH: !!opts.flipH, flipV: !!opts.flipV,
    line: { color, width: 2, endArrowType: 'triangle' } });
}
function line(slide, x, y, w, h, color) {
  slide.addShape(pres.ShapeType.line, { x, y, w, h, line: { color, width: 2 } });
}
function box(slide, x, y, w, h, fill, text, o = {}) {
  slide.addShape(pres.ShapeType.roundRect, { x, y, w, h, rectRadius: 0.1, fill: { color: fill },
    line: { color: o.line || fill, width: 1 } });
  slide.addText(text, { x, y, w, h, align: 'center', valign: 'middle', fontSize: o.size || 14, bold: o.bold !== false,
    color: o.color || C.background1, margin: 0.05, isTextBox: true, fontFace: 'Calibri' });
}
function panel(slide, x, y, w, h, fill) {
  slide.addShape(pres.ShapeType.roundRect, { x, y, w, h, rectRadius: 0.1, fill: { color: fill || C.background2 },
    line: { color: fill || C.background2 } });
}
const bullets = (items) => items.map((b, k) => ({ text: b, options: { bullet: true, breakLine: k < items.length - 1 } }));
const label = (s, t, x, y, w, h, color, o = {}) => s.addText(t, { x, y, w, h, fontSize: o.size || 11, color: color || C.accent6,
  align: o.align || 'center', margin: 0, isTextBox: true, bold: !!o.bold });

(async () => {
  const W = 'FFFFFF';
  const ic = {
    robot: await icon(fa.FaRobot, W), batt: await icon(fa.FaBatteryHalf, W), hand: await icon(fa.FaExchangeAlt, W),
    map: await icon(fa.FaMapMarkedAlt, W), click: await icon(fa.FaMousePointer, W), list: await icon(fa.FaListUl, W),
    speed: await icon(fa.FaTachometerAlt, W), log: await icon(fa.FaStream, W), plus: await icon(fa.FaPlus, W),
    plug: await icon(fa.FaChargingStation, W), cog: await icon(fa.FaCogs, W), pick: await icon(fa.FaBoxOpen, W),
    dolly: await icon(fa.FaDolly, W), scan: await icon(fa.FaBarcode, W), restock: await icon(fa.FaBoxes, W),
    route: await icon(fa.FaRoute, W), brain: await icon(fa.FaBrain, W), clock: await icon(fa.FaClock, W),
    shield: await icon(fa.FaShieldAlt, W), bug: await icon(fa.FaBug, W), eye: await icon(fa.FaEye, W),
  };
  const circle = (s, x, y, d, color, img) => {
    s.addShape(pres.ShapeType.ellipse, { x, y, w: d, h: d, fill: { color }, line: { color } });
    s.addImage({ data: img, x: x + d * 0.26, y: y + d * 0.26, w: d * 0.48, h: d * 0.48 });
  };
  const th = (t, o = {}) => ({ text: t, options: { bold: true, color: C.background1, fill: { color: C.text2 }, fontSize: 13, ...o } });
  const td = (t, o = {}) => ({ text: t, options: { fontSize: 12, color: C.text1, ...o } });
  const tableOpts = (x, y, w, colW, rowH) => ({ x, y, w, colW, border: { type: 'solid', pt: 0.5, color: C.accent6 }, rowH,
    fontFace: 'Calibri', valign: 'middle' });

  // ─────────────────────────────────────────────── Intro
  pres.addSection({ title: 'Intro' });
  let s = pres.addSlide({ masterName: 'DARK', sectionTitle: 'Intro' });
  circle(s, 0.7, 0.9, 1.1, C.accent1, ic.batt);
  s.addText('Battery-Aware Robot Swarm', { x: 0.7, y: 2.2, w: 8.6, h: 0.9, fontFace: 'Cambria', fontSize: 44, bold: true, color: C.background1, margin: 0, isTextBox: true });
  s.addText('Risk-bounded task allocation for a warehouse fleet on ROS 2', { x: 0.7, y: 3.15, w: 8.6, h: 0.5, fontSize: 20, color: C.accent1, margin: 0, isTextBox: true });
  s.addText('18 robots  ·  4 task kinds  ·  24 chargers  ·  ROS 2 Humble  ·  Docker', { x: 0.7, y: 4.5, w: 8.6, h: 0.4, fontSize: 14, color: C.accent6, margin: 0, isTextBox: true });
  s.addNotes('Opening: an 18-robot warehouse swarm, built as real ROS 2 nodes, that never sends a robot on a mission it is unlikely to finish and return from. Robots are identical; tasks come in four kinds. The admission rule is probabilistic, the drain is learned per robot, and a robot that runs low hands its task, and its load, to another robot. A live dashboard shows all of it.');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'Intro' });
  title(s, 'The problem: robots that die mid-task');
  [[ic.robot, C.accent4, 'Nearest-robot allocation ignores energy', 'A 20% robot gets a mission that needs 25%, and strands itself far from a charger.'],
   [ic.batt, C.accent2, 'A fixed battery reserve is the usual fix', 'But one margin for every task is too cautious for short jobs and too thin for long ones.'],
   [ic.hand, C.accent1, 'Our objective', 'Admit a robot only when it will very likely finish and get home; otherwise hand the task to one that can.'],
  ].forEach((r, i) => {
    const y = 1.45 + i * 1.25;
    circle(s, 0.5, y, 0.8, r[1], r[0]);
    s.addText(r[2], { x: 1.6, y: y - 0.05, w: 7.9, h: 0.4, fontSize: 20, bold: true, color: C.text1, margin: 0, isTextBox: true });
    s.addText(r[3], { x: 1.6, y: y + 0.38, w: 7.9, h: 0.6, fontSize: 16, color: C.accent6, margin: 0, isTextBox: true, valign: 'top' });
  });
  s.addNotes('A naive allocator picks the nearest robot without asking whether the battery covers travel, work and the trip home. The standard fix is a fixed reserve, say keep 20% after the mission. The weakness: the error in an energy estimate grows with the mission, so one fixed number is wrong in both directions. Our objective is the third row.');

  // ─────────────────────────────────────────────── Background
  pres.addSection({ title: 'Background' });
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'Background' });
  title(s, 'Where the idea comes from');
  [[C.accent3, 'Our synopsis', 'Battery Aware Multi Robot Using ROS 2', ['Robots broadcast battery state to each other', 'Bids penalised by distance to charger', 'Predict the point of no return, then hand the task off']],
   [C.accent1, 'Advaith and Tiwari, ICC 2024', 'Battery-aware hierarchical task allocation (B-HTA)', ['Market auction: lowest bid wins the task', 'Battery level and return trip inside the bid', 'Compared against battery-unaware allocation']],
  ].forEach((c, i) => {
    const x = 0.5 + i * 4.6;
    s.addShape(pres.ShapeType.roundRect, { x, y: 1.35, w: 4.3, h: 3.2, rectRadius: 0.1, fill: { color: C.background2 }, line: { color: c[0], width: 2 } });
    s.addText(c[1], { x: x + 0.25, y: 1.5, w: 3.8, h: 0.4, fontSize: 18, bold: true, color: c[0], margin: 0, isTextBox: true });
    s.addText(c[2], { x: x + 0.25, y: 1.95, w: 3.8, h: 0.6, fontSize: 14, italic: true, color: C.text1, margin: 0, isTextBox: true, valign: 'top' });
    s.addText(bullets(c[3]), { x: x + 0.25, y: 2.65, w: 3.8, h: 1.8, fontSize: 14, color: C.text1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 6 });
  });
  s.addText('This project turns those ideas into a running ROS 2 system, then adds to them.', { x: 0.5, y: 4.8, w: 9, h: 0.4, fontSize: 15, color: C.accent6, margin: 0, isTextBox: true });
  s.addNotes('Our synopsis cited the Advaith and Tiwari paper. The synopsis proposed battery telemetry, a cost-penalised auction and predictive handoff. The paper contributes the market auction with battery inside the bid. We built a working system on those ideas, then went further, as the next slides show.');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'Background' });
  title(s, 'Paper idea to our implementation');
  s.addTable([
    [th('Idea'), th('In the papers'), th('In our system')],
    [td('Battery in the bid'), td('Cost blends distance and remaining charge'), td('Bid = distance + energy% + workload (+ time until free)')],
    [td('Return trip counted'), td('Self cost includes pod to station'), td('Mission energy includes the trip to a charger')],
    [td('Battery model'), td('Linear: charge falls with distance'), td('Linear; hidden per-robot drain, learned online')],
    [td('Charge when low'), td('Charging task below a threshold'), td('Idle under 35% charges; rejoins at 80%')],
    [td('Safety margin'), td('Decline if it breaches the margin'), td('Risk gate: modelled P(end below 5%) ≤ 1%')],
    [td('Predictive handoff'), td('Hand off before the point of no return'), td('Checked every tick; load set down, task re-auctioned')],
    [td('Collision-free motion'), td('Listed as future work'), td('Heading planner; one-way aisles; one robot per charger')],
  ], tableOpts(0.5, 1.3, 9, [2.2, 3.2, 3.6], 0.45));
  s.addNotes('Walk down the table. The first rows are the same idea in both. The safety margin row is where we differ most: a probability bound instead of a fixed percentage. The handoff row adds that a carried load is set down so the next robot continues. The last row goes beyond the paper, which lists collision-free planning as future work.');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'Background' });
  title(s, 'What we added, and what we simplified');
  s.addText('Beyond the papers', { x: 0.5, y: 1.3, w: 4.3, h: 0.4, fontSize: 20, bold: true, color: C.accent1, margin: 0, isTextBox: true });
  s.addText(bullets(['Risk-bounded gate with a per-robot drain learned online', 'Four task kinds; loads handed on when a robot runs low',
    'Busy robots claim their next task by finish time', 'Planned relays for transports too long for one robot',
    'Warehouse floor with one-way aisles; live dashboard; tests']),
    { x: 0.5, y: 1.8, w: 4.3, h: 3.0, fontSize: 15, color: C.text1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 8 });
  s.addText('Simplified', { x: 5.2, y: 1.3, w: 4.3, h: 0.4, fontSize: 20, bold: true, color: C.accent2, margin: 0, isTextBox: true });
  s.addText(bullets(['One central allocator scores bids; robots only veto. Peer-to-peer bidding is future work',
    'Own heading planner instead of Nav2', 'No k-means zones; one flat auction is enough at this fleet size',
    'Routes specific to this warehouse; no charger queues']),
    { x: 5.2, y: 1.8, w: 4.3, h: 3.0, fontSize: 15, color: C.text1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 8 });
  s.addNotes('Say the right column before an examiner asks. The synopsis described decentralised bidding and Nav2; we built a central allocator with a robot-side veto and our own local planner. The decision logic is isolated in core, so those layers can be replaced. Routes are specific to this warehouse, and a blocked aisle is closed and routed around until the dead robot is collected.');

  // ─────────────────────────────────────────────── How it works
  pres.addSection({ title: 'How it works' });
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'How it works' });
  title(s, 'Architecture: three kinds of ROS 2 node');
  box(s, 0.5, 1.5, 2.1, 2.6, C.accent3, 'robot_node  × 18\n\none process per robot\nmoves, spends battery,\nre-checks its own cost', { size: 14 });
  box(s, 4.0, 1.5, 2.0, 2.6, C.text2, 'allocator_node\n\nthe auctioneer\nrisk gate, bids,\nrelays, learning', { size: 14 });
  box(s, 7.4, 1.5, 2.1, 2.6, C.accent1, 'dashboard_node\n\nHTTP on :8080\nlive map, tables,\ncontrols', { size: 14 });
  arrow(s, 2.6, 2.05, 1.4, 0, C.accent6); label(s, '/robot_states', 2.5, 1.72, 1.6, 0.3);
  arrow(s, 2.6, 2.75, 1.4, 0, C.accent6, { flipH: true }); label(s, '/task_assignment', 2.6, 2.4, 1.4, 0.3);
  arrow(s, 2.6, 3.55, 1.4, 0, C.accent6); label(s, '/task_released\n/task_completed', 2.6, 3.58, 1.4, 0.45);
  arrow(s, 6.0, 2.05, 1.4, 0, C.accent6); label(s, '/swarm_state 10 Hz\n/swarm_events', 5.9, 1.5, 1.6, 0.45);
  arrow(s, 6.0, 3.1, 1.4, 0, C.accent6, { flipH: true }); label(s, 'add_task\nset_auto_gen', 6.0, 3.15, 1.4, 0.45);
  s.addText('The dashboard also publishes /set_battery, /sim_speed and /robot_pickup straight to the robots.', { x: 0.5, y: 4.5, w: 9, h: 0.4, fontSize: 14, color: C.text1, margin: 0, isTextBox: true });
  s.addText('Robots never share memory. The allocator only knows what they broadcast, like real robots on a network.', { x: 0.5, y: 4.9, w: 8.6, h: 0.4, fontSize: 12, color: C.accent6, margin: 0, isTextBox: true });
  s.addNotes('A moving robot publishes its state at 20 Hz, one standing still at 2 Hz, and any change at once; that cut live CPU from 346% to 207% compared with 20 Hz from everyone. The allocator subscribes, runs the auction every 0.2 s and publishes assignments; robots reply with completed or released. The allocator publishes a timestamped swarm snapshot at 10 Hz for the dashboard. The core package has no ROS imports, so all the logic is unit-testable.');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'How it works' });
  title(s, 'The warehouse floor');
  const M = { x: 0.4, y: 1.25, k: 0.006 };                  // 1000 x 600 map units -> 6.0 x 3.6 in
  const R = (x0, y0, x1, y1, fill, o = {}) => s.addShape(pres.ShapeType.rect, { x: M.x + x0 * M.k, y: M.y + y0 * M.k,
    w: (x1 - x0) * M.k, h: (y1 - y0) * M.k, fill: { color: fill, transparency: o.t || 0 }, line: { color: o.line || fill, width: 0.75, dashType: o.dash || 'solid' } });
  R(0, 0, 1000, 600, C.background2, { line: C.accent6 });
  [['Receiving', 20, 330], ['Packing', 345, 655], ['Shipping', 670, 980]].forEach(d => {
    R(d[1], 525, d[2], 595, C.accent2, { t: 70, line: C.accent2, dash: 'dash' });
    label(s, d[0], M.x + d[1] * M.k, M.y + 535 * M.k, (d[2] - d[1]) * M.k, 0.3, C.text1, { size: 12 }); });
  for (let k = 0; k < 8; k++) {
    const x = 100 + 110 * k;
    R(x, 120, x + 30, 240, C.text2); R(x, 340, x + 30, 440, C.text2);
    R(x + 3, 244, x + 27, 264, C.accent1); R(x + 3, 444, x + 27, 464, C.accent1);
    R(374 - 13 + 36 * k, 20, 374 + 13 + 36 * k, 42, C.accent1);
  }
  for (let j = 0; j < 9; j++) [[140, 220], [350, 430]].forEach(([a, b]) =>
    arrow(s, M.x + (60 + 110 * j) * M.k, M.y + a * M.k, 0, (b - a) * M.k, C.accent6, { flipV: j % 2 === 1 }));
  label(s, 'Reserve storage', M.x + 0.1, M.y + 75 * M.k, 1.6, 0.25, C.text1, { size: 11, align: 'left' });
  label(s, 'Forward pick', M.x + 0.1, M.y + 298 * M.k, 1.6, 0.25, C.text1, { size: 11, align: 'left' });
  s.addText(bullets(['Goods flow: receiving → shelves → packing → shipping', 'Racks are solid; aisles are one-way, alternating',
    'Every distance is the route along the aisles', '24 chargers (green) beside the work, one robot each']),
    { x: 6.65, y: 1.25, w: 2.9, h: 2.25, fontSize: 14, color: C.text1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 6 });
  panel(s, 6.65, 3.6, 2.9, 1.25);
  s.addText([{ text: '+13% jobs', options: { fontSize: 22, bold: true, color: C.accent1, fontFace: 'Cambria', breakLine: true } },
    { text: 'from moving chargers next to the work; time spent driving to them fell from 14–17% to 5%', options: { fontSize: 12, color: C.text1 } }],
    { x: 6.75, y: 3.65, w: 2.7, h: 1.15, align: 'center', margin: 0, isTextBox: true, valign: 'middle' });
  s.addNotes('A U-shaped warehouse, all docks on one wall. Put-away goes from receiving to a shelf, orders from forward pick to packing, dispatch from packing to shipping; picks and restocks happen at forward-pick shelves and scans mostly in reserve storage. Two-way aisles jammed at their ends, so aisles are one-way, as in robot warehouses. Chargers were first all on the back wall, about 500 units from the docks; putting them at the rack ends gave 13% more jobs at saturation (5 seeds x 600 s, same seeds). Chargers only at the front, or a hub in the middle, stranded robots and were rejected.');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'How it works' });
  title(s, 'Robots are identical; tasks are not');
  const kinds = [
    [ic.pick, C.accent3, 'Pick', 'one shelf point', '3 s · 1.5–3%', '40% of tasks'],
    [ic.dolly, C.accent1, 'Transport', 'pickup → drop-off', '2 s + 2 s · 2–4%', 'loaded travel ×1.35'],
    [ic.scan, C.accent2, 'Inventory scan', 'one point', '8 s · 2–4%', 'long, low energy'],
    [ic.restock, C.accent4, 'Restock', 'one point', '15 s · 6–10%', 'longest, costliest'],
  ];
  kinds.forEach((k, i) => {
    const x = 0.5 + i * 2.3;
    panel(s, x, 1.35, 2.1, 2.75);
    circle(s, x + 0.65, 1.5, 0.8, k[1], k[0]);
    s.addText(k[2], { x, y: 2.4, w: 2.1, h: 0.4, align: 'center', fontSize: 18, bold: true, color: C.text1, margin: 0, isTextBox: true });
    s.addText(k[3], { x, y: 2.8, w: 2.1, h: 0.3, align: 'center', fontSize: 13, color: C.accent6, margin: 0, isTextBox: true });
    s.addText(k[4], { x, y: 3.15, w: 2.1, h: 0.35, align: 'center', fontSize: 15, bold: true, color: k[1], margin: 0, isTextBox: true });
    s.addText(k[5], { x, y: 3.55, w: 2.1, h: 0.3, align: 'center', fontSize: 12, color: C.accent6, margin: 0, isTextBox: true });
  });
  s.addText([
    { text: 'Why type-agnostic robots: ', options: { bold: true } },
    { text: 'warehouse fleets run identical drive units in a zone, and robot types would add a capability constraint that blurs the battery question.' },
  ], { x: 0.5, y: 4.35, w: 9, h: 0.7, fontSize: 14, color: C.text1, margin: 0, isTextBox: true, valign: 'top' });
  s.addNotes('Robots are type-agnostic: any robot can do any task, like the identical drive units of goods-to-person warehouses. The variety is in the tasks: how long they tie a robot up and how much energy the work uses. The 1.35 loaded factor comes from the MiR250 datasheet: 13 hours at maximum payload versus 17.5 hours empty. Restock to pick is about 5 to 1; a published warehouse model uses 6 to 1. Tasks appear where that work happens in the warehouse, at 0.65 tasks per simulated second, about 85% of fleet capacity.');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'How it works' });
  title(s, 'Life of one task');
  [['1', 'Created', 'Kind, position,\npriority, work;\ndrop-off if transport'],
   ['2', 'Auction', 'Idle and nearly\nfree robots bid;\ncheapest eligible\nwins'],
   ['3', 'Assigned', '/task_assignment\nto one robot'],
   ['4', 'Robot check', 'Robot re-costs\nwith its own\ndrain; may refuse'],
   ['5', 'Execute', 'Drive, work 3–15 s,\ncarry if transport;\nre-check every tick'],
   ['6', 'Done or\nreleased', 'Completed, or\ngiven back (load\nset down) and\nre-auctioned'],
  ].forEach((st, i) => {
    const x = 0.5 + i * 1.5;
    s.addShape(pres.ShapeType.ellipse, { x: x + 0.3, y: 1.5, w: 0.7, h: 0.7, fill: { color: i === 5 ? C.accent2 : C.accent1 }, line: { color: i === 5 ? C.accent2 : C.accent1 } });
    s.addText(st[0], { x: x + 0.3, y: 1.5, w: 0.7, h: 0.7, align: 'center', valign: 'middle', fontSize: 22, bold: true, color: C.background1, margin: 0, isTextBox: true });
    if (i < 5) arrow(s, x + 1.05, 1.85, 0.7, 0, C.accent6);
    s.addText(st[1], { x: x - 0.05, y: 2.4, w: 1.4, h: 0.6, align: 'center', fontSize: 16, bold: true, color: C.text1, margin: 0, isTextBox: true, valign: 'top' });
    s.addText(st[2], { x: x - 0.1, y: 3.1, w: 1.5, h: 1.3, align: 'center', fontSize: 12, color: C.accent6, margin: 0, isTextBox: true, valign: 'top' });
  });
  s.addText('Auction runs every 0.2 s; highest priority first.', { x: 0.5, y: 4.7, w: 9, h: 0.4, fontSize: 14, color: C.text1, margin: 0, isTextBox: true });
  s.addNotes('Trace one task. Step 2: busy robots can bid too, by when they will be free. Step 4: the robot has its own drain, unknown to the allocator, so it can refuse. Step 6 is the handoff path; a transport keeps its progress because the load is set down where the robot stops.');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'How it works' });
  title(s, 'The cost: travel + work + carry + trip home');
  box(s, 0.5, 1.3, 9, 0.7, C.text1, 'mission  =  travel(robot → task)  +  work  +  1.35 × travel(pickup → drop-off)  +  travel(end → charger)', { size: 15 });
  [['13.9%', 'travel to task', '462.7 units × 0.03', C.accent3], ['5.0%', 'the work itself', 'a pick: no carry leg', C.accent2],
   ['2.1%', 'task → nearest charger', '70.7 units × 0.03', C.accent1], ['21.0%', 'mission total', 'before the margin', C.text2]].forEach((t, i) => {
    const x = 0.5 + i * 2.3;
    panel(s, x, 2.25, 2.1, 1.55);
    s.addText(t[0], { x, y: 2.3, w: 2.1, h: 0.75, align: 'center', fontSize: 36, bold: true, color: t[3], margin: 0, isTextBox: true, fontFace: 'Cambria' });
    s.addText(t[1], { x, y: 3.05, w: 2.1, h: 0.35, align: 'center', fontSize: 14, bold: true, color: C.text1, margin: 0, isTextBox: true });
    s.addText(t[2], { x, y: 3.4, w: 2.1, h: 0.3, align: 'center', fontSize: 12, color: C.accent6, margin: 0, isTextBox: true });
  });
  s.addText([
    { text: 'With the risk margin the plan needs 35.7% and must leave 5%.', options: { bold: true, breakLine: true } },
    { text: 'Robot at 90%: eligible.   ', options: { color: C.accent5, bold: true } },
    { text: 'Robot at 35%: skipped, even if it is nearest.', options: { color: C.accent4, bold: true } },
  ], { x: 0.5, y: 4.05, w: 9, h: 0.7, fontSize: 16, color: C.text1, margin: 0, isTextBox: true, valign: 'top' });
  s.addNotes('Worked example: robot at (100,300), pick at (400,100), work 5%. Along the aisles that is 13.88 + 5.00 + 2.12 = 21.00%. The return trip is the key idea: a robot that can reach a task but not get home is the one we must not send. The risk gate on the next slide turns 21.0 into a planned need of (21.0 + 3 docking) × 1.485 = 35.7%, and requires 5% to be left: 90% passes, 35% does not.');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'How it works' });
  title(s, 'The risk gate scales with the mission');
  const E = [5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60];
  s.addChart(pres.ChartType.line, [
    { name: 'Fixed 20% reserve', labels: E.map(String), values: E.map(e => e + 20) },
    { name: 'Risk gate (1%)', labels: E.map(String), values: E.map(e => +(5 + (e + 3) * 1.486).toFixed(1)) },
  ], { x: 0.4, y: 1.2, w: 5.4, h: 3.7, chartColors: [HEX.accent6, HEX.accent1], lineSize: 3, lineDataSymbol: 'none',
    showTitle: true, title: 'Battery needed to accept a mission (%)', titleFontSize: 13, titleColor: HEX.dk1, titleFontFace: '+mn-lt',
    showLegend: true, legendPos: 'b', legendFontSize: 11, legendFontFace: '+mn-lt',
    catAxisTitle: 'Mission energy (%)', showCatAxisTitle: true, catAxisTitleFontSize: 11, catAxisTitleColor: HEX.accent6,
    catAxisLabelColor: HEX.accent6, valAxisLabelColor: HEX.accent6, catAxisLabelFontSize: 11, valAxisLabelFontSize: 11,
    catAxisLabelFontFace: '+mn-lt', valAxisLabelFontFace: '+mn-lt', valAxisMinVal: 0, valAxisMaxVal: 100,
    valGridLine: { color: 'DDE3E6', size: 0.5 }, catGridLine: { style: 'none' } });
  s.addText('P(end below 5%)  ≤  1%', { x: 6.1, y: 1.3, w: 3.4, h: 0.5, fontSize: 18, bold: true, color: C.text1, margin: 0, isTextBox: true });
  s.addText(bullets(['Drain is unknown: robots differ, and each mission varies ±10%',
    'Need = (mission + docking) × (mean + 2.33 × sd) ≈ 1.49 × mission',
    'Short jobs need less spare battery than the fixed rule, long jobs more',
    'Mean and sd are learned for each robot as it works']),
    { x: 6.1, y: 1.95, w: 3.4, h: 2.9, fontSize: 13, color: C.text1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 6 });
  s.addNotes('The core idea. The allocator does not know a robot\'s real drain: robots differ (1.0 to 1.3 times nominal) and each mission varies by about 10%. So it asks for a probability: at most a 1% chance the mission ends below the 5% safety floor. With a normal approximation that becomes need = (mission + docking allowance) times (mean + 2.33 sd). Because the margin is proportional to the mission, it crosses the fixed 20% line at about a 30% mission: below that it accepts robots the fixed rule would refuse; above it, it asks for more. Setting epsilon to 0 restores the old fixed rule, which we keep as the baseline.');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'How it works' });
  title(s, 'Each robot is a seven-state machine');
  box(s, 0.6, 1.5, 1.8, 0.75, C.accent5, 'IDLE');
  box(s, 3.6, 1.5, 1.8, 0.75, C.accent3, 'EXECUTING');
  box(s, 6.6, 1.5, 1.8, 0.75, C.accent3, 'WORKING');
  box(s, 6.6, 2.75, 1.8, 0.7, C.accent3, 'CARRYING');
  box(s, 3.6, 3.75, 1.8, 0.75, C.accent2, 'RETURNING');
  box(s, 0.6, 3.75, 1.8, 0.75, C.accent2, 'CHARGING');
  box(s, 6.6, 3.75, 1.8, 0.75, C.accent4, 'DEAD');
  arrow(s, 2.4, 1.875, 1.2, 0, C.accent6); label(s, 'assigned', 2.4, 1.52, 1.2, 0.3);
  arrow(s, 5.4, 1.875, 1.2, 0, C.accent6); label(s, 'arrived', 5.4, 1.52, 1.2, 0.3);
  arrow(s, 7.25, 2.25, 0, 0.5, C.accent6); label(s, 'loaded', 6.4, 2.36, 0.78, 0.28, C.accent6, { align: 'right' });
  arrow(s, 7.75, 2.25, 0, 0.5, C.accent6, { flipV: true }); label(s, 'at drop', 7.83, 2.36, 0.8, 0.28, C.accent6, { align: 'left' });
  line(s, 7.5, 1.25, 0, 0.25, C.accent6); line(s, 1.5, 1.25, 6.0, 0, C.accent6); arrow(s, 1.5, 1.25, 0, 0.25, C.accent6);
  label(s, 'done (or start the claimed next task)', 2.7, 0.98, 3.6, 0.26);
  arrow(s, 4.5, 2.25, 0, 1.5, C.accent4);
  label(s, 'remaining mission\ntoo risky', 4.6, 2.55, 1.6, 0.45, C.accent4, { align: 'left' });
  arrow(s, 2.4, 4.125, 1.2, 0, C.accent6, { flipH: true }); label(s, 'free charger', 2.4, 4.18, 1.2, 0.28);
  arrow(s, 1.0, 2.25, 0, 1.5, C.accent6, { flipV: true }); label(s, '≥ 80%', 1.05, 2.85, 0.7, 0.28, C.accent6, { align: 'left' });
  arrow(s, 5.4, 4.125, 1.2, 0, C.accent4); label(s, 'stranded', 5.4, 4.18, 1.2, 0.28, C.accent4);
  s.addText('Idle robots park in a free charger, never in an aisle. A load is set down where a robot aborts.', { x: 0.5, y: 4.75, w: 9, h: 0.4, fontSize: 13, color: C.text1, margin: 0, isTextBox: true });
  s.addNotes('A transport goes WORKING (load), CARRYING to the drop-off at 1.35 times the drain, then WORKING (unload). The abort check runs every tick while driving, working or carrying: if battery minus the remaining mission cost, using the robot\'s own drain, would fall below 5%, it releases the task. If it holds a load, it sets it down where it is. A returning robot takes the nearest free charger it can reach, one robot per charger, and rejoins at 80%. A dead robot raises an alert; a worker collects it and presses Picked up, which puts it in a free charger.');

  // ─────────────────────────────────────────────── The key behaviour
  pres.addSection({ title: 'The key behaviour' });
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'The key behaviour' });
  title(s, 'Handoff: the task, and its load, survive');
  panel(s, 0.5, 1.3, 3.7, 3.5);
  s.addText('Without battery awareness', { x: 0.7, y: 1.4, w: 3.3, h: 0.4, fontSize: 18, bold: true, color: C.accent4, margin: 0, isTextBox: true });
  s.addText(bullets(['Nearest robot is sent, battery 22%', 'Battery hits 0 far from a charger', 'Robot is stranded, task is lost', 'Demanding drain: 17 to 18 of 18 robots lost']),
    { x: 0.7, y: 1.9, w: 3.3, h: 2.6, fontSize: 15, color: C.text1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 8 });
  panel(s, 4.5, 1.3, 5.0, 3.5, C.accent1);
  s.addText('With it (this project)', { x: 4.7, y: 1.4, w: 4.6, h: 0.4, fontSize: 18, bold: true, color: C.background1, margin: 0, isTextBox: true });
  s.addText(bullets(['R15 is carrying T34; its projection says it would end below 5%',
    'R15 sets the load down, publishes /task_released and heads to a free charger',
    'T34 now starts where the load lies; R15 is skipped until it gains 10%',
    'Next auction: R2 picks the load up and finishes the delivery']),
    { x: 4.7, y: 1.9, w: 4.6, h: 2.8, fontSize: 15, color: C.background1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 8 });
  s.addNotes('The main demo, taken from a live run. In the dashboard: select a robot that is carrying a load, force its battery to 8%, apply. The event log shows the handoff with where the load was set down, and the next robot needs only the remaining part of the route. Without battery awareness, the comparison runs lose 17.6 of 18 robots on average under demanding drain (16.0 at default drain).');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'The key behaviour' });
  title(s, 'The allocator: a risk-gated auction');
  s.addText('Eligibility (hard gate)', { x: 0.5, y: 1.3, w: 4.2, h: 0.4, fontSize: 20, bold: true, color: C.accent1, margin: 0, isTextBox: true });
  s.addText(bullets(['Idle, or busy with no task claimed yet', 'P(end below 5%) ≤ 1%, with this robot\'s learned drain', 'Has not just given this task back']),
    { x: 0.5, y: 1.8, w: 4.2, h: 1.6, fontSize: 16, color: C.text1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 6 });
  s.addText('Bid (lower wins)', { x: 5.2, y: 1.3, w: 4.3, h: 0.4, fontSize: 20, bold: true, color: C.accent2, margin: 0, isTextBox: true });
  box(s, 5.2, 1.85, 4.3, 0.9, C.text1, 'time-until-free + distance\n+ 5 × energy% + 10 × workload', { size: 15 });
  s.addText('Workload spreads tasks across the fleet.', { x: 5.2, y: 2.85, w: 4.3, h: 0.4, fontSize: 14, color: C.accent6, margin: 0, isTextBox: true });
  panel(s, 0.5, 3.7, 9, 1.2);
  s.addText([
    { text: 'Nobody can afford it? ', options: { bold: true } }, { text: 'The task waits for a charged robot.   ', options: { breakLine: true } },
    { text: 'Too long for any robot? ', options: { bold: true } }, { text: 'A transport is split into relay legs; anything else is marked Infeasible.' },
  ], { x: 0.7, y: 3.75, w: 8.6, h: 1.1, fontSize: 15, color: C.text1, margin: 0, isTextBox: true, valign: 'middle' });
  s.addNotes('Energy is a hard gate, not a penalty: an ineligible robot is never offered the task. Among eligible robots, cost combines time until free (zero for an idle robot), distance, energy and workload. Tasks go highest priority first. It is greedy, not globally optimal, which is a stated limitation.');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'The key behaviour' });
  title(s, 'Three extensions on top of the gate');
  [[ic.clock, C.accent3, 'Finish-time bids', 'A robot finishing in 2 s next to a task can claim it as its next job, instead of calling an idle robot from across the map. The battery check covers both missions.', 'Biggest single gain: +36% jobs'],
   [ic.route, C.accent2, 'Planned relays', 'A transport too long for any robot is split into 2–4 legs that each pass the gate. A leg waits until the previous one delivers the load.', 'Serves every job, at some cost'],
   [ic.brain, C.accent1, 'Drain learning', 'After each mission the allocator compares battery used with the estimate and updates that robot\'s belief (a Bayesian update).', 'Learns the true drain; no extra jobs here'],
  ].forEach((c, i) => {
    const x = 0.5 + i * 3.07;
    panel(s, x, 1.3, 2.85, 3.65);
    circle(s, x + 0.2, 1.45, 0.7, c[1], c[0]);
    s.addText(c[2], { x: x + 1.0, y: 1.55, w: 1.75, h: 0.5, fontSize: 17, bold: true, color: C.text1, margin: 0, isTextBox: true, valign: 'middle' });
    s.addText(c[3], { x: x + 0.2, y: 2.3, w: 2.45, h: 1.85, fontSize: 13, color: C.text1, margin: 0, isTextBox: true, valign: 'top' });
    s.addText(c[4], { x: x + 0.2, y: 4.3, w: 2.45, h: 0.5, fontSize: 13, bold: true, color: c[1], margin: 0, isTextBox: true, valign: 'top' });
  });
  s.addNotes('Finish-time bids were your idea: a busy robot bids with eta times speed plus the distance from where its current task ends, and holds at most one claimed task. Relays exist so that, under heavy drain, long transports are not simply refused. Learning: battery used divided by nominal energy, folded into a Normal-Normal update per robot; the dashboard shows learned next to true. Results for each are on the evaluation slides.');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'The key behaviour' });
  title(s, 'Robots steer around each other');
  [[ic.robot, C.accent3, 'Broadcast position and velocity', '20 Hz while moving, 2 Hz when still; neighbours dead-reckon each other to the current instant.'],
   [ic.cog, C.accent1, 'Pick the best of 25 headings', 'Progress to goal, minus crowding; headings that get too close are rejected. Passing on the right.'],
   [ic.plug, C.accent2, 'One robot per charger', '24 chargers; a robot takes the nearest free one it can reach, and idle robots park there.'],
  ].forEach((r, i) => {
    const y = 1.35 + i * 1.0;
    circle(s, 0.5, y, 0.7, r[1], r[0]);
    s.addText(r[2], { x: 1.45, y: y - 0.03, w: 4.4, h: 0.35, fontSize: 17, bold: true, color: C.text1, margin: 0, isTextBox: true });
    s.addText(r[3], { x: 1.45, y: y + 0.33, w: 4.4, h: 0.55, fontSize: 13, color: C.accent6, margin: 0, isTextBox: true, valign: 'top' });
  });
  panel(s, 6.2, 1.35, 3.3, 3.0);
  s.addText([{ text: '18.0', options: { fontSize: 44, bold: true, color: C.accent1, fontFace: 'Cambria', breakLine: true } },
    { text: 'closest approach on live ROS 2 at 3× (contact = 26); 13 of ~69,000 samples below contact', options: { fontSize: 14, color: C.text1 } }],
    { x: 6.4, y: 1.5, w: 2.9, h: 2.7, align: 'center', margin: 0, isTextBox: true, valign: 'middle' });
  s.addText('Reactive avoidance over a network: it avoids collisions in practice, but it is not a hard guarantee.', { x: 0.5, y: 4.6, w: 9, h: 0.4, fontSize: 13, color: C.accent6, margin: 0, isTextBox: true });
  s.addNotes('Each robot is a 13-unit disc; decisions are decentralised, using only what neighbours broadcast. A jammed robot waits 4 s rather than jitter and waste battery. Measured with scripts/separation_check.py on the live system at 3x: closest 18.0 units over 45 s, 13 of about 69,000 pair samples below 26. Say "avoids collisions", not "guarantees no contact".');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'The key behaviour' });
  title(s, 'Two bugs that testing found');
  [[ic.bug, C.accent4, 'The refuse / re-offer loop', '12,000+ handoffs in a stress run', 'A robot refused a task with its real drain, looked idle again 0.2 s later, and was offered the same task again.', 'Fix: a task remembers the battery at which a robot gave it back; that robot waits until it has 10% more.'],
   [ic.route, C.accent2, 'The sealed aisle', '981 give-backs in one live run', 'Two idle robots parked side by side in a one-way aisle, with a dead one in its entrance. Loads were carried in, abandoned and re-auctioned forever.', 'Fix: idle robots park in a free charger. Checked live: every task finished and all 18 parked within 39 s.'],
  ].forEach((b, i) => {
    const x = 0.5 + i * 4.6;
    panel(s, x, 1.3, 4.3, 3.65);
    circle(s, x + 0.2, 1.45, 0.65, b[1], b[0]);
    s.addText(b[2], { x: x + 1.0, y: 1.45, w: 3.15, h: 0.4, fontSize: 17, bold: true, color: C.text1, margin: 0, isTextBox: true });
    s.addText(b[3], { x: x + 1.0, y: 1.85, w: 3.15, h: 0.3, fontSize: 13, bold: true, color: b[1], margin: 0, isTextBox: true });
    s.addText(b[4], { x: x + 0.2, y: 2.35, w: 3.9, h: 1.2, fontSize: 13, color: C.text1, margin: 0, isTextBox: true, valign: 'top' });
    s.addText(b[5], { x: x + 0.2, y: 3.65, w: 3.9, h: 1.1, fontSize: 13, bold: true, color: C.text2, margin: 0, isTextBox: true, valign: 'top' });
  });
  s.addNotes('Two good stories. The loop: a feedback between a robot refusing and an allocator that only sees broadcasts; it only showed up under harsh settings. The aisle: a robot stayed where its last task ended, so two idle ones could seal an aisle for good. It was found on the live system on an overloaded laptop, not in the simulations. Both have regression tests.');

  // ─────────────────────────────────────────────── The system
  pres.addSection({ title: 'The system' });
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'The system' });
  title(s, 'ROS 2 interface at a glance');
  s.addTable([
    [th('Topic / service'), th('Direction'), th('Carries')],
    [td('/robot_states'), td('robot → allocator'), td('pose, velocity, battery, state, task kind, ETA, progress (20 Hz moving, 2 Hz still)')],
    [td('/task_assignment'), td('allocator → robot'), td('task id, kind, pickup, drop-off, work cost and time')],
    [td('/task_completed'), td('robot → allocator'), td('robot id, task id')],
    [td('/task_released'), td('robot → allocator'), td('task id, reason, battery, where a load was set down')],
    [td('/swarm_state, /swarm_events'), td('allocator → dashboard'), td('timestamped snapshot (10 Hz); auction and handoff log')],
    [td('add_task, set_auto_gen'), td('dashboard → allocator'), td('services (add_task takes a kind and drop-off)')],
    [td('/set_battery, /sim_speed, /robot_pickup'), td('dashboard → robots'), td('demo override; time multiplier; worker collected a dead robot')],
  ], tableOpts(0.5, 1.3, 9, [2.6, 2.1, 4.3], 0.42));
  s.addNotes('Reference slide. Packages: swarm_interfaces (messages) and battery_swarm (nodes, core logic, launch). All tuning constants are ROS parameters taken from one configuration class, so robots and allocator always agree.');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'The system' });
  title(s, 'Dashboard tour: localhost:8080');
  [[ic.map, C.accent3, 'Live map', 'Warehouse plan, zoom and routes; state = colour + symbol'],
   [ic.click, C.accent1, 'Select robot or task', 'Route, next task and charger drawn; detail panel'],
   [ic.list, C.accent6, 'Tables', 'Robots sorted by attention; open tasks first'],
   [ic.log, C.accent2, 'Event log', 'Times, severity symbols, filters: handoffs, relays'],
   [ic.eye, C.accent5, 'Smooth and honest', 'Interpolated motion; live / stale indicator'],
   [ic.brain, C.accent1, 'Learned drain', 'Each robot\'s learned drain next to its true value'],
   [ic.plus, C.accent3, 'Add task', 'Pick a kind, place it on the map; or auto tasks'],
   [ic.batt, C.accent4, 'Force battery, Picked up', 'Set a robot to 8% to demo a handoff; collect a dead robot in its row'],
  ].forEach((f, i) => {
    const col = i % 2, row = Math.floor(i / 2);
    const x = 0.5 + col * 4.6, y = 1.3 + row * 0.95;
    circle(s, x, y, 0.65, f[1], f[0]);
    s.addText(f[2], { x: x + 0.8, y: y - 0.02, w: 3.6, h: 0.32, fontSize: 16, bold: true, color: C.text1, margin: 0, isTextBox: true });
    s.addText(f[3], { x: x + 0.8, y: y + 0.32, w: 3.6, h: 0.45, fontSize: 12, color: C.accent6, margin: 0, isTextBox: true, valign: 'top' });
  });
  s.addNotes('Live demo here, at 3x. The page follows researched readability rules: one meaning per visual channel, never colour alone, red only for real problems. Click a robot: its route, its claimed next task and the charger it would use are drawn. Point at the drain column: learned versus true. Then select a carrying robot, force 8%, and show the handoff and the load being picked up by another robot.');

  // ─────────────────────────────────────────────── Proof
  pres.addSection({ title: 'Proof' });
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'Proof' });
  title(s, 'What has been verified');
  [['74', 'automated tests (no ROS needed)', C.accent1], ['18', 'live ROS 2 robot nodes', C.accent3], ['PASS', 'end-to-end handoff after every change', C.accent5], ['5 × 15', 'seeded runs: 5 seeds, 15 policy arms', C.accent2]].forEach((t, i) => {
    const x = 0.5 + i * 2.3;
    panel(s, x, 1.4, 2.1, 1.9);
    s.addText(t[0], { x, y: 1.55, w: 2.1, h: 0.9, align: 'center', fontSize: 40, bold: true, color: t[2], margin: 0, isTextBox: true, fontFace: 'Cambria' });
    s.addText(t[1], { x: x + 0.1, y: 2.5, w: 1.9, h: 0.7, align: 'center', fontSize: 14, color: C.text1, margin: 0, isTextBox: true, valign: 'top' });
  });
  s.addText([
    { text: 'End-to-end test: ', options: { bold: true } },
    { text: 'force a working robot to 8%; require it to give the task back and a different robot to complete it.', options: { breakLine: true } },
    { text: 'Ablation: ', options: { bold: true } },
    { text: 'same tasks, robots and seeds for every policy; 95% confidence intervals; two loads, two drain profiles.' },
  ], { x: 0.5, y: 3.65, w: 9, h: 1.3, fontSize: 15, color: C.text1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 6 });
  s.addNotes('The tests run without ROS. The smoke test runs against 18 real nodes in Docker and passed after every change. The ablation runs headless with the same core code, so seeds, tasks, drain factors and noise are identical across policies; results in docs/results/ablation.txt.');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'Proof' });
  title(s, 'What each part buys');
  s.addChart(pres.ChartType.bar, [
    { name: 'Jobs completed', labels: ['Fixed 20%', 'Risk gate', '+ finish-time', '+ learning', 'Oracle'], values: [253, 261, 355, 344, 344] },
  ], { x: 0.4, y: 1.2, w: 5.4, h: 3.75, barDir: 'col', chartColors: [HEX.accent1],
    showTitle: true, title: 'Jobs per 400 s run, saturated load, default drain', titleFontSize: 13, titleColor: HEX.dk1, titleFontFace: '+mn-lt',
    showValue: true, dataLabelPosition: 'outEnd', dataLabelFontSize: 11, dataLabelColor: HEX.dk1, dataLabelFontFace: '+mn-lt',
    showLegend: false, catAxisLabelColor: HEX.accent6, valAxisLabelColor: HEX.accent6, catAxisLabelFontSize: 11, valAxisLabelFontSize: 11,
    catAxisLabelFontFace: '+mn-lt', valAxisLabelFontFace: '+mn-lt', valAxisMinVal: 0, valAxisMaxVal: 400,
    valGridLine: { color: 'DDE3E6', size: 0.5 }, catGridLine: { style: 'none' } });
  s.addTable([
    [th('Saturated', { fontSize: 12 }), th('Fixed', { fontSize: 12, align: 'center' }), th('Risk gate', { fontSize: 12, align: 'center' })],
    [td('Handoffs, default'), td('51', { align: 'center' }), td('3.6', { align: 'center', bold: true })],
    [td('Handoffs, demanding'), td('186', { align: 'center' }), td('2.8', { align: 'center', bold: true })],
    [td('Jobs, demanding'), td('226', { align: 'center' }), td('292 (+66)', { align: 'center', bold: true })],
  ], tableOpts(6.1, 1.35, 3.4, [1.75, 0.7, 0.95], 0.4));
  s.addText(bullets(['Finish-time bids: 261 → 355 jobs (+36%)', 'Gate alone, default drain: +8 ± 12, within noise; its gain is fewer handoffs', 'Learning: no measurable change']),
    { x: 6.1, y: 3.2, w: 3.4, h: 1.6, fontSize: 13, color: C.text1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 6 });
  s.addNotes('Saturated load means more tasks than the fleet can do, so it measures capacity. 5 seeds of 400 s on the warehouse floor, 95% confidence intervals. The risk gate alone adds 8 plus or minus 12 jobs at default drain, which is within noise, but cuts handoffs from 51 to 3.6; at demanding drain it adds 66 plus or minus 11 jobs and cuts handoffs from 186 to 2.8. Finish-time bids are the biggest gain: 261 to 355 jobs. The fixed rule given the same extras reaches 311, with 321 handoffs. Drain learning adds nothing measurable (344 against 355, overlapping intervals), and neither does an allocator told the true drains, so knowing the drain is not the bottleneck. Relays cost capacity: the full system completes 264 jobs at demanding drain against 292 for the gate alone. Raw numbers in docs/results/ablation.txt.');

  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'Proof' });
  title(s, 'Does the gate keep its promise?');
  s.addTable([
    [th('Promise ε', { align: 'center' }), th('Default drain', { align: 'center' }), th('Demanding drain', { align: 'center' }), th('Robot refusals', { align: 'center' })],
    [td('20%', { align: 'center' }), td('1.09%', { align: 'center' }), td('3.98%', { align: 'center' }), td('39.9%', { align: 'center' })],
    [td('10%', { align: 'center' }), td('1.25%', { align: 'center' }), td('2.09%', { align: 'center' }), td('23.4%', { align: 'center' })],
    [td('5%', { align: 'center' }), td('1.26%', { align: 'center' }), td('1.71%', { align: 'center' }), td('13.6%', { align: 'center' })],
    [td('1%', { align: 'center', bold: true }), td('0.63%', { align: 'center', bold: true }), td('1.41%', { align: 'center', bold: true }), td('1.6%', { align: 'center', bold: true })],
    [td('0.1%', { align: 'center' }), td('0.18%', { align: 'center' }), td('0.83%', { align: 'center' }), td('0.3%', { align: 'center' })],
  ], tableOpts(0.5, 1.3, 5.6, [1.2, 1.5, 1.6, 1.3], 0.42));
  s.addText('Share of accepted missions that ended in a low-battery give-back or a dead robot (3 seeds × 400 s, saturated load; refusals at default drain).', { x: 0.5, y: 3.95, w: 5.6, h: 0.6, fontSize: 12, color: C.accent6, margin: 0, isTextBox: true, valign: 'top' });
  panel(s, 6.4, 1.3, 3.1, 2.75);
  s.addText(bullets(['Kept at 1% under default drain (0.63%)', 'Slightly above 1% under demanding drain (1.41%)', 'Was 1.8–2.2% until robots could reverse a little in an aisle', 'An upper bound: robots give up before they reach 5%']),
    { x: 6.6, y: 1.45, w: 2.75, h: 3.0, fontSize: 13, color: C.text1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 8 });
  s.addNotes('This checks the novelty directly. For each epsilon we count, over every mission robots accepted, those that ended in a low-battery give-back or a dead robot: an upper bound on real violations, because robots abort before they reach the floor. At the default 1%: 0.63% at default drain, kept; 1.41% at demanding drain, slightly above (13 of 922 missions). At 0.1% it is exceeded (0.18% and 0.83%). The first warehouse version measured 1.8% and 2.2%. A controlled test found why: with robots ignoring each other it fell to 0.04%, and in 85% of bad endings the remaining route had jumped in one step. A robot nudged just past its target in a one-way aisle had to loop round the next one. Letting it reverse up to 60 units fixed most of it. Raw numbers in docs/results/calibration.txt.');

  s = pres.addSlide({ masterName: 'DARK', sectionTitle: 'Proof' });
  title(s, 'Limits and next steps', true);
  s.addText('Limits', { x: 0.5, y: 1.3, w: 4.2, h: 0.4, fontSize: 20, bold: true, color: C.accent2, margin: 0, isTextBox: true });
  s.addText(bullets(['1% promise slightly exceeded under demanding drain (1.4%)', 'A dead robot closes its aisle until a worker collects it', 'Greedy central auction; a single point of failure',
    'Relays cost capacity; learning adds no throughput yet', 'Simulation only; linear battery model']),
    { x: 0.5, y: 1.8, w: 4.2, h: 3.0, fontSize: 15, color: C.background1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 8 });
  s.addText('Next', { x: 5.2, y: 1.3, w: 4.3, h: 0.4, fontSize: 20, bold: true, color: C.accent1, margin: 0, isTextBox: true });
  s.addText(bullets(['Chargers with queues; bid on expected wait', 'Account for congestion in the risk gate', 'Relay points at chargers, not equal legs',
    'Robot state timeline and replay on the dashboard', 'Gazebo / Nav2, then real robots']),
    { x: 5.2, y: 1.8, w: 4.3, h: 3.0, fontSize: 15, color: C.background1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 8 });
  s.addNotes('Be upfront: these are replaceable layers, and the decision logic in core can sit on top of a physics simulator unchanged. The next steps are listed in the study guide, section 13.');

  await pres.writeFile({ fileName: OUT });
  if (SKILL) {
    const { applyTheme } = require(path.join(SKILL, 'scripts', 'apply_theme.js'));
    await applyTheme(OUT, THEME);
  } else {
    console.warn('PPTX_SKILL_DIR not set: theme colours not applied (scheme colours fall back to Office defaults)');
  }
  console.log('built', OUT);
})();
