const pptxgen = require('pptxgenjs');
const React = require('react');
const RDS = require('react-dom/server');
const sharp = require('sharp');
const fa = require('react-icons/fa');
const path = require('path');
// Optional: directory of the Claude `pptx` skill, used to write theme colours into the deck.
//   PPTX_SKILL_DIR=/path/to/pptx NODE_PATH=$PWD/node_modules node build_deck.js
const SKILL = process.env.PPTX_SKILL_DIR;
const OUT = path.join(__dirname, '..', 'Battery_Swarm_Presentation.pptx');

const THEME = {
  name: 'Battery Swarm',
  headFontFace: 'Cambria', bodyFontFace: 'Calibri',
  colors: { dk1: '0B1F2A', lt1: 'FFFFFF', dk2: '15384A', lt2: 'EAF4F2',
    accent1: '1FB6A6', accent2: 'F5A623', accent3: '3D8BFD', accent4: 'E5484D',
    accent5: '2FB872', accent6: '7A8A96', hlink: '3D8BFD', folHlink: '7A8A96' },
};

const pres = new pptxgen();
pres.layout = 'LAYOUT_16x9';           // 10 x 5.625
pres.title = 'Battery-Aware Robot Swarm';
pres.author = 'Hari Shankar N';
pres.theme = { headFontFace: THEME.headFontFace, bodyFontFace: THEME.bodyFontFace };
const C = pres.SchemeColor;
const W = 10, H = 5.625;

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
function box(slide, x, y, w, h, fill, text, o = {}) {
  slide.addShape(pres.ShapeType.roundRect, { x, y, w, h, rectRadius: 0.1, fill: { color: fill },
    line: { color: o.line || fill, width: 1 } });
  slide.addText(text, { x, y, w, h, align: 'center', valign: 'middle', fontSize: o.size || 14, bold: o.bold !== false,
    color: o.color || C.background1, margin: 0.05, isTextBox: true, fontFace: 'Calibri' });
}

(async () => {
  const ic = {
    robot: await icon(fa.FaRobot, 'FFFFFF'), batt: await icon(fa.FaBatteryHalf, 'FFFFFF'),
    bolt: await icon(fa.FaBolt, 'FFFFFF'), hand: await icon(fa.FaExchangeAlt, 'FFFFFF'),
    map: await icon(fa.FaMapMarkedAlt, 'FFFFFF'), click: await icon(fa.FaMousePointer, 'FFFFFF'),
    list: await icon(fa.FaListUl, 'FFFFFF'), speed: await icon(fa.FaTachometerAlt, 'FFFFFF'),
    log: await icon(fa.FaStream, 'FFFFFF'), plus: await icon(fa.FaPlus, 'FFFFFF'),
    plug: await icon(fa.FaChargingStation, 'FFFFFF'), tasks: await icon(fa.FaTasks, 'FFFFFF'),
    flag: await icon(fa.FaFlagCheckered, 'FFFFFF'), cog: await icon(fa.FaCogs, 'FFFFFF'),
  };
  const circle = (s, x, y, d, color, img) => {
    s.addShape(pres.ShapeType.ellipse, { x, y, w: d, h: d, fill: { color }, line: { color } });
    s.addImage({ data: img, x: x + d * 0.26, y: y + d * 0.26, w: d * 0.48, h: d * 0.48 });
  };

  // 1 ── Title
  pres.addSection({ title: 'Intro' });
  let s = pres.addSlide({ masterName: 'DARK', sectionTitle: 'Intro' });
  circle(s, 0.7, 1.0, 1.1, C.accent1, ic.batt);
  s.addText('Battery-Aware Robot Swarm', { x: 0.7, y: 2.3, w: 8.6, h: 0.9, fontFace: 'Cambria', fontSize: 44, bold: true, color: C.background1, margin: 0, isTextBox: true });
  s.addText('Cost-based task allocation, return-to-charge and live handoff on ROS 2', { x: 0.7, y: 3.25, w: 8.6, h: 0.5, fontSize: 20, color: C.accent1, margin: 0, isTextBox: true });
  s.addText('18 robots  ·  3 charging bases  ·  ROS 2 Humble  ·  Docker', { x: 0.7, y: 4.5, w: 8.6, h: 0.4, fontSize: 14, color: C.accent6, margin: 0, isTextBox: true });
  s.addNotes('Opening: this project is a swarm of 18 simulated robots that allocate tasks by energy cost. The core idea: never send a robot on a mission it cannot finish and return from. Everything runs as real ROS 2 nodes in Docker, with a localhost dashboard.');

  // 2 ── Problem
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'Intro' });
  title(s, 'The problem: robots that die mid-task');
  const rows = [
    [ic.robot, C.accent4, 'Nearest-robot allocation ignores energy', 'A 20% robot gets a mission that needs 25%, and strands itself far from a charger.'],
    [ic.batt, C.accent2, 'A lost robot is a lost task', 'The task is dropped, the robot is gone, and the rest of the swarm has no warning.'],
    [ic.hand, C.accent1, 'Our objective', 'Cost every task before assigning it. If it is too expensive, hand it to a robot that can finish it.'],
  ];
  rows.forEach((r, i) => {
    const y = 1.45 + i * 1.25;
    circle(s, 0.5, y, 0.8, r[1], r[0]);
    s.addText(r[2], { x: 1.6, y: y - 0.05, w: 7.9, h: 0.4, fontSize: 20, bold: true, color: C.text1, margin: 0, isTextBox: true });
    s.addText(r[3], { x: 1.6, y: y + 0.38, w: 7.9, h: 0.6, fontSize: 16, color: C.accent6, margin: 0, isTextBox: true, valign: 'top' });
  });
  s.addNotes('Set up the contrast. A naive allocator picks the nearest robot. It does not consider whether the battery covers travel, work and the trip home. Our objective is the third row.');

  // 3 ── Architecture
  pres.addSection({ title: 'How it works' });
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'How it works' });
  title(s, 'Architecture: three kinds of ROS 2 node');
  box(s, 0.5, 1.5, 2.1, 2.6, C.accent3, 'robot_node  × 18\n\none process per robot\nmoves, spends battery,\nre-checks its own cost', { size: 14 });
  box(s, 4.0, 1.5, 2.0, 2.6, C.text2, 'allocator_node\n\nthe auctioneer\ncosts missions,\nassigns and re-auctions', { size: 14 });
  box(s, 7.4, 1.5, 2.1, 2.6, C.accent1, 'dashboard_node\n\nHTTP on :8080\nlive map, tables,\ncontrols', { size: 14 });
  const lab = (t, x, y, h) => s.addText(t, { x, y, w: 1.4, h, fontSize: 11, color: C.accent6, align: 'center', margin: 0, isTextBox: true });
  arrow(s, 2.6, 2.05, 1.4, 0, C.accent6); lab('/robot_states', 2.6, 1.72, 0.3);
  arrow(s, 2.6, 2.75, 1.4, 0, C.accent6, { flipH: true }); lab('/task_assignment', 2.6, 2.4, 0.3);
  arrow(s, 2.6, 3.55, 1.4, 0, C.accent6); lab('/task_released\n/task_completed', 2.6, 3.58, 0.45);
  arrow(s, 6.0, 2.05, 1.4, 0, C.accent6); lab('/swarm_state\n/swarm_events', 6.0, 1.5, 0.45);
  arrow(s, 6.0, 3.1, 1.4, 0, C.accent6, { flipH: true }); lab('add_task\nset_auto_gen', 6.0, 3.15, 0.45);
  s.addText('Dashboard also publishes /set_battery and /sim_speed straight to the robots', { x: 0.5, y: 4.5, w: 9, h: 0.4, fontSize: 14, color: C.text1, margin: 0, isTextBox: true });
  s.addText('Robots never share memory. The allocator only knows what they broadcast, like real robots on a network.', { x: 0.5, y: 4.9, w: 8.6, h: 0.4, fontSize: 12, color: C.accent6, margin: 0, isTextBox: true });
  s.addNotes('Walk left to right. Robots publish state at 5 Hz. The allocator subscribes, runs the auction every 0.2 s and publishes assignments. Robots reply with completed or released. The dashboard is just another node: it subscribes to swarm state, calls services, and publishes two control topics. Also mention the core/ package has no ROS imports so the logic is unit-testable.');

  // 4 ── Life of a task
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'How it works' });
  title(s, 'Life of one task');
  const steps = [
    ['1', 'Created', 'Pending, with\nposition, priority,\nwork cost'],
    ['2', 'Auction', 'Every idle robot\nis costed; the\ncheapest eligible\nwins'],
    ['3', 'Assigned', '/task_assignment\nto one robot'],
    ['4', 'Robot check', 'Robot re-costs\nwith its own\ndrain; may refuse'],
    ['5', 'Execute', 'Drive, work 2 s,\nre-check every\ntick'],
    ['6', 'Done or\nreleased', 'Completed, or\ngiven back and\nre-auctioned'],
  ];
  steps.forEach((st, i) => {
    const x = 0.5 + i * 1.5;
    s.addShape(pres.ShapeType.ellipse, { x: x + 0.3, y: 1.5, w: 0.7, h: 0.7, fill: { color: i === 5 ? C.accent2 : C.accent1 }, line: { color: i === 5 ? C.accent2 : C.accent1 } });
    s.addText(st[0], { x: x + 0.3, y: 1.5, w: 0.7, h: 0.7, align: 'center', valign: 'middle', fontSize: 22, bold: true, color: C.background1, margin: 0, isTextBox: true });
    if (i < 5) arrow(s, x + 1.05, 1.85, 0.7, 0, C.accent6);
    s.addText(st[1], { x: x - 0.05, y: 2.4, w: 1.4, h: 0.6, align: 'center', fontSize: 16, bold: true, color: C.text1, margin: 0, isTextBox: true, valign: 'top' });
    s.addText(st[2], { x: x - 0.1, y: 3.1, w: 1.5, h: 1.2, align: 'center', fontSize: 12, color: C.accent6, margin: 0, isTextBox: true, valign: 'top' });
  });
  s.addText('Auction runs every 0.2 s; highest priority first.', { x: 0.5, y: 4.7, w: 9, h: 0.4, fontSize: 14, color: C.text1, margin: 0, isTextBox: true });
  s.addNotes('Trace one task. Emphasise step 4: the robot has its own drain factor, unknown to the allocator, so it can refuse. Step 6 is the handoff path covered later.');

  // 5 ── Energy model
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'How it works' });
  title(s, 'The cost: travel + work + trip home');
  box(s, 0.5, 1.3, 9, 0.7, C.text1, 'mission energy  =  travel(robot → task)  +  work cost  +  travel(task → nearest base)', { size: 16 });
  const tiles = [['10.8%', 'travel to task', '360.6 units × 0.03', C.accent3], ['5.0%', 'the task itself', 'work cost', C.accent2], ['6.7%', 'task → nearest base', '223.6 units × 0.03', C.accent1], ['22.5%', 'mission total', 'must leave ≥ 20%', C.text2]];
  tiles.forEach((t, i) => {
    const x = 0.5 + i * 2.3;
    s.addShape(pres.ShapeType.roundRect, { x, y: 2.25, w: 2.1, h: 1.55, rectRadius: 0.1, fill: { color: C.background2 }, line: { color: C.background2 } });
    s.addText(t[0], { x, y: 2.3, w: 2.1, h: 0.75, align: 'center', fontSize: 36, bold: true, color: t[3], margin: 0, isTextBox: true, fontFace: 'Cambria' });
    s.addText(t[1], { x, y: 3.05, w: 2.1, h: 0.35, align: 'center', fontSize: 14, bold: true, color: C.text1, margin: 0, isTextBox: true });
    s.addText(t[2], { x, y: 3.4, w: 2.1, h: 0.3, align: 'center', fontSize: 12, color: C.accent6, margin: 0, isTextBox: true });
  });
  s.addText([
    { text: 'Robot at 90%: ', options: { bold: true } }, { text: '90 − 22.5 = 67.5 ≥ 20  → eligible', options: { color: C.accent5, bold: true, breakLine: true } },
    { text: 'Robot at 35%: ', options: { bold: true } }, { text: '35 − 22.5 = 12.5 < 20  → skipped, even if nearest', options: { color: C.accent4, bold: true } },
  ], { x: 0.5, y: 4.05, w: 9, h: 0.9, fontSize: 16, color: C.text1, margin: 0, isTextBox: true, valign: 'top' });
  s.addNotes('Worked example from the study guide. Robot at (100,300), task at (400,100), work cost 5%. The return trip is the key idea: a robot that can reach a task but not get home is the one we must not send. Energy per map unit is 0.03%, so 800 units is about 24%.');

  // 6 ── State machine
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'How it works' });
  title(s, 'Each robot is a six-state machine');
  box(s, 0.6, 1.5, 1.8, 0.8, C.accent5, 'IDLE');
  box(s, 3.6, 1.5, 1.8, 0.8, C.accent3, 'EXECUTING');
  box(s, 6.6, 1.5, 1.8, 0.8, C.accent3, 'WORKING');
  box(s, 3.6, 3.6, 1.8, 0.8, C.accent2, 'RETURNING');
  box(s, 0.6, 3.6, 1.8, 0.8, C.accent2, 'CHARGING');
  box(s, 6.6, 3.6, 1.8, 0.8, C.accent4, 'DEAD');
  arrow(s, 2.4, 1.9, 1.2, 0, C.accent6); s.addText('assigned', { x: 2.4, y: 1.55, w: 1.2, h: 0.3, fontSize: 11, color: C.accent6, align: 'center', margin: 0, isTextBox: true });
  arrow(s, 5.4, 1.9, 1.2, 0, C.accent6); s.addText('arrived', { x: 5.4, y: 1.55, w: 1.2, h: 0.3, fontSize: 11, color: C.accent6, align: 'center', margin: 0, isTextBox: true });
  // WORKING -> IDLE elbow (done)
  s.addShape(pres.ShapeType.line, { x: 7.5, y: 2.3, w: 0, h: 0.65, line: { color: C.accent6, width: 2 } });
  s.addShape(pres.ShapeType.line, { x: 1.9, y: 2.95, w: 5.6, h: 0, line: { color: C.accent6, width: 2 } });
  arrow(s, 1.9, 2.3, 0, 0.65, C.accent6, { flipV: true });
  s.addText('task done', { x: 5.7, y: 3.0, w: 1.0, h: 0.28, fontSize: 11, color: C.accent6, margin: 0, align: 'center', isTextBox: true });
  // EXECUTING -> RETURNING
  arrow(s, 4.5, 2.3, 0, 1.3, C.accent4);
  s.addText('remaining mission\ntoo expensive', { x: 4.6, y: 2.45, w: 1.9, h: 0.45, fontSize: 11, color: C.accent4, margin: 0, isTextBox: true });
  arrow(s, 2.4, 4.0, 1.2, 0, C.accent6, { flipH: true }); // RETURNING -> CHARGING
  s.addText('at base', { x: 2.4, y: 4.05, w: 1.2, h: 0.28, fontSize: 11, color: C.accent6, align: 'center', margin: 0, isTextBox: true });
  arrow(s, 1.0, 2.3, 0, 1.3, C.accent6, { flipV: true }); // CHARGING -> IDLE
  s.addText('≥ 80%', { x: 1.05, y: 2.95, w: 0.7, h: 0.28, fontSize: 11, color: C.accent6, margin: 0, isTextBox: true });
  arrow(s, 5.4, 4.0, 1.2, 0, C.accent4); s.addText('stranded', { x: 5.4, y: 4.05, w: 1.2, h: 0.28, fontSize: 11, color: C.accent4, align: 'center', margin: 0, isTextBox: true });
  s.addText('CHARGING → IDLE at ≥ 80%.  Idle robots under 35% start RETURNING on their own.', { x: 0.5, y: 4.8, w: 9, h: 0.4, fontSize: 14, color: C.text1, margin: 0, isTextBox: true });
  s.addNotes('The abort check runs every tick while EXECUTING or WORKING: if battery minus the remaining mission cost (using the robots own drain) falls below the 5% safety floor, the robot releases the task and goes home. CHARGING returns to IDLE at 80%.');

  // 7 ── Handoff
  pres.addSection({ title: 'The key behaviour' });
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'The key behaviour' });
  title(s, 'Handoff: the task survives');
  s.addShape(pres.ShapeType.roundRect, { x: 0.5, y: 1.3, w: 3.7, h: 3.5, rectRadius: 0.1, fill: { color: C.background2 }, line: { color: C.background2 } });
  s.addText('Without cost awareness', { x: 0.7, y: 1.4, w: 3.3, h: 0.4, fontSize: 18, bold: true, color: C.accent4, margin: 0, isTextBox: true });
  s.addText([
    { text: 'Nearest robot is sent, battery 22%', options: { bullet: true, breakLine: true } },
    { text: 'Battery hits 0 away from a base', options: { bullet: true, breakLine: true } },
    { text: 'Robot is stranded, task is lost', options: { bullet: true, breakLine: true } },
    { text: 'Swarm is one robot smaller', options: { bullet: true } },
  ], { x: 0.7, y: 1.9, w: 3.3, h: 2.6, fontSize: 15, color: C.text1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 8 });
  s.addShape(pres.ShapeType.roundRect, { x: 4.5, y: 1.3, w: 5.0, h: 3.5, rectRadius: 0.1, fill: { color: C.accent1 }, line: { color: C.accent1 } });
  s.addText('With it (this project)', { x: 4.7, y: 1.4, w: 4.6, h: 0.4, fontSize: 18, bold: true, color: C.background1, margin: 0, isTextBox: true });
  s.addText([
    { text: 'R7 is working on T10; its battery projection says it will end below 5%', options: { bullet: true, breakLine: true } },
    { text: 'R7 publishes /task_released (low_battery) and heads to the nearest base', options: { bullet: true, breakLine: true } },
    { text: 'T10 returns to Pending; R7 is excluded until it gains 10%', options: { bullet: true, breakLine: true } },
    { text: 'Next auction: R4 at 91% wins and completes T10', options: { bullet: true } },
  ], { x: 4.7, y: 1.9, w: 4.6, h: 2.8, fontSize: 15, color: C.background1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 8 });
  s.addNotes('This is the main demo. In the dashboard: select a robot that is EXECUTING, force its battery to 8%, apply. Watch it turn yellow and head to a base, and the event log shows a handoff line. The task then shows assigned to a different robot.');

  // 8 ── Allocator
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'The key behaviour' });
  title(s, 'The allocator: an energy-gated auction');
  s.addText('Eligibility (hard gate)', { x: 0.5, y: 1.3, w: 4.2, h: 0.4, fontSize: 20, bold: true, color: C.accent1, margin: 0, isTextBox: true });
  s.addText([
    { text: 'Robot is IDLE and free', options: { bullet: true, breakLine: true } },
    { text: 'battery − mission energy ≥ 20% reserve', options: { bullet: true, breakLine: true } },
    { text: 'Has not already given this task back', options: { bullet: true } },
  ], { x: 0.5, y: 1.8, w: 4.2, h: 1.6, fontSize: 16, color: C.text1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 6 });
  s.addText('Bid (lower wins)', { x: 5.2, y: 1.3, w: 4.3, h: 0.4, fontSize: 20, bold: true, color: C.accent2, margin: 0, isTextBox: true });
  box(s, 5.2, 1.85, 4.3, 0.9, C.text1, 'distance + 5 × energy% + 10 × workload', { size: 15 });
  s.addText('Workload spreads tasks across the fleet.', { x: 5.2, y: 2.85, w: 4.3, h: 0.4, fontSize: 14, color: C.accent6, margin: 0, isTextBox: true });
  s.addShape(pres.ShapeType.roundRect, { x: 0.5, y: 3.7, w: 9, h: 1.2, rectRadius: 0.1, fill: { color: C.background2 }, line: { color: C.background2 } });
  s.addText([
    { text: 'Nobody can afford it? ', options: { bold: true } },
    { text: 'The task is deferred and waits for a charged robot.   ', options: { breakLine: true } },
    { text: 'Too big for any robot? ', options: { bold: true } },
    { text: 'It is marked Infeasible once, instead of retried forever.' },
  ], { x: 0.7, y: 3.75, w: 8.6, h: 1.1, fontSize: 15, color: C.text1, margin: 0, isTextBox: true, valign: 'middle' });
  s.addNotes('Energy is a hard gate, not just a penalty: an ineligible robot is never offered the task. Among eligible robots, cost combines distance, energy and workload. Tasks are processed highest priority first. It is greedy, not globally optimal, which is a stated limitation.');

  // 9 ── Bug story
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'The key behaviour' });
  title(s, 'A bug the scenario test found');
  s.addText('12,000+', { x: 0.5, y: 1.3, w: 3.6, h: 1.1, fontSize: 60, bold: true, color: C.accent4, margin: 0, isTextBox: true, fontFace: 'Cambria' });
  s.addText('handoffs in one 10-minute\nstress run: the same tasks\noffered again and again', { x: 0.5, y: 2.45, w: 3.6, h: 1.0, fontSize: 15, color: C.text1, margin: 0, isTextBox: true, valign: 'top' });
  s.addText('Cause', { x: 4.6, y: 1.3, w: 4.9, h: 0.4, fontSize: 18, bold: true, color: C.text1, margin: 0, isTextBox: true });
  s.addText('A robot refused a task (its real drain made it too costly), looked IDLE again on the next broadcast, and the allocator re-offered the same task.', { x: 4.6, y: 1.7, w: 4.9, h: 1.1, fontSize: 14, color: C.text1, margin: 0, isTextBox: true, valign: 'top' });
  s.addText('Fix', { x: 4.6, y: 2.95, w: 4.9, h: 0.4, fontSize: 18, bold: true, color: C.accent1, margin: 0, isTextBox: true });
  s.addText('Each task remembers the battery level at which a robot gave it back. That robot is skipped until it has gained 10%. A regression test locks it in.', { x: 4.6, y: 3.35, w: 4.9, h: 1.2, fontSize: 14, color: C.text1, margin: 0, isTextBox: true, valign: 'top' });
  s.addNotes('A good story: a headless swarm scenario with harsher energy settings exposed a feedback loop between a robot refusing and an allocator that only sees broadcast state. The fix is the retry gain. Be careful to say the 12,000 figure came from an extreme setting (energy per unit 0.1, drain variance 0.8), not the defaults.');

  // 10 ── ROS interface
  pres.addSection({ title: 'The system' });
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'The system' });
  title(s, 'ROS 2 interface at a glance');
  const hdr = (t) => ({ text: t, options: { bold: true, color: C.background1, fill: { color: C.text2 }, fontSize: 13 } });
  const cell = (t, o = {}) => ({ text: t, options: { fontSize: 12, color: C.text1, ...o } });
  s.addTable([
    [hdr('Topic / service'), hdr('Direction'), hdr('Carries')],
    [cell('/robot_states'), cell('robot → allocator'), cell('pose, battery, state, workload (5 Hz)')],
    [cell('/task_assignment'), cell('allocator → robot'), cell('task id, position, work cost')],
    [cell('/task_completed'), cell('robot → allocator'), cell('robot id, task id')],
    [cell('/task_released'), cell('robot → allocator'), cell('task id, reason, battery')],
    [cell('/swarm_state, /swarm_events'), cell('allocator → dashboard'), cell('full snapshot; auction/handoff log')],
    [cell('add_task, set_auto_gen'), cell('dashboard → allocator'), cell('services')],
    [cell('/set_battery, /sim_speed'), cell('dashboard → robots'), cell('demo override; time multiplier (latched)')],
  ], { x: 0.5, y: 1.3, w: 9, colW: [3.0, 2.4, 3.6], border: { type: 'solid', pt: 0.5, color: C.accent6 }, rowH: 0.42, fontFace: 'Calibri', valign: 'middle' });
  s.addNotes('Reference slide. Packages: swarm_interfaces (messages) and battery_swarm (nodes, core logic, launch). All tuning constants are ROS parameters.');

  // 11 ── Dashboard tour
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'The system' });
  title(s, 'Dashboard tour: localhost:8080');
  const feats = [
    [ic.map, C.accent3, 'Live map', 'Robots by ID, battery fill, state ring, task dots'],
    [ic.click, C.accent1, 'Select a robot', 'Click on map or table; halo, path and detail panel'],
    [ic.list, C.accent6, 'Robot and task tables', 'State, battery bar, task, completed count'],
    [ic.log, C.accent2, 'Event log', 'Assigned, deferred, handoff, infeasible'],
    [ic.speed, C.accent3, 'Sim speed', '1x, 3x, 5x, 10x time multiplier'],
    [ic.batt, C.accent4, 'Force battery', 'Set the selected robot to e.g. 8% to demo a handoff'],
    [ic.plus, C.accent5, 'Add task', 'x, y, priority, work cost; or auto tasks'],
    [ic.plug, C.accent2, 'Bases', 'Charging stations on the map'],
  ];
  feats.forEach((f, i) => {
    const col = i % 2, row = Math.floor(i / 2);
    const x = 0.5 + col * 4.6, y = 1.3 + row * 0.95;
    circle(s, x, y, 0.65, f[1], f[0]);
    s.addText(f[2], { x: x + 0.8, y: y - 0.02, w: 3.6, h: 0.32, fontSize: 16, bold: true, color: C.text1, margin: 0, isTextBox: true });
    s.addText(f[3], { x: x + 0.8, y: y + 0.32, w: 3.6, h: 0.45, fontSize: 12, color: C.accent6, margin: 0, isTextBox: true, valign: 'top' });
  });
  s.addNotes('Do the live demo here. Open localhost:8080, click a robot, point out the detail panel with its nearest base and current task. Switch speed to 10x. Then force a low battery on a working robot and show the handoff in the event log.');

  // 12 ── Verification
  pres.addSection({ title: 'Proof' });
  s = pres.addSlide({ masterName: 'LIGHT', sectionTitle: 'Proof' });
  title(s, 'What has been verified');
  const stats = [['15', 'unit and scenario tests', C.accent1], ['18', 'live ROS 2 robot nodes', C.accent3], ['3 / 3', 'end-to-end handoff runs passed', C.accent5], ['0', 'robots lost in normal runs', C.accent2]];
  stats.forEach((t, i) => {
    const x = 0.5 + i * 2.3;
    s.addShape(pres.ShapeType.roundRect, { x, y: 1.4, w: 2.1, h: 1.9, rectRadius: 0.1, fill: { color: C.background2 }, line: { color: C.background2 } });
    s.addText(t[0], { x, y: 1.55, w: 2.1, h: 0.9, align: 'center', fontSize: 44, bold: true, color: t[2], margin: 0, isTextBox: true, fontFace: 'Cambria' });
    s.addText(t[1], { x: x + 0.1, y: 2.5, w: 1.9, h: 0.7, align: 'center', fontSize: 14, color: C.text1, margin: 0, isTextBox: true, valign: 'top' });
  });
  s.addText([
    { text: 'End-to-end test: ', options: { bold: true } },
    { text: 'force one working robot to 8% battery; require that it gives the task back and a different robot completes it.', options: { breakLine: true } },
    { text: 'Throughput: ', options: { bold: true } },
    { text: 'about 2.6 tasks/s at 3x and 5 tasks/s at 10x simulation speed.' },
  ], { x: 0.5, y: 3.65, w: 9, h: 1.3, fontSize: 15, color: C.text1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 6 });
  s.addNotes('The unit tests run without ROS in about 1.5 s. The end-to-end smoke test runs against 18 real nodes in Docker. Be honest that at default settings handoffs are rare because the reserve is conservative; they show up under higher drain or a forced battery.');

  // 13 ── Limits / next
  s = pres.addSlide({ masterName: 'DARK', sectionTitle: 'Proof' });
  title(s, 'Limits and next steps', true);
  s.addText('Limits', { x: 0.5, y: 1.3, w: 4.2, h: 0.4, fontSize: 20, bold: true, color: C.accent2, margin: 0, isTextBox: true });
  s.addText([
    { text: 'Point robots, straight lines, no collisions', options: { bullet: true, breakLine: true } },
    { text: 'Greedy auction, not globally optimal', options: { bullet: true, breakLine: true } },
    { text: 'Chargers have unlimited capacity', options: { bullet: true, breakLine: true } },
    { text: 'Linear battery model', options: { bullet: true, breakLine: true } },
    { text: 'Central allocator is a single point of failure', options: { bullet: true } },
  ], { x: 0.5, y: 1.8, w: 4.2, h: 2.8, fontSize: 15, color: C.background1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 8 });
  s.addText('Next', { x: 5.2, y: 1.3, w: 4.3, h: 0.4, fontSize: 20, bold: true, color: C.accent1, margin: 0, isTextBox: true });
  s.addText([
    { text: 'Gazebo / Nav2 physics layer', options: { bullet: true, breakLine: true } },
    { text: 'Charger queues and capacity', options: { bullet: true, breakLine: true } },
    { text: 'Decentralised peer-to-peer bidding', options: { bullet: true, breakLine: true } },
    { text: 'Task deadlines; metrics and replay', options: { bullet: true } },
  ], { x: 5.2, y: 1.8, w: 4.3, h: 2.8, fontSize: 15, color: C.background1, margin: 0, isTextBox: true, valign: 'top', paraSpaceAfter: 8 });
  s.addNotes('Be upfront about limitations; they are replaceable layers. The decision logic is isolated in core/ so it can sit on top of a physics simulator unchanged.');

  await pres.writeFile({ fileName: OUT });
  if (SKILL) {
    const { applyTheme } = require(path.join(SKILL, 'scripts', 'apply_theme.js'));
    await applyTheme(OUT, THEME);
  } else {
    console.warn('PPTX_SKILL_DIR not set: theme colours not applied (scheme colours fall back to Office defaults)');
  }
  console.log('built', OUT);
})();
