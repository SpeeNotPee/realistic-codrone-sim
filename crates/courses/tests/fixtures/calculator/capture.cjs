// re-captures the calculator fixtures (solo_piloting.json, solo_autonomous.json,
// alliance.json) from the official online Fast Track score calculator.
//
// drives the live page in headless chromium with real mouse clicks, reads the
// totals the page shows, and writes one fixture per mission next to this file.
// the expected totals come only from the page; this script never computes a
// score. see docs/calculator-cases.md.
//
//   NODE_PATH=<dir with node_modules/puppeteer-core> CHROME=<chrome binary> \
//     node crates/courses/tests/fixtures/calculator/capture.cjs [--manual 1.2]
//
// keep raw downloads (html, js chunks) outside the repo: pass --raw <dir>.

'use strict';
const puppeteer = require('puppeteer-core');
const crypto = require('node:crypto');
const fs = require('node:fs');
const path = require('node:path');

const URL = 'https://games.recf.org/adc/calculator';
const MANUAL_URL = 'https://games.recf.org/adc';
const STORAGE_KEY = 'fast-track-calc-v1';

const argv = process.argv.slice(2);
const arg = (k, d) => (argv.includes(k) ? argv[argv.indexOf(k) + 1] : d);
const OUT_DIR = arg('--out', __dirname);
const RAW_DIR = arg('--raw', null);

// ---------------------------------------------------------------- the cases
// actions: plus/minus <row label> n times, toggle <checkbox label>,
// landing <option>, step <phase label> <index>. `attempted` = what the
// operator tried to enter where the calculator refused part of it; the tally
// uses it for tasks with a manual cap. `tally` overrides parts of the mapped
// tally (only where the calculator has no way to enter it, see `note`).

const plus = (row, n = 1) => ({ plus: row, n });
const minus = (row, n = 1) => ({ minus: row, n });
const toggle = (label) => ({ toggle: label });
const landing = (option) => ({ landing: option });
const step = (phase, index) => ({ step: phase, index });

const PILOTING = [
  { name: 'all_zero', description: 'nothing entered', actions: [] },
  { name: 'takeoff_only', description: 'take off checked', actions: [toggle('Take off')] },
  { name: 'phase_1_once', description: 'phase 1 once', actions: [plus('Phase 1')] },
  { name: 'phase_2_once', description: 'phase 2 once (calculator warns about the order)', actions: [plus('Phase 2')] },
  { name: 'phase_3_once', description: 'phase 3 once', actions: [plus('Phase 3')] },
  { name: 'phase_4_once', description: 'phase 4 once', actions: [plus('Phase 4')] },
  { name: 'landing_pad', description: 'landing on the pad only', actions: [landing('Pad')] },
  { name: 'landing_cube', description: 'landing on a cube only', actions: [landing('Cube')] },
  { name: 'landing_bullseye', description: 'landing on the bullseye only', actions: [landing('Bullseye')] },
  {
    name: 'landing_none_after_unpick',
    description: 'take off, pad picked then picked again (back to none)',
    actions: [toggle('Take off'), landing('Pad'), landing('Pad')],
  },
  {
    name: 'landing_changed_pad_to_bullseye',
    description: 'pad picked, then bullseye: only the last pick counts',
    actions: [landing('Pad'), landing('Bullseye')],
  },
  {
    name: 'takeoff_toggled_off',
    description: 'take off clicked twice (checkbox back off)',
    actions: [toggle('Take off'), toggle('Take off')],
  },
  {
    name: 'takeoff_tallied_twice',
    description: 'a tally with two take offs; the calculator has a once-per-match checkbox',
    actions: [toggle('Take off')],
    tally: { counts: { takeoff: 2 } },
    note: 'the calculator cannot enter a second take off (checkbox). manual 3.1: take off max once per match',
  },
  { name: 'phase_1_five_times', description: 'phase 1 five times (unlimited)', actions: [plus('Phase 1', 5)] },
  {
    name: 'phase_steps_checklist',
    description: 'phase 1 and phase 3 entered by ticking every step of their checklists',
    actions: [step('Phase 1', 0), step('Phase 1', 1), step('Phase 1', 2), step('Phase 3', 0), step('Phase 3', 1), step('Phase 3', 2), step('Phase 3', 3)],
  },
  {
    name: 'phase_steps_partial',
    description: 'only steps 1 and 2 of phase 3 ticked: an unfinished phase scores nothing',
    actions: [step('Phase 3', 0), step('Phase 3', 1)],
  },
  {
    name: 'phases_out_of_order',
    description: 'phase 2 twice with no phase 1 (the manual forbids it; the calculator warns and scores)',
    actions: [plus('Phase 2', 2)],
    note: 'manual 3.3.2: phases must be completed in order. the calculator shows a warning but still scores',
  },
  {
    name: 'one_lap_bullseye',
    description: 'take off, phases 1-4 once each, bullseye',
    actions: [toggle('Take off'), plus('Phase 1'), plus('Phase 2'), plus('Phase 3'), plus('Phase 4'), landing('Bullseye')],
  },
  {
    name: 'two_laps_cube',
    description: 'take off, phases 1-3 twice, phase 4 once, cube landing',
    actions: [toggle('Take off'), plus('Phase 1', 2), plus('Phase 2', 2), plus('Phase 3', 2), plus('Phase 4', 1), landing('Cube')],
  },
  {
    name: 'max_plausible',
    description: 'take off, three full laps in 60 s, bullseye',
    actions: [toggle('Take off'), plus('Phase 1', 3), plus('Phase 2', 3), plus('Phase 3', 3), plus('Phase 4', 3), landing('Bullseye')],
  },
  { name: 'phase_1_twenty_times', description: 'phase 1 twenty times: no cap in the calculator', actions: [plus('Phase 1', 20)] },
  { name: 'landing_without_takeoff', description: 'cube landing without take off', actions: [landing('Cube')] },
  {
    name: 'phase_4_plus_two_minus_one',
    description: 'phase 4 raised to 2 then lowered to 1, plus minus at 0 on phase 2',
    actions: [plus('Phase 4', 2), minus('Phase 4', 1), minus('Phase 2', 1)],
  },
];

const AUTO_ROWS = {
  arch_red: 'Fly under red arch gate',
  arch_blue: 'Fly under blue arch gate',
  keyhole_green: 'Fly through green keyhole gate',
  keyhole_yellow: 'Fly through yellow keyhole gate',
  cube_large: 'Fly through the large cube',
  mini_keyhole_1: 'Mini keyhole #1 (lowest)',
  mini_keyhole_2: 'Mini keyhole #2 (middle)',
  mini_keyhole_3: 'Mini keyhole #3 (top)',
  spiral_bonus: 'Spiral bonus',
  tunnel: 'Fly through tunnel',
};
const AUTO_FIELD = {
  autoArchRed: 'arch_red',
  autoArchBlue: 'arch_blue',
  autoKeyholeGreen: 'keyhole_green',
  autoKeyholeYellow: 'keyhole_yellow',
  autoCube: 'cube_large',
  autoSmall1: 'mini_keyhole_1',
  autoSmall2: 'mini_keyhole_2',
  autoSmall3: 'mini_keyhole_3',
  autoSpiral: 'spiral_bonus',
  autoTunnel: 'tunnel',
};
const allAuto = (n) => Object.values(AUTO_ROWS).map((r) => plus(r, n));

const AUTONOMOUS = [
  { name: 'all_zero', description: 'nothing entered', actions: [] },
  { name: 'takeoff_only', description: 'take off checked', actions: [toggle('Take off')] },
  ...Object.entries(AUTO_ROWS).map(([id, row]) => ({
    name: `${id}_once`,
    description: `${row.toLowerCase()} once, nothing else`,
    actions: [plus(row)],
    ...(id === 'spiral_bonus'
      ? { note: 'manual 4.2.2: the spiral bonus needs mini keyholes 1, 2, 3 in order. the calculator scores it alone' }
      : {}),
  })),
  { name: 'landing_pad', description: 'landing on the pad only', actions: [landing('Pad')] },
  { name: 'landing_cube', description: 'landing on a cube only', actions: [landing('Cube')] },
  { name: 'landing_bullseye', description: 'landing on the bullseye only', actions: [landing('Bullseye')] },
  {
    name: 'landing_none_after_unpick',
    description: 'take off, bullseye picked then picked again (back to none)',
    actions: [toggle('Take off'), landing('Bullseye'), landing('Bullseye')],
  },
  {
    name: 'arch_red_cap',
    description: 'red arch + clicked five times; the calculator stops at 2',
    actions: [plus(AUTO_ROWS.arch_red, 5)],
    attempted: { autoArchRed: 5 },
  },
  {
    name: 'every_task_three_times_capped',
    description: 'take off, every repeatable task clicked three times (stops at 2 each), bullseye',
    actions: [toggle('Take off'), ...allAuto(3), landing('Bullseye')],
    attempted: Object.fromEntries(Object.keys(AUTO_FIELD).map((f) => [f, 3])),
  },
  {
    name: 'max_every_task_twice_bullseye',
    description: 'maximum: take off, every repeatable task twice, bullseye',
    actions: [toggle('Take off'), ...allAuto(2), landing('Bullseye')],
  },
  {
    name: 'spiral_run_pad',
    description: 'take off, mini keyholes 1-3 once with the spiral bonus, pad',
    actions: [toggle('Take off'), plus(AUTO_ROWS.mini_keyhole_1), plus(AUTO_ROWS.mini_keyhole_2), plus(AUTO_ROWS.mini_keyhole_3), plus(AUTO_ROWS.spiral_bonus), landing('Pad')],
  },
  {
    name: 'gates_cube_tunnel_cube_landing',
    description: 'take off, each arch and keyhole gate once, large cube once, tunnel once, cube landing',
    actions: [toggle('Take off'), plus(AUTO_ROWS.arch_red), plus(AUTO_ROWS.arch_blue), plus(AUTO_ROWS.keyhole_green), plus(AUTO_ROWS.keyhole_yellow), plus(AUTO_ROWS.cube_large), plus(AUTO_ROWS.tunnel), landing('Cube')],
  },
  {
    name: 'takeoff_after_resets',
    description: 'a tally with three take offs (one per reset); the calculator has a once-per-match checkbox',
    actions: [toggle('Take off'), plus(AUTO_ROWS.keyhole_yellow, 2)],
    tally: { counts: { takeoff: 3 } },
    note: 'the calculator cannot enter a second take off (checkbox). manual 4.2: take off max 1, even with resets (4.1.3)',
  },
  {
    name: 'tunnel_plus_two_minus_one',
    description: 'tunnel raised to 2 then lowered to 1',
    actions: [plus(AUTO_ROWS.tunnel, 2), minus(AUTO_ROWS.tunnel, 1)],
  },
];

const TEAMWORK = [
  { name: 'all_zero', description: 'nothing entered', actions: [] },
  { name: 'goal_1_single_ball', description: 'one ball in goal 1, the other goals empty (bonus 0)', actions: [plus('Goal 1')] },
  { name: 'goal_bonus_fewest_1', description: 'one ball in each goal (fewest 1)', actions: [plus('Goal 1'), plus('Goal 2'), plus('Goal 3'), plus('Goal 4')] },
  { name: 'goal_bonus_fewest_0', description: 'goals 0, 5, 5, 5 (fewest 0)', actions: [plus('Goal 2', 5), plus('Goal 3', 5), plus('Goal 4', 5)] },
  { name: 'goal_bonus_fewest_4', description: 'goals 4, 5, 6, 7 (fewest 4)', actions: [plus('Goal 1', 4), plus('Goal 2', 5), plus('Goal 3', 6), plus('Goal 4', 7)] },
  { name: 'goal_bonus_fewest_10', description: 'goals 10, 10, 10, 10 (fewest 10, all 40 balls)', actions: [plus('Goal 1', 10), plus('Goal 2', 10), plus('Goal 3', 10), plus('Goal 4', 10)] },
  { name: 'scoring_zone_7', description: 'seven balls in scoring zones', actions: [plus('Balls in scoring zone', 7)] },
  { name: 'bean_bag_1', description: 'one bean bag cleared', actions: [plus('Bean bags cleared', 1)] },
  { name: 'bean_bags_2', description: 'two bean bags cleared', actions: [plus('Bean bags cleared', 2)] },
  {
    name: 'bean_bags_cap',
    description: 'bean bags + clicked four times; the calculator stops at 2',
    actions: [plus('Bean bags cleared', 4)],
    attempted: { beanBags: 4 },
  },
  { name: 'flight_path_1', description: 'one flight path', actions: [plus('Fast Track flight path', 1)] },
  { name: 'flight_paths_2', description: 'two flight paths (one per drone)', actions: [plus('Fast Track flight path', 2)] },
  {
    name: 'flight_paths_cap',
    description: 'flight path + clicked three times; the calculator stops at 2',
    actions: [plus('Fast Track flight path', 3)],
    attempted: { flightPaths: 3 },
  },
  { name: 'land_small_cube', description: 'one drone on the small cube', actions: [toggle('Land on small cube')] },
  { name: 'land_large_cube', description: 'one drone on the large cube', actions: [toggle('Land on large cube')] },
  { name: 'land_both_cubes', description: 'one drone on each cube', actions: [toggle('Land on small cube'), toggle('Land on large cube')] },
  {
    name: 'land_both_cubes_drone_order_swapped',
    description: 'one drone on each cube, drone 1 on the large one',
    actions: [toggle('Land on large cube'), toggle('Land on small cube')],
    tally: { outcomes: { landing: ['large_cube', 'small_cube'] } },
    note: 'the calculator does not say which drone is on which cube; the tally lists drone 1 first',
  },
  {
    name: 'landing_toggled_off',
    description: 'small cube clicked twice (back off), three balls in scoring zones',
    actions: [toggle('Land on small cube'), toggle('Land on small cube'), plus('Balls in scoring zone', 3)],
  },
  {
    name: 'two_drones_same_cube',
    description: 'both drones on the small cube: only one counts',
    actions: [toggle('Land on small cube')],
    tally: { outcomes: { landing: ['small_cube', 'small_cube'] } },
    note: 'the calculator has one checkbox per cube, so a second drone on the same cube cannot be entered. manual 5.1.6: only one drone counts',
  },
  {
    name: 'forty_ball_limit_goals',
    description: '10 balls in each goal, then one more for goal 1 and two for the scoring zone: refused at 40 balls',
    actions: [plus('Goal 1', 10), plus('Goal 2', 10), plus('Goal 3', 10), plus('Goal 4', 10), plus('Goal 1', 1), plus('Balls in scoring zone', 2)],
    attempted_note: 'goal 1 +11, scoring zone +2; the calculator keeps 40 balls (goal 1 at 10, scoring zone 0)',
    note: 'the tally keeps the 40 balls the calculator holds: 40 is the field inventory (5.1 setup: 2 x 18 supply + 4 on tracks), not a scoring cap',
  },
  {
    name: 'forty_ball_limit_mixed',
    description: '9 balls in each goal and 4 in scoring zones (40), then three more scoring-zone clicks refused',
    actions: [plus('Goal 1', 9), plus('Goal 2', 9), plus('Goal 3', 9), plus('Goal 4', 9), plus('Balls in scoring zone', 7)],
    attempted_note: 'scoring zone +7; the calculator stops at 4 (40 balls in total)',
    note: 'the tally keeps the 40 balls the calculator holds (field inventory, not a scoring cap)',
  },
  {
    name: 'combo_mid_match',
    description: 'goals 3, 2, 4, 1, five balls in scoring zones, one bean bag, one flight path, small cube',
    actions: [plus('Goal 1', 3), plus('Goal 2', 2), plus('Goal 3', 4), plus('Goal 4', 1), plus('Balls in scoring zone', 5), plus('Bean bags cleared', 1), plus('Fast Track flight path', 1), toggle('Land on small cube')],
  },
  {
    name: 'max_plausible',
    description: 'maximum: 10 balls in each goal, both bean bags, both flight paths, both cubes',
    actions: [plus('Goal 1', 10), plus('Goal 2', 10), plus('Goal 3', 10), plus('Goal 4', 10), plus('Bean bags cleared', 2), plus('Fast Track flight path', 2), toggle('Land on small cube'), toggle('Land on large cube')],
  },
];

const MISSIONS = [
  { mission: 'solo_piloting', tab: 'Piloting', file: 'solo_piloting.json', cases: PILOTING },
  { mission: 'solo_autonomous', tab: 'Autonomous', file: 'solo_autonomous.json', cases: AUTONOMOUS },
  { mission: 'alliance', tab: 'Teamwork', file: 'alliance.json', cases: TEAMWORK },
];

// ------------------------------------------- calculator state -> tally (contract 3.3)

const MODE_FIELDS = {
  solo_piloting: ['pilotTakeoff', 'pilotPhase1', 'pilotPhase2', 'pilotPhase3', 'pilotPhase4', 'pilotLanding'],
  solo_autonomous: ['autoTakeoff', ...Object.keys(AUTO_FIELD), 'autoLanding'],
  alliance: ['goals', 'scoringZone', 'beanBags', 'flightPaths', 'landSmallCube', 'landLargeCube'],
};

function mapTally(mission, s, attempted = {}) {
  const v = (f) => (f in attempted ? attempted[f] : s[f]);
  const b = (x) => (x ? 1 : 0);
  if (mission === 'solo_piloting') {
    return {
      counts: { takeoff: b(s.pilotTakeoff), phase_1: v('pilotPhase1'), phase_2: v('pilotPhase2'), phase_3: v('pilotPhase3'), phase_4: v('pilotPhase4') },
      outcomes: { landing: [s.pilotLanding] },
    };
  }
  if (mission === 'solo_autonomous') {
    const counts = { takeoff: b(s.autoTakeoff) };
    for (const [f, id] of Object.entries(AUTO_FIELD)) counts[id] = v(f);
    return { counts, outcomes: { landing: [s.autoLanding] } };
  }
  const landing = [];
  if (s.landSmallCube) landing.push('small_cube');
  if (s.landLargeCube) landing.push('large_cube');
  while (landing.length < 2) landing.push('none');
  return {
    counts: {
      goal_1: s.goals[0], goal_2: s.goals[1], goal_3: s.goals[2], goal_4: s.goals[3],
      scoring_zone: s.scoringZone, bean_bag: v('beanBags'), flight_path: v('flightPaths'),
    },
    outcomes: { landing },
  };
}

// ------------------------------------------------------------- page driving

async function dismissCookies(page) {
  await page.evaluate(() => {
    const b = [...document.querySelectorAll('button')].find((x) => x.textContent.trim() === 'Decline');
    if (b) b.click();
  });
}

async function freshPage(page, tab) {
  await page.goto(URL, { waitUntil: 'load' });
  await page.evaluate((k) => localStorage.removeItem(k), STORAGE_KEY);
  await page.reload({ waitUntil: 'load' });
  // mounted and hydrated once the component has written its state back
  await page.waitForFunction((k) => localStorage.getItem(k) !== null, {}, STORAGE_KEY);
  await dismissCookies(page);
  const t = await page.evaluateHandle((label) => [...document.querySelectorAll('button')].find((x) => x.textContent.trim() === label), tab);
  await t.asElement().click();
  await page.waitForFunction((label) => [...document.querySelectorAll('div')].some((d) => d.textContent.trim() === `${label} score`), {}, tab);
}

// the card (counter row or phase card) whose title span is exactly `label`
function rowHandle(page, label) {
  return page.evaluateHandle((label) => {
    const span = [...document.querySelectorAll('span')].find((s) => s.textContent.trim() === label);
    if (!span) throw new Error(`no row ${label}`);
    let el = span;
    while (el && !el.querySelector('button[aria-label="Increase"]')) el = el.parentElement;
    if (!el) throw new Error(`no counter for ${label}`);
    return el;
  }, label);
}

async function act(page, a) {
  let h;
  if (a.plus || a.minus) {
    const row = await rowHandle(page, a.plus || a.minus);
    h = await row.evaluateHandle((r, dir) => r.querySelector(`button[aria-label="${dir}"]`), a.plus ? 'Increase' : 'Decrease');
    for (let i = 0; i < a.n; i++) {
      await h.asElement().click();
      await sleep(25);
    }
    return;
  }
  if (a.toggle) {
    h = await page.evaluateHandle((label) => [...document.querySelectorAll('button[role="checkbox"]')].find((b) => b.querySelector(':scope > div > div')?.textContent.trim() === label), a.toggle);
  } else if (a.landing) {
    h = await page.evaluateHandle((opt) => [...document.querySelectorAll('button[aria-pressed]')].find((b) => b.textContent.trim().startsWith(opt + ' ')), a.landing);
  } else if (a.step) {
    const row = await rowHandle(page, a.step);
    h = await row.evaluateHandle((r, i) => {
      const card = r.parentElement.closest('.rounded-lg') || r.parentElement;
      return card.querySelectorAll('button[role="checkbox"]')[i];
    }, a.index);
  }
  if (!h || !h.asElement()) throw new Error(`no control for ${JSON.stringify(a)}`);
  await h.asElement().click();
  await sleep(25);
}

async function readout(page) {
  await sleep(150);
  return page.evaluate((k) => {
    const total = document.querySelector('span.text-4xl')?.textContent.trim();
    const bonus = [...document.querySelectorAll('div')].map((d) => d.textContent.trim()).find((t) => /^Bonus \+\d+$/.test(t));
    const goalsHeader = [...document.querySelectorAll('h2')].map((h) => h.innerText.trim()).find((t) => /BALLS$/i.test(t));
    const warnings = [...document.querySelectorAll('p')].filter((p) => /amber/.test(p.className)).map((p) => p.textContent.trim());
    const disabledIncrease = [...document.querySelectorAll('button[aria-label="Increase"]')]
      .filter((b) => b.disabled)
      .map((b) => {
        let el = b;
        while (el && !el.querySelector('span.truncate')) el = el.parentElement;
        return el?.querySelector('span.truncate')?.textContent.trim();
      });
    return { total, bonus, goalsHeader, warnings, disabledIncrease, state: JSON.parse(localStorage.getItem(k)) };
  }, STORAGE_KEY);
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const sha256 = (buf) => crypto.createHash('sha256').update(buf).digest('hex');

function puppeteerVersion() {
  let dir = path.dirname(require.resolve('puppeteer-core'));
  while (dir !== path.dirname(dir)) {
    const p = path.join(dir, 'package.json');
    if (fs.existsSync(p)) {
      const pkg = JSON.parse(fs.readFileSync(p, 'utf8'));
      if (pkg.name === 'puppeteer-core') return pkg.version;
    }
    dir = path.dirname(dir);
  }
  return 'unknown';
}

async function main() {
  const browser = await puppeteer.launch({
    executablePath: process.env.CHROME,
    headless: true,
    args: ['--no-sandbox', '--disable-gpu', '--disable-dev-shm-usage'],
  });
  const version = await browser.version();
  const page = await browser.newPage();
  await page.setViewport({ width: 1280, height: 2000 });

  // hash what the browser actually received
  const chunks = {};
  let docHtml = null;
  page.on('response', async (res) => {
    const u = res.url();
    try {
      if (u.includes('/_next/static/chunks/') && u.endsWith('.js')) {
        const buf = await res.buffer();
        chunks[path.basename(u)] = { sha256: sha256(buf), fastTrack: buf.includes('fast-track-calc-v1'), config: buf.includes('DEFAULT_FAST_TRACK_CONFIG'), buf };
      } else if (u.split('?')[0] === URL && res.request().resourceType() === 'document') {
        docHtml = await res.text();
      }
    } catch {
      // redirects and cached responses have no body
    }
  });

  // manual version the site serves (the calculator's "Manual" link goes to /adc)
  const manualRes = await page.goto(MANUAL_URL, { waitUntil: 'domcontentloaded' });
  const manualUrl = page.url();
  const manualVersion = await page.evaluate(() => {
    const m = document.body.innerText.match(/Version\s+(\d+(\.\d+)*)/);
    return m ? m[1] : null;
  });
  void manualRes;

  const captured = new Date().toISOString();
  const results = {};
  for (const m of MISSIONS) {
    results[m.mission] = [];
    for (const c of m.cases) {
      await freshPage(page, m.tab);
      for (const a of c.actions) await act(page, a);
      const r = await readout(page);
      if (r.state.mode !== { solo_piloting: 'piloting', solo_autonomous: 'auto', alliance: 'teamwork' }[m.mission]) {
        throw new Error(`${m.mission}/${c.name}: wrong mode ${r.state.mode}`);
      }
      const inputs = Object.fromEntries(MODE_FIELDS[m.mission].map((f) => [f, r.state[f]]));
      const tally = mapTally(m.mission, r.state, c.attempted);
      if (c.tally?.counts) Object.assign(tally.counts, c.tally.counts);
      if (c.tally?.outcomes) Object.assign(tally.outcomes, c.tally.outcomes);
      const out = {
        name: c.name,
        description: c.description,
        actions: c.actions,
        inputs,
      };
      if (c.attempted) out.attempted = c.attempted;
      if (c.attempted_note) out.attempted_note = c.attempted_note;
      out.shown = { total: r.total };
      if (r.bonus) out.shown.bonus = r.bonus;
      if (r.goalsHeader) out.shown.goals_header = r.goalsHeader;
      if (r.warnings.length) out.shown.warnings = r.warnings;
      if (r.disabledIncrease.length) out.shown.increase_disabled = r.disabledIncrease;
      out.tally = tally;
      out.tally_from = c.tally ? 'mapping' : c.attempted ? 'attempted' : 'calculator_state';
      out.expected_total = Number(r.total);
      if (m.mission === 'alliance' && r.bonus) out.expected_lines = { goal_bonus: Number(r.bonus.replace('Bonus +', '')) };
      if (c.note) out.note = c.note;
      results[m.mission].push(out);
      process.stdout.write(`${m.mission}/${c.name}: ${r.total}${r.bonus ? ' (' + r.bonus + ')' : ''}\n`);
    }
  }

  // not a test case: what the calculator does with over-cap values restored
  // from its saved state (localStorage), a path the buttons never allow
  const storageProbes = [];
  for (const stored of [
    { mode: 'teamwork', goals: [30, 30, 30, 30], beanBags: 5, flightPaths: 4 },
    { mode: 'auto', autoArchRed: 7, autoTakeoff: true },
  ]) {
    await page.goto(URL, { waitUntil: 'load' });
    await page.evaluate((k, v) => localStorage.setItem(k, JSON.stringify(v)), STORAGE_KEY, stored);
    await page.reload({ waitUntil: 'load' });
    await page.waitForFunction((k, mode) => JSON.parse(localStorage.getItem(k) || '{}').timeLeft !== undefined && document.querySelector('span.text-4xl'), {}, STORAGE_KEY, stored.mode);
    const r = await readout(page);
    storageProbes.push({ stored, shown_total: Number(r.total), shown_bonus: r.bonus ?? null });
    process.stdout.write(`storage probe ${JSON.stringify(stored)}: ${r.total}\n`);
  }
  await page.evaluate((k) => localStorage.removeItem(k), STORAGE_KEY);

  // served config (rsc payload of the calculator page)
  let servedConfig = null;
  if (docHtml) {
    const flat = docHtml.replace(/\\"/g, '"').replace(/\\\\/g, '\\');
    const i = flat.indexOf('"config":{"teamwork"');
    if (i >= 0) {
      let depth = 0;
      let j = i + '"config":'.length;
      const start = j;
      for (; j < flat.length; j++) {
        if (flat[j] === '{') depth++;
        else if (flat[j] === '}' && --depth === 0) break;
      }
      servedConfig = JSON.parse(flat.slice(start, j + 1));
    }
  }
  const calcChunk = Object.entries(chunks).find(([, v]) => v.fastTrack);
  const cfgChunk = Object.entries(chunks).find(([, v]) => v.config && !v.fastTrack);
  if (RAW_DIR) {
    fs.mkdirSync(RAW_DIR, { recursive: true });
    if (docHtml) fs.writeFileSync(path.join(RAW_DIR, 'calculator.html'), docHtml);
    for (const [n, v] of Object.entries(chunks)) if (v.fastTrack || v.config) fs.writeFileSync(path.join(RAW_DIR, n), v.buf);
  }

  for (const m of MISSIONS) {
    const doc = {
      source: {
        url: URL,
        captured,
        method: `headless chromium (${version}) driven by puppeteer-core ${puppeteerVersion()}: fresh page per case, real mouse clicks on the calculator's own buttons, total read from the rendered score card`,
        bundle_hash: calcChunk ? `sha256:${calcChunk[1].sha256}` : null,
        bundle_files: Object.fromEntries(
          [calcChunk, cfgChunk].filter(Boolean).map(([n, v]) => [`/_next/static/chunks/${n}`, `sha256:${v.sha256}`]),
        ),
        manual_version: manualVersion,
        manual_url: manualUrl,
        calculator_tab: m.tab,
        served_config: servedConfig,
        storage_restore_probe: storageProbes,
      },
      mission: m.mission,
      cases: results[m.mission],
    };
    fs.writeFileSync(path.join(OUT_DIR, m.file), JSON.stringify(doc, null, 2) + '\n');
    process.stdout.write(`wrote ${path.join(OUT_DIR, m.file)} (${results[m.mission].length} cases)\n`);
  }
  await browser.close();
}

main().catch((e) => {
  console.error(e);
  process.exit(1);
});
