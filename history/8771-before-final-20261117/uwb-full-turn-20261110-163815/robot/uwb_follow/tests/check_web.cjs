// Run with node tests/check_web.cjs. Uses fake HTTP responses; no hardware.
const fs = require('node:fs');
const vm = require('node:vm');
const assert = require('node:assert/strict');
const page = fs.readFileSync(require('node:path').join(__dirname, '../m20_follow/web.html'), 'utf8');
const script = page.match(/<script>([\s\S]*?)<\/script>/)[1]
  .replace('pollLogs();', '').replace(/;poll\(\);\s*$/, ';');
function fixture() {
  let now = 0;
  const elements = {}, calls = [], listeners = {}, replies = [];
  const element = () => ({checked: true, disabled: true, textContent: '', children: [], append(...nodes){this.children.push(...nodes)}, replaceChildren(){this.children=[]}});
  const context = vm.createContext({
    document: {hidden: false, getElementById: id => elements[id] ||= element(),
      createElement: element, addEventListener: (event, cb) => listeners[event] = cb},
    window: {addEventListener(){}, location:{reload(){calls.push({url:"reload"})}}}, performance: {now: () => now},
    AbortSignal, setTimeout(){}, setInterval(){},
    fetch: async (url, opts) => {
      calls.push({url, opts});
      const reply = replies.shift();
      if (reply instanceof Error) throw reply;
      if (typeof reply === 'function') return reply();
      return {ok: true, json: async () => reply || {success: true}};
    }
  });
  vm.runInContext(script, context);
  return {elements, calls, replies, context, listeners,
    run: code => vm.runInContext(code, context), advance: ms => now += ms};
}
(async () => {
  const f = fixture();
  f.run('fresh=true;testState={available:true,active:false,blockers:[]};controls()');
  assert.equal(f.elements['test-start'].disabled, true);
  f.advance(1100); f.run('controls()');
  assert.equal(f.elements['test-start'].disabled, false);
  f.run('testState.blockers=["test_target_outside_corridor"];controls()');
  assert.equal(f.elements['test-start'].disabled, true);
  f.run('testState.blockers=[];controls()');
  assert.equal(f.elements['test-start'].disabled, true); // no blink on one ready sample
  f.advance(1100); f.run('controls()');
  f.replies.push({success:true, lease:'fixture-lease'}, {success:true,message:'test_heartbeat'});
  await f.run('command("test/start")');
  assert.deepEqual(f.calls.map(c => c.url), ['/api/test/start','/api/test/heartbeat']);
  f.run('controls()'); // cached inactive status cannot re-enable start after response
  assert.equal(f.elements['test-start'].disabled, true);
  assert.match(f.elements['test-feedback'].textContent, /网页心跳正常/);
  await f.run('command("test/start")');
  assert.equal(f.calls.length, 2);
  f.replies.push({success:false,message:'test_target_outside_corridor'});
  await f.run('heartbeat()');
  assert.match(f.elements['test-feedback'].textContent, /标签超出测试区域/);
  assert.equal(f.run('testLease'), null);
  assert.equal(f.calls.at(-1).url, '/api/disarm');

  const g = fixture();
  g.run('testLease="fixture-lease"');
  g.replies.push(new Error('timeout'));
  await g.run('heartbeat()');
  assert.equal(g.calls.at(-1).url, '/api/disarm');
  assert.match(g.elements['test-feedback'].textContent, /600ms/);

  const h = fixture();
  let resolve;
  h.replies.push(() => new Promise(r => resolve = r));
  const pending = h.run('command("test/start")');
  h.context.document.hidden = true;
  h.listeners.visibilitychange();
  resolve({ok:true,json:async()=>({success:true,lease:'late'})});
  await pending;
  assert.equal(h.run('testLease'), null);
  assert.equal(h.calls.filter(c => c.url === '/api/test/heartbeat').length, 0);
  assert.equal(h.calls.at(-1).url, '/api/disarm');
  const waiting = fixture();
  waiting.run('testLease="waiting-lease"');
  waiting.replies.push({fresh:true,status_age_s:0,status:{enabled:false,telemetry:{},test:{available:true,
    active:true,reason:'test_waiting_target',target_wait_reason:'test_tag_unavailable',
    target_reason:'test_tag_unavailable',blockers:['test_tag_unavailable'],duration_s:null}}});
  await waiting.run('poll()');
  assert.equal(waiting.run('testLease'), 'waiting-lease');
  assert.match(waiting.elements['test-reason'].textContent, /等待目标/);
  assert.equal(waiting.elements['test-start'].disabled, true);
  waiting.replies.push({success:true,message:'test_heartbeat'});
  await waiting.run('heartbeat()');
  waiting.replies.push({fresh:true,status_age_s:0,status:{enabled:false,telemetry:{},test:{available:true,
    active:true,reason:'test_following',target_reason:null,blockers:[],duration_s:null}}});
  await waiting.run('poll()');
  assert.equal(waiting.run('testLease'), 'waiting-lease');
  assert.equal(waiting.calls.filter(c => c.url === '/api/disarm').length, 0);
  const rear = fixture();
  rear.run('testLease="rear-lease"');
  rear.replies.push({fresh:true,status:{enabled:false,telemetry:{},test:{available:true,active:true,
    reason:'test_waiting_target',target_reason:'test_target_behind',target_wait_reason:'test_target_behind',
    blockers:['test_target_behind'],duration_s:null,
    front_rear:{phase:'rear',delta_A_minus_B_m:-.5}}}});
  await rear.run('poll()');
  assert.match(rear.elements['test-reason'].textContent, /后方/);
  assert.match(rear.elements['test-status'].children.map(c => c.textContent).join(' '), /A−B距离差/);
  assert.equal(rear.run('testLease'), 'rear-lease');
  assert.equal(rear.calls.filter(c => c.url === '/api/disarm').length, 0);
  const turnaround = fixture();
  turnaround.run('testLease="turnaround-lease"');
  turnaround.replies.push({fresh:true,status:{enabled:false,telemetry:{},test:{available:true,active:true,
    reason:'test_rear_turning',blockers:['test_target_behind'],duration_s:null,
    rear_turn:{phase:'turning',progress_deg:90},front_rear:{phase:'rear'}}}});
  await turnaround.run('poll()');
  assert.match(turnaround.elements['test-reason'].textContent, /原地掉头/);
  assert.match(turnaround.elements['test-status'].children.map(c => c.textContent).join(' '), /掉头已转角度/);
  assert.equal(turnaround.run('testLease'), 'turnaround-lease');
  const stale = fixture();
  stale.run('testLease="old-lease";fresh=true');
  stale.replies.push({fresh:true,page_session:'new-server',status:{}});
  await stale.run('poll()');
  assert.equal(stale.run('testLease'), null);
  assert.equal(stale.calls.filter(c=>c.url==='reload').length, 1);
  assert.equal(stale.calls.filter(c=>c.url==='/api/test/start').length, 0);
  const csrf = fixture();
  csrf.replies.push({error:'csrf_token_required'});
  await csrf.run('command("test/prepare")');
  assert.equal(csrf.calls.filter(c=>c.url==='reload').length, 1);
  assert.equal(csrf.calls.filter(c=>c.url==='/api/test/prepare').length, 1);
  const segment = fixture();
  segment.run('testLease="segment-lease"');
  segment.replies.push({fresh:true,status:{enabled:false,telemetry:{},test:{available:true,active:true,
    reason:'test_turn_segment',blockers:[],duration_s:null,turn_segment:{phase:'turning',planned_angle_deg:30,duration_s:.76}}}});
  await segment.run('poll()');
  assert.match(segment.elements['test-reason'].textContent, /边前进边转向/);
  assert.equal(segment.run('testLease'), 'segment-lease');
  assert.equal(segment.calls.filter(c => c.url === '/api/disarm').length, 0);
  console.log('WEB_UI_OK readiness stability, immediate heartbeat, pending start, stop reason, timeout, hidden page');
})().catch(error => {console.error(error); process.exitCode = 1;});
