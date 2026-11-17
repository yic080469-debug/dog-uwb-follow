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
  const element = () => ({checked: true, disabled: true, textContent: '', append(){}, replaceChildren(){}});
  const context = vm.createContext({
    document: {hidden: false, getElementById: id => elements[id] ||= element(),
      createElement: element, addEventListener: (event, cb) => listeners[event] = cb},
    window: {addEventListener(){}}, performance: {now: () => now},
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
 const f=fixture();
 f.run('fresh=true;controls()');
 f.elements['follow-mode-select'].value='normal';
 f.elements['follow-mode-select'].onchange();
 assert.equal(f.elements['follow-mode-save'].disabled,false);
 await f.elements['follow-mode-save'].onclick();
 assert.equal(f.calls.at(-1).url,'/api/follow/mode/normal');
 assert.equal(f.calls.at(-1).opts.method,'POST');
 assert.ok(f.calls.at(-1).opts.headers['X-UWB-CSRF']);
 assert.equal(f.run('modeDirty'),false);
 assert.equal(f.run('selectedFollowMode'),'normal');
 f.elements['follow-mode-select'].value='assist';
 f.elements['follow-mode-select'].onchange();
 f.replies.push({success:false,message:'follow_mode_save_failed'});
 await f.elements['follow-mode-save'].onclick();
 assert.equal(f.run('selectedFollowMode'),'normal');
 assert.equal(f.run('modeDirty'),true);
 f.run('fresh=false;controls()');
 assert.equal(f.elements['follow-mode-save'].disabled,true);
 console.log('MODE_UI_OK selection, CSRF request, success/failure, offline');
})().catch(error => {console.error(error); process.exitCode=1});
