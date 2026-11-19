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
 f.elements['follow-mode-select'].value='normal_stairs';
 f.elements['follow-mode-select'].onchange();
 await f.elements['follow-mode-save'].onclick();
 assert.equal(f.calls.at(-1).url,'/api/follow/mode/normal_stairs');
 assert.equal(f.run('selectedFollowMode'),'normal_stairs');
 f.elements['follow-mode-select'].value='assist';
 f.elements['follow-mode-select'].onchange();
 f.replies.push({success:false,message:'follow_mode_save_failed'});
 await f.elements['follow-mode-save'].onclick();
 assert.equal(f.run('selectedFollowMode'),'normal_stairs');
 assert.equal(f.run('modeDirty'),true);
 f.run('fresh=false;controls()');
 assert.equal(f.elements['follow-mode-save'].disabled,true);
 const g=fixture();
 g.replies.push({fresh:true,status_age_s:0,status:{follow_mode:{
   selected:'normal_stairs',actual_mode:0,actual_gait:4099,confirmed:true
 }}});
 await g.run('poll()');
 assert.equal(g.elements['follow-mode-select'].value,'normal_stairs');
 assert.ok(g.elements['follow-mode-status'].textContent.includes('常规模式（楼梯'));
 assert.ok(g.elements['follow-mode-status'].textContent.includes('步态：楼梯'));
 assert.ok(g.elements['follow-mode-status'].textContent.includes('模式与步态一致'));
 const h=fixture();
 h.replies.push({fresh:true,status_age_s:0,status:{auto_follow:{auto_stand:true}}});
 await h.run('poll()');
 assert.equal(h.elements['auto-stand-toggle'].checked,true);
 assert.equal(h.elements['auto-stand-toggle'].disabled,false);
 h.elements['auto-stand-toggle'].checked=false;
 await h.elements['auto-stand-toggle'].onchange();
 assert.equal(h.calls.at(-1).url,'/api/auto/stand/off');
 assert.equal(h.calls.at(-1).opts.method,'POST');
 assert.ok(h.calls.at(-1).opts.headers['X-UWB-CSRF']);
 assert.equal(h.elements['auto-stand-toggle'].checked,false);
 assert.ok(h.elements['auto-stand-feedback'].textContent.includes('已关闭并保存'));
 h.elements['auto-stand-toggle'].checked=true;
 h.replies.push({success:false,message:'auto_stand_save_failed'});
 await h.elements['auto-stand-toggle'].onchange();
 assert.equal(h.elements['auto-stand-toggle'].checked,false);
 assert.ok(h.elements['auto-stand-feedback'].textContent.includes('保存失败'));
 h.elements['auto-stand-toggle'].checked=true;
 await h.elements['auto-stand-toggle'].onchange();
 assert.equal(h.elements['auto-stand-toggle'].checked,true);
 const posts=h.calls.filter(c=>c.opts?.method==='POST');
 assert.ok(posts.every(c=>c.url.startsWith('/api/auto/stand/')));
 h.run('fresh=false;controls()');
 assert.equal(h.elements['auto-stand-toggle'].disabled,true);
 assert.equal(h.elements['auto-stand-state'].textContent,'状态过期');
 console.log('MODE_UI_OK modes and auto-stand: CSRF, on/off, failure rollback, offline');
})().catch(error => {console.error(error); process.exitCode=1});
