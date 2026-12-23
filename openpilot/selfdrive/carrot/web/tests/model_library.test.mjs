import assert from 'node:assert/strict';
import test from 'node:test';
import { renderModelTabs, renderLibrary } from '../src/features/tools/model_library.js';
class Element {
  constructor(tag) { this.tag = tag; this.children = []; this.dataset = {}; this.events = {}; }
  append(...children) { this.children.push(...children); }
  replaceChildren(...children) { this.children = children; }
  setAttribute() {}
  showModal() { this.open = true; }
  close() { this.open = false; }
  addEventListener(name, callback) { this.events[name] = callback; }
  querySelector(tag) { return this.children.find(e => e.tag === tag) || this.children.map(e => e.querySelector?.(tag)).find(Boolean); }
}
function setupDocument() {
  const elements = new Map();
  for (const id of ['drivingModelTabs', 'drivingModelsTitle', 'modelLibraryEditor',
    'internalModelPanel', 'jetsonModelPanel', 'egpuModelPanel', 'tabInternalModel', 'tabJetsonModel', 'tabEgpuModel']) {
    elements.set(id, new Element('div'));
  }
  globalThis.document = { getElementById: id => elements.get(id), createElement: tag => new Element(tag) };
  return { editor: elements.get('modelLibraryEditor'), elements };
}
test('only connected editors appear, hot-plugging keeps user choice and tabs never submit', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { elements } = setupDocument();
  const el = id => elements.get(id);
  const jet = { jetson_connected: true, jetson: { stage: 'waiting' } };
  const gpu = { egpu_connected: true };
  renderModelTabs({ available: true, jetlink: { label: 'jetSON', fresh: false } });
  assert.ok(el('drivingModelTabs').hidden && el('jetsonModelPanel').hidden && el('egpuModelPanel').hidden);
  assert.equal(el('internalModelPanel').hidden, false);
  renderModelTabs(jet);
  assert.equal(el('jetsonModelPanel').hidden, false);
  assert.equal(el('tabJetsonModel').ariaPressed, 'true');
  assert.ok(el('tabEgpuModel').hidden);
  el('tabInternalModel').onclick();
  renderModelTabs(jet);
  assert.equal(el('internalModelPanel').hidden, false);
  assert.ok(el('jetsonModelPanel').hidden);
  el('tabJetsonModel').onclick();
  renderModelTabs(gpu);
  assert.ok(el('tabJetsonModel').hidden && el('internalModelPanel').hidden);
  assert.equal(el('egpuModelPanel').hidden, false);
  renderModelTabs({ ...gpu, ...jet });
  el('tabEgpuModel').onclick();
  assert.equal(el('tabEgpuModel').ariaPressed, 'true');
  assert.ok(el('jetsonModelPanel').hidden);
  renderModelTabs({});
  assert.ok(el('drivingModelTabs').hidden);
  assert.equal(el('internalModelPanel').hidden, false);
});
test('a phone link or an eGPU that does not connect keeps its card reachable', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { elements } = setupDocument();
  const el = id => elements.get(id);
  elements.set('egpuModelCard', Object.assign(new Element('section'), { hidden: false }));
  renderModelTabs({ jetlink: { label: 'iPhone', fresh: true } });
  assert.equal(el('egpuModelPanel').hidden, false);
  assert.ok(el('tabEgpuModel').textContent.endsWith('iPhone'));
  delete el('drivingModelTabs').dataset.choice;
  renderModelTabs({ available: true, jetlink: null });
  assert.equal(el('internalModelPanel').hidden, false);
  assert.equal(el('tabEgpuModel').hidden, false);
  assert.ok(el('tabEgpuModel').textContent.endsWith('eGPU'));
  el('tabEgpuModel').onclick();
  assert.equal(el('egpuModelPanel').hidden, false);
  // The Jetson has its own panel, which shows its faults.
  renderModelTabs({ jetson_connected: true, jetson: { stage: 'waiting' }, jetlink: { label: 'jetSON', fresh: true } });
  assert.ok(el('tabEgpuModel').hidden);
  el('egpuModelCard').hidden = true;
  renderModelTabs({});
  assert.ok(el('drivingModelTabs').hidden);
});
const data = { effective: 'n16', selected: 'flip-flop', reboot_required: true, models: [
  { id: 'n16', name: 'N16 Nav', noo: true, hidden: false, protected: true, egpu_bytes: 100, jetson_bytes: null },
  { id: 'flip-flop', name: 'Flip Flop', noo: false, hidden: false, protected: true, egpu_bytes: 200, jetson_bytes: 300 },
] };
test('model choice distinguishes current/pending/NOO and preserves in-flight choice across polls', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { editor } = setupDocument();
  renderLibrary(data);
  const select = editor.querySelector('select');
  assert.equal(select.value, 'flip-flop');
  assert.deepEqual(select.children.map(x => x.value), ['n16', 'flip-flop']);
  assert.match(select.children[0].textContent, /Navigation input/);
  assert.match(select.children[1].textContent, /No navigation input/);
  assert.ok(editor.children.some(e => e.textContent.includes('This boot N16')));
  assert.ok(editor.children.some(e => e.textContent.includes('Reboot comma')));
  select.value = 'n16';
  select.disabled = true;
  renderLibrary({ ...data, jetson_inventory_fresh: true });
  assert.equal(editor.querySelector('select').value, 'n16');
  renderLibrary(data, true);
  assert.equal(editor.querySelector('select').value, 'flip-flop');
});

test('selection alone saves next boot and exposes no deletion action', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { editor } = setupDocument();
  const calls = [];
  globalThis.postJson = async (url, body) => { calls.push({url, body}); return {library: {...data, selected: body.model}}; };
  renderLibrary(data, true);
  const select = editor.querySelector('select');
  select.value = 'n16';
  await select.events.change();
  assert.deepEqual(calls, [{url: '/api/egpu/model/library', body: {action:'select',model:'n16'}}]);
  assert.equal(editor.querySelector('button'), undefined);
  assert.equal(editor.querySelector('select').value, 'n16');
});

test('failed selection restores the saved choice', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { editor } = setupDocument();
  globalThis.postJson = async () => { throw new Error('offline'); };
  renderLibrary(data, true);
  const select = editor.querySelector('select');
  select.value = 'n16';
  await select.events.change();
  assert.equal(editor.querySelector('select').value, 'flip-flop');
  assert.ok(!editor.querySelector('select').disabled);
});


test('the inline eGPU editor retains its focused selection on inventory polls', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { editor } = setupDocument();
  const active = { ...data, selected: 'n16', reboot_required: false };
  renderLibrary(active);
  const select = editor.querySelector('select');
  renderLibrary({ ...active, jetson_inventory_fresh: true });
  assert.equal(editor.querySelector('select'), select);
  assert.equal(editor.querySelector('button'), undefined);
});
