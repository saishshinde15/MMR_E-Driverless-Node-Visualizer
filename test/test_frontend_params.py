"""Frontend parameter manual-apply and draft-preservation tests executed via Node VM."""

import json
from pathlib import Path
import shutil
import subprocess
import unittest


APP_JS = Path(__file__).resolve().parents[1] / 'mmr_ros_graph' / 'static' / 'app.js'

NODE_HARNESS = r"""
const fs = require('fs');
const vm = require('vm');
const assert = require('assert');

class FakeClassList {
  constructor(owner) {
    this.owner = owner;
    this._set = new Set();
  }
  _syncFromClassName(val) {
    this._set = new Set(String(val || '').split(/\s+/).filter(Boolean));
  }
  add(...names) { names.forEach((n) => this._set.add(n)); this.owner._className = Array.from(this._set).join(' '); }
  remove(...names) { names.forEach((n) => this._set.delete(n)); this.owner._className = Array.from(this._set).join(' '); }
  toggle(name, force) {
    if (force === undefined) {
      if (this._set.has(name)) this._set.delete(name);
      else this._set.add(name);
    } else if (force) {
      this._set.add(name);
    } else {
      this._set.delete(name);
    }
    this.owner._className = Array.from(this._set).join(' ');
    return this._set.has(name);
  }
  contains(name) { return this._set.has(name); }
}

class FakeElement {
  constructor(tagName = 'div', id = '') {
    this.tagName = String(tagName).toUpperCase();
    this.id = id;
    this.children = [];
    this.parentNode = null;
    this.listeners = new Map();
    this.attributes = new Map();
    this.dataset = {};
    this.style = { setProperty: (k, v) => { this.style[k] = v; } };
    this._className = '';
    this.classList = new FakeClassList(this);
    this.textContent = '';
    this.value = '';
    this.checked = false;
    this.disabled = false;
    this.hidden = false;
    this.clientWidth = 800;
    this.clientHeight = 600;
    this.viewBox = { baseVal: { x: 0, y: 0, width: 200, height: 130 } };
  }
  get className() { return this._className; }
  set className(val) {
    this._className = String(val || '');
    this.classList._syncFromClassName(this._className);
  }
  get firstChild() { return this.children[0] || null; }
  get lastChild() { return this.children[this.children.length - 1] || null; }
  appendChild(child) {
    child.parentNode = this;
    this.children.push(child);
    return child;
  }
  removeChild(child) {
    const idx = this.children.indexOf(child);
    if (idx >= 0) {
      this.children.splice(idx, 1);
      child.parentNode = null;
    }
    return child;
  }
  remove() {
    if (this.parentNode) this.parentNode.removeChild(this);
  }
  querySelector(selector) {
    return this.querySelectorAll(selector)[0] || null;
  }
  setAttribute(k, v) {
    this.attributes.set(k, String(v));
    if (k === 'type' || k === 'value' || k === 'min' || k === 'max' || k === 'step') {
      this[k] = String(v);
    }
  }
  removeAttribute(k) { this.attributes.delete(k); }
  hasAttribute(k) { return this.attributes.has(k); }
  getAttribute(k) { return this.attributes.get(k) || null; }
  addEventListener(type, fn) {
    if (!this.listeners.has(type)) this.listeners.set(type, []);
    this.listeners.get(type).push(fn);
  }
  dispatchEvent(event) {
    const ev = event || {};
    ev.target = ev.target || this;
    ev.preventDefault = ev.preventDefault || (() => {});
    ev.stopPropagation = ev.stopPropagation || (() => {});
    const list = this.listeners.get(ev.type) || [];
    list.forEach((fn) => fn(ev));
  }
  click() {
    if (!this.disabled) this.dispatchEvent({ type: 'click' });
  }
  contains(node) {
    if (!node) return false;
    if (node === this) return true;
    return this.children.some((c) => c.contains(node));
  }
  closest() { return null; }
  matches() { return false; }
  focus() {}
  select() {}
  blur() {}
  setPointerCapture() {}
  releasePointerCapture() {}
  hasPointerCapture() { return false; }
  getBoundingClientRect() { return { left: 0, top: 0, width: 200, height: 130 }; }
  querySelectorAll(selector) {
    const out = [];
    const walk = (node) => {
      node.children.forEach((ch) => {
        if (selector === '[role="tab"]' && ch.getAttribute('role') === 'tab') out.push(ch);
        if (selector === '[role="tabpanel"]' && ch.getAttribute('role') === 'tabpanel') out.push(ch);
        walk(ch);
      });
    };
    walk(this);
    return out;
  }
}

const byId = new Map();
const makeEl = (tag, id) => {
  const el = new FakeElement(tag, id);
  if (id) byId.set(id, el);
  return el;
};

const knownIds = [
  'canvas', 'viewport', 'groups', 'wires', 'nodes', 'counts', 'live', 'diag-pill', 'sr-status',
  'view-mode', 'system', 'hide-leaf', 'hide-dead', 'group-ns',
  'search', 'search-results', 'export-json', 'export-svg', 'toggle-inspector',
  'workspace', 'sidebar-resizer', 'sidebar-collapse', 'sidebar-peek',
  'zoom-out', 'zoom-reset', 'zoom-in', 'fit-view', 'auto-layout', 'toggle-map', 'minimap', 'minimap-svg',
  'legend', 'legend-toggle', 'legend-chevron', 'legend-body',
  'detail', 'health-list', 'health-badge', 'log-badge', 'log-list', 'log-level', 'log-node-only', 'log-pause', 'log-clear',
];
knownIds.forEach((id) => makeEl('div', id));
byId.get('view-mode').value = 'all';
byId.get('group-ns').checked = true;

const tabSel = makeEl('button', 'tab-selection'); tabSel.setAttribute('role', 'tab');
const tabCon = makeEl('button', 'tab-console'); tabCon.setAttribute('role', 'tab');
const tabHlt = makeEl('button', 'tab-health'); tabHlt.setAttribute('role', 'tab');
const panelSel = makeEl('div', 'panel-selection'); panelSel.setAttribute('role', 'tabpanel');
const panelCon = makeEl('div', 'panel-console'); panelCon.setAttribute('role', 'tabpanel');
const panelHlt = makeEl('div', 'panel-health'); panelHlt.setAttribute('role', 'tabpanel');

const documentObj = {
  body: new FakeElement('body'),
  activeElement: null,
  getElementById: (id) => byId.get(id) || makeEl('div', id),
  createElement: (tag) => new FakeElement(tag),
  createElementNS: (_ns, tag) => new FakeElement(tag),
  createTextNode: (txt) => {
    const n = new FakeElement('#text');
    n.textContent = String(txt);
    return n;
  },
  querySelectorAll: (sel) => {
    if (sel === '[role="tab"]') return [tabSel, tabCon, tabHlt];
    if (sel === '[role="tabpanel"]') return [panelSel, panelCon, panelHlt];
    return [];
  },
  addEventListener: () => {},
};

const paramPosts = [];
let mockSetHandler = (body) => ({ ok: true, node: body.node, name: body.name, type: body.type, value: body.value });

const mockParams = [
  {
    name: 'enabled',
    type: 'bool',
    value: true,
    read_only: false,
    description: 'Enable controller',
    integer_range: null,
    floating_point_range: null,
  },
  {
    name: 'publish_rate_hz',
    type: 'double',
    value: 5.0,
    read_only: false,
    description: 'Rate',
    integer_range: null,
    floating_point_range: { from: 0.5, to: 25.0, step: 0.5 },
  },
  {
    name: 'hw_rev',
    type: 'string',
    value: 'v1',
    read_only: true,
    description: 'Read only',
    integer_range: null,
    floating_point_range: null,
  },
  {
    name: 'pid.kp',
    type: 'double',
    value: 2,
    read_only: false,
    description: 'Nested proportional gain',
    integer_range: null,
    floating_point_range: null,
  },
  {
    name: 'weights',
    type: 'double_array',
    value: [1, 2.5],
    read_only: false,
    description: 'Weights array',
    integer_range: null,
    floating_point_range: null,
  },
  {
    name: 'use_sim_time',
    type: 'bool',
    value: false,
    read_only: false,
    description: '',
    integer_range: null,
    floating_point_range: null,
  },
];

function mockFetch(url, options) {
  if (url.startsWith('/api/graph')) {
    return Promise.resolve({
      json: () => Promise.resolve({
        nodes: [{ id: '/control/mpc_controller', namespace: '/control', name: 'mpc_controller', count: 1, services: [], clients: [], actions: [] }],
        topics: [],
        links: [],
        diagnostics: [],
        error: '',
      }),
    });
  }
  if (url.startsWith('/api/logs')) {
    return Promise.resolve({ json: () => Promise.resolve({ logs: [] }) });
  }
  if (url.startsWith('/api/params?node=')) {
    return Promise.resolve({
      json: () => Promise.resolve({ node: '/control/mpc_controller', parameters: JSON.parse(JSON.stringify(mockParams)), error: '' }),
    });
  }
  if (url === '/api/params' && options && options.method === 'POST') {
    const body = JSON.parse(options.body);
    paramPosts.push(body);
    return Promise.resolve({ json: () => Promise.resolve(mockSetHandler(body)) });
  }
  return Promise.resolve({ json: () => Promise.resolve({}) });
}

class FakeEventSource {
  constructor() {}
  addEventListener() {}
}

const downloads = [];
class FakeBlob {
  constructor(parts, opts) {
    this.text = (parts || []).join('');
    this.type = (opts && opts.type) || '';
  }
}

const ctx = {
  console,
  document: documentObj,
  window: { addEventListener: () => {} },
  localStorage: { getItem: () => null, setItem: () => {} },
  EventSource: FakeEventSource,
  Blob: FakeBlob,
  URL: {
    createObjectURL: (blob) => {
      downloads.push({ content: blob.text, type: blob.type });
      return 'blob://mock';
    },
    revokeObjectURL: () => {},
  },
  fetch: mockFetch,
  Map,
  Set,
  Promise,
  JSON,
  Number,
  String,
  Boolean,
  Array,
  Math,
  Date,
  encodeURIComponent,
  setTimeout,
  clearTimeout,
};

const code = fs.readFileSync(process.argv[1], 'utf8');
vm.runInNewContext(code, ctx, { filename: 'app.js' });

function findAll(root, pred) {
  const res = [];
  const walk = (n) => {
    if (pred(n)) res.push(n);
    n.children.forEach(walk);
  };
  walk(root);
  return res;
}

(async () => {
  await new Promise((r) => setTimeout(r, 20));
  ctx.selectNode('/control/mpc_controller');
  await new Promise((r) => setTimeout(r, 20));

  const detail = byId.get('detail');
  const findCards = () => findAll(detail, (n) => n.classList.contains('param-card'));
  const findBatchBar = () => findAll(detail, (n) => n.classList.contains('param-batch-bar'))[0];

  assert.strictEqual(paramPosts.length, 0, 'Selecting node should not POST params');
  assert.strictEqual(findCards().length, 5);

  // 1) Toggling bool checkbox must NOT auto-update ROS node
  const boolCard = findCards()[0];
  const checkbox = findAll(boolCard, (n) => n.tagName === 'INPUT' && n.type === 'checkbox')[0];
  const boolSetBtn = findAll(boolCard, (n) => n.tagName === 'BUTTON' && n.textContent === 'Set')[0];
  assert.ok(boolSetBtn, 'Boolean parameter must have an explicit Set button');

  checkbox.checked = false;
  checkbox.dispatchEvent({ type: 'change' });
  await new Promise((r) => setTimeout(r, 10));
  assert.strictEqual(paramPosts.length, 0, 'Checkbox toggle must NOT trigger POST /api/params');
  assert.ok(boolCard.classList.contains('dirty'), 'Toggled bool card must show dirty/pending state');
  assert.ok(findBatchBar().textContent.includes('Apply All (1)') || findAll(findBatchBar(), (n) => n.tagName === 'BUTTON' && n.textContent === 'Apply All (1)').length === 1);

  // 2) Slider/input edits and Enter key must NOT auto-update
  const rateCard = findCards()[1];
  const rateSlider = findAll(rateCard, (n) => n.tagName === 'INPUT' && n.type === 'range')[0];
  const rateInput = findAll(rateCard, (n) => n.tagName === 'INPUT' && n.type === 'number')[0];
  rateSlider.value = '12.5';
  rateSlider.dispatchEvent({ type: 'input' });
  rateInput.dispatchEvent({ type: 'keydown', key: 'Enter' });
  await new Promise((r) => setTimeout(r, 10));
  assert.strictEqual(paramPosts.length, 0, 'Slider and Enter must NOT trigger POST /api/params');

  // 3) Live SSE graph refresh must preserve unapplied drafts
  ctx.renderNodeDetail('/control/mpc_controller');
  const refreshedBool = findAll(findCards()[0], (n) => n.tagName === 'INPUT' && n.type === 'checkbox')[0];
  const refreshedRate = findAll(findCards()[1], (n) => n.tagName === 'INPUT' && n.type === 'number')[0];
  assert.strictEqual(refreshedBool.checked, false, 'Bool draft preserved across re-render');
  assert.strictEqual(refreshedRate.value, '12.5', 'Numeric draft preserved across re-render');

  // 4) Pressing explicit Set button on boolean sends ONLY that param
  const refreshedBoolSetBtn = findAll(findCards()[0], (n) => n.tagName === 'BUTTON' && n.textContent === 'Set')[0];
  refreshedBoolSetBtn.click();
  await new Promise((r) => setTimeout(r, 20));
  assert.strictEqual(paramPosts.length, 1);
  assert.deepStrictEqual(paramPosts[0], {
    node: '/control/mpc_controller',
    name: 'enabled',
    type: 'bool',
    value: false,
  });
  assert.ok(!findCards()[0].classList.contains('dirty'), 'Saved bool card clears dirty state');
  assert.ok(findCards()[1].classList.contains('dirty'), 'Other unapplied draft remains dirty');

  // 5) Clicking Discard reverts unapplied numeric draft back to live value
  const discardBtn = findAll(findBatchBar(), (n) => n.tagName === 'BUTTON' && n.textContent === 'Discard')[0];
  discardBtn.click();
  assert.strictEqual(findAll(findCards()[1], (n) => n.tagName === 'INPUT' && n.type === 'number')[0].value, '5');
  assert.ok(!findCards()[1].classList.contains('dirty'));

  // 6) Out-of-range numeric edits must set min/max, flag invalid, disable Set, and never POST
  const rateBoxOor = findAll(findCards()[1], (n) => n.tagName === 'INPUT' && n.type === 'number')[0];
  assert.strictEqual(rateBoxOor.min, '0.5', 'Bounded numeric input must set min attribute');
  assert.strictEqual(rateBoxOor.max, '25', 'Bounded numeric input must set max attribute');
  rateBoxOor.value = '99';
  rateBoxOor.dispatchEvent({ type: 'input' });
  const rateSetOor = findAll(findCards()[1], (n) => n.tagName === 'BUTTON' && n.textContent === 'Set')[0];
  assert.ok(findCards()[1].classList.contains('invalid'), 'Out-of-range card must be marked invalid');
  assert.strictEqual(rateBoxOor.getAttribute('aria-invalid'), 'true');
  assert.strictEqual(rateSetOor.disabled, true, 'Set button must be disabled for out-of-range values');
  const oorBefore = paramPosts.length;
  rateSetOor.click();
  await new Promise((r) => setTimeout(r, 10));
  assert.strictEqual(paramPosts.length, oorBefore, 'Out-of-range Set must never POST');
  const oorApplyAll = findAll(findBatchBar(), (n) => n.tagName === 'BUTTON' && n.textContent === 'Apply All (1)')[0];
  oorApplyAll.click();
  await new Promise((r) => setTimeout(r, 20));
  assert.strictEqual(paramPosts.length, oorBefore, 'Out-of-range Apply All must never POST');

  // 7) Apply All handles partial success + server-side rejection without wiping rejected draft
  const boolBox2 = findAll(findCards()[0], (n) => n.tagName === 'INPUT' && n.type === 'checkbox')[0];
  boolBox2.checked = true;
  boolBox2.dispatchEvent({ type: 'change' });
  const rateBox2 = findAll(findCards()[1], (n) => n.tagName === 'INPUT' && n.type === 'number')[0];
  rateBox2.value = '20';
  rateBox2.dispatchEvent({ type: 'input' });
  assert.ok(!findCards()[1].classList.contains('invalid'), 'In-range value clears invalid state');

  mockSetHandler = (body) => {
    if (body.name === 'publish_rate_hz') {
      return { ok: false, reason: 'rate rejected by node callback' };
    }
    return { ok: true, node: body.node, name: body.name, type: body.type, value: body.value };
  };

  const applyAllBtn = findAll(findBatchBar(), (n) => n.tagName === 'BUTTON' && n.textContent === 'Apply All (2)')[0];
  assert.ok(applyAllBtn);
  applyAllBtn.click();
  await new Promise((r) => setTimeout(r, 40));

  assert.strictEqual(paramPosts.length, 3);
  assert.ok(!findCards()[0].classList.contains('dirty'), 'Accepted param cleared dirty');
  assert.ok(findCards()[1].classList.contains('dirty'), 'Rejected param keeps dirty draft');
  assert.strictEqual(findAll(findCards()[1], (n) => n.tagName === 'INPUT' && n.type === 'number')[0].value, '20');

  // 8) Empty numeric input must be rejected client-side without sending 0
  const beforeCount = paramPosts.length;
  const rateBox3 = findAll(findCards()[1], (n) => n.tagName === 'INPUT' && n.type === 'number')[0];
  rateBox3.value = '';
  rateBox3.dispatchEvent({ type: 'input' });
  const rateSetBtn3 = findAll(findCards()[1], (n) => n.tagName === 'BUTTON' && n.textContent === 'Set')[0];
  rateSetBtn3.click();
  await new Promise((r) => setTimeout(r, 20));
  assert.strictEqual(paramPosts.length, beforeCount, 'Empty numeric input must never POST 0');

  // 9) Export YAML produces valid ROS 2 YAML using live values (excluding unapplied drafts)
  const exportBtn = findAll(detail, (n) => n.tagName === 'BUTTON' && n.textContent === 'Export YAML')[0];
  assert.ok(exportBtn, 'Export YAML button must render in Parameters header');
  exportBtn.click();
  assert.strictEqual(downloads.length, 1);
  const yaml = downloads[0].content;
  assert.ok(yaml.includes('/control/mpc_controller:\n  ros__parameters:\n'), 'YAML root uses node ID + ros__parameters');
  assert.ok(yaml.includes("    hw_rev: 'v1'\n"), 'Read-only string param is quoted cleanly');
  assert.ok(yaml.includes('    publish_rate_hz: 5.0\n'), 'Export YAML uses live value (5.0), not unapplied draft');
  assert.ok(yaml.includes('    pid:\n      kp: 2.0\n'), 'Dotted parameter nests and integer-valued double includes .0');
  assert.ok(yaml.includes('    weights: [1.0, 2.5]\n'), 'Double array preserves .0 on integer elements');
  assert.ok(yaml.includes('    use_sim_time: false\n'), 'System params are exported even when collapsed in the UI');
  const exportStatus = findAll(detail, (n) => n.classList.contains('param-export-status'))[0];
  assert.ok(exportStatus.textContent.includes('incl. 1 system'), 'Export status notes included system params');
  assert.ok(exportStatus.textContent.includes('unapplied draft excluded'), 'Export status warns when drafts are excluded');

  console.log('FRONTEND_PARAM_TESTS_OK');
})();
"""


class FrontendParameterTests(unittest.TestCase):
    """Verify frontend manual-apply parameter controls and draft preservation using Node."""

    def test_manual_parameter_apply_and_draft_preservation(self):
        """Ensure checkbox toggles and numeric edits never auto-POST and preserve drafts until Set/Apply All."""
        node = shutil.which('node')
        self.assertIsNotNone(node, 'node binary is required to run frontend VM parameter tests')
        proc = subprocess.run(
            [node, '-e', NODE_HARNESS, str(APP_JS)],
            capture_output=True,
            text=True,
            timeout=15,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, f'Node harness failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}')
        self.assertIn('FRONTEND_PARAM_TESTS_OK', proc.stdout)


if __name__ == '__main__':
    unittest.main()
