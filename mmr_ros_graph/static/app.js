/* Deep navy node theme paired with soft-violet topic pills and distinct non-violet arrow hues. */
const NODE_COLOR = '#1e293b';
const TOPIC_BG = '#f3e8ff';
const TOPIC_INK = '#581c87';
const TOPIC_BORDER = '#d8b4fe';
const WIRE_PALETTE = [
  '#1d4ed8', // Cobalt blue
  '#0f766e', // Deep teal
  '#0284c7', // Ocean blue
  '#15803d', // Forest green
  '#0e7490', // Cyan teal
  '#4338ca', // Deep indigo
];
const WIRE_SEMANTIC = {
  warn: '#d97706',
  error: '#c92a2a',
  sel: '#e07a2f',
  leafPub: '#64748b', // Muted slate gray so unconnected stubs never resemble active wires
  leafSub: '#64748b',
};
const NODE_W = 220;
const STORAGE_KEY = 'mmr-ros-graph-state-v1';
const GRID = 24;

/* Cached DOM element handles for canvas, toolbar, and right-hand inspector sidebar. */
const canvas = document.getElementById('canvas');
const viewport = document.getElementById('viewport');
const groupsEl = document.getElementById('groups');
const wires = document.getElementById('wires');
const nodesEl = document.getElementById('nodes');
const counts = document.getElementById('counts');
const live = document.getElementById('live');
const diagPill = document.getElementById('diag-pill');
const srStatus = document.getElementById('sr-status');

const viewModeEl = document.getElementById('view-mode');
const systemBox = document.getElementById('system');
const hideLeafBox = document.getElementById('hide-leaf');
const hideDeadBox = document.getElementById('hide-dead');
const groupNsBox = document.getElementById('group-ns');

const searchInput = document.getElementById('search');
const searchResults = document.getElementById('search-results');
const exportJsonBtn = document.getElementById('export-json');
const exportSvgBtn = document.getElementById('export-svg');
const toggleInspectorBtn = document.getElementById('toggle-inspector');

const workspaceEl = document.getElementById('workspace');
const sidebarResizer = document.getElementById('sidebar-resizer');
const sidebarCollapseBtn = document.getElementById('sidebar-collapse');
const sidebarPeekBtn = document.getElementById('sidebar-peek');

const zoomOutBtn = document.getElementById('zoom-out');
const zoomResetBtn = document.getElementById('zoom-reset');
const zoomInBtn = document.getElementById('zoom-in');
const fitViewBtn = document.getElementById('fit-view');
const autoLayoutBtn = document.getElementById('auto-layout');
const toggleMapBtn = document.getElementById('toggle-map');
const minimapBox = document.getElementById('minimap');
const minimapSvg = document.getElementById('minimap-svg');
const legendEl = document.getElementById('legend');
const legendToggleBtn = document.getElementById('legend-toggle');
const legendChevronEl = document.getElementById('legend-chevron');
const legendBodyEl = document.getElementById('legend-body');

const tabButtons = Array.from(document.querySelectorAll('[role="tab"]'));
const tabPanels = Array.from(document.querySelectorAll('[role="tabpanel"]'));
const detailEl = document.getElementById('detail');
const healthListEl = document.getElementById('health-list');
const healthBadgeEl = document.getElementById('health-badge');
const logBadgeEl = document.getElementById('log-badge');
const logListEl = document.getElementById('log-list');
const logLevelEl = document.getElementById('log-level');
const logNodeOnlyEl = document.getElementById('log-node-only');
const logPauseBtn = document.getElementById('log-pause');
const logClearBtn = document.getElementById('log-clear');

/* Client-side graph state and DOM node/port/parameter/schema/service caches. */
const positions = new Map();
const nodeCards = new Map();
const portSignatures = new Map();
const paramCache = new Map();
const paramDrafts = new Map();
const paramStatuses = new Map();
const paramBatchBusy = new Set();
const interfaceCache = new Map();
const expandedItems = new Set();
const serviceResults = new Map();
const serviceInputs = new Map();
const nodeLogCounts = new Map();

/* Plain-English knowledge base explaining common ROS 2 messages, QoS policies, and system entities. */
const MSG_DESCRIPTIONS = {
  LaserScan: '2D planar distance scan from a LiDAR range-finder (`ranges[]`, angles, min/max range).',
  Imu: 'Inertial measurement unit telemetry: orientation, angular velocity, and linear acceleration.',
  Odometry: 'Vehicle pose and linear/angular velocity estimate relative to an odometry frame.',
  Path: 'Ordered sequence of target poses representing a planned driving trajectory.',
  Twist: 'Velocity / steering command (`linear.{x,y,z}`, `angular.{x,y,z}`).',
  PoseArray: 'List of 3D poses (commonly detected cones, landmarks, or waypoints).',
  PoseStamped: 'Single timestamped 3D position + orientation.',
  BatteryState: 'High-voltage or LV battery pack status (voltage, current, charge percentage).',
  DiagnosticArray: 'Structured vehicle hardware/software health statuses and key-value metrics.',
  Float32MultiArray: 'Numeric float array (typically wheel speeds, torques, or actuator arrays).',
  String: 'Plain UTF-8 status or debug text string.',
  Log: 'ROS 2 `/rosout` log message with severity level, logger name, source file, and text.',
  ParameterEvent: 'ROS 2 system event emitted whenever any node adds, updates, or deletes parameters.',
  Trigger: 'Zero-argument trigger request returning `{success, message}`.',
  SetBool: 'Boolean toggle service taking `{data: bool}` and returning `{success, message}`.',
  Empty: 'Empty service signal carrying no request or response fields.',
  Fibonacci: 'Demo/benchmark ROS 2 action goal computing a sequence with progress feedback.',
};

const SYSTEM_TOPIC_HINTS = {
  '/rosout': 'Global ROS 2 logging bus carrying DEBUG/INFO/WARN/ERROR/FATAL node log messages.',
  '/parameter_events': 'Global ROS 2 parameter-change broadcast stream monitored by tooling.',
};

const QOS_POLICY_HINTS = {
  RELIABLE: 'RELIABLE guarantees packet delivery via retries (ideal for commands, odometry, trajectories).',
  BEST_EFFORT: 'BEST_EFFORT favors lowest latency and drops lost packets (standard for high-rate sensors).',
  TRANSIENT_LOCAL: 'TRANSIENT_LOCAL caches recent messages so late-joining subscribers get the latest state.',
  VOLATILE: 'VOLATILE only delivers messages published after a subscriber connects.',
};

let graph = { nodes: [], topics: [], links: [], diagnostics: [], error: '' };
let selected = null;
let hovered = null;
let view = { x: 32, y: 28, scale: 1 };
let showMinimap = false;
let legendOpen = true;
let sidebarOpen = true;
let sidebarWidth = 380;
let lastRenderState = { mode: 'all', ids: [], nodeMap: new Map(), topics: [], leafTopics: [], links: [], ports: { outs: {}, ins: {} } };

let logs = [];
let logPaused = false;
let topicMonitor = { topic: '', type: '', active: false, hz: 0, kbps: 0, count: 0, sample: null, error: '' };
let topicStatusNode = null;
let topicSamplePre = null;

/** Build an HTML element with attributes, event listeners, and children. */
function el(tag, attrs = {}, children = []) {
  const node = document.createElement(tag);
  Object.entries(attrs).forEach(([key, value]) => {
    if (value === null || value === undefined || value === false) return;
    if (key === 'className') node.className = value;
    else if (key === 'text') node.textContent = value;
    else if (key === 'dataset') Object.assign(node.dataset, value);
    else if (key.startsWith('on') && typeof value === 'function') {
      node.addEventListener(key.slice(2).toLowerCase(), value);
    } else if (key === 'checked' || key === 'disabled') {
      node[key] = Boolean(value);
    } else {
      node.setAttribute(key, String(value));
    }
  });
  (Array.isArray(children) ? children : [children]).forEach((child) => {
    if (child === null || child === undefined) return;
    node.appendChild(typeof child === 'string' ? document.createTextNode(child) : child);
  });
  return node;
}

/** Remove all child DOM nodes from a container element. */
function clearEl(node) {
  while (node.firstChild) node.removeChild(node.firstChild);
}

/** Update screen-reader live region with short status announcements. */
function announce(text) {
  srStatus.textContent = text;
}

/** Trigger a browser download for generated text, SVG, or YAML files. */
function downloadTextFile(filename, content, mimeType) {
  const blob = new Blob([content], { type: mimeType });
  const url = URL.createObjectURL(blob);
  const link = el('a', { href: url, download: filename });
  document.body.appendChild(link);
  link.click();
  link.remove();
  URL.revokeObjectURL(url);
}

/** Build the default `<ns>_<node>_params.yaml` filename for a ROS 2 node ID. */
function paramsYamlFilename(nodeId) {
  const clean = String(nodeId || 'node').replace(/^\/+/, '').replace(/[^A-Za-z0-9_-]+/g, '_');
  return `${clean || 'node'}_params.yaml`;
}

/** Quote a YAML mapping key when special characters or reserved literals could be misparsed. */
function yamlQuoteKey(key) {
  const text = String(key ?? '');
  if (/^[A-Za-z_/][A-Za-z0-9_./-]*$/.test(text) && !/^(true|false|null|yes|no|on|off)$/i.test(text)) {
    return text;
  }
  return JSON.stringify(text);
}

/** Format a finite double with a decimal point so ROS 2 YAML parsers load it as `double`, not `int`. */
function yamlFormatDouble(value) {
  const num = Number(value);
  if (!Number.isFinite(num)) return '0.0';
  const text = String(num);
  return (text.includes('.') || text.includes('e') || text.includes('E')) ? text : `${text}.0`;
}

/** Quote a string scalar safely for ROS 2 YAML (`'...'` single-quoted or JSON for control chars). */
function yamlFormatString(value) {
  const text = value === null || value === undefined ? '' : String(value);
  if (/[\r\n\t\x00-\x1f]/.test(text)) return JSON.stringify(text);
  return `'${text.replace(/'/g, "''")}'`;
}

/** Format a single scalar ROS 2 parameter value according to its declared ROS parameter type. */
function yamlFormatScalar(typeName, value) {
  if (typeName === 'bool') return value ? 'true' : 'false';
  if (typeName === 'int') return String(Math.trunc(Number(value)));
  if (typeName === 'double') return yamlFormatDouble(value);
  return yamlFormatString(value);
}

/** Format a scalar or array ROS 2 parameter value into a valid YAML literal. */
function yamlFormatValue(param) {
  if (param.type && param.type.endsWith('_array')) {
    const arr = Array.isArray(param.value) ? param.value : [];
    const elemType = param.type === 'bool_array'
      ? 'bool'
      : (param.type === 'double_array' ? 'double' : (param.type === 'string_array' ? 'string' : 'int'));
    return `[${arr.map((item) => yamlFormatScalar(elemType, item)).join(', ')}]`;
  }
  return yamlFormatScalar(param.type, param.value);
}

/** Serialize live node parameters into standard ROS 2 `node_id: { ros__parameters: ... }` YAML text. */
function buildRos2ParamsYaml(nodeId, parameters) {
  const targetNode = '/' + String(nodeId || '').replace(/^\/+/, '');
  const filename = paramsYamlFilename(targetNode);
  const root = {};

  (parameters || []).forEach((param) => {
    if (!param || param.type === 'not_set' || param.value === undefined || param.value === null) return;
    const parts = String(param.name || '').split('.').filter(Boolean);
    if (!parts.length) return;
    let cursor = root;
    for (let i = 0; i < parts.length - 1; i += 1) {
      const seg = parts[i];
      if (!cursor[seg] || typeof cursor[seg] !== 'object' || cursor[seg].__leaf) {
        cursor[seg] = {};
      }
      cursor = cursor[seg];
    }
    cursor[parts[parts.length - 1]] = { __leaf: true, param };
  });

  const lines = [
    `# ROS 2 parameters for ${targetNode}`,
    '# Exported from MMR ROS Graph (live node values in RAM)',
    `# Load with: ros2 run <package> <executable> --ros-args --params-file ${filename}`,
    `${yamlQuoteKey(targetNode)}:`,
    '  ros__parameters:',
  ];

  const writeTree = (obj, indent) => {
    const keys = Object.keys(obj).sort();
    if (!keys.length && indent === 4) {
      lines.push('    {}');
      return;
    }
    const pad = ' '.repeat(indent);
    keys.forEach((key) => {
      const entry = obj[key];
      if (entry && entry.__leaf) {
        lines.push(`${pad}${yamlQuoteKey(key)}: ${yamlFormatValue(entry.param)}`);
      } else if (entry && typeof entry === 'object') {
        lines.push(`${pad}${yamlQuoteKey(key)}:`);
        writeTree(entry, indent + 2);
      }
    });
  };

  writeTree(root, 4);
  lines.push('');
  return lines.join('\n');
}

/** Download current live node values as a ROS 2 YAML file and show download feedback. */
function exportNodeParamsYaml(nodeId, parameters, statusNode) {
  const filename = paramsYamlFilename(nodeId);
  const yamlText = buildRos2ParamsYaml(nodeId, parameters);
  downloadTextFile(filename, yamlText, 'text/yaml;charset=utf-8');
  if (statusNode) {
    const pendingCount = getPendingParams(nodeId).length;
    statusNode.hidden = false;
    statusNode.className = pendingCount > 0
      ? 'param-status param-export-status pending'
      : 'param-status param-export-status ok';
    statusNode.textContent = pendingCount > 0
      ? `Exported ${filename} with live values (${pendingCount} unapplied ${pendingCount === 1 ? 'draft' : 'drafts'} excluded — click Apply All first to include)`
      : `Exported ${filename}`;
  }
  return yamlText;
}

/** Deterministically pick a readable arrow/wire palette index from a topic or link key. */
function wireColorIndex(link) {
  const key = (link && (link.topic || link.id)) || '';
  let hash = 0;
  for (let i = 0; i < key.length; i += 1) hash = (hash * 33 + key.charCodeAt(i)) >>> 0;
  return hash % WIRE_PALETTE.length;
}

/** Resolve stroke color and SVG marker suffix for a link based on selection and QoS health. */
function wireAppearance(link) {
  if (isSelectedWire(link)) {
    return { stroke: WIRE_SEMANTIC.sel, tag: 'sel', flow: false };
  }
  if (link.compatibility === 'error') {
    return { stroke: WIRE_SEMANTIC.error, tag: 'error', flow: false };
  }
  if (link.compatibility === 'warning') {
    return { stroke: WIRE_SEMANTIC.warn, tag: 'warn', flow: false };
  }
  const idx = wireColorIndex(link);
  return { stroke: WIRE_PALETTE[idx], tag: `ok-${idx}`, flow: true };
}

/** Restore saved node positions, toolbar filters, view mode, and sidebar dimensions from localStorage. */
function loadState() {
  try {
    const raw = localStorage.getItem(STORAGE_KEY);
    if (!raw) return;
    const saved = JSON.parse(raw);
    if (saved.positions && typeof saved.positions === 'object') {
      Object.entries(saved.positions).forEach(([id, point]) => {
        if (point && typeof point.x === 'number' && typeof point.y === 'number') {
          positions.set(id, { x: Math.max(16, point.x), y: Math.max(16, point.y) });
        }
      });
    }
    if (saved.viewMode) viewModeEl.value = saved.viewMode;
    if (typeof saved.system === 'boolean') systemBox.checked = saved.system;
    if (typeof saved.hideLeaf === 'boolean') hideLeafBox.checked = saved.hideLeaf;
    if (typeof saved.hideDead === 'boolean') hideDeadBox.checked = saved.hideDead;
    if (typeof saved.groupNs === 'boolean') groupNsBox.checked = saved.groupNs;
    if (typeof saved.legendOpen === 'boolean') legendOpen = saved.legendOpen;
    if (typeof saved.sidebarOpen === 'boolean') sidebarOpen = saved.sidebarOpen;
    if (typeof saved.sidebarWidth === 'number') {
      sidebarWidth = Math.max(280, Math.min(680, saved.sidebarWidth));
    }
  } catch (_err) {
    // Ignore storage access errors in private contexts.
  }
}

/** Persist user layout positions, filters, and sidebar open/width state in localStorage. */
function saveState() {
  try {
    const posObj = {};
    positions.forEach((pt, id) => {
      posObj[id] = { x: Math.round(pt.x), y: Math.round(pt.y) };
    });
    localStorage.setItem(STORAGE_KEY, JSON.stringify({
      positions: posObj,
      viewMode: viewModeEl.value,
      system: systemBox.checked,
      hideLeaf: hideLeafBox.checked,
      hideDead: hideDeadBox.checked,
      groupNs: groupNsBox.checked,
      legendOpen,
      sidebarOpen,
      sidebarWidth,
    }));
  } catch (_err) {
    // Ignore storage quota/privacy failures.
  }
}

/** Apply current sidebar open/collapsed CSS classes, ARIA attributes, and peek button visibility. */
function applySidebarState() {
  workspaceEl.style.setProperty('--sidebar-w', `${sidebarWidth}px`);
  workspaceEl.classList.toggle('sidebar-collapsed', !sidebarOpen);
  toggleInspectorBtn.setAttribute('aria-pressed', sidebarOpen ? 'true' : 'false');
  sidebarPeekBtn.hidden = sidebarOpen;
}

/** Open or collapse the right-hand inspector sidebar and save the preference. */
function setSidebarOpen(nextOpen) {
  sidebarOpen = Boolean(nextOpen);
  applySidebarState();
  saveState();
}

/** Sync the bottom-left visual legend card downward-collapse classes and ARIA state. */
function applyLegendState() {
  legendEl.classList.toggle('collapsed', !legendOpen);
  legendBodyEl.setAttribute('aria-hidden', legendOpen ? 'false' : 'true');
  legendToggleBtn.setAttribute('aria-expanded', legendOpen ? 'true' : 'false');
  legendChevronEl.textContent = legendOpen ? '▾' : '▴';
}

/** Expand or collapse the visual legend panel and persist the state in localStorage. */
function setLegendOpen(nextOpen) {
  legendOpen = Boolean(nextOpen);
  applyLegendState();
  saveState();
}

/** Draw a compact inline SVG sample illustrating one wire (or dual-hue active wires) for the Legend. */
function makeLegendWireSample({ color, extraColor = '', dash = '', flow = false, width = 2.2, origin = true, mid = false, startArrow = false, endArrow = true, hollow = false }) {
  const ns = 'http://www.w3.org/2000/svg';
  const rows = extraColor ? [[color, 3.8], [extraColor, 11.2]] : [[color, 7]];
  const svg = document.createElementNS(ns, 'svg');
  svg.setAttribute('viewBox', extraColor ? '0 0 46 15' : '0 0 46 14');
  svg.setAttribute('aria-hidden', 'true');

  const x1 = origin ? 5 : 3;
  const x2 = endArrow ? 38 : 43;
  rows.forEach(([rowColor, cy]) => {
    const line = document.createElementNS(ns, 'path');
    line.setAttribute('d', `M ${x1} ${cy} L ${x2} ${cy}`);
    line.setAttribute('fill', 'none');
    line.setAttribute('stroke', rowColor);
    line.setAttribute('stroke-width', String(extraColor ? 1.9 : width));
    line.setAttribute('stroke-linecap', 'round');
    if (flow) line.setAttribute('class', 'wire active-flow');
    if (dash) line.setAttribute('stroke-dasharray', dash);
    svg.appendChild(line);

    if (origin) {
      const dot = document.createElementNS(ns, 'circle');
      dot.setAttribute('cx', '5');
      dot.setAttribute('cy', String(cy));
      dot.setAttribute('r', extraColor ? '1.9' : '2.3');
      dot.setAttribute('fill', hollow ? '#ffffff' : rowColor);
      if (hollow) {
        dot.setAttribute('stroke', rowColor);
        dot.setAttribute('stroke-width', '1.4');
      }
      svg.appendChild(dot);
    }
    if (startArrow) {
      const head = document.createElementNS(ns, 'path');
      head.setAttribute('d', `M 11 ${cy - 3.5} L 3 ${cy} L 11 ${cy + 3.5} L 9.2 ${cy} z`);
      head.setAttribute('fill', hollow ? '#ffffff' : rowColor);
      if (hollow) {
        head.setAttribute('stroke', rowColor);
        head.setAttribute('stroke-width', '1.3');
        head.setAttribute('stroke-linejoin', 'round');
      }
      svg.appendChild(head);
    }
    if (mid && !extraColor) {
      const chev = document.createElementNS(ns, 'path');
      chev.setAttribute('d', `M 19 ${cy - 3} L 26 ${cy} L 19 ${cy + 3} L 21 ${cy} z`);
      chev.setAttribute('fill', rowColor);
      chev.setAttribute('stroke', '#ffffff');
      chev.setAttribute('stroke-width', '0.8');
      svg.appendChild(chev);
    }
    if (endArrow) {
      const head = document.createElementNS(ns, 'path');
      const dy = extraColor ? 2.7 : 3.5;
      head.setAttribute('d', `M 35 ${cy - dy} L 43 ${cy} L 35 ${cy + dy} L 36.8 ${cy} z`);
      head.setAttribute('fill', hollow ? '#ffffff' : rowColor);
      if (hollow) {
        head.setAttribute('stroke', rowColor);
        head.setAttribute('stroke-width', '1.3');
        head.setAttribute('stroke-linejoin', 'round');
      }
      svg.appendChild(head);
    }
  });
  return svg;
}

/** Populate the bottom-left visual legend with live-styled nodes, topics, pins, and arrow keys. */
function renderLegend() {
  clearEl(legendBodyEl);
  const addSection = (title, rows) => {
    const sec = el('div', { className: 'legend-section' }, [
      el('div', { className: 'legend-sec-title', text: title }),
    ]);
    rows.forEach(({ swatch, label, sub, extra }) => {
      const textWrap = el('div', { className: 'legend-label' }, [
        el('div', { text: label }),
        sub ? el('div', { className: 'legend-sub', text: sub }) : null,
        extra || null,
      ]);
      sec.appendChild(el('div', { className: 'legend-row' }, [
        el('div', { className: 'legend-swatch' }, [swatch]),
        textWrap,
      ]));
    });
    legendBodyEl.appendChild(sec);
  };

  const pubPort = el('span', { className: 'port out port-sample' }, [makePortIcon('out')]);
  const subPort = el('span', { className: 'port in port-sample' }, [makePortIcon('in')]);
  const paletteStrip = el('div', { className: 'legend-palette-strip', title: 'All active wires use one color per topic' },
    WIRE_PALETTE.map((hex) => {
      const chip = el('span', { className: 'legend-palette-dot' });
      chip.style.backgroundColor = hex;
      return chip;
    }));

  addSection('Graph Elements', [
    { swatch: el('span', { className: 'legend-chip-node' }), label: 'ROS 2 Node', sub: 'Uniform slate card' },
    { swatch: el('span', { className: 'legend-chip-topic', text: '/topic' }), label: 'ROS 2 Topic', sub: 'Soft-violet pill badge' },
    { swatch: el('span', { className: 'legend-chip-ns' }), label: 'Namespace Group', sub: 'Drag header to move all' },
  ]);

  addSection('Node Ports', [
    { swatch: pubPort, label: 'Publisher Pin (Out)', sub: 'Teal hatch + outgoing arrow' },
    { swatch: subPort, label: 'Subscriber Pin (In)', sub: 'Cobalt dots + double chevron' },
  ]);

  addSection('Wires & Arrows', [
    { swatch: makeLegendWireSample({ color: WIRE_PALETTE[2], extraColor: WIRE_PALETTE[3], dash: '6 3', flow: true }), label: 'Active Pub -> Sub', sub: 'Any palette hue = healthy flow (1/topic)', extra: paletteStrip },
    { swatch: makeLegendWireSample({ color: WIRE_SEMANTIC.warn, dash: '6 3', origin: false }), label: 'QoS Warning', sub: 'Potential compatibility risk' },
    { swatch: makeLegendWireSample({ color: WIRE_SEMANTIC.error, dash: '7 3 2 3', origin: false }), label: 'QoS Mismatch', sub: 'Incompatible / silent wire' },
    { swatch: makeLegendWireSample({ color: WIRE_SEMANTIC.sel, width: 3.0 }), label: 'Selected Link', sub: 'Inspected in sidebar' },
    { swatch: makeLegendWireSample({ color: WIRE_SEMANTIC.leafPub, dash: '1.8 4', width: 1.7, origin: true, endArrow: true, hollow: true }), label: 'Leaf Publisher', sub: 'No subscriber' },
    { swatch: makeLegendWireSample({ color: WIRE_SEMANTIC.leafSub, dash: '1.5 4', width: 1.7, origin: false, startArrow: true, endArrow: false, hollow: true }), label: 'Leaf Subscriber', sub: 'No publisher' },
  ]);
}

/** Extract the full node ID from either a string endpoint or `{node, qos}` object. */
function nodeOf(endpoint) {
  return typeof endpoint === 'string' ? endpoint : endpoint.node;
}

/** Split `/namespace/node_name` into `{ ns, short }` for display and namespace box grouping. */
function splitNodeName(id) {
  const idx = id.lastIndexOf('/');
  if (idx <= 0) return { ns: '/', short: id.replace(/^\//, '') };
  return { ns: id.slice(0, idx), short: id.slice(idx + 1) };
}

/** Return the trailing short message type name (e.g. `LaserScan` from `sensor_msgs/msg/LaserScan`). */
function shortType(msgType) {
  const parts = (msgType || '').split('/');
  return parts[parts.length - 1] || 'topic';
}

/** Format an endpoint's full QoS profile (`ros2 topic info -v` style) into one readable line. */
function qosText(endpointOrQos) {
  const qos = endpointOrQos && endpointOrQos.qos ? endpointOrQos.qos : (endpointOrQos || {});
  if (!qos.reliability && !qos.durability) return 'QoS not announced';
  const parts = [qos.reliability || '?', qos.durability || '?'];
  if (qos.history && qos.history !== 'UNKNOWN' && qos.history !== 'SYSTEM_DEFAULT') {
    parts.push(qos.depth ? `${qos.history}(${qos.depth})` : qos.history);
  }
  if (qos.liveliness && qos.liveliness !== 'SYSTEM_DEFAULT' && qos.liveliness !== 'AUTOMATIC') {
    parts.push(qos.liveliness);
  }
  if (qos.deadline_ns) parts.push(`deadline ${Math.round(qos.deadline_ns / 1e6)}ms`);
  if (qos.lifespan_ns) parts.push(`lifespan ${Math.round(qos.lifespan_ns / 1e6)}ms`);
  return parts.join(' / ');
}

/** Fallback client-side QoS check when inspecting payloads without server-computed link compatibility. */
function qosProblem(publisher, subscriber) {
  const offered = (publisher.qos || {});
  const asked = (subscriber.qos || {});
  const reasons = [];
  if (!offered.reliability || !asked.reliability) return reasons;
  if (asked.reliability === 'RELIABLE' && offered.reliability !== 'RELIABLE') {
    reasons.push(`subscriber is RELIABLE, publisher is ${offered.reliability}`);
  }
  if (asked.durability === 'TRANSIENT_LOCAL' && offered.durability !== 'TRANSIENT_LOCAL') {
    reasons.push(`subscriber is TRANSIENT_LOCAL, publisher is ${offered.durability || 'VOLATILE'}`);
  }
  return reasons;
}

/** Derive filtered nodes, topics, leaf stubs, and wire links according to active view mode and checkboxes. */
function filteredGraphData() {
  const showSystem = systemBox.checked;
  const hideLeaf = hideLeafBox.checked;
  const hideDead = hideDeadBox.checked;
  const mode = viewModeEl.value;
  const effectiveHideLeaf = mode !== 'all' || hideLeaf;
  const effectiveHideDead = mode === 'active' || hideDead;

  const rawTopics = (graph.topics || []).filter((topic) => {
    if (!showSystem && (topic.system || topic.action_internal)) return false;
    const pubs = topic.publishers || [];
    const subs = topic.subscribers || [];
    if (effectiveHideLeaf && (pubs.length === 0 || subs.length === 0)) {
      return false;
    }
    return true;
  });

  const allowedTopics = new Set(rawTopics.map((topic) => topic.name));
  let links = [];
  const fromServer = (graph.links || []).filter((link) => allowedTopics.has(link.topic));

  if (fromServer.length > 0) {
    links = fromServer.map((link) => ({
      ...link,
      id: link.id || `${link.publisher}->${link.subscriber}|${link.topic}`,
      topics: [link.topic],
    }));
  } else {
    rawTopics.forEach((topic) => {
      (topic.publishers || []).forEach((pub) => {
        (topic.subscribers || []).forEach((sub) => {
          const pubNode = nodeOf(pub);
          const subNode = nodeOf(sub);
          if (!pubNode || !subNode || pubNode === subNode) return;
          const problems = qosProblem(pub, sub);
          links.push({
            id: `${pubNode}->${subNode}|${topic.name}`,
            topic: topic.name,
            topics: [topic.name],
            type: topic.type,
            publisher: pubNode,
            subscriber: subNode,
            compatibility: problems.length ? 'error' : 'ok',
            reason: problems.join('. '),
            pub_qos: pub.qos || {},
            sub_qos: sub.qos || {},
          });
        });
      });
    });
  }

  links = links.filter((link) => link.publisher && link.subscriber && link.publisher !== link.subscriber);

  if (mode === 'nodes') {
    const grouped = new Map();
    const rankWeight = { ok: 0, warning: 1, error: 2 };
    links.forEach((link) => {
      const key = `${link.publisher}->${link.subscriber}`;
      const existing = grouped.get(key);
      if (!existing) {
        grouped.set(key, {
          ...link,
          id: key,
          topic: '__node__',
          topics: [link.topic],
        });
        return;
      }
      if (!existing.topics.includes(link.topic)) existing.topics.push(link.topic);
      if ((rankWeight[link.compatibility] || 0) > (rankWeight[existing.compatibility] || 0)) {
        existing.compatibility = link.compatibility;
        existing.reason = link.reason;
      } else if (link.reason && existing.reason && !existing.reason.includes(link.reason)) {
        existing.reason += `; ${link.reason}`;
      }
    });
    links = Array.from(grouped.values()).map((item) => ({
      ...item,
      topic: item.topics.length > 1 ? `${item.topics.length} topics` : '',
    }));
  }

  const nodeMap = new Map();
  (graph.nodes || []).forEach((item) => {
    const obj = typeof item === 'string' ? { id: item, services: [], clients: [], actions: [], count: 1 } : item;
    if (obj.id) nodeMap.set(obj.id, obj);
  });
  rawTopics.forEach((topic) => {
    (topic.publishers || []).forEach((ep) => {
      const id = nodeOf(ep);
      if (id && !nodeMap.has(id)) nodeMap.set(id, { id, services: [], clients: [], actions: [], count: 1 });
    });
    (topic.subscribers || []).forEach((ep) => {
      const id = nodeOf(ep);
      if (id && !nodeMap.has(id)) nodeMap.set(id, { id, services: [], clients: [], actions: [], count: 1 });
    });
  });

  const connectedNodes = new Set();
  links.forEach((link) => {
    connectedNodes.add(link.publisher);
    connectedNodes.add(link.subscriber);
  });

  const leafTopics = mode === 'all' && !effectiveHideLeaf
    ? rawTopics.filter((topic) => {
      const pubs = topic.publishers || [];
      const subs = topic.subscribers || [];
      return (pubs.length > 0 && subs.length === 0) || (subs.length > 0 && pubs.length === 0);
    })
    : [];

  leafTopics.forEach((topic) => {
    (topic.publishers || []).forEach((ep) => connectedNodes.add(nodeOf(ep)));
    (topic.subscribers || []).forEach((ep) => connectedNodes.add(nodeOf(ep)));
  });

  let ids = Array.from(nodeMap.keys()).sort();
  if (effectiveHideDead) {
    ids = ids.filter((id) => connectedNodes.has(id));
  }

  return { mode, ids, nodeMap, topics: rawTopics, leafTopics, links };
}

/**
 * Arrange connected nodes into left-to-right stage columns using Kahn's topological sort,
 * falling back cleanly for cycles and placing disconnected nodes in a bottom grid.
 */
function computeTopologicalLayout(ids, links) {
  const adj = new Map();
  const indeg = new Map();
  ids.forEach((id) => {
    adj.set(id, []);
    indeg.set(id, 0);
  });
  links.forEach((link) => {
    if (!adj.has(link.publisher) || !adj.has(link.subscriber)) return;
    if (!adj.get(link.publisher).includes(link.subscriber)) {
      adj.get(link.publisher).push(link.subscriber);
      indeg.set(link.subscriber, indeg.get(link.subscriber) + 1);
    }
  });

  const rank = new Map();
  const queue = [];
  ids.forEach((id) => {
    rank.set(id, 0);
    if (indeg.get(id) === 0) queue.push(id);
  });

  const visited = new Set();
  while (queue.length) {
    const cur = queue.shift();
    visited.add(cur);
    const curRank = rank.get(cur) || 0;
    (adj.get(cur) || []).forEach((next) => {
      rank.set(next, Math.max(rank.get(next) || 0, curRank + 1));
      indeg.set(next, indeg.get(next) - 1);
      if (indeg.get(next) === 0) queue.push(next);
    });
  }

  // Fallback for cyclic members
  ids.forEach((id) => {
    if (!visited.has(id) && !rank.has(id)) rank.set(id, 1);
  });

  const connected = new Set();
  links.forEach((link) => {
    connected.add(link.publisher);
    connected.add(link.subscriber);
  });

  const columns = new Map();
  const isolated = [];
  ids.forEach((id) => {
    if (!connected.has(id)) {
      isolated.push(id);
      return;
    }
    const r = rank.get(id) || 0;
    if (!columns.has(r)) columns.set(r, []);
    columns.get(r).push(id);
  });

  const nextCoords = new Map();
  let maxY = 48;
  Array.from(columns.keys()).sort((a, b) => a - b).forEach((colIdx) => {
    const colIds = columns.get(colIdx).sort();
    colIds.forEach((id, row) => {
      const y = 48 + row * 108;
      maxY = Math.max(maxY, y + 108);
      nextCoords.set(id, { x: 48 + colIdx * 310, y });
    });
  });

  isolated.sort().forEach((id, idx) => {
    const col = idx % 3;
    const row = Math.floor(idx / 3);
    nextCoords.set(id, { x: 48 + col * 310, y: maxY + 24 + row * 92 });
  });

  return nextCoords;
}

/** Return true if placing a node card at `(x, y)` collides with any other node card. */
function overlapsAny(x, y, ignoreId) {
  for (const [otherId, pt] of positions.entries()) {
    if (otherId === ignoreId) continue;
    if (Math.abs(pt.x - x) < NODE_W + 24 && Math.abs(pt.y - y) < 64) return true;
  }
  return false;
}

/** Drop coordinates for disappeared nodes and auto-place newly discovered nodes without disturbing user drags. */
function ensurePositions(ids, links) {
  const known = new Set(ids);
  Array.from(positions.keys()).forEach((id) => {
    if (!known.has(id)) positions.delete(id);
  });

  const missing = ids.filter((id) => !positions.has(id));
  if (!missing.length) return;

  const suggested = computeTopologicalLayout(ids, links);
  missing.forEach((id) => {
    const base = suggested.get(id) || { x: 48, y: 48 };
    let y = base.y;
    while (overlapsAny(base.x, y, id)) {
      y += 96;
    }
    positions.set(id, { x: base.x, y });
  });
}

/** Recompute all node coordinates cleanly from topology and fit the viewport. */
function autoLayout() {
  const { ids, links } = lastRenderState;
  const fresh = computeTopologicalLayout(ids, links);
  fresh.forEach((pt, id) => positions.set(id, pt));
  saveState();
  render();
  fitView();
  announce('Graph nodes auto-arranged');
}

/** Map each visible node ID to ordered outgoing (publisher) and incoming (subscriber) pin keys. */
function portMap(links, leafTopics, mode) {
  const outs = {};
  const ins = {};
  if (mode === 'nodes') {
    links.forEach((link) => {
      outs[link.publisher] = ['__node__'];
      ins[link.subscriber] = ['__node__'];
    });
    return { outs, ins };
  }
  links.forEach((link) => {
    outs[link.publisher] = outs[link.publisher] || [];
    ins[link.subscriber] = ins[link.subscriber] || [];
    if (!outs[link.publisher].includes(link.topic)) outs[link.publisher].push(link.topic);
    if (!ins[link.subscriber].includes(link.topic)) ins[link.subscriber].push(link.topic);
  });
  (leafTopics || []).forEach((topic) => {
    (topic.publishers || []).forEach((ep) => {
      const id = nodeOf(ep);
      outs[id] = outs[id] || [];
      if (!outs[id].includes(topic.name)) outs[id].push(topic.name);
    });
    (topic.subscribers || []).forEach((ep) => {
      const id = nodeOf(ep);
      ins[id] = ins[id] || [];
      if (!ins[id].includes(topic.name)) ins[id].push(topic.name);
    });
  });
  return { outs, ins };
}

/** Compute dynamic card height so every topic pin has comfortable vertical spacing. */
function nodeHeight(id, ports) {
  const count = Math.max((ports.outs[id] || []).length, (ports.ins[id] || []).length, 1);
  return Math.max(40, count * 22 + 18);
}

/** Return world coordinates `(x, y)` where a wire attaches to a publisher/subscriber port pin. */
function portAnchor(id, topic, side, ports) {
  const point = positions.get(id);
  if (!point) return null;
  const key = lastRenderState.mode === 'nodes' ? '__node__' : topic;
  const list = (side === 'out' ? ports.outs[id] : ports.ins[id]) || [key];
  const index = Math.max(0, list.indexOf(key));
  const height = nodeHeight(id, ports);
  const y = point.y + 20 + index * ((height - 20) / Math.max(list.length, 1));
  return { x: point.x + (side === 'out' ? NODE_W : 0), y };
}

/** Check whether a link matches the currently selected wire in the inspector. */
function isSelectedWire(link) {
  return selected && selected.kind === 'wire' && selected.id === link.id;
}

/** Sync pan/zoom transform on `#viewport` and keep background grid aligned with zoom scale. */
function applyViewportTransform() {
  viewport.style.transform = `translate(${view.x}px, ${view.y}px) scale(${view.scale})`;
  const step = GRID * view.scale;
  canvas.style.backgroundSize = `${step}px ${step}px`;
  canvas.style.backgroundPosition = `${view.x}px ${view.y}px`;
  zoomResetBtn.textContent = `${Math.round(view.scale * 100)}%`;
}

/** Convert browser client coordinates into graph world coordinates. */
function screenToWorld(clientX, clientY) {
  const rect = canvas.getBoundingClientRect();
  return {
    x: (clientX - rect.left - view.x) / view.scale,
    y: (clientY - rect.top - view.y) / view.scale,
  };
}

/** Zoom the canvas around a pointer position (or canvas center) clamped to `[0.25, 2.2]`. */
function zoomAround(factor, clientX, clientY) {
  const rect = canvas.getBoundingClientRect();
  const cx = clientX !== undefined ? clientX : rect.left + rect.width / 2;
  const cy = clientY !== undefined ? clientY : rect.top + rect.height / 2;
  const worldBefore = screenToWorld(cx, cy);
  const nextScale = Math.max(0.25, Math.min(2.2, view.scale * factor));
  view.scale = nextScale;
  view.x = cx - rect.left - worldBefore.x * nextScale;
  view.y = cy - rect.top - worldBefore.y * nextScale;
  applyViewportTransform();
  drawMinimap();
}

/** Compute bounding box of all visible nodes and zoom/center the viewport to fit them cleanly. */
function fitView() {
  const { ids, ports } = lastRenderState;
  if (!ids.length) {
    view = { x: 32, y: 28, scale: 1 };
    applyViewportTransform();
    drawMinimap();
    return;
  }
  let minX = Infinity;
  let minY = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;
  ids.forEach((id) => {
    const pt = positions.get(id);
    if (!pt) return;
    const h = nodeHeight(id, ports);
    minX = Math.min(minX, pt.x);
    minY = Math.min(minY, pt.y);
    maxX = Math.max(maxX, pt.x + NODE_W);
    maxY = Math.max(maxY, pt.y + h);
  });
  const pad = 48;
  const bw = Math.max(100, maxX - minX + pad * 2);
  const bh = Math.max(100, maxY - minY + pad * 2);
  const scale = Math.max(0.25, Math.min(1.25, Math.min(canvas.clientWidth / bw, canvas.clientHeight / bh)));
  view.scale = scale;
  view.x = (canvas.clientWidth - bw * scale) / 2 - (minX - pad) * scale;
  view.y = (canvas.clientHeight - bh * scale) / 2 - (minY - pad) * scale;
  applyViewportTransform();
  drawMinimap();
}

/** Center the camera viewport on a specific node card without altering zoom scale. */
function centerOnNode(id) {
  const pt = positions.get(id);
  if (!pt) return;
  const h = nodeHeight(id, lastRenderState.ports);
  view.x = canvas.clientWidth / 2 - (pt.x + NODE_W / 2) * view.scale;
  view.y = canvas.clientHeight / 2 - (pt.y + h / 2) * view.scale;
  applyViewportTransform();
  drawMinimap();
}

/** Create an inline SVG directional arrow/socket glyph for node port pins. */
function makePortIcon(side) {
  const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  svg.setAttribute('viewBox', '0 0 10 10');
  svg.setAttribute('aria-hidden', 'true');
  const icon = document.createElementNS('http://www.w3.org/2000/svg', 'path');
  if (side === 'out') {
    icon.setAttribute('d', 'M1.5 2 L8.5 5 L1.5 8 Z');
    icon.setAttribute('fill', 'currentColor');
  } else {
    icon.setAttribute('d', 'M2 2 L5.5 5 L2 8 M5.5 2 L9 5 L5.5 8');
    icon.setAttribute('fill', 'none');
    icon.setAttribute('stroke', 'currentColor');
    icon.setAttribute('stroke-width', '1.6');
    icon.setAttribute('stroke-linecap', 'round');
    icon.setAttribute('stroke-linejoin', 'round');
  }
  svg.appendChild(icon);
  return svg;
}

/** Reconcile textured Publisher (out) and Subscriber (in) port pins on a node card only when changed. */
function updatePortsOnCard(card, id, ports, height) {
  const outs = ports.outs[id] || [];
  const ins = ports.ins[id] || [];
  const sig = `${height}|${ins.join(',')}|${outs.join(',')}`;
  if (portSignatures.get(id) === sig) return;
  portSignatures.set(id, sig);

  card.querySelectorAll('.port').forEach((node) => node.remove());
  const addSide = (topicNames, side) => {
    const count = Math.max(topicNames.length, 1);
    topicNames.forEach((topic, index) => {
      const dot = document.createElement('span');
      dot.className = `port ${side}`;
      const center = 20 + index * ((height - 20) / count);
      dot.style.top = `${center - 7}px`;
      dot.title = side === 'out' ? `Publisher: ${topic}` : `Subscriber: ${topic}`;
      dot.appendChild(makePortIcon(side));
      card.appendChild(dot);
    });
  };
  addSide(ins, 'in');
  addSide(outs, 'out');
}

/** Summarize duplicate-node, QoS error/warning, and `/rosout` log badges for a node card. */
function nodeDiagnostics(id, nodeInfo, links) {
  const badges = [];
  if (nodeInfo && nodeInfo.count > 1) {
    badges.push({ cls: 'warn', text: `x${nodeInfo.count}`, title: `${nodeInfo.count} duplicate nodes share ${id}` });
  }
  const hasErr = links.some((l) => (l.publisher === id || l.subscriber === id) && l.compatibility === 'error');
  const hasWarn = links.some((l) => (l.publisher === id || l.subscriber === id) && l.compatibility === 'warning');
  if (hasErr) badges.push({ cls: 'error', text: 'QoS!', title: 'QoS mismatch on attached topic' });
  else if (hasWarn) badges.push({ cls: 'warn', text: 'QoS', title: 'QoS warning on attached topic' });

  const logStats = nodeLogCounts.get(id);
  if (logStats && logStats.error > 0) {
    badges.push({ cls: 'error', text: `${logStats.error} err`, title: `${logStats.error} error log(s)` });
  } else if (logStats && logStats.warn > 0) {
    badges.push({ cls: 'warn', text: `${logStats.warn} warn`, title: `${logStats.warn} warning log(s)` });
  }
  return badges;
}

/** Build an interactive node card DOM element with drag/drop, keyboard nudge, and hover focus. */
function createNodeCard(id) {
  const { ns, short } = splitNodeName(id);
  const titleEl = el('div', { className: 'title', text: short || id });
  const headEl = el('div', { className: 'node-head' }, [titleEl]);
  const nsEl = ns !== '/' ? el('div', { className: 'ns-sub', text: ns }) : null;
  const badgesEl = el('div', { className: 'node-badges' });

  const card = el('article', {
    className: 'node',
    tabindex: '0',
    role: 'button',
    'aria-label': `ROS node ${id}`,
  }, [headEl, nsEl, badgesEl]);

  let dragState = null;

  card.addEventListener('pointerdown', (event) => {
    if (event.button !== 0) return;
    if (event.target.closest('button, input, select, textarea, a')) return;
    event.stopPropagation();
    const pt = positions.get(id) || { x: 48, y: 48 };
    const world = screenToWorld(event.clientX, event.clientY);
    dragState = {
      pointerId: event.pointerId,
      dx: world.x - pt.x,
      dy: world.y - pt.y,
      startX: pt.x,
      startY: pt.y,
      moved: false,
    };
    card.setPointerCapture(event.pointerId);
  });

  card.addEventListener('pointermove', (event) => {
    if (!dragState || !card.hasPointerCapture(event.pointerId)) return;
    const world = screenToWorld(event.clientX, event.clientY);
    let nx = Math.max(16, world.x - dragState.dx);
    let ny = Math.max(16, world.y - dragState.dy);
    if (event.shiftKey) {
      nx = Math.max(16, Math.round(nx / GRID) * GRID);
      ny = Math.max(16, Math.round(ny / GRID) * GRID);
    }
    if (Math.abs(nx - dragState.startX) + Math.abs(ny - dragState.startY) > 4) {
      dragState.moved = true;
      card.classList.add('dragging');
    }
    positions.set(id, { x: nx, y: ny });
    card.style.left = `${nx}px`;
    card.style.top = `${ny}px`;
    drawDynamicLayers();
  });

  const endDrag = (event, canceled) => {
    if (!dragState) return;
    const wasMoved = dragState.moved;
    dragState = null;
    card.classList.remove('dragging');
    if (wasMoved) {
      saveState();
      announce(`Moved ${id}`);
    } else if (!canceled) {
      selectNode(id);
    }
  };

  card.addEventListener('pointerup', (event) => {
    if (card.hasPointerCapture(event.pointerId)) {
      card.releasePointerCapture(event.pointerId);
    }
    endDrag(event, false);
  });

  card.addEventListener('lostpointercapture', (event) => endDrag(event, true));

  card.addEventListener('keydown', (event) => {
    const step = event.shiftKey ? GRID : 15;
    const pt = positions.get(id);
    if (!pt) return;
    if (event.key === 'ArrowLeft') pt.x = Math.max(16, pt.x - step);
    else if (event.key === 'ArrowRight') pt.x += step;
    else if (event.key === 'ArrowUp') pt.y = Math.max(16, pt.y - step);
    else if (event.key === 'ArrowDown') pt.y += step;
    else if (event.key === 'Enter' || event.key === ' ') {
      event.preventDefault();
      selectNode(id);
      return;
    } else {
      return;
    }
    event.preventDefault();
    card.style.left = `${pt.x}px`;
    card.style.top = `${pt.y}px`;
    saveState();
    drawDynamicLayers();
    announce(`Moved ${id}`);
  });

  card.addEventListener('pointerenter', () => {
    hovered = { kind: 'node', id };
    updateHighlightClasses();
  });

  card.addEventListener('pointerleave', () => {
    if (hovered && hovered.kind === 'node' && hovered.id === id) {
      hovered = null;
      updateHighlightClasses();
    }
  });

  card.addEventListener('click', (event) => event.stopPropagation());

  return card;
}

/** Incrementally add, remove, reposition, and badge node cards without breaking active drags. */
function syncNodes(ids, nodeMap, ports, links) {
  const activeSet = new Set(ids);
  Array.from(nodeCards.keys()).forEach((id) => {
    if (!activeSet.has(id)) {
      nodeCards.get(id).remove();
      nodeCards.delete(id);
      portSignatures.delete(id);
    }
  });

  ids.forEach((id) => {
    let card = nodeCards.get(id);
    if (!card) {
      card = createNodeCard(id);
      nodeCards.set(id, card);
      nodesEl.appendChild(card);
    }
    const pt = positions.get(id);
    const height = nodeHeight(id, ports);
    card.style.left = `${pt.x}px`;
    card.style.top = `${pt.y}px`;
    card.style.height = `${height}px`;
    card.classList.toggle('selected', Boolean(selected && selected.kind === 'node' && selected.id === id));

    const badgesEl = card.querySelector('.node-badges');
    clearEl(badgesEl);
    nodeDiagnostics(id, nodeMap.get(id), links).forEach((badge) => {
      badgesEl.appendChild(el('span', {
        className: `node-badge ${badge.cls}`,
        text: badge.text,
        title: badge.title,
      }));
    });

    updatePortsOnCard(card, id, ports, height);
  });
}

/** Dynamically group non-root namespaces into draggable bounding boxes behind their member nodes. */
function drawGroups(ids, ports) {
  clearEl(groupsEl);
  if (!groupNsBox.checked) return;

  const byNs = new Map();
  ids.forEach((id) => {
    const { ns } = splitNodeName(id);
    if (!ns || ns === '/') return;
    if (!byNs.has(ns)) byNs.set(ns, []);
    byNs.get(ns).push(id);
  });

  byNs.forEach((memberIds, ns) => {
    let minX = Infinity;
    let minY = Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;
    memberIds.forEach((id) => {
      const pt = positions.get(id);
      if (!pt) return;
      const h = nodeHeight(id, ports);
      minX = Math.min(minX, pt.x);
      minY = Math.min(minY, pt.y);
      maxX = Math.max(maxX, pt.x + NODE_W);
      maxY = Math.max(maxY, pt.y + h);
    });
    if (!Number.isFinite(minX)) return;

    const gx = minX - 18;
    const gy = minY - 34;
    const gw = maxX - minX + 36;
    const gh = maxY - minY + 52;

    const header = el('div', { className: 'ns-group-header' }, [
      el('span', { text: ns }),
      el('span', { text: `${memberIds.length}` }),
    ]);
    const box = el('div', { className: 'ns-group' }, [header]);
    box.style.left = `${gx}px`;
    box.style.top = `${gy}px`;
    box.style.width = `${gw}px`;
    box.style.height = `${gh}px`;

    let groupDrag = null;
    header.addEventListener('pointerdown', (event) => {
      if (event.button !== 0) return;
      event.stopPropagation();
      const world = screenToWorld(event.clientX, event.clientY);
      const snapshotPts = new Map();
      memberIds.forEach((id) => {
        const pt = positions.get(id);
        if (pt) snapshotPts.set(id, { ...pt });
      });
      groupDrag = { startWorld: world, snapshotPts };
      header.setPointerCapture(event.pointerId);
    });

    header.addEventListener('pointermove', (event) => {
      if (!groupDrag || !header.hasPointerCapture(event.pointerId)) return;
      const world = screenToWorld(event.clientX, event.clientY);
      const dx = world.x - groupDrag.startWorld.x;
      const dy = world.y - groupDrag.startWorld.y;
      groupDrag.snapshotPts.forEach((orig, id) => {
        const nx = Math.max(16, orig.x + dx);
        const ny = Math.max(16, orig.y + dy);
        positions.set(id, { x: nx, y: ny });
        const card = nodeCards.get(id);
        if (card) {
          card.style.left = `${nx}px`;
          card.style.top = `${ny}px`;
        }
      });
      // Update group frame + wires without tearing down dragged header.
      box.style.left = `${gx + dx}px`;
      box.style.top = `${gy + dy}px`;
      drawWires(lastRenderState.links, lastRenderState.ports);
      drawMinimap();
    });

    const stopGroupDrag = () => {
      if (!groupDrag) return;
      groupDrag = null;
      saveState();
      drawDynamicLayers();
    };
    header.addEventListener('pointerup', stopGroupDrag);
    header.addEventListener('lostpointercapture', stopGroupDrag);

    groupsEl.appendChild(box);
  });
}

/** Build SVG `<defs>` containing color-matched publisher origin plugs and subscriber arrowheads. */
function wireDefs() {
  const defs = document.createElementNS('http://www.w3.org/2000/svg', 'defs');
  const specs = [
    ...WIRE_PALETTE.map((color, idx) => [`ok-${idx}`, color]),
    ['warn', WIRE_SEMANTIC.warn],
    ['error', WIRE_SEMANTIC.error],
    ['sel', WIRE_SEMANTIC.sel],
    ['leaf-pub', WIRE_SEMANTIC.leafPub],
    ['leaf-sub', WIRE_SEMANTIC.leafSub],
  ];

  specs.forEach(([tag, fill]) => {
    const isLeafMarker = tag.startsWith('leaf-');
    const arrow = document.createElementNS('http://www.w3.org/2000/svg', 'marker');
    arrow.setAttribute('id', `arrow-${tag}`);
    arrow.setAttribute('viewBox', '0 0 12 10');
    arrow.setAttribute('refX', '9.5');
    arrow.setAttribute('refY', '5');
    arrow.setAttribute('markerWidth', '7');
    arrow.setAttribute('markerHeight', '7');
    arrow.setAttribute('orient', 'auto-start-reverse');
    const tri = document.createElementNS('http://www.w3.org/2000/svg', 'path');
    tri.setAttribute('d', 'M 0 1 L 10.5 5 L 0 9 L 2.2 5 z');
    if (isLeafMarker) {
      // Unconnected leaf stubs end in a hollow open arrowhead so they never blend with active wires.
      tri.setAttribute('fill', '#f7f8fb');
      tri.setAttribute('stroke', fill);
      tri.setAttribute('stroke-width', '1.4');
      tri.setAttribute('stroke-linejoin', 'round');
    } else {
      tri.setAttribute('fill', fill);
    }
    arrow.appendChild(tri);
    defs.appendChild(arrow);

    const origin = document.createElementNS('http://www.w3.org/2000/svg', 'marker');
    origin.setAttribute('id', `origin-${tag}`);
    origin.setAttribute('viewBox', '0 0 8 8');
    origin.setAttribute('refX', '4');
    origin.setAttribute('refY', '4');
    origin.setAttribute('markerWidth', '5');
    origin.setAttribute('markerHeight', '5');
    origin.setAttribute('orient', 'auto');
    const dot = document.createElementNS('http://www.w3.org/2000/svg', 'circle');
    dot.setAttribute('cx', '4');
    dot.setAttribute('cy', '4');
    dot.setAttribute('r', '2.5');
    if (isLeafMarker) {
      dot.setAttribute('fill', '#f7f8fb');
      dot.setAttribute('stroke', fill);
      dot.setAttribute('stroke-width', '1.5');
    } else {
      dot.setAttribute('fill', fill);
    }
    origin.appendChild(dot);
    defs.appendChild(origin);
  });
  return defs;
}

/**
 * Compute cubic Bezier SVG path, label anchor, and midpoint arrow angle for a wire.
 * Backward edges drop underneath both cards so wires never cross behind node text.
 */
function wirePathGeometry(start, end, laneOffset, pubHeight, subHeight) {
  let cx1;
  let cy1;
  let cx2;
  let cy2;
  let lx;
  let ly;
  if (end.x >= start.x + 28) {
    const bend = Math.max(60, Math.abs(end.x - start.x) * 0.45);
    cx1 = start.x + bend;
    cy1 = start.y + laneOffset * 0.35;
    cx2 = end.x - bend;
    cy2 = end.y + laneOffset * 0.35;
    lx = (start.x + end.x) / 2;
    ly = (start.y + end.y) / 2 - 12 + laneOffset;
  } else {
    const drop = Math.max(pubHeight, subHeight) + 34 + Math.abs(laneOffset) * 1.4;
    const routeY = Math.max(start.y, end.y) + drop;
    cx1 = start.x + 70;
    cy1 = routeY;
    cx2 = end.x - 70;
    cy2 = routeY;
    lx = (start.x + end.x) / 2;
    ly = routeY - 14;
  }

  // Evaluate cubic Bezier B(0.5) and tangent B'(0.5) so the mid-wire chevron follows the curve.
  const mx = (start.x + 3 * cx1 + 3 * cx2 + end.x) / 8;
  const my = (start.y + 3 * cy1 + 3 * cy2 + end.y) / 8;
  const tx = end.x + cx2 - cx1 - start.x;
  const ty = end.y + cy2 - cy1 - start.y;
  const angle = Math.atan2(ty, tx) * (180 / Math.PI);

  return {
    d: `M ${start.x} ${start.y} C ${cx1} ${cy1}, ${cx2} ${cy2}, ${end.x} ${end.y}`,
    lx,
    ly,
    mx,
    my,
    angle,
  };
}

/** Draw a uniform soft-violet rounded SVG pill badge for a topic label along a wire or leaf stub. */
function appendTopicBadge(parentSvg, opts) {
  const g = document.createElementNS('http://www.w3.org/2000/svg', 'g');
  g.setAttribute('class', opts.onClick ? 'wire-label-group clickable' : 'wire-label-group');
  g.dataset.linkId = opts.linkId;
  if (opts.publisher) g.dataset.publisher = opts.publisher;
  if (opts.subscriber) g.dataset.subscriber = opts.subscriber;
  if (opts.owner) g.dataset.owner = opts.owner;

  const rect = document.createElementNS('http://www.w3.org/2000/svg', 'rect');
  rect.setAttribute('class', opts.isLeaf ? 'wire-label-bg leaf-badge' : 'wire-label-bg');
  rect.setAttribute('rx', '5');
  rect.setAttribute('ry', '5');

  const label = document.createElementNS('http://www.w3.org/2000/svg', 'text');
  label.setAttribute('class', opts.isLeaf ? 'wire-label leaf-label' : 'wire-label');
  label.setAttribute('x', opts.x);
  label.setAttribute('y', opts.y);
  label.setAttribute('text-anchor', opts.anchor || 'middle');
  label.textContent = opts.text;

  g.appendChild(rect);
  g.appendChild(label);
  if (opts.onClick) {
    g.addEventListener('click', (event) => {
      event.stopPropagation();
      opts.onClick();
    });
  }
  parentSvg.appendChild(g);

  let width = Math.max(42, Math.round(opts.text.length * 6.3 + 14));
  let boxX = opts.x - width / 2;
  if (opts.anchor === 'start') boxX = opts.x - 6;
  else if (opts.anchor === 'end') boxX = opts.x - width + 6;
  let boxY = opts.y - 12.5;
  let boxH = 17;

  try {
    if (typeof label.getBBox === 'function') {
      const bb = label.getBBox();
      if (bb && bb.width > 0) {
        boxX = bb.x - 6;
        boxY = bb.y - 2;
        width = bb.width + 12;
        boxH = bb.height + 4;
      }
    }
  } catch (_err) {
    // Keep estimated badge dimensions when SVG layout measurement is unavailable.
  }

  rect.setAttribute('x', boxX.toFixed(1));
  rect.setAttribute('y', boxY.toFixed(1));
  rect.setAttribute('width', width.toFixed(1));
  rect.setAttribute('height', boxH.toFixed(1));
}

/** Render textured, color-coded Publisher -> Subscriber wires, arrows, leaf stubs, and topic labels. */
function drawWires(links, ports, leafTopics = lastRenderState.leafTopics, mode = lastRenderState.mode) {
  clearEl(wires);
  wires.appendChild(wireDefs());

  const pairCounts = new Map();
  const pairSeen = new Map();
  links.forEach((link) => {
    const key = `${link.publisher}->${link.subscriber}`;
    pairCounts.set(key, (pairCounts.get(key) || 0) + 1);
  });

  links.forEach((link) => {
    const start = portAnchor(link.publisher, link.topic, 'out', ports);
    const end = portAnchor(link.subscriber, link.topic, 'in', ports);
    if (!start || !end) return;

    const pairKey = `${link.publisher}->${link.subscriber}`;
    const total = pairCounts.get(pairKey) || 1;
    const idx = pairSeen.get(pairKey) || 0;
    pairSeen.set(pairKey, idx + 1);
    const laneOffset = (idx - (total - 1) / 2) * 18;

    const geom = wirePathGeometry(
      start,
      end,
      laneOffset,
      nodeHeight(link.publisher, ports),
      nodeHeight(link.subscriber, ports),
    );
    const look = wireAppearance(link);

    const bindWireEvents = (elNode) => {
      elNode.dataset.linkId = link.id;
      elNode.dataset.publisher = link.publisher;
      elNode.dataset.subscriber = link.subscriber;
      elNode.addEventListener('click', (event) => {
        event.stopPropagation();
        selectWire(link);
      });
      elNode.addEventListener('pointerenter', () => {
        hovered = { kind: 'wire', id: link.id, publisher: link.publisher, subscriber: link.subscriber };
        updateHighlightClasses();
      });
      elNode.addEventListener('pointerleave', () => {
        if (hovered && hovered.kind === 'wire' && hovered.id === link.id) {
          hovered = null;
          updateHighlightClasses();
        }
      });
    };

    const track = document.createElementNS('http://www.w3.org/2000/svg', 'path');
    track.setAttribute('d', geom.d);
    track.setAttribute('class', 'wire-track');
    track.setAttribute('stroke', look.stroke);
    bindWireEvents(track);
    wires.appendChild(track);

    const path = document.createElementNS('http://www.w3.org/2000/svg', 'path');
    path.setAttribute('d', geom.d);
    const classes = ['wire'];
    if (look.flow) classes.push('active-flow');
    if (link.compatibility === 'error') classes.push('mismatch');
    else if (link.compatibility === 'warning') classes.push('warning');
    if (isSelectedWire(link)) classes.push('selected');
    path.setAttribute('class', classes.join(' '));
    path.setAttribute('stroke', look.stroke);
    path.setAttribute('marker-start', `url(#origin-${look.tag})`);
    path.setAttribute('marker-end', `url(#arrow-${look.tag})`);
    bindWireEvents(path);
    wires.appendChild(path);

    const midArrow = document.createElementNS('http://www.w3.org/2000/svg', 'path');
    midArrow.setAttribute('d', 'M -5 -4 L 5 0 L -5 4 L -2.5 0 z');
    midArrow.setAttribute('transform', `translate(${geom.mx.toFixed(1)}, ${geom.my.toFixed(1)}) rotate(${geom.angle.toFixed(1)})`);
    midArrow.setAttribute('fill', look.stroke);
    midArrow.setAttribute('stroke', '#f7f8fb');
    midArrow.setAttribute('stroke-width', '0.9');
    midArrow.setAttribute('class', 'wire-mid-arrow');
    midArrow.dataset.linkId = link.id;
    midArrow.dataset.publisher = link.publisher;
    midArrow.dataset.subscriber = link.subscriber;
    wires.appendChild(midArrow);

    if (link.topic) {
      appendTopicBadge(wires, {
        x: geom.lx,
        y: geom.ly,
        anchor: 'middle',
        text: link.topic,
        linkId: link.id,
        publisher: link.publisher,
        subscriber: link.subscriber,
        isLeaf: false,
        onClick: () => selectWire(link),
      });
    }
  });

  if (mode === 'all' && leafTopics && leafTopics.length) {
    leafTopics.forEach((topic) => {
      const isPubOnly = (topic.publishers || []).length > 0 && (topic.subscribers || []).length === 0;
      const endpoints = isPubOnly ? topic.publishers : topic.subscribers;
      endpoints.forEach((ep) => {
        const nodeId = nodeOf(ep);
        const side = isPubOnly ? 'out' : 'in';
        const anchor = portAnchor(nodeId, topic.name, side, ports);
        if (!anchor) return;
        const dx = isPubOnly ? 58 : -58;
        const endX = anchor.x + dx;

        const leafId = `leaf:${topic.name}:${nodeId}`;
        const stub = document.createElementNS('http://www.w3.org/2000/svg', 'path');
        stub.setAttribute('d', `M ${anchor.x} ${anchor.y} L ${endX} ${anchor.y}`);
        stub.setAttribute('class', isPubOnly ? 'wire leaf-stub leaf-pub' : 'wire leaf-stub leaf-sub');
        stub.setAttribute('stroke', isPubOnly ? WIRE_SEMANTIC.leafPub : WIRE_SEMANTIC.leafSub);
        stub.dataset.linkId = leafId;
        stub.dataset.owner = nodeId;
        if (isPubOnly) {
          stub.setAttribute('marker-start', 'url(#origin-leaf-pub)');
          stub.setAttribute('marker-end', 'url(#arrow-leaf-pub)');
        } else {
          stub.setAttribute('marker-start', 'url(#arrow-leaf-sub)');
        }
        stub.addEventListener('click', (event) => {
          event.stopPropagation();
          selectTopic(topic.name);
        });
        wires.appendChild(stub);

        appendTopicBadge(wires, {
          x: endX + (isPubOnly ? 10 : -10),
          y: anchor.y + 4,
          anchor: isPubOnly ? 'start' : 'end',
          text: topic.name,
          linkId: leafId,
          owner: nodeId,
          isLeaf: true,
          onClick: () => selectTopic(topic.name),
        });
      });
    });
  }

  updateHighlightClasses();
}

/** Dim unrelated nodes/wires and emphasize connected neighbors while hovering the graph. */
function updateHighlightClasses() {
  const { links } = lastRenderState;
  const activeNodes = new Set();
  const activeLinks = new Set();

  if (hovered) {
    if (hovered.kind === 'node') {
      activeNodes.add(hovered.id);
      links.forEach((l) => {
        if (l.publisher === hovered.id || l.subscriber === hovered.id) {
          activeLinks.add(l.id);
          activeNodes.add(l.publisher);
          activeNodes.add(l.subscriber);
        }
      });
    } else if (hovered.kind === 'wire') {
      activeLinks.add(hovered.id);
      activeNodes.add(hovered.publisher);
      activeNodes.add(hovered.subscriber);
    }
  }

  nodeCards.forEach((card, id) => {
    const dim = Boolean(hovered) && !activeNodes.has(id);
    const hi = Boolean(hovered) && activeNodes.has(id);
    card.classList.toggle('dimmed', dim);
    card.classList.toggle('highlighted', hi);
  });

  wires.querySelectorAll('.wire, .wire-track, .wire-mid-arrow, .wire-label-group').forEach((node) => {
    const lid = node.dataset.linkId;
    const owner = node.dataset.owner;
    const isHit = activeLinks.has(lid) || (hovered && hovered.kind === 'node' && owner === hovered.id);
    const dim = Boolean(hovered) && !isHit;
    const hi = Boolean(hovered) && isHit;
    node.classList.toggle('dimmed', dim);
    node.classList.toggle('highlighted', hi);
  });
}

/** Render the scaled-down graph overview and live viewport frame inside the minimap SVG. */
function drawMinimap() {
  if (!showMinimap) return;
  clearEl(minimapSvg);
  const { ids, ports } = lastRenderState;
  if (!ids.length) return;

  let minX = 0;
  let minY = 0;
  let maxX = 1000;
  let maxY = 650;
  ids.forEach((id) => {
    const pt = positions.get(id);
    if (!pt) return;
    minX = Math.min(minX, pt.x - 40);
    minY = Math.min(minY, pt.y - 40);
    maxX = Math.max(maxX, pt.x + NODE_W + 40);
    maxY = Math.max(maxY, pt.y + nodeHeight(id, ports) + 40);
  });

  const vw = Math.max(200, maxX - minX);
  const vh = Math.max(130, maxY - minY);
  minimapSvg.setAttribute('viewBox', `${minX} ${minY} ${vw} ${vh}`);

  ids.forEach((id) => {
    const pt = positions.get(id);
    if (!pt) return;
    const rect = document.createElementNS('http://www.w3.org/2000/svg', 'rect');
    rect.setAttribute('x', pt.x);
    rect.setAttribute('y', pt.y);
    rect.setAttribute('width', NODE_W);
    rect.setAttribute('height', nodeHeight(id, ports));
    rect.setAttribute('rx', '12');
    rect.setAttribute('fill', NODE_COLOR);
    minimapSvg.appendChild(rect);
  });

  const box = document.createElementNS('http://www.w3.org/2000/svg', 'rect');
  box.setAttribute('x', -view.x / view.scale);
  box.setAttribute('y', -view.y / view.scale);
  box.setAttribute('width', canvas.clientWidth / view.scale);
  box.setAttribute('height', canvas.clientHeight / view.scale);
  box.setAttribute('fill', 'rgba(28, 126, 214, 0.12)');
  box.setAttribute('stroke', '#1c7ed6');
  box.setAttribute('stroke-width', String(Math.max(4, vw * 0.012)));
  minimapSvg.appendChild(box);
}

/** Redraw namespace boxes, SVG wires, and minimap after nodes move or filters change. */
function drawDynamicLayers() {
  drawGroups(lastRenderState.ids, lastRenderState.ports);
  drawWires(lastRenderState.links, lastRenderState.ports);
  drawMinimap();
}

/** Full render pass: filter current graph, reconcile DOM cards, redraw layers, and update inspector. */
function render() {
  const { mode, ids, nodeMap, topics, leafTopics, links } = filteredGraphData();
  ensurePositions(ids, links);
  const ports = portMap(links, leafTopics, mode);
  lastRenderState = { mode, ids, nodeMap, topics, leafTopics, links, ports };

  hideLeafBox.disabled = mode !== 'all';
  hideDeadBox.disabled = mode === 'active';

  const error = graph.error ? ` · ${graph.error}` : '';
  const summary = mode === 'nodes'
    ? `${ids.length} nodes · ${links.length} links (nodes only)`
    : `${ids.length} nodes · ${topics.length} topics`;
  counts.textContent = `${summary}${error}`;
  live.classList.toggle('down', Boolean(graph.error));
  live.textContent = graph.error ? 'error' : 'live';

  syncNodes(ids, nodeMap, ports, links);
  drawDynamicLayers();
  applyViewportTransform();
  renderHealthPanel();
  refreshSelectedInspector();
}

/** Activate one sidebar tab (`Selection`, `Console`, or `Health`) and sync ARIA attributes. */
function switchTab(tabId) {
  const map = {
    'tab-selection': 'panel-selection',
    'tab-console': 'panel-console',
    'tab-health': 'panel-health',
  };
  tabButtons.forEach((btn) => {
    const active = btn.id === tabId;
    btn.setAttribute('aria-selected', active ? 'true' : 'false');
    btn.tabIndex = active ? 0 : -1;
  });
  tabPanels.forEach((panel) => {
    const visible = panel.id === map[tabId];
    panel.hidden = !visible;
    if (visible) panel.tabIndex = 0;
    else panel.removeAttribute('tabindex');
  });
}

tabButtons.forEach((btn, idx) => {
  btn.addEventListener('click', () => switchTab(btn.id));
  btn.addEventListener('keydown', (event) => {
    let nextIdx = idx;
    if (event.key === 'ArrowRight') nextIdx = (idx + 1) % tabButtons.length;
    else if (event.key === 'ArrowLeft') nextIdx = (idx - 1 + tabButtons.length) % tabButtons.length;
    else if (event.key === 'Home') nextIdx = 0;
    else if (event.key === 'End') nextIdx = tabButtons.length - 1;
    else return;
    event.preventDefault();
    tabButtons[nextIdx].focus();
    switchTab(tabButtons[nextIdx].id);
  });
});

/** Select a node on the canvas, open the sidebar, and render its Pub/Sub, Services, Actions, and Params. */
function selectNode(id) {
  selected = { kind: 'node', id };
  setSidebarOpen(true);
  switchTab('tab-selection');
  syncNodes(lastRenderState.ids, lastRenderState.nodeMap, lastRenderState.ports, lastRenderState.links);
  drawWires(lastRenderState.links, lastRenderState.ports);
  renderNodeDetail(id);
  if (logNodeOnlyEl.checked) renderLogs();
}

/** Select a wire edge on the canvas, open the sidebar, and inspect QoS compatibility + live traffic. */
function selectWire(link) {
  selected = {
    kind: 'wire',
    id: link.id,
    topic: link.topic || (link.topics && link.topics[0]) || '',
    topics: link.topics || [link.topic],
    publisher: link.publisher,
    subscriber: link.subscriber,
  };
  setSidebarOpen(true);
  switchTab('tab-selection');
  syncNodes(lastRenderState.ids, lastRenderState.nodeMap, lastRenderState.ports, lastRenderState.links);
  drawWires(lastRenderState.links, lastRenderState.ports);
  renderWireDetail(link);
}

/** Select a topic by name (e.g. from search or node details) and display its endpoints and monitor. */
function selectTopic(topicName) {
  selected = { kind: 'topic', name: topicName };
  setSidebarOpen(true);
  switchTab('tab-selection');
  syncNodes(lastRenderState.ids, lastRenderState.nodeMap, lastRenderState.ports, lastRenderState.links);
  drawWires(lastRenderState.links, lastRenderState.ports);
  renderTopicDetail(topicName);
}

/** Refresh inspector contents after a live graph update while protecting active form inputs from focus loss. */
function refreshSelectedInspector() {
  if (!selected) return;
  if (selected.kind === 'node') {
    if (!lastRenderState.nodeMap.has(selected.id)) {
      selected = null;
      clearEl(detailEl);
      detailEl.appendChild(el('p', { className: 'muted-note', text: 'Selected node is no longer active.' }));
      return;
    }
    // Avoid rebuilding active inputs, expanded schemas, or parameter focus while live updates arrive.
    if (!detailEl.contains(document.activeElement)) {
      renderNodeDetail(selected.id);
    }
  } else if (selected.kind === 'wire') {
    const match = lastRenderState.links.find((item) => item.id === selected.id);
    if (!match) {
      selected = null;
      clearEl(detailEl);
      detailEl.appendChild(el('p', { className: 'muted-note', text: 'Selected wire is no longer active.' }));
      return;
    }
    if (!(topicMonitor.active && topicMonitor.topic === match.topic) && !detailEl.contains(document.activeElement)) {
      renderWireDetail(match);
    }
  } else if (selected.kind === 'topic') {
    const match = lastRenderState.topics.find((item) => item.name === selected.name);
    if (!match) {
      selected = null;
      clearEl(detailEl);
      detailEl.appendChild(el('p', { className: 'muted-note', text: 'Selected topic is no longer active.' }));
      return;
    }
    if (!(topicMonitor.active && topicMonitor.topic === match.name) && !detailEl.contains(document.activeElement)) {
      renderTopicDetail(selected.name);
    }
  }
}

/** Return the per-node draft value map (`paramName -> rawDraftValue`). */
function getNodeDrafts(nodeId) {
  let map = paramDrafts.get(nodeId);
  if (!map) {
    map = new Map();
    paramDrafts.set(nodeId, map);
  }
  return map;
}

/** Return the per-node parameter status map (`paramName -> { kind, text }`). */
function getNodeParamStatuses(nodeId) {
  let map = paramStatuses.get(nodeId);
  if (!map) {
    map = new Map();
    paramStatuses.set(nodeId, map);
  }
  return map;
}

/** Format a parameter value for display inside text/number inputs. */
function formatParamValue(param, value) {
  if (param.type === 'bool') return Boolean(value);
  if (Array.isArray(value)) return JSON.stringify(value);
  return value === null || value === undefined ? '' : String(value);
}

/** Compare a local draft parameter value against the node's live parameter value. */
function valuesEqualForParam(param, draftVal, liveVal) {
  if (param.type === 'bool') return Boolean(draftVal) === Boolean(liveVal);
  if (param.type === 'int' || param.type === 'double') {
    if (typeof draftVal === 'string' && draftVal.trim() === '') return false;
    const a = Number(draftVal);
    const b = Number(liveVal);
    if (!Number.isFinite(a) || !Number.isFinite(b)) return false;
    if (param.type === 'int') return Number.isInteger(a) && a === b;
    return Math.abs(a - b) <= 1e-12;
  }
  if (param.type && param.type.endsWith('_array')) {
    const liveNorm = JSON.stringify(Array.isArray(liveVal) ? liveVal : []);
    if (Array.isArray(draftVal)) return JSON.stringify(draftVal) === liveNorm;
    if (typeof draftVal === 'string') {
      try {
        return JSON.stringify(JSON.parse(draftVal)) === liveNorm;
      } catch (_err) {
        return draftVal.trim() === liveNorm;
      }
    }
    return false;
  }
  return String(draftVal ?? '') === String(liveVal ?? '');
}

/** Store or clear a pending parameter draft whenever the user edits a control (without sending to ROS). */
function setParamDraft(nodeId, param, rawValue) {
  const drafts = getNodeDrafts(nodeId);
  getNodeParamStatuses(nodeId).delete(param.name);
  if (valuesEqualForParam(param, rawValue, param.value)) {
    drafts.delete(param.name);
  } else {
    drafts.set(param.name, rawValue);
  }
}

/** List all pending unapplied parameter changes (`{ param, rawValue }`) for `nodeId`. */
function getPendingParams(nodeId) {
  const pState = paramCache.get(nodeId);
  const drafts = paramDrafts.get(nodeId);
  if (!pState || !drafts || !drafts.size) return [];
  const pending = [];
  (pState.parameters || []).forEach((param) => {
    if (param.read_only || !drafts.has(param.name)) return;
    const rawValue = drafts.get(param.name);
    if (!valuesEqualForParam(param, rawValue, param.value)) {
      pending.push({ param, rawValue });
    }
  });
  return pending;
}

/** Discard all unapplied parameter drafts and status messages for `nodeId`. */
function discardNodeParamDrafts(nodeId) {
  paramDrafts.delete(nodeId);
  paramStatuses.delete(nodeId);
}

/** Validate and coerce a parameter value on the client before sending `POST /api/params`. */
function coerceParamPayload(param, rawValue) {
  if (param.type === 'bool') return { ok: true, value: Boolean(rawValue) };
  if (param.type === 'int' || param.type === 'double') {
    if (typeof rawValue === 'boolean' || String(rawValue ?? '').trim() === '') {
      return { ok: false, reason: `Enter a valid ${param.type} value` };
    }
    const num = Number(rawValue);
    if (!Number.isFinite(num) || (param.type === 'int' && !Number.isInteger(num))) {
      return { ok: false, reason: `Invalid ${param.type} value` };
    }
    return { ok: true, value: num };
  }
  return { ok: true, value: rawValue };
}

/** Fetch all ROS parameters and descriptors for `nodeId` from `/api/params` (cached unless `force`). */
function fetchNodeParameters(nodeId, force = false) {
  const existing = paramCache.get(nodeId);
  if (!force && existing && (existing.loading || existing.loaded)) return;

  const state = {
    loading: true,
    loaded: false,
    error: '',
    parameters: existing ? existing.parameters : [],
    showSystem: existing ? existing.showSystem : false,
  };
  paramCache.set(nodeId, state);

  fetch(`/api/params?node=${encodeURIComponent(nodeId)}`)
    .then((res) => res.json())
    .then((data) => {
      if (force) paramStatuses.delete(nodeId);
      const nextParams = data.parameters || [];
      const drafts = paramDrafts.get(nodeId);
      if (drafts) {
        const byName = new Map(nextParams.map((item) => [item.name, item]));
        Array.from(drafts.entries()).forEach(([pname, draftVal]) => {
          const liveParam = byName.get(pname);
          if (!liveParam || valuesEqualForParam(liveParam, draftVal, liveParam.value)) {
            drafts.delete(pname);
          }
        });
      }
      paramCache.set(nodeId, {
        loading: false,
        loaded: true,
        error: data.error || '',
        parameters: nextParams,
        showSystem: state.showSystem,
      });
      if (selected && selected.kind === 'node' && selected.id === nodeId) {
        renderNodeDetail(nodeId);
      }
    })
    .catch((err) => {
      paramCache.set(nodeId, {
        loading: false,
        loaded: true,
        error: String(err),
        parameters: [],
        showSystem: state.showSystem,
      });
      if (selected && selected.kind === 'node' && selected.id === nodeId) {
        renderNodeDetail(nodeId);
      }
    });
}

/** Send one `POST /api/params` request and return `{ ok, value, reason }`. */
function sendParameterUpdate(nodeId, param, rawValue) {
  const checked = coerceParamPayload(param, rawValue);
  if (!checked.ok) {
    return Promise.resolve({ ok: false, reason: checked.reason });
  }
  return fetch('/api/params', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({
      node: nodeId,
      name: param.name,
      type: param.type,
      value: checked.value,
    }),
  })
    .then((res) => res.json())
    .then((data) => {
      if (data.ok) {
        param.value = data.value;
        getNodeDrafts(nodeId).delete(param.name);
        getNodeParamStatuses(nodeId).set(param.name, { kind: 'ok', text: 'Saved' });
        return { ok: true, value: data.value, reason: '' };
      }
      const reason = data.reason || 'Rejected';
      getNodeParamStatuses(nodeId).set(param.name, { kind: 'error', text: reason });
      return { ok: false, reason };
    })
    .catch((err) => {
      const reason = String(err);
      getNodeParamStatuses(nodeId).set(param.name, { kind: 'error', text: reason });
      return { ok: false, reason };
    });
}

/** Explicitly send a single parameter update (`POST /api/params`) when a button is pressed. */
function saveParameter(nodeId, param, rawValue, statusNode, applyBtn, onSettled) {
  const statuses = getNodeParamStatuses(nodeId);
  statuses.set(param.name, { kind: 'saving', text: 'Saving...' });
  statusNode.className = 'param-status';
  statusNode.textContent = 'Saving...';
  if (applyBtn) applyBtn.disabled = true;

  return sendParameterUpdate(nodeId, param, rawValue).then((result) => {
    if (applyBtn) applyBtn.disabled = paramBatchBusy.has(nodeId);
    if (result.ok) {
      statusNode.className = 'param-status ok';
      statusNode.textContent = 'Saved';
    } else {
      statuses.set(param.name, { kind: 'error', text: result.reason });
      statusNode.className = 'param-status error';
      statusNode.textContent = result.reason;
    }
    if (onSettled) onSettled(result);
    return result;
  });
}

/** Apply all pending parameter drafts for `nodeId` sequentially when `Apply All` is clicked. */
async function applyAllParameters(nodeId) {
  const pending = getPendingParams(nodeId);
  if (!pending.length || paramBatchBusy.has(nodeId)) return;

  paramBatchBusy.add(nodeId);
  const statuses = getNodeParamStatuses(nodeId);
  pending.forEach(({ param }) => {
    statuses.set(param.name, { kind: 'saving', text: 'Saving...' });
  });
  if (selected && selected.kind === 'node' && selected.id === nodeId) {
    renderNodeDetail(nodeId);
  }

  for (const { param, rawValue } of pending) {
    // Send sequentially so node callbacks apply deterministically and each row keeps its own status.
    // eslint-disable-next-line no-await-in-loop
    await sendParameterUpdate(nodeId, param, rawValue);
  }

  paramBatchBusy.delete(nodeId);
  if (selected && selected.kind === 'node' && selected.id === nodeId) {
    renderNodeDetail(nodeId);
  }
}

/** Render an interactive parameter card (changes stay local/pending until `Set` or `Apply All` is clicked). */
function buildParameterRow(nodeId, param, onDraftChange) {
  const drafts = getNodeDrafts(nodeId);
  const statuses = getNodeParamStatuses(nodeId);
  const hasDraft = drafts.has(param.name);
  const currentVal = hasDraft ? drafts.get(param.name) : param.value;
  const isBusy = paramBatchBusy.has(nodeId);

  const statusEl = el('div', { className: 'param-status' });
  const pendingPill = el('span', { className: 'pill warn', text: 'pending', hidden: true });
  const top = el('div', { className: 'param-top' }, [
    el('span', { className: 'param-name', text: param.name, title: param.description || '' }),
    el('div', { className: 'desc-badge-row' }, [
      pendingPill,
      el('span', { className: 'pill', text: param.type }),
    ]),
  ]);

  if (param.read_only) {
    top.lastChild.appendChild(el('span', { className: 'pill warn', text: 'read-only' }));
  }

  const card = el('div', { className: 'param-card' }, [top]);
  if (param.description) {
    card.appendChild(el('div', { className: 'item-sub', text: param.description }));
  }

  const controls = el('div', { className: 'param-controls' });
  let applyBtn = null;
  let readCurrentValue = () => currentVal;

  const syncRowVisualState = () => {
    const dirty = !param.read_only && drafts.has(param.name) && !valuesEqualForParam(param, drafts.get(param.name), param.value);
    card.classList.toggle('dirty', dirty);
    pendingPill.hidden = !dirty;

    const savedStatus = statuses.get(param.name);
    if (savedStatus) {
      statusEl.className = savedStatus.kind === 'ok'
        ? 'param-status ok'
        : (savedStatus.kind === 'error' ? 'param-status error' : 'param-status');
      statusEl.textContent = savedStatus.text;
    } else if (dirty) {
      statusEl.className = 'param-status pending';
      statusEl.textContent = 'Pending — click Set or Apply All';
    } else {
      statusEl.className = 'param-status';
      statusEl.textContent = '';
    }
    if (applyBtn) {
      applyBtn.className = dirty ? 'btn-small btn-primary' : 'btn-small';
      applyBtn.disabled = isBusy;
    }
  };

  if (param.type === 'bool') {
    const checkbox = el('input', {
      type: 'checkbox',
      checked: Boolean(currentVal),
      disabled: param.read_only || isBusy,
    });
    const label = el('span', { className: 'param-bool-label', text: checkbox.checked ? 'true' : 'false' });
    readCurrentValue = () => checkbox.checked;
    checkbox.addEventListener('change', () => {
      label.textContent = checkbox.checked ? 'true' : 'false';
      setParamDraft(nodeId, param, checkbox.checked);
      syncRowVisualState();
      if (onDraftChange) onDraftChange();
    });
    controls.appendChild(checkbox);
    controls.appendChild(label);
  } else {
    const isNumeric = param.type === 'int' || param.type === 'double';
    const range = param.type === 'int' ? param.integer_range : param.floating_point_range;
    const formatted = formatParamValue(param, currentVal);

    const input = el('input', {
      type: isNumeric ? 'number' : 'text',
      value: formatted,
      disabled: param.read_only || isBusy,
    });
    if (isNumeric) {
      input.step = param.type === 'int' ? '1' : 'any';
    }
    readCurrentValue = () => (isNumeric ? input.value : input.value);

    let slider = null;
    if (range && !param.read_only && range.to > range.from) {
      slider = el('input', {
        type: 'range',
        min: range.from,
        max: range.to,
        step: range.step > 0 ? range.step : (param.type === 'int' ? 1 : 0.01),
        value: Number.isFinite(Number(currentVal)) ? Number(currentVal) : range.from,
        disabled: isBusy,
      });
      slider.addEventListener('input', () => {
        input.value = slider.value;
        setParamDraft(nodeId, param, input.value);
        syncRowVisualState();
        if (onDraftChange) onDraftChange();
      });
      controls.appendChild(slider);
    }

    input.addEventListener('input', () => {
      if (slider && input.value.trim() !== '' && Number.isFinite(Number(input.value))) {
        slider.value = input.value;
      }
      setParamDraft(nodeId, param, input.value);
      syncRowVisualState();
      if (onDraftChange) onDraftChange();
    });
    controls.appendChild(input);
  }

  if (!param.read_only) {
    applyBtn = el('button', {
      type: 'button',
      className: 'btn-small',
      text: 'Set',
      disabled: isBusy,
      onClick: () => {
        saveParameter(nodeId, param, readCurrentValue(), statusEl, applyBtn, () => {
          syncRowVisualState();
          if (onDraftChange) onDraftChange();
        });
      },
    });
    controls.appendChild(applyBtn);
  }

  card.appendChild(controls);
  card.appendChild(statusEl);
  syncRowVisualState();
  return card;
}

/** Convert a ROS 2 interface type string into a plain-English summary (even for unknown custom types). */
function describeMessageType(msgType) {
  const short = shortType(msgType);
  if (MSG_DESCRIPTIONS[short]) return MSG_DESCRIPTIONS[short];
  if (!msgType || msgType === 'unknown') return 'Message type has not been announced yet.';
  const spaced = short.replace(/([a-z0-9])([A-Z])/g, '$1 $2').toLowerCase();
  const pkg = msgType.split('/')[0] || 'ros';
  return `Custom/package ${pkg} interface for "${spaced}" (${msgType}).`;
}

/** Format QoS history policy and optional queue depth cleanly for display. */
function formatHistoryPolicy(qos) {
  if (!qos || !qos.history || qos.history === 'UNKNOWN') return '—';
  return qos.depth ? `${qos.history} (${qos.depth})` : qos.history;
}

/** Synthesize a plain-English summary card (`role`, `summary`, `hints`) for a clicked ROS 2 node. */
function describeNodeSummary(id, nodeInfo, outgoing, incoming, links) {
  const { ns } = splitNodeName(id);
  const userServices = (nodeInfo.services || []).filter((s) => !s.system);
  const actions = nodeInfo.actions || [];
  const pState = paramCache.get(id);
  const customDescParam = (pState && pState.parameters || []).find(
    (p) => (p.name === 'node_description' || p.name === 'description') && typeof p.value === 'string' && p.value.trim(),
  );

  let role = 'Idle / Standby Node';
  if (outgoing.length && incoming.length) role = 'Processing / Pipeline Node';
  else if (outgoing.length && !incoming.length) role = 'Source / Sensor / Publisher';
  else if (!outgoing.length && incoming.length) role = 'Sink / Actuator / Monitor';
  else if (userServices.length || actions.length) role = 'Service / Action Utility';

  const summaryParts = [];
  if (customDescParam) {
    summaryParts.push(customDescParam.value.trim());
  } else {
    const nsNote = ns !== '/' ? `inside namespace ${ns}` : 'in the root namespace (/)';
    if (outgoing.length && incoming.length) {
      summaryParts.push(`Active pipeline node ${nsNote}: consumes ${incoming.length} input topic(s) and produces ${outgoing.length} output topic(s).`);
    } else if (outgoing.length) {
      summaryParts.push(`Data producer ${nsNote}: publishes ${outgoing.length} outgoing topic(s) to downstream nodes.`);
    } else if (incoming.length) {
      summaryParts.push(`Data consumer ${nsNote}: listens to ${incoming.length} incoming topic(s).`);
    } else if (userServices.length || actions.length) {
      summaryParts.push(`On-demand utility node ${nsNote}: hosts ${userServices.length} service(s) and ${actions.length} action(s) without continuous topic streams.`);
    } else {
      summaryParts.push(`Idle node ${nsNote}: currently has no active topic links, services, or actions.`);
    }
  }

  const hints = [];
  if (outgoing.length) hints.push(`Publishes: ${outgoing.slice(0, 3).map((t) => t.name).join(', ')}${outgoing.length > 3 ? ` (+${outgoing.length - 3} more)` : ''}`);
  if (incoming.length) hints.push(`Subscribes: ${incoming.slice(0, 3).map((t) => t.name).join(', ')}${incoming.length > 3 ? ` (+${incoming.length - 3} more)` : ''}`);
  const qosErrs = links.filter((l) => (l.publisher === id || l.subscriber === id) && l.compatibility === 'error').length;
  if (qosErrs > 0) hints.push(`Alert: ${qosErrs} attached topic link(s) are failing QoS delivery.`);
  const logStats = nodeLogCounts.get(id);
  if (logStats && (logStats.error || logStats.warn)) {
    hints.push(`Logs: ${logStats.error} error(s), ${logStats.warn} warning(s) recorded on /rosout.`);
  }
  if (ns === '/vehicle') hints.push('Vehicle layer: interfaces autonomous software with chassis / CAN / ECU.');

  return { role, summary: summaryParts.join(' '), hints };
}

/** Synthesize a plain-English summary card (`role`, `summary`, `hints`) for a clicked topic or wire. */
function describeTopicSummary(topicName, msgType, pubs, subs, link = null) {
  let role = 'Active Topic';
  if (SYSTEM_TOPIC_HINTS[topicName]) role = 'ROS 2 System Topic';
  else if (link && link.compatibility === 'error') role = 'Broken Wire (QoS Mismatch)';
  else if (link && link.compatibility === 'warning') role = 'Topic Wire (QoS Warning)';
  else if (pubs.length && !subs.length) role = 'Leaf Publisher (No Subscribers)';
  else if (!pubs.length && subs.length) role = 'Waiting Subscriber (No Publishers)';

  const summary = SYSTEM_TOPIC_HINTS[topicName] || describeMessageType(msgType);
  const hints = [];
  if (link) {
    hints.push(`Route: ${link.publisher} publishes -> ${link.subscriber} receives.`);
  } else {
    hints.push(`Endpoints: ${pubs.length} publisher(s), ${subs.length} subscriber(s).`);
  }

  const reliabilities = new Set(pubs.concat(subs).map((ep) => (ep.qos || ep).reliability).filter(Boolean));
  const durabilities = new Set(pubs.concat(subs).map((ep) => (ep.qos || ep).durability).filter(Boolean));
  reliabilities.forEach((r) => {
    if (QOS_POLICY_HINTS[r]) hints.push(QOS_POLICY_HINTS[r]);
  });
  durabilities.forEach((d) => {
    if (QOS_POLICY_HINTS[d]) hints.push(QOS_POLICY_HINTS[d]);
  });
  return { role, summary, hints };
}

/** Build a reusable plain-English description card placed at the top of the Selection inspector. */
function buildDescriptionCard({ role, summary, hints }) {
  const card = el('div', { className: 'desc-card' }, [
    el('div', { className: 'desc-badge-row' }, [
      el('span', { className: 'desc-role-badge', text: role }),
    ]),
    el('div', { className: 'desc-text', text: summary }),
  ]);
  if (hints && hints.length) {
    const ul = el('ul', { className: 'desc-hints' }, hints.map((h) => el('li', { text: h })));
    card.appendChild(ul);
  }
  return card;
}

/** Fetch field schema and `.msg/.srv/.action` definition text from `/api/interface` (cached). */
function fetchInterfaceSchema(ifaceType) {
  if (!ifaceType || ifaceType === 'unknown') return;
  const existing = interfaceCache.get(ifaceType);
  if (existing && (existing.loading || existing.loaded)) return;

  interfaceCache.set(ifaceType, { loading: true, loaded: false, type: ifaceType, sections: [], definition: '', example_request: null, error: '' });
  fetch(`/api/interface?type=${encodeURIComponent(ifaceType)}`)
    .then((res) => res.json())
    .then((data) => {
      interfaceCache.set(ifaceType, { loading: false, loaded: true, ...data });
      if (selected && !detailEl.contains(document.activeElement)) refreshSelectedInspector();
    })
    .catch((err) => {
      interfaceCache.set(ifaceType, { loading: false, loaded: true, type: ifaceType, sections: [], definition: '', example_request: null, error: String(err) });
      if (selected && !detailEl.contains(document.activeElement)) refreshSelectedInspector();
    });
}

/** Render an in-browser `ros2 interface show` field schema + optional raw ROS definition viewer. */
function buildInterfaceSchemaBox(ifaceType, showRawToggle = true) {
  fetchInterfaceSchema(ifaceType);
  const state = interfaceCache.get(ifaceType);
  if (!state || state.loading) {
    return el('div', { className: 'muted-note', style: 'margin-top: 4px', text: `Loading schema for ${ifaceType}...` });
  }
  if (state.error) {
    return el('div', { className: 'alert-box', text: state.error });
  }

  const box = el('div', { className: 'schema-box' });
  const sections = state.sections || [];
  if (!sections.length && !state.definition) {
    box.appendChild(el('div', { className: 'muted-note', text: 'No structured fields declared (empty interface).' }));
    return box;
  }

  sections.forEach((sec) => {
    const part = el('div', { className: 'schema-part' }, [
      el('div', { className: 'schema-part-title', text: sec.title }),
    ]);
    const fields = sec.fields || [];
    if (!fields.length) {
      part.appendChild(el('div', { className: 'muted-note', text: '(empty — takes no arguments)' }));
    } else {
      const list = el('div', { className: 'schema-fields' });
      fields.forEach((f) => {
        list.appendChild(el('div', { className: 'schema-field-row' }, [
          el('span', { text: f.name }),
          el('span', { className: 'schema-field-type', text: f.type }),
        ]));
      });
      part.appendChild(list);
    }
    box.appendChild(part);
  });

  if (showRawToggle && state.definition) {
    const rawKey = `raw:${ifaceType}`;
    const rawDetails = el('details', { className: 'schema-raw-details', open: expandedItems.has(rawKey) }, [
      el('summary', { text: 'Raw .msg / .srv / .action definition' }),
      el('pre', { className: 'schema-raw', text: state.definition }),
    ]);
    rawDetails.addEventListener('toggle', () => {
      if (rawDetails.open) expandedItems.add(rawKey);
      else expandedItems.delete(rawKey);
    });
    box.appendChild(rawDetails);
  }
  return box;
}

/** Render the full Publisher vs. Subscriber QoS comparison table matching `ros2 topic info -v`. */
function buildQosTable(pubQos, subQos) {
  const pq = pubQos || {};
  const sq = subQos || {};
  return el('table', { className: 'qos-table' }, [
    el('thead', {}, [el('tr', {}, [el('th', { text: 'Policy' }), el('th', { text: 'Publisher' }), el('th', { text: 'Subscriber' })])]),
    el('tbody', {}, [
      el('tr', {}, [el('td', { text: 'Reliability' }), el('td', { text: pq.reliability || '—' }), el('td', { text: sq.reliability || '—' })]),
      el('tr', {}, [el('td', { text: 'Durability' }), el('td', { text: pq.durability || '—' }), el('td', { text: sq.durability || '—' })]),
      el('tr', {}, [el('td', { text: 'History (Depth)' }), el('td', { text: formatHistoryPolicy(pq) }), el('td', { text: formatHistoryPolicy(sq) })]),
      el('tr', {}, [el('td', { text: 'Liveliness' }), el('td', { text: pq.liveliness || '—' }), el('td', { text: sq.liveliness || '—' })]),
      el('tr', {}, [
        el('td', { text: 'Deadline' }),
        el('td', { text: pq.deadline_ns ? `${Math.round(pq.deadline_ns / 1e6)} ms` : '∞' }),
        el('td', { text: sq.deadline_ns ? `${Math.round(sq.deadline_ns / 1e6)} ms` : '∞' }),
      ]),
      el('tr', {}, [
        el('td', { text: 'Lifespan' }),
        el('td', { text: pq.lifespan_ns ? `${Math.round(pq.lifespan_ns / 1e6)} ms` : '∞' }),
        el('td', { text: sq.lifespan_ns ? `${Math.round(sq.lifespan_ns / 1e6)} ms` : '∞' }),
      ]),
    ]),
  ]);
}

/** Invoke a ROS 2 service (`POST /api/service/call`), store response, and re-render the active node inspector. */
function callRosService(nodeId, srvName, srvType, requestObj) {
  serviceResults.set(srvName, { pending: true, result: null });
  if (selected && selected.kind === 'node' && selected.id === nodeId) renderNodeDetail(nodeId);

  fetch('/api/service/call', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ service: srvName, type: srvType, request: requestObj }),
  })
    .then((res) => res.json())
    .then((data) => {
      serviceResults.set(srvName, { pending: false, result: data });
      if (selected && selected.kind === 'node' && selected.id === nodeId) renderNodeDetail(nodeId);
    })
    .catch((err) => {
      serviceResults.set(srvName, { pending: false, result: { ok: false, error: String(err), response: null } });
      if (selected && selected.kind === 'node' && selected.id === nodeId) renderNodeDetail(nodeId);
    });
}

/** Build a collapsible interactive Service row (schema viewer + live request caller) inside Node details. */
function buildServiceCard(nodeId, srv) {
  const key = `srv:${nodeId}:${srv.name}`;
  const isOpen = expandedItems.has(key);
  const toggleBtn = el('button', {
    type: 'button',
    className: 'btn-small',
    text: isOpen ? 'Hide' : 'Inspect / Call',
    onClick: () => {
      if (expandedItems.has(key)) expandedItems.delete(key);
      else expandedItems.add(key);
      renderNodeDetail(nodeId);
    },
  });

  const row = el('div', { className: 'item-row' }, [
    el('div', { className: 'row-head' }, [
      el('div', {}, [el('code', { text: srv.name }), ' ', el('span', { className: 'pill', text: 'server' })]),
      toggleBtn,
    ]),
    el('div', { className: 'item-sub', text: `${shortType(srv.type)} — ${describeMessageType(srv.type)}` }),
  ]);

  if (!isOpen) return row;

  const panel = el('div', { className: 'service-panel' });
  panel.appendChild(buildInterfaceSchemaBox(srv.type, false));

  const schemaState = interfaceCache.get(srv.type);
  const callState = serviceResults.get(srv.name);
  const busy = Boolean(callState && callState.pending);
  const isSetBool = srv.type === 'std_srvs/srv/SetBool';
  const reqFields = schemaState && schemaState.sections && schemaState.sections[0]
    ? (schemaState.sections[0].fields || [])
    : null;

  const actionsBar = el('div', { className: 'service-actions' });
  if (isSetBool) {
    actionsBar.appendChild(el('button', {
      type: 'button',
      className: 'btn-small btn-primary',
      disabled: busy,
      text: busy ? 'Calling...' : 'Send true',
      onClick: () => callRosService(nodeId, srv.name, srv.type, { data: true }),
    }));
    actionsBar.appendChild(el('button', {
      type: 'button',
      className: 'btn-small',
      disabled: busy,
      text: busy ? 'Calling...' : 'Send false',
      onClick: () => callRosService(nodeId, srv.name, srv.type, { data: false }),
    }));
    panel.appendChild(actionsBar);
  } else if (reqFields && reqFields.length === 0) {
    actionsBar.appendChild(el('button', {
      type: 'button',
      className: 'btn-small btn-primary',
      disabled: busy,
      text: busy ? 'Calling...' : `Call ${shortType(srv.type)}`,
      onClick: () => callRosService(nodeId, srv.name, srv.type, {}),
    }));
    panel.appendChild(actionsBar);
  } else {
    const defaultText = serviceInputs.has(srv.name)
      ? serviceInputs.get(srv.name)
      : JSON.stringify(schemaState && schemaState.example_request ? schemaState.example_request : {}, null, 2);
    const jsonBox = el('textarea', { className: 'service-json', 'aria-label': `Request JSON for ${srv.name}` });
    jsonBox.value = defaultText;
    jsonBox.addEventListener('input', () => serviceInputs.set(srv.name, jsonBox.value));

    const parseStatus = el('div', { className: 'param-status error', hidden: true });
    actionsBar.appendChild(el('button', {
      type: 'button',
      className: 'btn-small btn-primary',
      disabled: busy,
      text: busy ? 'Calling...' : 'Call Service',
      onClick: () => {
        try {
          const parsed = JSON.parse(jsonBox.value.trim() || '{}');
          parseStatus.hidden = true;
          callRosService(nodeId, srv.name, srv.type, parsed);
        } catch (err) {
          parseStatus.hidden = false;
          parseStatus.textContent = `Invalid JSON request: ${err.message}`;
        }
      },
    }));
    panel.appendChild(jsonBox);
    panel.appendChild(actionsBar);
    panel.appendChild(parseStatus);
  }

  if (callState && !callState.pending && callState.result) {
    const res = callState.result;
    if (res.ok) {
      const timing = res.duration_ms !== undefined ? ` (${res.duration_ms} ms)` : '';
      panel.appendChild(el('div', { className: 'param-status ok', text: `Response OK${timing}` }));
      panel.appendChild(el('pre', { className: 'topic-preview', text: JSON.stringify(res.response, null, 2) }));
    } else {
      panel.appendChild(el('div', { className: 'alert-box error', text: res.error || 'Service call failed' }));
    }
  }

  row.appendChild(panel);
  return row;
}

/** Build a collapsible reference card showing the exact ROS 2 CLI commands replaced by this UI panel. */
function buildCliReferenceSection(commands) {
  const key = `cli:${selected ? `${selected.kind}:${selected.id || selected.name}` : 'none'}`;
  const details = el('details', { className: 'cli-ref', open: expandedItems.has(key) }, [
    el('summary', { text: 'Equivalent ROS 2 CLI commands (reference)' }),
  ]);
  details.addEventListener('toggle', () => {
    if (details.open) expandedItems.add(key);
    else expandedItems.delete(key);
  });
  const list = el('div', { className: 'cli-ref-list' });
  commands.forEach((cmd) => {
    const copyBtn = el('button', {
      type: 'button',
      className: 'btn-small',
      text: 'Copy',
      onClick: () => {
        if (navigator.clipboard && navigator.clipboard.writeText) {
          navigator.clipboard.writeText(cmd).then(() => {
            copyBtn.textContent = 'Copied';
            setTimeout(() => { copyBtn.textContent = 'Copy'; }, 1200);
          }).catch(() => {});
        }
      },
    });
    list.appendChild(el('div', { className: 'cli-ref-row' }, [
      el('code', { text: cmd }),
      copyBtn,
    ]));
  });
  details.appendChild(list);
  return details;
}

/** Render the full Selection view for one node: description, Pub/Sub topics, Actions, Services, and live Parameters. */
function renderNodeDetail(id) {
  clearEl(detailEl);
  const nodeInfo = lastRenderState.nodeMap.get(id) || { id, services: [], clients: [], actions: [], count: 1 };
  const topics = lastRenderState.topics;
  const outgoing = topics.filter((topic) => (topic.publishers || []).some((ep) => nodeOf(ep) === id));
  const incoming = topics.filter((topic) => (topic.subscribers || []).some((ep) => nodeOf(ep) === id));

  // Trigger parameter load early so any `description` / `node_description` param surfaces above.
  fetchNodeParameters(id, false);

  detailEl.appendChild(el('strong', { text: id }));
  detailEl.appendChild(buildDescriptionCard(describeNodeSummary(id, nodeInfo, outgoing, incoming, lastRenderState.links)));

  if (nodeInfo.count > 1) {
    detailEl.appendChild(el('div', {
      className: 'alert-box',
      text: `Warning: ${nodeInfo.count} active nodes share the exact name ${id}.`,
    }));
  }

  const renderTopicSection = (title, list, roleKey) => {
    detailEl.appendChild(el('div', { className: 'sec-head', text: `${title} (${list.length})` }));
    if (!list.length) {
      detailEl.appendChild(el('div', { className: 'muted-note', text: 'none' }));
      return;
    }
    const dirClass = roleKey === 'publishers' ? 'pill topic-pill dir-pub' : 'pill topic-pill dir-sub';
    const dirPrefix = roleKey === 'publishers' ? 'PUB ▸ ' : '◂ SUB ';
    const wrap = el('div', { className: 'item-list' });
    list.forEach((topic) => {
      const ep = (topic[roleKey] || []).find((entry) => nodeOf(entry) === id);
      const row = el('div', { className: 'item-row clickable', title: 'Click for description, fields & live monitor' }, [
        el('div', {}, [
          el('code', { text: topic.name }),
          ' ',
          el('span', { className: dirClass, text: `${dirPrefix}${shortType(topic.type)}` }),
        ]),
        el('div', { className: 'item-sub', text: describeMessageType(topic.type) }),
        el('div', { className: 'item-sub', text: `QoS: ${qosText(ep)}` }),
      ]);
      row.addEventListener('click', () => selectTopic(topic.name));
      wrap.appendChild(row);
    });
    detailEl.appendChild(wrap);
  };

  renderTopicSection('Publishes', outgoing, 'publishers');
  renderTopicSection('Subscribes', incoming, 'subscribers');

  // Actions (with expandable Goal/Result/Feedback schema)
  const actions = nodeInfo.actions || [];
  if (actions.length) {
    detailEl.appendChild(el('div', { className: 'sec-head', text: `Actions (${actions.length})` }));
    const wrap = el('div', { className: 'item-list' });
    actions.forEach((act) => {
      const actKey = `act:${id}:${act.name}`;
      const isOpen = expandedItems.has(actKey);
      const toggleBtn = el('button', {
        type: 'button',
        className: 'btn-small',
        text: isOpen ? 'Hide' : 'Schema',
        onClick: () => {
          if (expandedItems.has(actKey)) expandedItems.delete(actKey);
          else expandedItems.add(actKey);
          renderNodeDetail(id);
        },
      });
      const row = el('div', { className: 'item-row' }, [
        el('div', { className: 'row-head' }, [
          el('div', {}, [el('code', { text: act.name }), ' ', el('span', { className: 'pill', text: act.role })]),
          toggleBtn,
        ]),
        el('div', { className: 'item-sub', text: `${act.type} — ${describeMessageType(act.type)}` }),
      ]);
      if (isOpen) row.appendChild(buildInterfaceSchemaBox(act.type, false));
      wrap.appendChild(row);
    });
    detailEl.appendChild(wrap);
  }

  // Interactive Services & Clients
  const userServices = (nodeInfo.services || []).filter((s) => !s.system);
  const sysServices = (nodeInfo.services || []).filter((s) => s.system);
  const userClients = (nodeInfo.clients || []).filter((c) => !c.system);

  detailEl.appendChild(el('div', { className: 'sec-head', text: `Services (${userServices.length})` }));
  if (!userServices.length && !userClients.length) {
    detailEl.appendChild(el('div', { className: 'muted-note', text: sysServices.length ? `none (${sysServices.length} std param services hidden)` : 'none' }));
  } else {
    const wrap = el('div', { className: 'item-list' });
    userServices.forEach((srv) => wrap.appendChild(buildServiceCard(id, srv)));
    userClients.forEach((cli) => {
      wrap.appendChild(el('div', { className: 'item-row' }, [
        el('div', {}, [el('code', { text: cli.name }), ' ', el('span', { className: 'pill', text: 'client' })]),
        el('div', { className: 'item-sub', text: `${cli.type} — ${describeMessageType(cli.type)}` }),
      ]));
    });
    detailEl.appendChild(wrap);
  }

  // Parameters
  const pState = paramCache.get(id) || { loading: true, parameters: [], error: '', showSystem: false };
  const allParams = pState.parameters || [];
  const userParams = allParams.filter((p) => !p.name.startsWith('qos_overrides.') && p.name !== 'use_sim_time');
  const sysParams = allParams.filter((p) => p.name.startsWith('qos_overrides.') || p.name === 'use_sim_time');
  const shown = pState.showSystem ? allParams : (userParams.length ? userParams : allParams);

  const exportStatusEl = el('div', { className: 'param-status param-export-status', hidden: true });
  const exportYamlBtn = el('button', {
    type: 'button',
    className: 'btn-small',
    text: 'Export YAML',
    title: 'Download current live node parameters as ROS 2 YAML',
    disabled: pState.loading || Boolean(pState.error) || !shown.length,
    onClick: () => exportNodeParamsYaml(id, shown, exportStatusEl),
  });
  const refreshBtn = el('button', {
    type: 'button',
    className: 'btn-small',
    text: pState.loading ? 'Loading...' : 'Refresh',
    onClick: () => fetchNodeParameters(id, true),
  });
  const paramHead = el('div', { className: 'sec-head' }, [
    el('span', { text: `Parameters (${allParams.length})` }),
    el('div', { className: 'sec-head-actions' }, [exportYamlBtn, refreshBtn]),
  ]);
  detailEl.appendChild(paramHead);
  detailEl.appendChild(exportStatusEl);

  if (pState.error) {
    detailEl.appendChild(el('div', { className: 'alert-box error', text: pState.error }));
  } else if (pState.loading && !allParams.length) {
    detailEl.appendChild(el('div', { className: 'muted-note', text: 'Fetching node parameters...' }));
  } else {
    if (!shown.length) {
      detailEl.appendChild(el('div', { className: 'muted-note', text: 'No parameters declared.' }));
    } else {
      const hasEditable = allParams.some((p) => !p.read_only);
      const batchSummary = el('span', { className: 'param-batch-summary' });
      const applyAllBtn = el('button', {
        type: 'button',
        className: 'btn-small btn-primary',
        onClick: () => applyAllParameters(id),
      });
      const discardBtn = el('button', {
        type: 'button',
        className: 'btn-small',
        text: 'Discard',
        onClick: () => {
          discardNodeParamDrafts(id);
          renderNodeDetail(id);
        },
      });
      const batchBar = el('div', { className: 'param-batch-bar' }, [
        batchSummary,
        el('div', { className: 'param-batch-actions' }, [discardBtn, applyAllBtn]),
      ]);

      const syncBatchBar = () => {
        const busy = paramBatchBusy.has(id);
        const pending = getPendingParams(id);
        const count = pending.length;
        const shownNames = new Set(shown.map((p) => p.name));
        const hiddenCount = pending.filter(({ param }) => !shownNames.has(param.name)).length;
        batchBar.classList.toggle('has-pending', count > 0);
        if (busy) {
          batchSummary.textContent = 'Applying parameter updates...';
          applyAllBtn.textContent = 'Applying...';
        } else if (count > 0) {
          const suffix = hiddenCount > 0 ? ` (${hiddenCount} in system params)` : '';
          batchSummary.textContent = `${count} unapplied ${count === 1 ? 'change' : 'changes'}${suffix}`;
          applyAllBtn.textContent = `Apply All (${count})`;
        } else {
          batchSummary.textContent = 'Edits stay pending until Set or Apply All';
          applyAllBtn.textContent = 'Apply All';
        }
        applyAllBtn.disabled = busy || count === 0;
        discardBtn.disabled = busy || count === 0;
      };

      if (hasEditable) {
        syncBatchBar();
        detailEl.appendChild(batchBar);
      }

      const list = el('div', { className: 'item-list' });
      shown.forEach((param) => list.appendChild(buildParameterRow(id, param, syncBatchBar)));
      detailEl.appendChild(list);
    }

    if (sysParams.length && userParams.length) {
      const toggleSysBtn = el('button', {
        type: 'button',
        className: 'btn-small',
        style: 'margin-top: 6px',
        text: pState.showSystem ? 'Hide system params' : `Show ${sysParams.length} system/qos params (use_sim_time, qos_overrides)`,
        onClick: () => {
          pState.showSystem = !pState.showSystem;
          renderNodeDetail(id);
        },
      });
      detailEl.appendChild(toggleSysBtn);
    }
  }

  detailEl.appendChild(buildCliReferenceSection([
    `ros2 node info ${id}`,
    `ros2 param list ${id}`,
  ]));
}

/** Build the Live Monitor card (Hz, KB/s, and JSON sample preview) toggled via `POST /api/topic/watch`. */
function buildTopicMonitorSection(topicName, msgType) {
  const isWatching = topicMonitor.active && topicMonitor.topic === topicName;
  const toggleBtn = el('button', {
    type: 'button',
    className: isWatching ? 'btn-small' : 'btn-small btn-primary',
    text: isWatching ? 'Stop monitor' : 'Monitor Live (Hz / Echo)',
  });

  topicStatusNode = el('div', { className: 'item-sub', text: isWatching ? `${topicMonitor.hz} Hz · ${topicMonitor.kbps} KB/s · ${topicMonitor.count} msgs` : 'Click Monitor Live to inspect publish rate and messages.' });
  topicSamplePre = el('pre', { className: 'topic-preview', text: isWatching && topicMonitor.sample !== null ? JSON.stringify(topicMonitor.sample, null, 2) : '(waiting for message)' });
  if (!isWatching) topicSamplePre.hidden = true;

  toggleBtn.addEventListener('click', () => {
    const nextTopic = isWatching ? '' : topicName;
    toggleBtn.disabled = true;
    fetch('/api/topic/watch', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ topic: nextTopic, type: nextTopic ? (msgType || '') : '' }),
    })
      .then((res) => res.json())
      .then((data) => {
        topicMonitor = data;
        toggleBtn.disabled = false;
        if (selected && selected.kind === 'wire') {
          const match = lastRenderState.links.find((l) => l.id === selected.id);
          if (match) renderWireDetail(match);
        } else if (selected && selected.kind === 'topic') {
          renderTopicDetail(topicName);
        }
      })
      .catch((err) => {
        toggleBtn.disabled = false;
        topicStatusNode.textContent = String(err);
      });
  });

  const wrap = el('div', {}, [
    el('div', { className: 'sec-head' }, [
      el('span', { text: 'Live Monitor' }),
      toggleBtn,
    ]),
    topicStatusNode,
    topicSamplePre,
  ]);
  if (isWatching && topicMonitor.error) {
    wrap.appendChild(el('div', { className: 'alert-box error', text: topicMonitor.error }));
  }
  return wrap;
}

/** Render Selection details for a wire link: plain-English description, full QoS table, interface fields, and monitor. */
function renderWireDetail(link) {
  clearEl(detailEl);
  const singleTopic = (link.topics && link.topics.length === 1) ? link.topics[0] : link.topic;
  const titleText = singleTopic || `${link.publisher} → ${link.subscriber}`;
  const matchedTopic = lastRenderState.topics.find((t) => t.name === singleTopic);

  detailEl.appendChild(el('strong', { text: titleText }));
  detailEl.appendChild(el('div', { className: 'item-sub' }, [el('code', { text: link.type || 'unknown' })]));

  detailEl.appendChild(buildDescriptionCard(describeTopicSummary(
    titleText,
    link.type,
    matchedTopic ? (matchedTopic.publishers || []) : [{ qos: link.pub_qos || {} }],
    matchedTopic ? (matchedTopic.subscribers || []) : [{ qos: link.sub_qos || {} }],
    link,
  )));

  const routeBox = el('div', { className: 'item-row', style: 'margin-top: 8px' }, [
    el('div', { text: `${link.publisher} → ${link.subscriber}` }),
  ]);
  if (link.topics && link.topics.length > 1) {
    routeBox.appendChild(el('div', { className: 'item-sub', text: `Aggregated Topics (${link.topics.length}): ${link.topics.join(', ')}` }));
  }
  detailEl.appendChild(routeBox);

  if (link.compatibility === 'error') {
    detailEl.appendChild(el('div', {
      className: 'alert-box error',
      text: `Silent wire (QoS incompatible): ${link.reason || 'QoS mismatch'}`,
    }));
  } else if (link.compatibility === 'warning') {
    detailEl.appendChild(el('div', {
      className: 'alert-box',
      text: `QoS warning: ${link.reason || 'Potential QoS compatibility warning'}`,
    }));
  } else {
    detailEl.appendChild(el('div', { style: 'margin-top: 8px' }, [
      el('span', { className: 'pill ok', text: 'QoS compatible' }),
    ]));
  }

  if (link.pub_qos || link.sub_qos) {
    detailEl.appendChild(el('div', { className: 'sec-head', text: 'QoS Comparison (ros2 topic info -v)' }));
    detailEl.appendChild(buildQosTable(link.pub_qos, link.sub_qos));
  }

  if (!link.topics || link.topics.length === 1) {
    if (link.type && link.type !== 'unknown') {
      detailEl.appendChild(el('div', { className: 'sec-head', text: 'Message Schema (ros2 interface show)' }));
      detailEl.appendChild(buildInterfaceSchemaBox(link.type, true));
    }
    detailEl.appendChild(buildTopicMonitorSection(singleTopic, link.type));
    detailEl.appendChild(buildCliReferenceSection([
      `ros2 topic info -v ${singleTopic}`,
      ...(link.type && link.type !== 'unknown' ? [`ros2 interface show ${link.type}`] : []),
      `ros2 topic echo ${singleTopic}`,
    ]));
  }
}

/** Render Selection details for a single topic: description, Publishers/Subscribers QoS, schema, and live monitor. */
function renderTopicDetail(topicName) {
  clearEl(detailEl);
  const topic = lastRenderState.topics.find((item) => item.name === topicName);
  if (!topic) {
    detailEl.appendChild(el('p', { className: 'muted-note', text: 'Topic not found.' }));
    return;
  }
  const pubs = topic.publishers || [];
  const subs = topic.subscribers || [];

  detailEl.appendChild(el('strong', { text: topic.name }));
  detailEl.appendChild(el('div', { className: 'item-sub' }, [el('code', { text: topic.type || 'unknown' })]));
  detailEl.appendChild(buildDescriptionCard(describeTopicSummary(topic.name, topic.type, pubs, subs, null)));

  const addEndList = (title, list) => {
    detailEl.appendChild(el('div', { className: 'sec-head', text: `${title} (${list.length})` }));
    if (!list.length) {
      detailEl.appendChild(el('div', { className: 'muted-note', text: 'none' }));
      return;
    }
    const wrap = el('div', { className: 'item-list' });
    list.forEach((ep) => {
      const id = nodeOf(ep);
      const row = el('div', { className: 'item-row clickable' }, [
        el('div', { text: id }),
        el('div', { className: 'item-sub', text: qosText(ep) }),
      ]);
      row.addEventListener('click', () => {
        selectNode(id);
        centerOnNode(id);
      });
      wrap.appendChild(row);
    });
    detailEl.appendChild(wrap);
  };

  addEndList('Publishers', pubs);
  addEndList('Subscribers', subs);

  if (topic.type && topic.type !== 'unknown') {
    detailEl.appendChild(el('div', { className: 'sec-head', text: 'Message Schema (ros2 interface show)' }));
    detailEl.appendChild(buildInterfaceSchemaBox(topic.type, true));
  }

  detailEl.appendChild(buildTopicMonitorSection(topic.name, topic.type));
  detailEl.appendChild(buildCliReferenceSection([
    `ros2 topic info -v ${topic.name}`,
    ...(topic.type && topic.type !== 'unknown' ? [`ros2 interface show ${topic.type}`] : []),
    `ros2 topic hz ${topic.name}`,
  ]));
}

/** Update header/tab diagnostic badges and render the Health tab issue list with jump links. */
function renderHealthPanel() {
  const diags = graph.diagnostics || [];
  const errCount = diags.filter((d) => d.level === 'error').length;
  const warnCount = diags.length - errCount;

  if (diags.length > 0) {
    diagPill.hidden = false;
    diagPill.classList.toggle('has-error', errCount > 0);
    diagPill.textContent = errCount > 0 ? `${errCount} err · ${warnCount} warn` : `${warnCount} warn`;
    healthBadgeEl.hidden = false;
    healthBadgeEl.className = `tab-badge ${errCount > 0 ? 'error' : 'warn'}`;
    healthBadgeEl.textContent = String(diags.length);
  } else {
    diagPill.hidden = true;
    healthBadgeEl.hidden = true;
  }

  clearEl(healthListEl);
  if (!diags.length) {
    healthListEl.appendChild(el('p', { className: 'muted-note', text: 'No QoS mismatches or duplicate node warnings detected.' }));
    return;
  }

  const wrap = el('div', { className: 'item-list' });
  diags.forEach((diag) => {
    const row = el('div', { className: `alert-box ${diag.level === 'error' ? 'error' : ''}` }, [
      el('div', { style: 'font-weight: 700', text: `${diag.kind} · ${diag.target}` }),
      el('div', { text: diag.message }),
    ]);
    row.style.cursor = 'pointer';
    row.addEventListener('click', () => {
      if (diag.kind === 'duplicate_node' && lastRenderState.nodeMap.has(diag.target)) {
        selectNode(diag.target);
        centerOnNode(diag.target);
      } else if (lastRenderState.topics.some((t) => t.name === diag.target)) {
        selectTopic(diag.target);
      }
    });
    wrap.appendChild(row);
  });
  healthListEl.appendChild(wrap);
}

/** Render filtered `/rosout` logs in the Console tab (up to 120 newest entries). */
function renderLogs() {
  const minLevel = Number(logLevelEl.value || 0);
  const nodeOnly = logNodeOnlyEl.checked && selected && selected.kind === 'node' ? selected.id : '';

  const filtered = logs.filter((entry) => {
    if (minLevel && Number(entry.level || 0) < minLevel) return false;
    if (nodeOnly && entry.name !== nodeOnly) return false;
    return true;
  });

  const warnErrTotal = logs.filter((e) => Number(e.level || 0) >= 30).length;
  logBadgeEl.hidden = warnErrTotal === 0;
  logBadgeEl.textContent = String(warnErrTotal);
  logBadgeEl.className = logs.some((e) => Number(e.level || 0) >= 40) ? 'tab-badge error' : 'tab-badge warn';

  clearEl(logListEl);
  if (!filtered.length) {
    logListEl.appendChild(el('p', { className: 'muted-note', text: 'No matching /rosout logs yet.' }));
    return;
  }

  const recent = filtered.slice(-120).reverse();
  recent.forEach((entry) => {
    const ts = entry.stamp ? new Date(entry.stamp * 1000).toLocaleTimeString() : '';
    const card = el('div', {
      className: `log-entry ${entry.level_name || 'INFO'}`,
      title: entry.file ? `${entry.file}:${entry.line} (${entry.function})` : '',
    }, [
      el('div', { className: 'log-meta' }, [
        el('span', { text: `${entry.level_name || 'INFO'} · ${entry.name || 'unknown'}` }),
        el('span', { text: ts }),
      ]),
      el('div', { text: entry.msg || '' }),
    ]);
    logListEl.appendChild(card);
  });
}

/** Append an incoming `/rosout` log entry (unless paused) and update per-node warn/error badge counts. */
function pushLogEntry(entry) {
  if (!entry || logPaused) return;
  logs.push(entry);
  if (logs.length > 300) logs.shift();
  const lvl = Number(entry.level || 0);
  if (entry.name && lvl >= 30) {
    const cur = nodeLogCounts.get(entry.name) || { warn: 0, error: 0 };
    if (lvl >= 40) cur.error += 1;
    else cur.warn += 1;
    nodeLogCounts.set(entry.name, cur);
  }
  renderLogs();
}

/** Populate the search dropdown matching nodes, topics, non-system services, and actions. */
function updateSearchResults() {
  const query = searchInput.value.trim().toLowerCase();
  clearEl(searchResults);
  if (!query) {
    searchResults.hidden = true;
    return;
  }

  const matches = [];
  lastRenderState.ids.forEach((id) => {
    if (id.toLowerCase().includes(query)) matches.push({ kind: 'node', label: id, action: () => { selectNode(id); centerOnNode(id); } });
    const info = lastRenderState.nodeMap.get(id);
    if (info) {
      (info.services || []).filter((s) => !s.system).forEach((s) => {
        if (s.name.toLowerCase().includes(query)) matches.push({ kind: 'service', label: s.name, action: () => { selectNode(id); centerOnNode(id); } });
      });
      (info.actions || []).forEach((a) => {
        if (a.name.toLowerCase().includes(query)) matches.push({ kind: 'action', label: a.name, action: () => { selectNode(id); centerOnNode(id); } });
      });
    }
  });
  lastRenderState.topics.forEach((topic) => {
    if (topic.name.toLowerCase().includes(query)) {
      matches.push({ kind: 'topic', label: topic.name, action: () => selectTopic(topic.name) });
    }
  });

  if (!matches.length) {
    searchResults.appendChild(el('div', { className: 'search-item', text: 'No matches' }));
    searchResults.hidden = false;
    return;
  }

  matches.slice(0, 14).forEach((item) => {
    const btn = el('button', {
      type: 'button',
      className: 'search-item',
      onClick: () => {
        item.action();
        searchResults.hidden = true;
      },
    }, [
      el('span', { text: item.label }),
      el('span', { className: 'search-kind', text: item.kind }),
    ]);
    searchResults.appendChild(btn);
  });
  searchResults.hidden = false;
}

/** Serialize the current visible graph (uniform node cards, colored/textured wires, and labels) as a standalone SVG download. */
function exportSvgDiagram() {
  const { ids, links, ports } = lastRenderState;
  let minX = 0;
  let minY = 0;
  let maxX = 900;
  let maxY = 560;
  ids.forEach((id) => {
    const pt = positions.get(id);
    if (!pt) return;
    minX = Math.min(minX, pt.x - 40);
    minY = Math.min(minY, pt.y - 50);
    maxX = Math.max(maxX, pt.x + NODE_W + 40);
    maxY = Math.max(maxY, pt.y + nodeHeight(id, ports) + 60);
  });

  const width = Math.round(maxX - minX);
  const height = Math.round(maxY - minY);
  const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  svg.setAttribute('xmlns', 'http://www.w3.org/2000/svg');
  svg.setAttribute('viewBox', `${minX} ${minY} ${width} ${height}`);
  svg.setAttribute('width', String(width));
  svg.setAttribute('height', String(height));
  svg.style.fontFamily = '"Segoe UI", "Helvetica Neue", sans-serif';

  const bg = document.createElementNS('http://www.w3.org/2000/svg', 'rect');
  bg.setAttribute('x', minX);
  bg.setAttribute('y', minY);
  bg.setAttribute('width', width);
  bg.setAttribute('height', height);
  bg.setAttribute('fill', '#f7f8fb');
  svg.appendChild(bg);
  svg.appendChild(wireDefs());

  wires.querySelectorAll('.wire, .wire-mid-arrow, .wire-label-group').forEach((child) => {
    const clone = child.cloneNode(true);
    if (clone.classList.contains('wire')) {
      clone.setAttribute('fill', 'none');
      if (!clone.getAttribute('stroke')) {
        clone.setAttribute('stroke', clone.classList.contains('mismatch') ? WIRE_SEMANTIC.error : (clone.classList.contains('warning') ? WIRE_SEMANTIC.warn : WIRE_PALETTE[0]));
      }
      clone.setAttribute('stroke-width', clone.classList.contains('selected') ? '3.6' : (clone.classList.contains('leaf-stub') ? '1.7' : '2.4'));
      clone.setAttribute('stroke-linecap', 'round');
      if (clone.classList.contains('mismatch')) clone.setAttribute('stroke-dasharray', '9 4 2 4');
      else if (clone.classList.contains('warning')) clone.setAttribute('stroke-dasharray', '8 4');
      else if (clone.classList.contains('leaf-sub')) clone.setAttribute('stroke-dasharray', '1.5 4.5');
      else if (clone.classList.contains('leaf-stub')) clone.setAttribute('stroke-dasharray', '2 5');
      else if (clone.classList.contains('active-flow')) clone.setAttribute('stroke-dasharray', '10 4');
    } else if (clone.classList.contains('wire-label-group')) {
      const bgPill = clone.querySelector('.wire-label-bg');
      const txt = clone.querySelector('.wire-label');
      if (bgPill) {
        const isLeafBg = bgPill.classList.contains('leaf-badge');
        bgPill.setAttribute('fill', isLeafBg ? '#faf5ff' : TOPIC_BG);
        bgPill.setAttribute('stroke', TOPIC_BORDER);
        bgPill.setAttribute('stroke-width', '1.2');
        if (isLeafBg) bgPill.setAttribute('stroke-dasharray', '3.5 2.5');
      }
      if (txt) {
        txt.setAttribute('font-size', '11');
        txt.setAttribute('font-weight', '650');
        txt.setAttribute('fill', TOPIC_INK);
      }
    }
    svg.appendChild(clone);
  });

  ids.forEach((id) => {
    const pt = positions.get(id);
    if (!pt) return;
    const h = nodeHeight(id, ports);
    const rect = document.createElementNS('http://www.w3.org/2000/svg', 'rect');
    rect.setAttribute('x', pt.x);
    rect.setAttribute('y', pt.y);
    rect.setAttribute('width', NODE_W);
    rect.setAttribute('height', h);
    rect.setAttribute('rx', '6');
    rect.setAttribute('fill', NODE_COLOR);
    rect.setAttribute('stroke', '#334155');
    rect.setAttribute('stroke-width', '1.5');
    svg.appendChild(rect);

    const text = document.createElementNS('http://www.w3.org/2000/svg', 'text');
    text.setAttribute('x', pt.x + 14);
    text.setAttribute('y', pt.y + h / 2 + 4);
    text.setAttribute('fill', '#ffffff');
    text.setAttribute('font-size', '13');
    text.setAttribute('font-weight', '650');
    text.textContent = id;
    svg.appendChild(text);
  });

  downloadTextFile('mmr-ros-graph.svg', new XMLSerializer().serializeToString(svg), 'image/svg+xml');
}

// Canvas panning & wheel zoom
let panState = null;

canvas.addEventListener('pointerdown', (event) => {
  if (event.button !== 0 && event.button !== 1) return;
  if (event.target.closest('.node, .ns-group-header, .canvas-controls, .minimap, .legend, .wire, .wire-label-group')) return;
  panState = {
    pointerId: event.pointerId,
    startX: event.clientX,
    startY: event.clientY,
    viewX: view.x,
    viewY: view.y,
    moved: false,
  };
  canvas.setPointerCapture(event.pointerId);
});

canvas.addEventListener('pointermove', (event) => {
  if (!panState || !canvas.hasPointerCapture(event.pointerId)) return;
  const dx = event.clientX - panState.startX;
  const dy = event.clientY - panState.startY;
  if (Math.abs(dx) + Math.abs(dy) > 4) {
    panState.moved = true;
    canvas.classList.add('panning');
  }
  view.x = panState.viewX + dx;
  view.y = panState.viewY + dy;
  applyViewportTransform();
  drawMinimap();
});

/** Finish background panning, or clear active selection when canvas is clicked without dragging. */
const stopPan = (canceled) => {
  if (!panState) return;
  const moved = panState.moved;
  panState = null;
  canvas.classList.remove('panning');
  if (!moved && !canceled) {
    selected = null;
    syncNodes(lastRenderState.ids, lastRenderState.nodeMap, lastRenderState.ports, lastRenderState.links);
    drawWires(lastRenderState.links, lastRenderState.ports);
    clearEl(detailEl);
    detailEl.appendChild(el('p', {
      className: 'muted-note',
      text: 'Click a node or wire to inspect QoS, services, actions, parameters, or live traffic.',
    }));
  }
};

canvas.addEventListener('pointerup', (event) => {
  if (canvas.hasPointerCapture(event.pointerId)) canvas.releasePointerCapture(event.pointerId);
  stopPan(false);
});
canvas.addEventListener('lostpointercapture', () => stopPan(true));

canvas.addEventListener('wheel', (event) => {
  event.preventDefault();
  const factor = Math.exp(-event.deltaY * 0.0015);
  zoomAround(factor, event.clientX, event.clientY);
}, { passive: false });

// Minimap click/drag navigation
minimapSvg.addEventListener('pointerdown', (event) => {
  const vb = minimapSvg.viewBox.baseVal;
  if (!vb || !vb.width) return;
  const rect = minimapSvg.getBoundingClientRect();
  const wx = vb.x + ((event.clientX - rect.left) / rect.width) * vb.width;
  const wy = vb.y + ((event.clientY - rect.top) / rect.height) * vb.height;
  view.x = canvas.clientWidth / 2 - wx * view.scale;
  view.y = canvas.clientHeight / 2 - wy * view.scale;
  applyViewportTransform();
  drawMinimap();
});

// Controls & shortcuts
[viewModeEl, systemBox, hideLeafBox, hideDeadBox, groupNsBox].forEach((control) => {
  control.addEventListener('change', () => {
    saveState();
    render();
  });
});

zoomInBtn.addEventListener('click', () => zoomAround(1.18));
zoomOutBtn.addEventListener('click', () => zoomAround(1 / 1.18));
zoomResetBtn.addEventListener('click', () => {
  view.scale = 1;
  applyViewportTransform();
  drawMinimap();
});
fitViewBtn.addEventListener('click', fitView);
autoLayoutBtn.addEventListener('click', autoLayout);
toggleMapBtn.addEventListener('click', () => {
  showMinimap = !showMinimap;
  minimapBox.hidden = !showMinimap;
  toggleMapBtn.setAttribute('aria-pressed', showMinimap ? 'true' : 'false');
  drawMinimap();
});

diagPill.addEventListener('click', () => {
  setSidebarOpen(true);
  switchTab('tab-health');
});
exportJsonBtn.addEventListener('click', () => { window.location.href = '/api/export'; });
exportSvgBtn.addEventListener('click', exportSvgDiagram);

toggleInspectorBtn.addEventListener('click', () => setSidebarOpen(!sidebarOpen));
sidebarCollapseBtn.addEventListener('click', () => setSidebarOpen(false));
sidebarPeekBtn.addEventListener('click', () => setSidebarOpen(true));
legendToggleBtn.addEventListener('click', () => setLegendOpen(!legendOpen));
legendEl.addEventListener('wheel', (event) => event.stopPropagation(), { passive: true });

let resizeDrag = null;
sidebarResizer.addEventListener('pointerdown', (event) => {
  if (event.button !== 0 || !sidebarOpen) return;
  event.preventDefault();
  resizeDrag = { pointerId: event.pointerId, startX: event.clientX, startW: sidebarWidth };
  workspaceEl.classList.add('resizing');
  sidebarResizer.setPointerCapture(event.pointerId);
});

sidebarResizer.addEventListener('pointermove', (event) => {
  if (!resizeDrag || !sidebarResizer.hasPointerCapture(event.pointerId)) return;
  const delta = resizeDrag.startX - event.clientX;
  sidebarWidth = Math.max(280, Math.min(680, Math.round(resizeDrag.startW + delta)));
  workspaceEl.style.setProperty('--sidebar-w', `${sidebarWidth}px`);
  drawMinimap();
});

/** Commit sidebar width resize and persist preference to localStorage. */
const stopSidebarResize = () => {
  if (!resizeDrag) return;
  resizeDrag = null;
  workspaceEl.classList.remove('resizing');
  saveState();
};
sidebarResizer.addEventListener('pointerup', (event) => {
  if (sidebarResizer.hasPointerCapture(event.pointerId)) sidebarResizer.releasePointerCapture(event.pointerId);
  stopSidebarResize();
});
sidebarResizer.addEventListener('lostpointercapture', stopSidebarResize);
sidebarResizer.addEventListener('keydown', (event) => {
  if (event.key === 'ArrowLeft') {
    sidebarWidth = Math.min(680, sidebarWidth + 20);
  } else if (event.key === 'ArrowRight') {
    sidebarWidth = Math.max(280, sidebarWidth - 20);
  } else {
    return;
  }
  event.preventDefault();
  applySidebarState();
  saveState();
});

searchInput.addEventListener('input', updateSearchResults);
searchInput.addEventListener('focus', updateSearchResults);
document.addEventListener('click', (event) => {
  if (!event.target.closest('.search-wrap')) searchResults.hidden = true;
});

logLevelEl.addEventListener('change', renderLogs);
logNodeOnlyEl.addEventListener('change', renderLogs);
logPauseBtn.addEventListener('click', () => {
  logPaused = !logPaused;
  logPauseBtn.setAttribute('aria-pressed', logPaused ? 'true' : 'false');
  logPauseBtn.textContent = logPaused ? 'Resume' : 'Pause';
});
logClearBtn.addEventListener('click', () => {
  logs = [];
  nodeLogCounts.clear();
  fetch('/api/logs/clear', { method: 'POST' }).catch(() => {});
  renderLogs();
  render();
});

window.addEventListener('keydown', (event) => {
  if (event.ctrlKey && event.code === 'Space') {
    event.preventDefault();
    setSidebarOpen(!sidebarOpen);
    return;
  }
  if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === 'f') {
    event.preventDefault();
    searchInput.focus();
    searchInput.select();
    return;
  }
  if (event.target.matches('input, select, textarea')) {
    if (event.key === 'Escape') {
      searchResults.hidden = true;
      event.target.blur();
    }
    return;
  }
  if (event.key === '/') {
    event.preventDefault();
    searchInput.focus();
  } else if (event.key === '+' || event.key === '=') {
    zoomAround(1.18);
  } else if (event.key === '-') {
    zoomAround(1 / 1.18);
  } else if (event.key === '0') {
    view.scale = 1;
    applyViewportTransform();
    drawMinimap();
  } else if (event.key.toLowerCase() === 'f') {
    fitView();
  } else if (event.key.toLowerCase() === 'm') {
    toggleMapBtn.click();
  } else if (event.key.toLowerCase() === 'l') {
    setLegendOpen(!legendOpen);
  }
});

/** Apply an incoming graph snapshot while keeping the last valid graph visible during transient empty errors. */
function applyGraph(next) {
  const incoming = next || { nodes: [], topics: [], links: [], diagnostics: [], error: 'empty graph' };
  const lostEveryone = incoming.error && (!incoming.nodes || incoming.nodes.length === 0);
  if (lostEveryone && graph.nodes && graph.nodes.length) {
    counts.textContent = incoming.error;
    live.classList.add('down');
    live.textContent = 'error';
    return;
  }
  graph = incoming;
  render();
}

/** Update live Hz/KB/s readout and JSON echo payload when an SSE `topic` event matches the selected topic/wire. */
function applyTopicSample(sample) {
  if (!sample) return;
  topicMonitor = sample;
  const matchesSelected = selected && (
    (selected.kind === 'wire' && selected.topic === sample.topic)
    || (selected.kind === 'topic' && selected.name === sample.topic)
  );
  if (topicStatusNode && matchesSelected && sample.active) {
    topicStatusNode.textContent = `${sample.hz} Hz · ${sample.kbps} KB/s · ${sample.count} msgs`;
    if (topicSamplePre) {
      topicSamplePre.hidden = false;
      topicSamplePre.textContent = sample.sample !== null ? JSON.stringify(sample.sample, null, 2) : '(waiting for message)';
    }
  }
}

/* Initial UI restore, legend build, initial HTTP fetch, and live EventSource SSE subscription. */
loadState();
applySidebarState();
applyLegendState();
renderLegend();
applyViewportTransform();

fetch('/api/graph')
  .then((response) => response.json())
  .then(applyGraph)
  .catch((error) => {
    graph = { nodes: [], topics: [], links: [], diagnostics: [], error: String(error) };
    render();
  });

fetch('/api/logs')
  .then((response) => response.json())
  .then((data) => {
    (data.logs || []).forEach(pushLogEntry);
  })
  .catch(() => {});

const stream = new EventSource('/api/stream');
stream.onmessage = (event) => applyGraph(JSON.parse(event.data));
stream.addEventListener('topic', (event) => applyTopicSample(JSON.parse(event.data)));
stream.addEventListener('log', (event) => pushLogEntry(JSON.parse(event.data)));
stream.onerror = () => {
  live.classList.add('down');
  live.textContent = 'reconnecting';
};
