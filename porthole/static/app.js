// Feature-detect native HTML <input type="checkbox" switch> support
if (typeof HTMLInputElement !== 'undefined' && !('switch' in HTMLInputElement.prototype)) {
  document.querySelectorAll('input[type="checkbox"][switch]').forEach((el) => {
    el.setAttribute('role', 'switch');
  });
}

let latestState = null;
let formDirty = false;
let toastTimer = null;

function showToast(msg) {
  const el = document.getElementById('toast-status');
  if (!el) return;
  el.textContent = msg;
  el.hidden = false;
  if (toastTimer) clearTimeout(toastTimer);
  toastTimer = setTimeout(() => {
    el.hidden = true;
  }, 2600);
}

async function apiPost(url, body = {}) {
  const res = await fetch(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body),
  });
  const data = await res.json();
  if (data.state) {
    renderState(data.state, false);
  }
  if (!res.ok) {
    showToast(data.error || data.status || 'Request blocked');
  }
  return data;
}

function stepToPolarAngleDeg(step, fullSweepSteps) {
  const sweep = Math.max(1, fullSweepSteps || 600);
  const clampedRatio = Math.max(-0.1, Math.min(1.1, step / sweep));
  // Map 0..fullSweepSteps onto -157.5 deg .. +157.5 deg (315 deg sweep centered straight up)
  return -157.5 + clampedRatio * 315.0;
}

function polarToCartesian(cx, cy, r, angleDegFromTop) {
  const rad = ((angleDegFromTop - 90) * Math.PI) / 180.0;
  return {
    x: cx + r * Math.cos(rad),
    y: cy + r * Math.sin(rad),
  };
}

function updateDialVisualizer(state) {
  const cfg = state.config || {};
  const fullSweep = cfg.full_sweep_steps || 600;
  const cx = 160;
  const cy = 160;

  const currentAngle = stepToPolarAngleDeg(state.current_step, fullSweep);
  const targetAngle = stepToPolarAngleDeg(state.target_step, fullSweep);

  const curPt = polarToCartesian(cx, cy, 118, currentAngle);
  const tgtPt = polarToCartesian(cx, cy, 112, targetAngle);

  const curNeedle = document.getElementById('current-needle');
  const tgtNeedle = document.getElementById('target-needle');
  if (curNeedle) {
    curNeedle.setAttribute('x2', curPt.x.toFixed(1));
    curNeedle.setAttribute('y2', curPt.y.toFixed(1));
  }
  if (tgtNeedle) {
    tgtNeedle.setAttribute('x2', tgtPt.x.toFixed(1));
    tgtNeedle.setAttribute('y2', tgtPt.y.toFixed(1));
  }

  const ticksGroup = document.getElementById('dial-zone-ticks');
  if (ticksGroup && Array.isArray(cfg.zones)) {
    ticksGroup.replaceChildren();
    cfg.zones.forEach((z) => {
      const ang = stepToPolarAngleDeg(z.step, fullSweep);
      const p1 = polarToCartesian(cx, cy, 120, ang);
      const p2 = polarToCartesian(cx, cy, 132, ang);
      const line = document.createElementNS('http://www.w3.org/2000/svg', 'line');
      line.setAttribute('x1', p1.x.toFixed(1));
      line.setAttribute('y1', p1.y.toFixed(1));
      line.setAttribute('x2', p2.x.toFixed(1));
      line.setAttribute('y2', p2.y.toFixed(1));
      line.setAttribute('stroke', '#93c5fd');
      line.setAttribute('stroke-width', '2');
      ticksGroup.appendChild(line);
    });
  }
}

function renderZoneButtons(zones, activeZoneName) {
  const container = document.getElementById('zone-buttons-container');
  if (!container) return;
  container.replaceChildren();
  zones.forEach((z) => {
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.className = 'btn btn-zone' + (activeZoneName === z.name ? ' active-zone' : '');
    const title = document.createElement('span');
    title.className = 'zone-title';
    title.textContent = z.name;
    const stepSpan = document.createElement('span');
    stepSpan.className = 'zone-step';
    stepSpan.textContent = `Step ${z.step}`;
    btn.append(title, stepSpan);
    btn.addEventListener('click', () => {
      apiPost('/api/zone/select', { zone: z.id || z.name });
    });
    container.appendChild(btn);
  });
}

function renderZoneEditor(zones) {
  const listEl = document.getElementById('zone-editor-list');
  if (!listEl) return;
  listEl.replaceChildren();

  zones.forEach((z, idx) => {
    const row = document.createElement('div');
    row.className = 'zone-editor-row';

    const nameInput = document.createElement('input');
    nameInput.type = 'text';
    nameInput.value = z.name;
    nameInput.setAttribute('aria-label', `Zone ${idx + 1} name`);

    const stepInput = document.createElement('input');
    stepInput.type = 'number';
    stepInput.value = z.step;
    stepInput.setAttribute('aria-label', `Zone ${idx + 1} step`);

    const actions = document.createElement('div');
    actions.className = 'zone-row-actions';

    const btnSave = document.createElement('button');
    btnSave.type = 'button';
    btnSave.className = 'btn btn-secondary';
    btnSave.textContent = 'Save';
    btnSave.addEventListener('click', () => {
      const updated = zones.map((item, i) =>
        i === idx ? { ...item, name: nameInput.value.trim() || item.name, step: Number(stepInput.value) } : item
      );
      apiPost('/api/zones', { zones: updated }).then(() => showToast('Zone updated'));
    });

    const btnUp = document.createElement('button');
    btnUp.type = 'button';
    btnUp.className = 'btn btn-secondary';
    btnUp.textContent = '↑';
    btnUp.disabled = idx === 0;
    btnUp.addEventListener('click', () => {
      const copy = [...zones];
      [copy[idx - 1], copy[idx]] = [copy[idx], copy[idx - 1]];
      apiPost('/api/zones', { zones: copy });
    });

    const btnDown = document.createElement('button');
    btnDown.type = 'button';
    btnDown.className = 'btn btn-secondary';
    btnDown.textContent = '↓';
    btnDown.disabled = idx === zones.length - 1;
    btnDown.addEventListener('click', () => {
      const copy = [...zones];
      [copy[idx], copy[idx + 1]] = [copy[idx + 1], copy[idx]];
      apiPost('/api/zones', { zones: copy });
    });

    const btnDel = document.createElement('button');
    btnDel.type = 'button';
    btnDel.className = 'btn btn-secondary';
    btnDel.textContent = '✕';
    btnDel.addEventListener('click', () => {
      const copy = zones.filter((_, i) => i !== idx);
      apiPost('/api/zones', { zones: copy }).then(() => showToast('Zone removed'));
    });

    actions.append(btnSave, btnUp, btnDown, btnDel);
    row.append(nameInput, stepInput, actions);
    listEl.appendChild(row);
  });
}

function populateFormControls(cfg) {
  const setVal = (id, val) => {
    const el = document.getElementById(id);
    if (el && document.activeElement !== el) {
      el.value = val;
    }
  };
  const setChecked = (id, boolVal) => {
    const el = document.getElementById(id);
    if (el) el.checked = Boolean(boolVal);
  };
  const setRadio = (name, val) => {
    const el = document.querySelector(`input[name="${name}"][value="${val}"]`);
    if (el) el.checked = true;
  };

  setVal('cfg-dial-min', cfg.dial_min);
  setVal('cfg-dial-max', cfg.dial_max);
  setVal('cfg-full-sweep', cfg.full_sweep_steps);
  setVal('cfg-homing-steps', cfg.homing_steps);
  setChecked('cfg-invert-direction', cfg.invert_direction);
  setChecked('cfg-auto-dial-min', cfg.auto_move_to_dial_min);

  setRadio('step_mode', cfg.step_mode);
  setVal('cfg-step-delay', cfg.step_delay_ms);
  setVal('cfg-start-delay', cfg.start_delay_ms);
  setVal('cfg-ramp-steps', cfg.ramp_steps);
  setChecked('cfg-ramp-enabled', cfg.ramp_enabled);
  setChecked('cfg-auto-release', cfg.auto_release);

  setVal('cfg-bell-pulse', cfg.bell_pulse_ms);
  setVal('cfg-bell-cooldown', cfg.bell_cooldown_ms);
  setVal('cfg-bell-throttle', cfg.bell_throttle);
  setRadio('bell_polarity', cfg.bell_polarity);
  setRadio('bell_idle_mode', cfg.bell_idle_mode);

  setRadio('move_mode', cfg.move_mode);
  setChecked('toggle-bell-muted', cfg.bell_muted);

  const preview = document.getElementById('config-json-preview');
  if (preview) {
    preview.value = JSON.stringify(cfg, null, 2);
  }
}

function renderState(state, syncForms = false) {
  const prevConfigJson = latestState ? JSON.stringify(latestState.config) : null;
  latestState = state;
  const cfg = state.config || {};

  document.getElementById('val-current-step').textContent = state.current_step;
  document.getElementById('val-target-step').textContent = state.target_step;
  const deg = ((state.current_step / Math.max(1, cfg.full_sweep_steps || 600)) * 315.0).toFixed(1);
  document.getElementById('val-current-angle').textContent = `${deg}°`;
  document.getElementById('val-active-zone').textContent = state.active_zone || '—';
  document.getElementById('val-coils').textContent = state.coils_energized ? 'ENERGIZED' : 'Released';
  document.getElementById('val-bell-count').textContent = state.bell_rings_count;

  const hwBadge = document.getElementById('hw-mode-badge');
  hwBadge.textContent = state.is_mock ? 'MOCK MODE (Off-Pi Fallback)' : 'LIVE I2C HARDWARE (0x60)';

  const mqttBadge = document.getElementById('mqtt-badge');
  const mqttInfo = state.mqtt || {};
  if (mqttBadge) {
    if (mqttInfo.connected) {
      mqttBadge.textContent = `MQTT: ONLINE (${mqttInfo.topic_prefix || 'chadburn/porthole'})`;
      mqttBadge.className = 'badge badge-idle';
    } else if (mqttInfo.started) {
      mqttBadge.textContent = 'MQTT: CONNECTING...';
      mqttBadge.className = 'badge badge-busy';
    } else {
      mqttBadge.textContent = 'MQTT: STANDBY';
      mqttBadge.className = 'badge badge-info';
    }
  }
  const elBroker = document.getElementById('val-mqtt-broker');
  if (elBroker && mqttInfo.broker) elBroker.textContent = mqttInfo.broker;
  const elTopic = document.getElementById('val-mqtt-topic');
  if (elTopic && mqttInfo.topic_prefix) elTopic.textContent = `${mqttInfo.topic_prefix}/set`;
  const elLast = document.getElementById('val-mqtt-last');
  if (elLast) {
    if (mqttInfo.last_message) {
      elLast.textContent = `${mqttInfo.last_message.payload} (${mqttInfo.last_message.timestamp})`;
    } else {
      elLast.textContent = '—';
    }
  }

  const stateBadge = document.getElementById('state-badge');
  stateBadge.textContent = state.state;
  stateBadge.className =
    'badge ' +
    (state.state === 'ESTOPPED'
      ? 'badge-estop'
      : state.state === 'IDLE'
      ? 'badge-idle'
      : 'badge-busy');

  updateDialVisualizer(state);
  renderZoneButtons(cfg.zones || [], state.active_zone);

  const nextConfigJson = JSON.stringify(cfg);
  if (syncForms || prevConfigJson !== nextConfigJson) {
    populateFormControls(cfg);
    renderZoneEditor(cfg.zones || []);
  }
}

async function pollState() {
  try {
    const res = await fetch('/api/state');
    if (res.ok) {
      const data = await res.json();
      renderState(data, !latestState);
    }
  } catch (err) {
    // Ignore transient network errors during poll
  }
}

function bindEvents() {
  document.getElementById('btn-estop').addEventListener('click', () => {
    apiPost('/api/estop').then(() => showToast('Emergency Stop: All coils & solenoid released'));
  });

  document.getElementById('btn-release-coils').addEventListener('click', () => {
    apiPost('/api/release').then(() => showToast('Stepper coils released'));
  });

  document.getElementById('btn-home-sweep').addEventListener('click', () => {
    apiPost('/api/home').then(() => showToast('Homing sweep started'));
  });

  document.getElementById('btn-set-zero').addEventListener('click', () => {
    apiPost('/api/set-zero').then(() => showToast('Current position set as Physical 0'));
  });

  document.getElementById('btn-goto-dial-min').addEventListener('click', () => {
    if (!latestState) return;
    apiPost('/api/move-to-step', { target_step: latestState.config.dial_min, home_first: false });
  });

  document.getElementById('btn-goto-dial-max').addEventListener('click', () => {
    if (!latestState) return;
    apiPost('/api/move-to-step', { target_step: latestState.config.dial_max, home_first: false });
  });

  document.querySelectorAll('.btn-jog').forEach((btn) => {
    btn.addEventListener('click', () => {
      const steps = Number(btn.getAttribute('data-jog'));
      apiPost('/api/jog', { steps });
    });
  });

  document.getElementById('btn-jog-ccw').addEventListener('click', () => {
    const n = Math.abs(Number(document.getElementById('custom-jog-steps').value) || 1);
    apiPost('/api/jog', { steps: -n });
  });

  document.getElementById('btn-jog-cw').addEventListener('click', () => {
    const n = Math.abs(Number(document.getElementById('custom-jog-steps').value) || 1);
    apiPost('/api/jog', { steps: n });
  });

  document.getElementById('btn-ring-bell').addEventListener('click', () => {
    apiPost('/api/bell/ring', {
      pulse_ms: Number(document.getElementById('cfg-bell-pulse').value),
      throttle: Number(document.getElementById('cfg-bell-throttle').value),
      polarity: document.querySelector('input[name="bell_polarity"]:checked')?.value || '+',
      idle_mode: document.querySelector('input[name="bell_idle_mode"]:checked')?.value || 'hiz',
    }).then((res) => {
      if (res.ok) showToast(`Bell rang (${res.effective_pulse_ms} ms)`);
    });
  });

  document.getElementById('btn-run-stress').addEventListener('click', () => {
    const step_a = Number(document.getElementById('stress-step-a').value);
    const step_b = Number(document.getElementById('stress-step-b').value);
    const cycles = Number(document.getElementById('stress-cycles').value);
    apiPost('/api/stress-test', { step_a, step_b, cycles }).then(() =>
      showToast('Back-and-forth stress test started')
    );
  });

  // Immediate radio & switch toggles for move_mode, bell_muted, step_mode, auto_release, invert_direction
  document.querySelectorAll('input[name="move_mode"]').forEach((r) => {
    r.addEventListener('change', () => {
      if (r.checked) apiPost('/api/config', { move_mode: r.value });
    });
  });

  document.getElementById('toggle-bell-muted').addEventListener('change', (e) => {
    apiPost('/api/config', { bell_muted: e.target.checked });
  });

  document.querySelectorAll('input[name="step_mode"]').forEach((r) => {
    r.addEventListener('change', () => {
      if (r.checked) apiPost('/api/config', { step_mode: r.value }).then(() => showToast(`Mode: ${r.value}`));
    });
  });

  document.getElementById('cfg-auto-release').addEventListener('change', (e) => {
    apiPost('/api/config', { auto_release: e.target.checked });
  });

  document.getElementById('cfg-invert-direction').addEventListener('change', (e) => {
    apiPost('/api/config', { invert_direction: e.target.checked });
  });

  document.getElementById('form-calibration').addEventListener('submit', (e) => {
    e.preventDefault();
    apiPost('/api/config', {
      dial_min: Number(document.getElementById('cfg-dial-min').value),
      dial_max: Number(document.getElementById('cfg-dial-max').value),
      full_sweep_steps: Number(document.getElementById('cfg-full-sweep').value),
      homing_steps: Number(document.getElementById('cfg-homing-steps').value),
      invert_direction: document.getElementById('cfg-invert-direction').checked,
      auto_move_to_dial_min: document.getElementById('cfg-auto-dial-min').checked,
    }).then(() => showToast('Calibration settings saved'));
  });

  document.getElementById('form-stepper').addEventListener('submit', (e) => {
    e.preventDefault();
    apiPost('/api/config', {
      step_mode: document.querySelector('input[name="step_mode"]:checked')?.value || 'SINGLE',
      step_delay_ms: Number(document.getElementById('cfg-step-delay').value),
      start_delay_ms: Number(document.getElementById('cfg-start-delay').value),
      ramp_steps: Number(document.getElementById('cfg-ramp-steps').value),
      ramp_enabled: document.getElementById('cfg-ramp-enabled').checked,
      auto_release: document.getElementById('cfg-auto-release').checked,
    }).then(() => showToast('Stepper tuning saved'));
  });

  // Contextual blur validation on pulse duration input
  const bellPulseInput = document.getElementById('cfg-bell-pulse');
  bellPulseInput.addEventListener('input', () => {
    bellPulseInput.setCustomValidity('');
  });
  bellPulseInput.addEventListener('blur', () => {
    const val = Number(bellPulseInput.value);
    if (val > 500) {
      bellPulseInput.setCustomValidity('Pulse duration cannot exceed the 500 ms thermal safety ceiling.');
      bellPulseInput.reportValidity();
    }
  });

  document.getElementById('form-bell').addEventListener('submit', (e) => {
    e.preventDefault();
    apiPost('/api/config', {
      bell_pulse_ms: Number(document.getElementById('cfg-bell-pulse').value),
      bell_cooldown_ms: Number(document.getElementById('cfg-bell-cooldown').value),
      bell_throttle: Number(document.getElementById('cfg-bell-throttle').value),
      bell_polarity: document.querySelector('input[name="bell_polarity"]:checked')?.value || '+',
      bell_idle_mode: document.querySelector('input[name="bell_idle_mode"]:checked')?.value || 'hiz',
    }).then(() => showToast('Bell settings saved'));
  });

  document.getElementById('btn-set-new-zone-current').addEventListener('click', () => {
    if (latestState) {
      document.getElementById('new-zone-step').value = latestState.current_step;
    }
  });

  document.getElementById('form-add-zone').addEventListener('submit', (e) => {
    e.preventDefault();
    if (!latestState) return;
    const name = document.getElementById('new-zone-name').value.trim();
    const step = Number(document.getElementById('new-zone-step').value);
    if (!name) return;
    const zones = [...(latestState.config.zones || []), { name, step }];
    apiPost('/api/zones', { zones }).then(() => {
      document.getElementById('new-zone-name').value = '';
      showToast(`Added zone "${name}"`);
    });
  });

  document.getElementById('btn-copy-config').addEventListener('click', async () => {
    const text = document.getElementById('config-json-preview').value;
    try {
      await navigator.clipboard.writeText(text);
      showToast('Copied config.json to clipboard');
    } catch {
      showToast('Select and copy from textarea');
    }
  });
}

bindEvents();
pollState();
setInterval(pollState, 200);
