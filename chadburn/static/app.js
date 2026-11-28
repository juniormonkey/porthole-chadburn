if (typeof HTMLInputElement !== 'undefined' && !('switch' in HTMLInputElement.prototype)) {
  document.querySelectorAll('input[type="checkbox"][switch]').forEach((el) => {
    el.setAttribute('role', 'switch');
  });
}

let latestState = null;
let toastTimer = null;

function showToast(msg) {
  const el = document.getElementById('toast');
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
  if (data.state) renderState(data.state, false);
  if (!res.ok) showToast(data.error || 'Error');
  return data;
}

function normToAngleDeg(norm) {
  const u = Math.max(0, Math.min(1, norm));
  return -145 + u * 290;
}

function polarToCartesian(cx, cy, r, angleDegFromTop) {
  const rad = ((angleDegFromTop - 90) * Math.PI) / 180.0;
  return {
    x: cx + r * Math.cos(rad),
    y: cy + r * Math.sin(rad),
  };
}

function updateLeverSvg(state) {
  const cx = 160;
  const cy = 160;
  const ang = normToAngleDeg(state.normalized ?? 0.5);
  const pt = polarToCartesian(cx, cy, 118, ang);
  const needle = document.getElementById('lever-needle');
  if (needle) {
    needle.setAttribute('x2', pt.x.toFixed(1));
    needle.setAttribute('y2', pt.y.toFixed(1));
    needle.setAttribute('stroke', state.calibrated ? '#10b981' : '#f59e0b');
  }

  const zones = state.config?.zones || [];
  const ticks = document.getElementById('lever-zone-ticks');
  if (ticks && zones.length > 1) {
    ticks.replaceChildren();
    zones.forEach((z, idx) => {
      const u = idx / (zones.length - 1);
      const a = normToAngleDeg(u);
      const p1 = polarToCartesian(cx, cy, 120, a);
      const p2 = polarToCartesian(cx, cy, 132, a);
      const line = document.createElementNS('http://www.w3.org/2000/svg', 'line');
      line.setAttribute('x1', p1.x.toFixed(1));
      line.setAttribute('y1', p1.y.toFixed(1));
      line.setAttribute('x2', p2.x.toFixed(1));
      line.setAttribute('y2', p2.y.toFixed(1));
      line.setAttribute('stroke', state.current_zone === z.name ? '#f59e0b' : '#93c5fd');
      line.setAttribute('stroke-width', state.current_zone === z.name ? '4' : '2');
      ticks.appendChild(line);
    });
  }
}

function renderZones(zones, activeZone) {
  const container = document.getElementById('zone-pills');
  if (!container) return;
  container.replaceChildren();
  zones.forEach((z, idx) => {
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.className = 'btn btn-zone' + (activeZone === z.name ? ' active-zone' : '');
    const pct = zones.length > 1 ? Math.round((idx / (zones.length - 1)) * 100) : 50;
    btn.textContent = `${z.name} (${pct}%)`;
    btn.addEventListener('click', () => {
      apiPost('/api/mqtt/send-zone', { zone: z.name }).then((r) => {
        if (r.ok) showToast(`Sent "${z.name}" to Porthole`);
      });
    });
    container.appendChild(btn);
  });
}

function populateForm(cfg) {
  const setVal = (id, v) => {
    const el = document.getElementById(id);
    if (el && document.activeElement !== el) el.value = v;
  };
  const setChk = (id, v) => {
    const el = document.getElementById(id);
    if (el) el.checked = Boolean(v);
  };
  const radio = document.querySelector(`input[name="encoder_mode"][value="${cfg.encoder_mode}"]`);
  if (radio) radio.checked = true;

  setVal('cfg-min-span', cfg.min_calibration_span);
  setVal('cfg-cal-settle', cfg.calibration_settle_ms);
  setVal('cfg-mid-tol', cfg.middle_tolerance_fraction);
  setVal('cfg-cmd-settle', cfg.command_settle_ms);
  setVal('cfg-end-tol', cfg.end_threshold_fraction);
  setChk('cfg-two-end', cfg.require_two_end_sweep);
  setChk('cfg-recal-each', cfg.recalibrate_on_each_sweep);
  setChk('cfg-invert', cfg.invert_direction);
  setChk('cfg-3pt', cfg.use_3point_center);
  setChk('cfg-pub-on-cal', cfg.publish_on_calibration_complete);

  const preview = document.getElementById('cfg-json-preview');
  if (preview) preview.value = JSON.stringify(cfg, null, 2);
}

function renderState(state, syncForms = false) {
  const prevCfgStr = latestState ? JSON.stringify(latestState.config) : null;
  latestState = state;
  const cfg = state.config || {};
  const mqtt = state.mqtt || {};

  document.getElementById('val-pos').textContent = state.position;
  document.getElementById('val-bounds').textContent = `${state.cal_min} / ${state.cal_center} / ${state.cal_max}`;
  document.getElementById('val-norm').textContent = `${((state.normalized ?? 0.5) * 100).toFixed(1)}%`;
  document.getElementById('val-zone').textContent = state.current_zone || '—';
  document.getElementById('val-sent-zone').textContent = state.last_published_zone || '—';

  const rem = mqtt.porthole_remote_state;
  document.getElementById('val-porthole-remote').textContent = rem
    ? `${rem.active_zone || '—'} (step ${rem.current_step ?? '?'})`
    : '—';

  document.getElementById('hw-badge').textContent = state.is_mock
    ? 'MOCK ENCODER'
    : `LIVE GPIO (${cfg.pin_a}/${cfg.pin_b})`;

  const mqttBadge = document.getElementById('mqtt-badge');
  mqttBadge.textContent = mqtt.connected ? 'MQTT: ONLINE' : 'MQTT: CONNECTING';
  mqttBadge.className = 'badge ' + (mqtt.connected ? 'badge-ok' : 'badge-busy');

  const calBadge = document.getElementById('cal-badge');
  const banner = document.getElementById('calibration-banner');
  const title = document.getElementById('cal-banner-title');
  const desc = document.getElementById('cal-banner-desc');

  const minSpan = Math.max(1, state.min_calibration_span || 34);
  const activeSpan = state.calibrated && (state.command_stage === 'SWEEPING' || state.command_stage === 'ARMED')
    ? (state.gesture_span ?? 0)
    : state.observed_span;
  const pct = Math.min(100, Math.round((activeSpan / minSpan) * 100));
  document.getElementById('span-progress-bar').style.width = `${pct}%`;
  document.getElementById('span-progress-text').textContent = state.calibrated
    ? `Active Sweep Span: ${state.gesture_span ?? 0} / ${minSpan} counts | Bounds: [${state.cal_min} .. ${state.cal_center} .. ${state.cal_max}] (Recals: ${state.sweep_recalibrations_count ?? 0})`
    : `Observed Span: ${state.observed_span} / ${minSpan} counts (Midpoint ≈ ${state.midpoint})`;

  if (state.calibrated) {
    const cmdStage = state.command_stage || 'IDLE';
    if (cmdStage === 'ARMED') {
      calBadge.textContent = 'ARMED & RECALIBRATED';
      calBadge.className = 'badge badge-info';
      banner.className = 'cal-banner cal-mid';
      title.textContent = `Command ARMED & Recalibrated! Target: ${state.current_zone || '—'}`;
      desc.textContent = `Fresh bounds [${state.cal_min} .. ${state.cal_max}] locked! Move to your intended zone (or leave it at this end) and pause ${(cfg.command_settle_ms || 700) / 1000}s to transmit.`;
    } else if (cmdStage === 'SWEEPING' || cmdStage === 'HALF_ARMED_MIN' || cmdStage === 'HALF_ARMED_MAX') {
      calBadge.textContent = 'SWEEPING ENDS...';
      calBadge.className = 'badge badge-busy';
      banner.className = 'cal-banner cal-pending';
      title.textContent = `Sweeping Ends (${state.gesture_span ?? 0} / ${minSpan} counts)...`;
      desc.textContent = 'Continue sweeping to the opposite physical stop to recalibrate bounds and arm your telegraph order.';
    } else {
      calBadge.textContent = 'CALIBRATED (READY)';
      calBadge.className = 'badge badge-ok';
      banner.className = 'cal-banner cal-ready';
      title.textContent = 'Calibrated & Ready for Order';
      desc.textContent = cfg.require_two_end_sweep
        ? 'To send an order: sweep the lever to both ends first, then rest at your intended destination (for Bring Rum or Take Trash, just sweep to the opposite end and back with no extra move).'
        : 'Direct tracking enabled: moving the lever and pausing transmits the selected zone.';
    }
  } else if (state.calibration_stage === 'AWAITING_MIDDLE') {
    calBadge.textContent = 'MOVE TO MIDDLE';
    calBadge.className = 'badge badge-info';
    banner.className = 'cal-banner cal-mid';
    title.textContent = 'Step 2 of 2: Move Lever to the Middle (Stand By) & Pause';
    desc.textContent = `Full span (${state.observed_span} counts) detected! Park the handle near count ${state.midpoint} (Stand By) for ${(cfg.calibration_settle_ms || 600) / 1000}s to lock calibration.`;
  } else {
    calBadge.textContent = 'SWEEP BOTH ENDS';
    calBadge.className = 'badge badge-busy';
    banner.className = 'cal-banner cal-pending';
    title.textContent = 'Step 1 of 2: Sweep Lever to Both Physical Ends';
    desc.textContent = 'Push the Chadburn handle all the way to both ends, then return to the middle (Stand By).';
  }

  document.getElementById('val-mqtt-broker').textContent = mqtt.broker || 'connecting...';
  document.getElementById('val-porthole-topic').textContent = mqtt.porthole_set_topic || 'chadburn/porthole/set';
  document.getElementById('val-pub-count').textContent = mqtt.published_count ?? 0;

  updateLeverSvg(state);
  renderZones(cfg.zones || [], state.current_zone);

  const nextCfgStr = JSON.stringify(cfg);
  if (syncForms || prevCfgStr !== nextCfgStr) {
    populateForm(cfg);
  }
}

async function pollState() {
  try {
    const res = await fetch('/api/state');
    if (res.ok) {
      const data = await res.json();
      renderState(data, !latestState);
    }
  } catch {
    // ignore transient poll errors
  }
}

function bindEvents() {
  document.getElementById('btn-reset-cal').addEventListener('click', () => {
    apiPost('/api/calibrate/reset').then(() => showToast('Calibration reset — sweep both ends then middle'));
  });
  document.getElementById('btn-set-min').addEventListener('click', () => {
    apiPost('/api/calibrate/point', { point: 'min' }).then(() => showToast('Captured End 1 (Min)'));
  });
  document.getElementById('btn-set-center').addEventListener('click', () => {
    apiPost('/api/calibrate/point', { point: 'center' }).then(() => showToast('Captured Middle (Stand By)'));
  });
  document.getElementById('btn-set-max').addEventListener('click', () => {
    apiPost('/api/calibrate/point', { point: 'max' }).then(() => showToast('Captured End 2 (Max)'));
  });
  document.getElementById('btn-lock-cal').addEventListener('click', () => {
    apiPost('/api/calibrate/lock').then((r) => {
      if (r.ok) showToast('Calibration locked!');
    });
  });

  document.querySelectorAll('input[name="encoder_mode"]').forEach((r) => {
    r.addEventListener('change', () => {
      if (r.checked) apiPost('/api/config', { encoder_mode: r.value });
    });
  });

  document.getElementById('cfg-two-end').addEventListener('change', (e) => {
    apiPost('/api/config', { require_two_end_sweep: e.target.checked });
  });

  document.getElementById('cfg-recal-each').addEventListener('change', (e) => {
    apiPost('/api/config', { recalibrate_on_each_sweep: e.target.checked });
  });

  document.getElementById('cfg-invert').addEventListener('change', (e) => {
    apiPost('/api/config', { invert_direction: e.target.checked }).then(() =>
      showToast('Direction polarity updated')
    );
  });

  document.getElementById('form-tuning').addEventListener('submit', (e) => {
    e.preventDefault();
    apiPost('/api/config', {
      encoder_mode: document.querySelector('input[name="encoder_mode"]:checked')?.value || 'quad_4x',
      min_calibration_span: Number(document.getElementById('cfg-min-span').value),
      calibration_settle_ms: Number(document.getElementById('cfg-cal-settle').value),
      middle_tolerance_fraction: Number(document.getElementById('cfg-mid-tol').value),
      command_settle_ms: Number(document.getElementById('cfg-cmd-settle').value),
      end_threshold_fraction: Number(document.getElementById('cfg-end-tol').value),
      require_two_end_sweep: document.getElementById('cfg-two-end').checked,
      recalibrate_on_each_sweep: document.getElementById('cfg-recal-each').checked,
      invert_direction: document.getElementById('cfg-invert').checked,
      use_3point_center: document.getElementById('cfg-3pt').checked,
      publish_on_calibration_complete: document.getElementById('cfg-pub-on-cal').checked,
    }).then(() => showToast('Chadburn settings saved'));
  });

  document.getElementById('btn-copy-cfg').addEventListener('click', async () => {
    const text = document.getElementById('cfg-json-preview').value;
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
setInterval(pollState, 150);
