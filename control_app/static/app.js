"use strict";

(() => {
  const element = id => document.getElementById(id);
  const client = typeof crypto.randomUUID === "function" ? crypto.randomUUID() : Array.from(crypto.getRandomValues(new Uint8Array(16)), value => value.toString(16).padStart(2, "0")).join("");
  const defaults = {joint: 1, position: 2, orientation: 1, gripper: 20, grip: 340, settle: 0.5};
  const toleranceFields = [
    ["joint", "Joint (deg)", 0.01, 0.01, 20],
    ["position", "XYZ (mm)", 0.01, 0.1, 100],
    ["orientation", "Rotation (deg)", 0.01, 0.01, 20],
    ["gripper", "Gripper (SDK units)", 0, 1, 6800],
    ["grip", "Grip allowance (SDK units)", 0, 1, 6800],
    ["settle", "Settle (s)", 0.1, 0.1, 5]
  ];
  const rowGroups = {joint: [], cartesian: [], gripper: []};
  const quickSlots = [];
  let lastQuickFlow = null;
  let state = null;
  let library = {positions: [], flows: [], errors: []};
  let token = null;
  let acquiring = false;
  let stateReading = false;
  let libraryReading = null;
  let heartbeating = false;
  let pending = 0;
  let initializedTolerances = false;
  let activeJog = null;
  let sequence = [{preset: "home", dwell: 0}, {preset: "home", dwell: 0}];
  let cursor = 1;
  let dragItem = null;
  let noticeUntil = 0;

  function make(tag, className, value) {
    const node = document.createElement(tag);
    if (className) node.className = className;
    if (value !== undefined) node.textContent = value;
    return node;
  }

  function notice(message, persistent = false) {
    const box = element("notice");
    box.textContent = message;
    box.hidden = !message;
    noticeUntil = persistent ? Infinity : Date.now() + 7000;
  }

  async function request(path, body, authenticate = true) {
    const options = {method: body === undefined ? "GET" : "POST", cache: "no-store", headers: {Accept: "application/json"}};
    if (body !== undefined) {
      options.headers["Content-Type"] = "application/json";
      if (authenticate && token) options.headers["X-Control-Token"] = token;
      options.body = JSON.stringify(body);
    }
    let response;
    try {
      response = await fetch(path, options);
    } catch (_) {
      throw new Error("Connection unavailable.");
    }
    const text = await response.text();
    let data;
    try {
      data = text ? JSON.parse(text) : {};
    } catch (_) {
      throw new Error("Invalid server response.");
    }
    if (!response.ok) {
      const detail = typeof data.error === "string" ? data.error : data.error?.message;
      const error = new Error(detail || data.message || "Request failed.");
      error.status = response.status;
      error.details = data;
      throw error;
    }
    return data;
  }

  async function mutate(path, body) {
    if (!token) throw new Error("Control session unavailable.");
    pending += 1;
    updateAvailability();
    try {
      return await request(path, {client, ...body});
    } finally {
      pending -= 1;
      updateAvailability();
    }
  }

  function run(operation) {
    return Promise.resolve().then(operation).catch(error => notice(error.message));
  }

  function sendMotion(body) {
    return mutate("/api/motion", body);
  }

  async function acquireSession() {
    if (acquiring || token) return;
    acquiring = true;
    try {
      const result = await request("/api/session", {client}, false);
      token = result.token;
      if (!token) throw new Error("Control session unavailable.");
      updateAvailability();
    } catch (error) {
      notice(error.message);
    } finally {
      acquiring = false;
    }
  }

  async function heartbeat() {
    if (!token || heartbeating) return;
    heartbeating = true;
    try {
      await request("/api/heartbeat", {client});
    } catch (error) {
      if (error.status === 401 || error.status === 403) {
        token = null;
        updateAvailability();
      }
      if (activeJog) void endJog();
    } finally {
      heartbeating = false;
    }
  }

  function finite(input, minimum = -Infinity, maximum = Infinity) {
    const value = Number(input.value);
    if (input.value.trim() === "" || !Number.isFinite(value) || value < minimum || value > maximum) {
      input.setCustomValidity("Enter a valid number.");
      input.reportValidity();
      input.setCustomValidity("");
      throw new Error("Enter a valid number.");
    }
    return value;
  }

  function englishName(input) {
    const value = input.value.trim();
    if (!/^[A-Za-z][A-Za-z0-9 _-]{0,63}$/.test(value)) {
      input.setCustomValidity("Use an English name with letters, numbers, spaces, underscores or hyphens.");
      input.reportValidity();
      input.setCustomValidity("");
      throw new Error("Invalid name.");
    }
    return value;
  }

  function createToleranceInputs(container, values, onChange, prefix) {
    container.replaceChildren();
    for (const [key, label, minimum, step, maximum] of toleranceFields) {
      const field = make("div", "field");
      const input = make("input");
      input.type = "number";
      input.id = `${prefix}-${key}`;
      input.dataset.tolerance = key;
      input.min = String(minimum);
      input.max = String(maximum);
      input.step = String(step);
      input.value = String(values[key] ?? defaults[key]);
      input.required = true;
      const caption = make("label", "", label);
      caption.htmlFor = input.id;
      input.addEventListener("input", () => {
        if (onChange && input.value.trim() && Number.isFinite(Number(input.value)) && Number(input.value) >= minimum && Number(input.value) <= maximum) onChange(key, Number(input.value));
      });
      field.append(caption, input);
      container.append(field);
    }
  }

  function tolerances() {
    const values = {};
    for (const [key, , minimum, , maximum] of toleranceFields) values[key] = finite(element(`global-${key}`), minimum, maximum);
    return values;
  }

  function cap(group, index) {
    const source = state?.limits?.[group]?.[index];
    const value = typeof source === "number" ? source : source?.max;
    return Number.isFinite(value) && value > 0 ? value : null;
  }

  function axisDescription(group, index) {
    if (group === "joint") return {name: `J${index + 1}`, unit: "deg", speedUnit: "deg/s", step: 0.1};
    if (group === "gripper") return {name: index === 0 ? "Pair" : "Single", unit: "SDK units", speedUnit: "SDK units/s", step: 1};
    return {name: ["X", "Y", "Z", "Phi", "Psi", "Theta"][index], unit: index < 3 ? "mm" : "deg", speedUnit: index < 3 ? "mm/s" : "deg/s", step: 0.1};
  }

  function createRows(group, count) {
    const body = element(`${group}-rows`);
    body.replaceChildren();
    rowGroups[group] = [];
    for (let axis = 0; axis < count; axis += 1) {
      const description = axisDescription(group, axis);
      const row = make("tr");
      const name = make("td", "axis-name", description.name);
      const position = make("span", "", "—");
      const velocity = make("span", "", "—");
      const positionCell = make("td", "readout");
      const velocityCell = make("td", "readout");
      positionCell.append(position);
      velocityCell.append(velocity);
      if (group === "cartesian") {
        positionCell.append(make("span", "unit", description.unit));
        velocityCell.append(make("span", "unit", description.speedUnit));
      }
      const jogCell = make("td");
      const pair = make("div", "jog-pair");
      const negative = make("button", "jog", group === "gripper" ? "Open" : "−");
      const positive = make("button", "jog", group === "gripper" ? "Close" : "+");
      for (const [button, direction] of [[negative, -1], [positive, 1]]) {
        button.type = "button";
        button.setAttribute("aria-label", `${description.name} ${direction < 0 ? "negative" : "positive"}`);
        bindJog(button, group, axis, direction);
      }
      pair.append(negative, positive);
      jogCell.append(pair);
      const speed = make("input");
      speed.type = "number";
      speed.step = "any";
      speed.min = group === "gripper" ? "1" : group === "cartesian" && axis < 3 ? "0.1" : "0.01";
      speed.required = true;
      speed.setAttribute("aria-label", `${description.name} speed in ${description.speedUnit}`);
      speed.addEventListener("input", () => { speed.dataset.dirty = "true"; });
      const target = make("input");
      target.type = "number";
      target.step = String(description.step);
      target.required = true;
      target.setAttribute("aria-label", `${description.name} target in ${description.unit}`);
      const speedCell = make("td");
      const targetCell = make("td");
      const speedField = make("div", "number-field");
      const targetField = make("div", "number-field");
      speedField.append(speed);
      targetField.append(target);
      if (group === "cartesian") {
        speedField.append(make("span", "unit", description.speedUnit));
        targetField.append(make("span", "unit", description.unit));
      }
      speedCell.append(speedField);
      targetCell.append(targetField);
      const actionCell = make("td");
      const move = make("button", "motion-button", "Move");
      move.type = "button";
      move.addEventListener("click", () => run(() => moveGroup(group, axis)));
      target.addEventListener("keydown", event => {
        if (event.key === "Enter" && !move.disabled) void run(() => moveGroup(group, axis));
      });
      actionCell.append(move);
      row.append(name, positionCell, velocityCell, jogCell, speedCell, targetCell, actionCell);
      body.append(row);
      rowGroups[group].push({row, position, velocity, negative, positive, speed, target, move});
    }
  }

  function format(value, digits = 3) {
    return Number.isFinite(value) ? value.toFixed(digits) : "—";
  }

  function updateRows() {
    const snapshot = state?.snapshot;
    const count = snapshot?.joints?.length || state?.joint_count || state?.limits?.joint?.length || 6;
    if (rowGroups.joint.length !== count) createRows("joint", count);
    if (rowGroups.cartesian.length !== 6) createRows("cartesian", 6);
    if (rowGroups.gripper.length !== 2) createRows("gripper", 2);
    for (const group of Object.keys(rowGroups)) {
      const coordinates = snapshot?.[group === "joint" ? "joints" : group];
      const velocities = snapshot?.[group === "joint" ? "joint_velocity" : `${group}_velocity`];
      rowGroups[group].forEach((row, index) => {
        row.position.textContent = format(coordinates?.[index], group === "gripper" ? 1 : 3);
        row.velocity.textContent = format(velocities?.[index], group === "gripper" ? 1 : 3);
        const maximum = cap(group, index);
        if (maximum !== null) {
          row.speed.max = String(maximum);
          if (!row.speed.dataset.initialized || (!row.speed.dataset.dirty && row.speed.dataset.cap !== String(maximum)) || Number(row.speed.value) > maximum) {
            row.speed.value = String(maximum);
            row.speed.dataset.initialized = "true";
          }
          row.speed.dataset.cap = String(maximum);
        }
        if (!row.target.dataset.initialized && Number.isFinite(coordinates?.[index])) {
          row.target.value = String(Number(coordinates[index].toFixed(3)));
          row.target.dataset.initialized = "true";
        }
      });
    }
  }

  function updateAvailability() {
    const canMove = Boolean(token && state?.connected && state?.ready && !state?.busy && pending === 0 && !activeJog);
    const jointMode = [1, 2].includes(state?.snapshot?.quick_status?.ControlActiveModule);
    for (const button of document.querySelectorAll(".motion-button")) button.disabled = !canMove;
    for (const rows of Object.values(rowGroups)) for (const row of rows) {
      row.negative.disabled = !canMove && activeJog?.button !== row.negative;
      row.positive.disabled = !canMove && activeJog?.button !== row.positive;
    }
    element("frame").disabled = !canMove;
    element("home").disabled = !token || !state?.connected;
    element("retract").disabled = !token || !state?.connected;
    element("capture").disabled = !token || !state?.connected || state?.busy || pending > 0 || Boolean(activeJog);
    element("stop").disabled = !token;
    element("joystick-cartesian").disabled = !canMove || !jointMode || Boolean(state?.snapshot?.joystick);
    element("position-load").disabled = !element("position-list").value;
    element("position-execute").disabled = !canMove || !element("position-list").value;
    element("sequence-play").disabled = !canMove || sequence.length === 0 || sequence.some(step => step.position && !library.positions.some(item => sameName(item.name, step.position)));
    element("flow-load").disabled = !element("flow-list").value;
    element("flow-save").disabled = !token || pending > 0 || Boolean(state?.busy);
    for (const control of element("data-view").querySelectorAll("input, .data-action")) control.disabled = !token || pending > 0 || Boolean(state?.busy) || Boolean(activeJog);
    element("data-refresh").disabled = Boolean(libraryReading);
    quickSlots.forEach(slot => { slot.play.disabled = !canMove || !slot.select.value; });
    const repeat = element("quick-repeat");
    repeat.disabled = !canMove || !lastQuickFlow || !library.flows.some(item => sameName(item.name, lastQuickFlow));
    repeat.title = lastQuickFlow ? `Repeat ${lastQuickFlow}.` : "Play a Quick Action first.";
    repeat.setAttribute("aria-label", lastQuickFlow ? `Repeat last Quick Action: ${lastQuickFlow}` : "Repeat last Quick Action");
  }

  async function moveGroup(group, axis = null) {
    const rows = rowGroups[group];
    const targets = rows.map(row => finite(row.target, Number(row.target.min || -Infinity), Number(row.target.max || Infinity)));
    const speeds = rows.map((row, index) => finite(row.speed, Number(row.speed.min), cap(group, index) ?? Infinity));
    await sendMotion({action: "move", group, axis, targets, speeds, tolerances: tolerances()});
  }

  function bindJog(button, group, axis, direction) {
    button.addEventListener("pointerdown", event => {
      if (event.button !== 0 || button.disabled || activeJog) return;
      event.preventDefault();
      button.setPointerCapture(event.pointerId);
      let speed;
      try {
        const input = rowGroups[group][axis].speed;
        speed = finite(input, Number(input.min), cap(group, axis) ?? Infinity);
      } catch (error) {
        notice(error.message);
        return;
      }
      const jog = {button, pointer: event.pointerId, id: typeof crypto.randomUUID === "function" ? crypto.randomUUID() : `${client}-${Date.now()}`, started: false, released: false, timer: null, keeping: false};
      activeJog = jog;
      button.classList.add("held");
      updateAvailability();
      jog.start = sendMotion({action: "jog", group, axis, direction, speed, jog_id: jog.id}).then(() => {
        jog.started = true;
        if (jog.released) return request("/api/motion", {client, action: "jog_release", jog_id: jog.id});
        jog.timer = setInterval(async () => {
          if (jog.released || jog.keeping) return;
          jog.keeping = true;
          try {
            await request("/api/motion", {client, action: "jog_keepalive", jog_id: jog.id});
          } catch (error) {
            notice(error.message);
            void endJog();
          } finally {
            jog.keeping = false;
          }
        }, 100);
      }).catch(error => {
        notice(error.message);
        if (activeJog === jog) void endJog();
      });
    });
    for (const name of ["pointerup", "pointercancel", "lostpointercapture"]) button.addEventListener(name, event => {
      if (activeJog?.button === button && activeJog.pointer === event.pointerId) void endJog();
    });
    button.addEventListener("contextmenu", event => event.preventDefault());
  }

  async function endJog() {
    const jog = activeJog;
    if (!jog || jog.released) return;
    jog.released = true;
    clearInterval(jog.timer);
    jog.button.classList.remove("held");
    activeJog = null;
    if (jog.button.hasPointerCapture(jog.pointer)) jog.button.releasePointerCapture(jog.pointer);
    updateAvailability();
    if (!jog.started) {
      await jog.start;
      return;
    }
    if (jog.started) {
      try {
        await request("/api/motion", {client, action: "jog_release", jog_id: jog.id});
      } catch (error) {
        notice(error.message);
      }
    }
  }

  async function stop() {
    await endJog();
    await sendMotion({action: "stop"});
  }

  async function returnPreset(name) {
    await endJog();
    await sendMotion({action: name, tolerances: tolerances()});
  }

  async function readState() {
    if (stateReading) return;
    stateReading = true;
    try {
      state = await request("/api/state");
      element("status").textContent = state.status || (state.busy ? "Moving" : state.ready ? "Ready" : state.connected ? "Waiting" : "Disconnected");
      element("message").textContent = state.message || (typeof state.error === "string" ? state.error : state.error?.message) || "";
      const module = state.snapshot?.quick_status?.ControlActiveModule;
      const mode = [1, 2].includes(module) ? "Joint" : [3, 4].includes(module) ? "Cartesian XYZ" : "Unknown";
      const physicalJoystick = !state.busy && [0, 1].includes(state.snapshot?.controller);
      element("control-mode").textContent = state.connected ? `${physicalJoystick ? "Joystick" : "Robot"} mode: ${mode}` : "";
      const warning = element("robot-warning");
      const warnings = [];
      if (state.warning) warnings.push(`Robot warning: ${state.warning}.`);
      if (physicalJoystick && mode === "Joint") warnings.push("Physical joystick is in Joint mode. Use Joystick XYZ to restore Cartesian control.");
      warning.textContent = warnings.join(" ");
      warning.hidden = warnings.length === 0;
      const identity = state.identity || state.snapshot || {};
      element("robot-model").textContent = identity.model || (state.connected ? "Kinova" : "Unknown robot");
      element("robot-serial").textContent = identity.serial || "";
      const progress = state.motion;
      element("motion-progress").textContent = progress?.total ? `${progress.kind || "Sequence"} ${progress.step ?? 0} / ${progress.total}` : "";
      if (document.activeElement !== element("frame")) element("frame").value = state.reference || "native";
      if (!initializedTolerances && state.tolerances) {
        for (const [key] of toleranceFields) if (Number.isFinite(state.tolerances[key])) element(`global-${key}`).value = String(state.tolerances[key]);
        initializedTolerances = true;
      }
      updateRows();
      updateAvailability();
      if (Date.now() > noticeUntil) element("notice").hidden = true;
    } catch (error) {
      if (state) state = {...state, connected: false, ready: false};
      element("status").textContent = "Disconnected";
      element("message").textContent = error.message;
      updateAvailability();
    } finally {
      stateReading = false;
    }
  }

  function updateOptions(select, items, placeholder) {
    const signature = JSON.stringify(items.map(item => [item.name, item.file]));
    if (select.dataset.signature === signature) return;
    const selected = select.value;
    const options = [make("option", "", placeholder)];
    options[0].value = "";
    for (const item of items) {
      const option = make("option", "", item.name);
      option.value = item.name;
      options.push(option);
    }
    select.replaceChildren(...options);
    if (items.some(item => item.name === selected)) select.value = selected;
    select.dataset.signature = signature;
  }

  async function readLibrary(refresh = false) {
    if (libraryReading) {
      if (!refresh) return libraryReading;
      await libraryReading;
      return readLibrary();
    }
    libraryReading = request("/api/library").then(result => {
      const previous = JSON.stringify(library.positions.map(item => item.name));
      library = {...result, positions: result.positions || [], flows: result.flows || []};
      const issues = (library.errors || []).map(issue => typeof issue === "string" ? issue : issue.message || "Invalid storage file.");
      element("library-errors").textContent = issues.join(" | ");
      element("library-errors").hidden = issues.length === 0;
      updateOptions(element("position-list"), library.positions, "Select position");
      updateOptions(element("flow-list"), library.flows, "Select sequence");
      quickSlots.forEach(slot => updateOptions(slot.select, library.flows, "Select sequence"));
      renderPalette();
      renderData();
      if (previous !== JSON.stringify(library.positions.map(item => item.name))) renderFlow();
      updateAvailability();
    }).catch(error => {
      if (state?.connected) notice(error.message);
    }).finally(() => {
      libraryReading = null;
      updateAvailability();
    });
    updateAvailability();
    return libraryReading;
  }

  function sameName(first, second) {
    return String(first).toLowerCase() === String(second).toLowerCase();
  }

  function renderData() {
    for (const kind of ["positions", "flows"]) {
      const body = element(`data-${kind}`);
      const signature = JSON.stringify(library[kind].map(item => [item.name, item.file]));
      if (body.dataset.signature === signature) continue;
      body.dataset.signature = signature;
      body.replaceChildren();
      if (!library[kind].length) {
        const row = make("tr");
        const cell = make("td", "empty-label", kind === "positions" ? "No positions" : "No sequences");
        cell.colSpan = 3;
        row.append(cell);
        body.append(row);
      }
      for (const item of library[kind]) {
        const row = make("tr");
        const input = make("input");
        input.type = "text";
        input.value = item.name;
        input.maxLength = 64;
        input.autocomplete = "off";
        input.pattern = "[A-Za-z][A-Za-z0-9 _-]{0,63}";
        input.setAttribute("aria-label", `New name for ${item.name}`);
        const nameCell = make("td");
        nameCell.append(input);
        const actionsCell = make("td");
        const actions = make("div", "data-actions");
        const rename = make("button", "data-action", "Rename");
        rename.type = "button";
        rename.setAttribute("aria-label", `Rename ${item.name}`);
        const remove = make("button", "data-action", "Delete");
        remove.type = "button";
        remove.setAttribute("aria-label", `Delete ${item.name}`);
        rename.addEventListener("click", () => run(() => renameFile(kind, item.name, englishName(input))));
        input.addEventListener("keydown", event => {
          if (event.key === "Enter" && !rename.disabled) {
            event.preventDefault();
            void run(() => renameFile(kind, item.name, englishName(input)));
          }
        });
        remove.addEventListener("click", () => run(() => deleteFile(kind, item.name)));
        actions.append(rename, remove);
        actionsCell.append(actions);
        row.append(make("td", "", item.name), nameCell, actionsCell);
        body.append(row);
      }
    }
    updateAvailability();
  }

  async function renameFile(kind, oldName, newName) {
    if (oldName === newName) return;
    const selects = kind === "positions" ? [element("position-list")] : [element("flow-list"), ...quickSlots.map(slot => slot.select)];
    const selected = selects.map(select => select.value);
    let result;
    try {
      result = await mutate("/api/library/rename", {kind, name: oldName, new_name: newName});
    } catch (error) {
      if (error.status !== 409 || !error.details?.exists) throw error;
      const references = error.details.references || [];
      const affected = references.length ? `\nAffected sequences: ${references.join(", ")}.` : "";
      if (!window.confirm(`Overwrite ${newName}?${affected}`)) return;
      result = await mutate("/api/library/rename", {kind, name: oldName, new_name: newName, overwrite: true});
    }
    const previous = result.previous_name || oldName;
    const renamed = result.name || newName;
    if (kind === "positions") {
      for (const step of sequence) if (step.position && sameName(step.position, previous)) step.position = renamed;
      if (sameName(element("position-name").value, previous)) element("position-name").value = renamed;
    } else {
      if (sameName(element("flow-name").value, previous)) element("flow-name").value = renamed;
      if (lastQuickFlow && sameName(lastQuickFlow, previous)) lastQuickFlow = renamed;
    }
    await readLibrary(true);
    selects.forEach((select, index) => { if (sameName(selected[index], previous) || sameName(selected[index], renamed)) select.value = renamed; });
    renderFlow();
    notice(`Renamed ${previous} to ${renamed}.`);
    updateAvailability();
  }

  async function deleteFile(kind, name) {
    const label = kind === "positions" ? "position" : "sequence";
    if (!window.confirm(`Delete ${label} ${name}?`)) return;
    let result;
    try {
      result = await mutate("/api/library/delete", {kind, name});
    } catch (error) {
      if (error.status !== 409 || !error.details?.requires_confirmation) throw error;
      const references = error.details.references || [];
      if (!window.confirm(`Delete position ${name}?\nSequences cannot run until repaired: ${references.join(", ")}.`)) return;
      result = await mutate("/api/library/delete", {kind, name, force: true});
    }
    const deleted = result.name || name;
    if (kind === "positions" && sameName(element("position-name").value, deleted)) element("position-name").value = "";
    if (kind === "flows" && sameName(element("flow-name").value, deleted)) element("flow-name").value = "";
    if (kind === "flows" && lastQuickFlow && sameName(lastQuickFlow, deleted)) lastQuickFlow = null;
    await readLibrary(true);
    renderFlow();
    notice(`Deleted ${deleted}.`);
    updateAvailability();
  }

  async function saveFile(path, body) {
    try {
      await mutate(path, {...body, overwrite: false});
    } catch (error) {
      if (error.status !== 409) throw error;
      if (!window.confirm(`Overwrite ${body.name}?`)) return;
      await mutate(path, {...body, overwrite: true});
    }
    notice(`Saved ${body.name}.`);
    await readLibrary();
  }

  async function loadPosition() {
    const name = element("position-list").value;
    if (!name) return;
    const position = await request(`/api/positions/${encodeURIComponent(name)}`);
    for (const group of Object.keys(rowGroups)) {
      const values = position[group === "joint" ? "joints" : group];
      rowGroups[group].forEach((row, index) => {
        if (Number.isFinite(values?.[index])) {
          row.target.value = String(Number(values[index].toFixed(3)));
          row.target.dataset.initialized = "true";
        }
      });
    }
    element("position-name").value = position.name || name;
    element("position-motion").value = position.motion || "joint";
    notice(`Loaded ${name}.`);
  }

  function freshStep(name) {
    return {position: name, motion: "joint", order: "sequential", timing: "speed", speed: 100, duration: 3, dwell: 0, tolerances: tolerances()};
  }

  function insertStep(step, index = cursor) {
    const destination = Math.max(0, Math.min(index, sequence.length));
    sequence.splice(destination, 0, step);
    cursor = destination + 1;
    renderFlow();
  }

  function insertPosition(name, index = cursor) {
    if (!library.positions.some(position => position.name === name)) return;
    insertStep(freshStep(name), index);
  }

  function insertPreset(preset, index = cursor) {
    if (!['home', 'retract'].includes(preset)) return;
    insertStep({preset, dwell: 0}, index);
  }

  function setDrag(event, value) {
    dragItem = value;
    event.dataTransfer.effectAllowed = "move";
    event.dataTransfer.setData("application/x-kinova-step", JSON.stringify(value));
    event.dataTransfer.setData("text/plain", value.name || value.kind);
  }

  function renderPalette() {
    const palette = element("position-palette");
    const signature = JSON.stringify(library.positions.map(item => item.name));
    if (palette.dataset.signature === signature) return;
    palette.dataset.signature = signature;
    palette.replaceChildren();
    const entries = [{preset: 'home', name: 'Home'}, {preset: 'retract', name: 'Retract'}, ...library.positions];
    for (const position of entries) {
      const card = make("div", "palette-item");
      card.draggable = true;
      if (position.preset) card.dataset.preset = position.preset;
      else card.dataset.position = position.name;
      card.append(make("span", "", position.name));
      const add = make("button", "", "+");
      add.type = "button";
      add.setAttribute("aria-label", `Add ${position.name}`);
      add.addEventListener("click", () => run(() => position.preset ? insertPreset(position.preset) : insertPosition(position.name)));
      card.append(add);
      card.addEventListener("dragstart", event => setDrag(event, position.preset ? {kind: "preset", preset: position.preset, name: position.name} : {kind: "position", name: position.name}));
      card.addEventListener("dragend", () => { dragItem = null; });
      palette.append(card);
    }
  }

  function dropAt(event, index) {
    event.preventDefault();
    event.stopPropagation();
    let item = dragItem;
    if (!item) {
      try {
        item = JSON.parse(event.dataTransfer.getData("application/x-kinova-step"));
      } catch (_) {
        return;
      }
    }
    if (item.kind === "cursor") {
      cursor = Math.max(0, Math.min(index, sequence.length));
    } else if (item.kind === "preset") {
      insertPreset(item.preset, index);
      dragItem = null;
      return;
    } else if (item.kind === "position") {
      void run(() => insertPosition(item.name, index));
      dragItem = null;
      return;
    } else if (item.kind === "step" && Number.isInteger(item.index) && item.index >= 0 && item.index < sequence.length) {
      const [step] = sequence.splice(item.index, 1);
      const destination = Math.max(0, Math.min(item.index < index ? index - 1 : index, sequence.length));
      sequence.splice(destination, 0, step);
      cursor = destination + 1;
    }
    dragItem = null;
    renderFlow();
  }

  function dropZone(node, index) {
    node.addEventListener("dragover", event => {
      if (!dragItem && !event.dataTransfer.types.includes("application/x-kinova-step")) return;
      event.preventDefault();
      event.dataTransfer.dropEffect = "move";
      node.classList.add("drag-over");
    });
    node.addEventListener("dragleave", () => node.classList.remove("drag-over"));
    node.addEventListener("drop", event => dropAt(event, index));
  }

  function field(label, control) {
    const wrapper = make("div", "field");
    const caption = make("label", "", label);
    wrapper.append(caption, control);
    return wrapper;
  }

  function selectField(options, value, onChange) {
    const select = make("select");
    for (const [key, label] of options) {
      const option = make("option", "", label);
      option.value = key;
      select.append(option);
    }
    select.value = value;
    select.addEventListener("change", () => onChange(select.value));
    return select;
  }

  function numericField(value, minimum, step, onChange, maximum) {
    const input = make("input");
    input.type = "number";
    input.min = String(minimum);
    input.step = String(step);
    if (maximum !== undefined) input.max = String(maximum);
    input.value = String(value);
    input.required = true;
    input.addEventListener("input", () => {
      if (input.value.trim() && Number.isFinite(Number(input.value)) && Number(input.value) >= minimum && (maximum === undefined || Number(input.value) <= maximum)) onChange(Number(input.value));
    });
    return input;
  }

  function renderBlock(step, index) {
    const block = make("div", step.preset ? "flow-block preset-block" : "flow-block");
    block.dataset.index = String(index);
    const missing = step.position && !library.positions.some(item => sameName(item.name, step.position));
    const label = step.preset ? step.preset === 'home' ? 'Home' : 'Retract' : missing ? `Missing: ${step.position}` : step.position;
    const heading = make("div", "block-heading");
    const handle = make("span", "block-handle", "⋮⋮");
    handle.draggable = true;
    handle.tabIndex = 0;
    handle.setAttribute("aria-label", `Move ${label}`);
    handle.addEventListener("dragstart", event => setDrag(event, {kind: "step", index}));
    handle.addEventListener("dragend", () => { dragItem = null; });
    handle.addEventListener("keydown", event => {
      const destination = event.key === "ArrowUp" ? index - 1 : event.key === "ArrowDown" ? index + 1 : index;
      if (destination !== index && destination >= 0 && destination < sequence.length) {
        event.preventDefault();
        const [item] = sequence.splice(index, 1);
        sequence.splice(destination, 0, item);
        cursor = destination + 1;
        renderFlow();
      }
    });
    const remove = make("button", "block-remove", "Remove");
    remove.type = "button";
    remove.addEventListener("click", () => {
      sequence.splice(index, 1);
      if (cursor > index) cursor -= 1;
      cursor = Math.max(0, Math.min(cursor, sequence.length));
      renderFlow();
    });
    heading.append(handle, make("span", "block-name", label), remove);
    if (step.preset) {
      const controls = make("div", "preset-fields");
      controls.append(field("Preset", selectField([["home", "Home"], ["retract", "Retract"]], step.preset, value => { step.preset = value; renderFlow(); })));
      controls.append(field("Dwell (s)", numericField(step.dwell ?? 0, 0, 0.1, value => { step.dwell = value; }, 86400)));
      block.append(heading, controls);
      return block;
    }
    const controls = make("div", "block-fields");
    const motion = selectField([["joint", "Joint angles"], ["cartesian", "Cartesian (XYZ + orientation)"]], step.motion || "joint", value => { step.motion = value; });
    motion.title = "Cartesian moves in Cartesian space using XYZ and orientation; Joint moves in joint space using joint angles. The arm follows different paths.";
    controls.append(field("Motion", motion));
    controls.append(field("Order", selectField([["sequential", "Arm then gripper"], ["simultaneous", "Arm and gripper together"]], step.order, value => { step.order = value; })));
    const timing = make("div", "timing-fields");
    const timingMode = selectField([["speed", "Speed"], ["duration", "Time"]], step.timing, value => {
      step.timing = value;
      renderFlow();
    });
    const timingValue = numericField(step.timing === "duration" ? step.duration : step.speed, step.timing === "duration" ? 0.01 : 0.1, step.timing === "duration" ? 0.1 : 1, value => {
      step[step.timing === "duration" ? "duration" : "speed"] = value;
    }, step.timing === "duration" ? 86400 : 100);
    timingMode.setAttribute("aria-label", "Motion timing");
    timingValue.setAttribute("aria-label", step.timing === "duration" ? "Travel time in seconds" : "Speed percent");
    timing.append(timingMode, timingValue);
    controls.append(field(step.timing === "duration" ? "Time (s)" : "Speed (%)", timing));
    controls.append(field("Dwell (s)", numericField(step.dwell, 0, 0.1, value => { step.dwell = value; }, 86400)));
    const details = make("details", "block-tolerances");
    details.append(make("summary", "", "Tolerances"));
    const toleranceGrid = make("div", "tolerance-grid");
    createToleranceInputs(toleranceGrid, step.tolerances, (key, value) => { step.tolerances[key] = value; }, `block-${index}`);
    details.append(toleranceGrid);
    block.append(heading, controls, details);
    return block;
  }

  function renderFlow() {
    const editor = element("flow-editor");
    editor.replaceChildren();
    cursor = Math.max(0, Math.min(cursor, sequence.length));
    for (let index = 0; index <= sequence.length; index += 1) {
        if (index === cursor) {
          const marker = make("div", "insertion-cursor");
          marker.dataset.boundary = String(index);
          marker.draggable = true;
          marker.tabIndex = 0;
          marker.append(make("span", "", "Insertion cursor"));
          for (const [label, direction] of [["↑", -1], ["↓", 1]]) {
            const button = make("button", "", label);
            button.type = "button";
            button.setAttribute("aria-label", direction < 0 ? "Cursor up" : "Cursor down");
            button.disabled = direction < 0 ? cursor === 0 : cursor === sequence.length;
            button.addEventListener("click", () => { cursor += direction; renderFlow(); });
            marker.append(button);
          }
          marker.addEventListener("dragstart", event => setDrag(event, {kind: "cursor"}));
          marker.addEventListener("dragend", () => { dragItem = null; });
          marker.addEventListener("keydown", event => {
            const direction = event.key === "ArrowUp" ? -1 : event.key === "ArrowDown" ? 1 : 0;
            if (direction) { event.preventDefault(); cursor += direction; renderFlow(); }
          });
          dropZone(marker, index);
          editor.append(marker);
        } else {
          const slot = make("div", "drop-slot");
          slot.dataset.boundary = String(index);
          dropZone(slot, index);
          editor.append(slot);
        }
      if (index === sequence.length) continue;
      const block = renderBlock(sequence[index], index);
      block.addEventListener("dragover", event => {
        if (!dragItem) return;
        event.preventDefault();
      });
      block.addEventListener("drop", event => dropAt(event, index));
      editor.append(block);
    }
    updateAvailability();
  }

  function validatedSteps() {
    for (const input of element("flow-editor").querySelectorAll("input")) finite(input, Number(input.min || -Infinity), Number(input.max || Infinity));
    return sequence.map(step => step.preset ? {preset: step.preset, dwell: step.dwell ?? 0} : {
      position: step.position, motion: step.motion || "joint", order: step.order,
      timing: step.timing, speed: step.speed, duration: step.duration,
      dwell: step.dwell, tolerances: {...step.tolerances}
    });
  }

  async function loadFlow() {
    const name = element("flow-list").value;
    if (!name) return;
    const flow = await request(`/api/flows/${encodeURIComponent(name)}`);
    const steps = (flow.steps || []).map(step => step.preset ? {preset: step.preset, dwell: step.dwell ?? 0} : ({
      ...step, motion: step.motion || "joint", order: step.order || "sequential", timing: step.timing || "speed",
      speed: step.speed ?? 100, duration: step.duration ?? 3, dwell: step.dwell ?? 0,
      tolerances: {...defaults, ...step.tolerances}
    }));
    sequence = steps;
    cursor = Math.min(1, sequence.length);
    element("flow-name").value = flow.name || name;
    renderFlow();
    notice(`Loaded ${name}.`);
  }

  async function playQuickFlow(name) {
    if (!name) return;
    await sendMotion({action: "flow", name});
    lastQuickFlow = name;
    updateAvailability();
  }

  function createQuickSlots() {
    for (let index = 0; index < 4; index += 1) {
      const card = make("div", "quick-slot");
      const label = make("label", "", `Slot ${index + 1}`);
      const select = make("select");
      select.id = `quick-slot-${index}`;
      label.htmlFor = select.id;
      const option = make("option", "", "Select sequence");
      option.value = "";
      select.append(option);
      const play = make("button", "motion-button", "Play");
      play.type = "button";
      play.addEventListener("click", () => run(() => playQuickFlow(select.value)));
      select.addEventListener("change", updateAvailability);
      card.append(label, select, play);
      element("quick-slots").append(card);
      quickSlots.push({select, play});
    }
  }

  function showView(view) {
    void endJog();
    element("control-view").hidden = view !== "control";
    element("sequence-view").hidden = view !== "sequence";
    element("data-view").hidden = view !== "data";
    for (const key of ["control", "sequence", "data"]) {
      element(`${key}-tab`).classList.toggle("selected", key === view);
      element(`${key}-tab`).setAttribute("aria-selected", String(key === view));
    }
    if (view === "data") void readLibrary(true);
  }

  createToleranceInputs(element("global-tolerances"), defaults, null, "global");
  createRows("joint", 6);
  createRows("cartesian", 6);
  createRows("gripper", 2);
  createQuickSlots();
  renderFlow();
  updateAvailability();
  element("control-tab").addEventListener("click", () => showView("control"));
  element("sequence-tab").addEventListener("click", () => showView("sequence"));
  element("data-tab").addEventListener("click", () => showView("data"));
  element("data-refresh").addEventListener("click", () => run(() => readLibrary(true)));
  element("home").addEventListener("click", () => run(() => returnPreset("home")));
  element("retract").addEventListener("click", () => run(() => returnPreset("retract")));
  element("stop").addEventListener("click", () => run(stop));
  element("joystick-cartesian").addEventListener("click", () => run(() => sendMotion({action: "joystick_cartesian"})));
  for (const group of Object.keys(rowGroups)) element(`${group}-all`).addEventListener("click", () => run(() => moveGroup(group)));
  element("frame").addEventListener("change", () => run(() => mutate("/api/frame", {frame: element("frame").value})));
  element("capture").addEventListener("click", () => run(() => saveFile("/api/positions", {name: englishName(element("position-name"))})));
  element("position-load").addEventListener("click", () => run(loadPosition));
  element("position-list").addEventListener("change", updateAvailability);
  element("position-execute").addEventListener("click", () => run(() => sendMotion({action: "position", name: element("position-list").value, motion: element("position-motion").value, order: element("position-order").value, speed: 100, tolerances: tolerances()})));
  element("sequence-new").addEventListener("click", () => {
    sequence = [{preset: "home", dwell: 0}, {preset: "home", dwell: 0}];
    cursor = 1;
    element("flow-name").value = "";
    element("flow-list").value = "";
    renderFlow();
    updateAvailability();
  });
  element("sequence-play").addEventListener("click", () => run(() => sendMotion({action: "flow", steps: validatedSteps()})));
  element("quick-repeat").addEventListener("click", () => run(() => playQuickFlow(lastQuickFlow)));
  element("flow-save").addEventListener("click", () => run(() => saveFile("/api/flows", {name: englishName(element("flow-name")), steps: validatedSteps()})));
  element("flow-load").addEventListener("click", () => run(loadFlow));
  element("flow-list").addEventListener("change", updateAvailability);
  window.addEventListener("blur", () => { if (activeJog) void endJog(); });
  document.addEventListener("visibilitychange", () => { if (document.hidden && activeJog) void endJog(); });
  window.addEventListener("keydown", event => {
    if (event.key === "Escape" && token && (activeJog || state?.busy)) {
      event.preventDefault();
      void run(stop);
    }
  });
  window.addEventListener("pagehide", () => {
    if (activeJog) clearInterval(activeJog.timer);
    if (token) navigator.sendBeacon("/api/disconnect", new Blob([JSON.stringify({client, token})], {type: "application/json"}));
  });
  if (location.pathname === "/data") showView("data");
  else if (location.pathname === "/sequences") showView("sequence");
  void acquireSession();
  void readState();
  void readLibrary();
  setInterval(readState, 100);
  setInterval(heartbeat, 250);
  setInterval(() => { void readLibrary(); if (!token) void acquireSession(); }, 3000);
})();
