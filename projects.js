/* Local project history. Store editable input only, never computed routes. */
window.setupProjects = function ({ capture, restore, translate, download, hasDraft }) {
  const byId = id => document.getElementById('project-' + id);
  const status = key => { byId('status').textContent = translate()[key]; };
  const recent = byId('recent');
  const history = [JSON.stringify(capture())];
  let cursor = 0;
  let applying = false;
  let lastGroup = null;
  let lastTime = 0;
  let database;
  let pending;
  let timer;

  function refresh() {
    const tx = database.transaction('projects');
    const request = tx.objectStore('projects').getAll();
    request.onsuccess = () => {
      const previous = recent.value;
      const records = request.result.sort((a, b) => b.time - a.time);
      recent.replaceChildren(...records.map(item => new Option(
        item.name + ' · ' + new Date(item.time).toLocaleString(), item.id)));
      if (records.some(r => r.id === previous)) recent.value = previous;
      recent.disabled = byId('restore').disabled = byId('delete').disabled = !records.length;
    };
  }

  function write() {
    if (!database || !pending) return;
    const item = pending;
    pending = null;
    const tx = database.transaction('projects', 'readwrite');
    const store = tx.objectStore('projects');
    store.put(item);
    // A single rotating autosave plus explicit named snapshots.
    tx.oncomplete = () => {
      status('projectSaved');
      refresh();
    };
    tx.onabort = () => status('projectUnavailable');
  }

  function save(id = 'draft') {
    const data = history[cursor];
    const name = JSON.parse(data).name || translate().defaultMissionName;
    pending = { id, data, time: Date.now(), name: (id === 'draft' ? '↻ ' : '') + name };
    clearTimeout(timer);
    if (id === 'draft') timer = setTimeout(write, 250);
    else write();
  }

  function buttons() {
    byId('undo').disabled = cursor === 0;
    byId('redo').disabled = cursor === history.length - 1;
  }

  function record(group = null) {
    if (applying) return;
    const next = JSON.stringify(capture());
    if (history[cursor] === next) return;
    const now = Date.now();
    history.length = cursor + 1;
    if (group && lastGroup === group && now - lastTime < 500 && cursor > 0) {
      history[cursor] = next;
    } else {
      history.push(next);
      if (history.length > 60) history.shift();
      cursor = history.length - 1;
    }
    lastGroup = group;
    lastTime = now;
    buttons();
    save();
  }

  function apply(data) {
    applying = true;
    lastGroup = null;
    try {
      restore(JSON.parse(data));
    } finally {
      applying = false;
    }
  }

  function step(delta) {
    if (!history[cursor + delta]) return;
    apply(history[cursor + delta]);
    cursor += delta;
    buttons();
    save();
  }
  function open(data) {
    try {
      apply(data);
      record();
      status('projectLoaded');
    } catch {
      status('projectInvalid');
    }
  }
  try {
    const request = indexedDB.open('survey-planner', 1);
    request.onupgradeneeded = () => request.result.createObjectStore('projects', { keyPath: 'id' });
    request.onsuccess = () => {
      database = request.result;
      byId('save').disabled = false;
      refresh();
      write();
    };
    request.onerror = () => status('projectUnavailable');
  } catch {
    status('projectUnavailable');
  }
  window.addEventListener('pagehide', write);
  document.addEventListener('visibilitychange', () => { if (document.hidden) write(); });
  byId('save').onclick = () => save(String(Date.now()));
  byId('restore').onclick = () => {
    const request = database.transaction('projects').objectStore('projects').get(recent.value);
    request.onsuccess = () => { if (request.result) open(request.result.data); };
  };
  byId('delete').onclick = () => {
    if (!window.confirm(translate().projectRemove + ' ' + recent.selectedOptions[0].text + '?')) return;
    if (pending?.id === recent.value) pending = null;
    const tx = database.transaction('projects', 'readwrite');
    tx.objectStore('projects').delete(recent.value);
    tx.oncomplete = refresh;
  };
  byId('download').onclick = () => download(history[cursor]);
  byId('file').onchange = async e => {
    const file = e.target.files[0];
    e.target.value = '';
    if (!file) return;
    if (file.size > 4 * 1024 * 1024) return status('projectInvalid');
    try { open(await file.text()); } catch { status('projectInvalid'); }
  };
  byId('undo').onclick = () => step(-1);
  byId('redo').onclick = () => step(1);
  document.addEventListener('keydown', e => {
    if (e.defaultPrevented || e.altKey || !(e.ctrlKey || e.metaKey) || hasDraft() ||
        e.target.closest('input,textarea,select,[contenteditable]')) return;
    const key = e.key.toLowerCase();
    if (key !== 'z' && key !== 'y') return;
    e.preventDefault();
    step(key === 'y' || e.shiftKey ? 1 : -1);
  });
  buttons();
  return record;
};
