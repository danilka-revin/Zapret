/* Экран «Модуль датчиков» бортового экрана: замок, карты с ролями, окно погрузки.
 *
 * Плата живёт своей жизнью: сервер только показывает её состояние и передаёт
 * команды. Поэтому экран никогда не рисует «всё хорошо» из воздуха — нет кадра,
 * значит нет данных; нет ленты — значит габариты честно помечены как отключённые.
 * Концевик D42 и команда замку D7 — разные показания.
 */
(function () {
  'use strict';

  const POLL_MS = 500;
  const CARDINALS = ['С', 'СВ', 'В', 'ЮВ', 'Ю', 'ЮЗ', 'З', 'СЗ'];
  const LIGHT_TITLES = {
    head: 'передний свет', stop: 'стопы', left: 'левый поворотник',
    right: 'правый поворотник', dim: 'габариты',
  };
  const ROLE_TITLES = {admin: 'администратор', user: 'пользователь'};
  const WINDOW_TITLES = {none: 'нет окна', load: 'погрузка', unload: 'выгрузка'};

  const state = {data: null, busy: false, timer: 0, lastCardSignature: null, scansKey: null};
  let controlSession = null;

  function $(id) { return document.getElementById(id); }

  function csrfToken() {
    if (!controlSession) {
      const pending = fetch('/api/control/session', {cache: 'no-store'}).then(async response => {
        // Бортовой киоск не требует веб-сессии; на удалённом пульте API защищён.
        if (response.status === 404) return '';
        if (!response.ok) throw new Error('Для команды войдите в учётную запись оператора.');
        const data = await response.json();
        if (!data || data.ok !== true || !data.csrfToken) {
          throw new Error('Не удалось получить защитный токен команды.');
        }
        return data.csrfToken;
      });
      controlSession = pending;
      pending.catch(() => {
        if (controlSession === pending) controlSession = null;
      });
    }
    return controlSession;
  }

  function setText(el, text) {
    if (el && el.textContent !== String(text)) el.textContent = String(text);
  }

  function hasNumber(value) {
    return value !== null && value !== undefined && value !== '' && Number.isFinite(Number(value));
  }

  function fmt(value, digits) {
    if (!hasNumber(value)) return '—';
    return Number(value).toFixed(digits);
  }

  function cardinal(degrees) {
    if (!hasNumber(degrees)) return '';
    const index = Math.round(((Number(degrees) % 360) + 360) % 360 / 45) % 8;
    return CARDINALS[index];
  }

  function roleTitle(role) { return ROLE_TITLES[role] || 'нет'; }

  function message(text, tone) {
    const el = $('sm-msg');
    if (!el) return;
    el.textContent = text || '';
    el.dataset.tone = tone || '';
  }

  function pin() {
    const field = $('sm-pin');
    return field && typeof field.value === 'string' ? field.value.trim() : '';
  }

  function roleField() {
    const field = $('sm-card-role');
    const value = field && typeof field.value === 'string' ? field.value.trim() : '';
    return value === 'admin' ? 'admin' : 'user';
  }

  /* ------------------------------------------------------------ отрисовка */
  function renderStatus(data) {
    const badge = $('sm-status');
    const configured = data.configured;
    const ok = data.ok === true;
    const connected = data.connected === true || ok;
    let tone = 'err';
    let title = 'нет связи';
    let sub = 'Плата молчит: проверьте кабель и RC_SENSOR_PORT';
    if (configured === false) {
      title = 'не подключён';
      sub = 'Модуль датчиков не настроен: задайте RC_SENSOR_PORT в .env';
    } else if (ok && data.linkOk === false) {
      tone = 'warn';
      title = 'нет приёма команд';
      sub = 'Телеметрия приходит, но плата не получала команды; проверьте USB-связь';
    } else if (ok) {
      tone = 'live';
      title = 'на связи';
      sub = 'Плата отвечает и присылает кадры';
    } else if (connected) {
      tone = 'warn';
      title = 'команда подтверждена';
      sub = 'Плата ответила по USB; свежая телеметрия датчиков пока не получена';
      if (data.error) sub += ' · ' + String(data.error);
    } else if (data.stale) {
      tone = 'warn';
      title = 'данные устарели';
      sub = 'Нет свежей телеметрии — команды могут не дойти';
      if (data.error) sub += ' · ' + String(data.error);
    } else if (data.error) {
      // Сервер не ответил вовсе (configured неизвестен) — это не «ошибка порта».
      title = configured === true ? 'ошибка порта' : 'нет связи';
      sub = String(data.error);
    }
    if (badge) badge.dataset.tone = tone;
    setText($('sm-state'), title);
    setText($('sm-sub'), sub);
    setText($('sm-port'), data.port || '—');
    const age = Number(data.ageMs);
    setText($('sm-age'), Number.isFinite(age) ? (age / 1000).toFixed(1) + ' с назад' : '—');
    const errors = Array.isArray(data.errors) ? data.errors : [];
    setText($('sm-errors'), errors.length ? errors.join(', ') : (ok ? 'нет' : '—'));
    // Предупреждения не равны ошибкам датчиков: сейчас это «замок открыт
    // слишком долго» — по нему пищит зуммер, и оператор должен видеть причину.
    const warnings = Array.isArray(data.warnings) ? data.warnings : [];
    const warnBox = $('sm-warnings');
    setText(warnBox, warnings.length ? warnings.join(', ') : (ok ? 'нет' : '—'));
    if (warnBox) warnBox.dataset.tone = warnings.length ? 'warn' : '';
  }

  // Не выводить состояние двери из команды засову или из устаревшей телеметрии.
  function renderCompartment(data) {
    setText($('sm-lock'), data.lockOpen === true ? 'открыт'
      : data.lockOpen === false ? 'закрыт' : '—');
    const lockEl = $('sm-lock');
    if (lockEl) lockEl.dataset.state = data.lockOpen === true ? 'open' : data.lockOpen === false ? 'closed' : '';
    const closed = data.ok && !data.stale ? data.doorClosed : null;
    setText($('sm-door'), closed === true ? 'закрыта' : closed === false ? 'открыта' : 'нет данных');
  }

  function renderWindow(data) {
    const kind = data.windowKind || 'none';
    setText($('sm-window'), 'окно: ' + (kind === 'none' ? 'нет' : WINDOW_TITLES[kind] || kind));
    setText($('sm-window-state'), WINDOW_TITLES[kind] || 'нет окна');
    const box = $('sm-window');
    if (box) box.dataset.tone = kind === 'none' ? '' : 'ok';
  }

  function renderCompass(data) {
    const heading = data.heading;
    setText($('sm-heading'), hasNumber(heading) ? fmt(heading, 0) + '°' : '—');
    setText($('sm-cardinal'), cardinal(heading));
    const needle = $('sm-needle');
    if (needle && hasNumber(heading)) {
      needle.style.transform = 'rotate(' + Number(heading).toFixed(1) + 'deg)';
      needle.dataset.known = '1';
    } else if (needle) {
      needle.style.transform = 'rotate(0deg)';
      needle.dataset.known = '0';
    }
    const parts = [];
    parts.push(hasNumber(data.roll) ? 'крен ' + fmt(data.roll, 1) + '°' : 'крен —');
    parts.push(hasNumber(data.pitch) ? 'тангаж ' + fmt(data.pitch, 1) + '°' : 'тангаж —');
    parts.push(hasNumber(data.gyroZ) ? fmt(data.gyroZ, 1) + ' °/с' : '— °/с');
    setText($('sm-tilt'), parts.join(' · '));
  }

  function renderAttitude(data) {
    const panel = $('sm-attitude');
    const old = data.protocol != null && Number(data.protocol) !== 6;
    const badImu = (Number(data.errorsMask || 0) & 1) !== 0 ||
      (Array.isArray(data.errors) && data.errors.indexOf('MPU6050') !== -1);
    const known = data.ok === true && !data.stale && !badImu && Number(data.protocol) === 6 &&
      hasNumber(data.roll) && hasNumber(data.pitch);
    if (panel) panel.dataset.known = known ? '1' : '0';
    const roll = $('sm-roll-robot'), pitch = $('sm-pitch-robot');
    if (roll) roll.style.transform = known ? 'rotate(' + (-Number(data.roll)).toFixed(1) + 'deg)' : '';
    if (pitch) pitch.style.transform = known ? 'rotate(' + (-Number(data.pitch)).toFixed(1) + 'deg)' : '';
    setText($('sm-roll-value'), known ? fmt(data.roll, 1) + '°' : '—');
    setText($('sm-pitch-value'), known ? fmt(data.pitch, 1) + '°' : '—');
    setText($('sm-attitude-status'), old ? 'Старая прошивка: обновите плату под монтаж лицом вверх.' :
      badImu ? 'Ошибка MPU6050 — наклон неизвестен' : known ? 'Свежие данные MPU6050' : 'Нет свежих данных наклона');
  }

  function renderBarometer(data) {
    const hpa = Number(data.pressureHpa);
    if (Number.isFinite(hpa) && hpa > 0) {
      setText($('sm-pressure'), fmt(hpa, 1) + ' (' + fmt(hpa * 0.75006, 0) + ' мм рт. ст.)');
    } else {
      setText($('sm-pressure'), '—');
    }
    setText($('sm-temp'), hasNumber(data.temperatureC) ? fmt(data.temperatureC, 1) : '—');
    setText($('sm-alt'), hasNumber(data.altitudeM) ? fmt(data.altitudeM, 0) : '—');
  }

  // Автосигналы шасси: стоп-сигнал и тревога. Это не кнопки: сервер сам решает
  // по телеметрии и лидару. Оператор видит причину, а не «почему пищит».
  function renderSignals(data) {
    const box = $('sm-signals');
    if (!box) return;
    const signals = data.driveSignals;
    if (!signals || signals.enabled === false) {
      box.textContent = signals && signals.enabled === false
        ? 'Автосигналы выключены (RC_SIGNALS_ENABLED=0)'
        : 'Автосигналы: нет данных';
      box.dataset.tone = '';
      return;
    }
    const parts = [];
    if (signals.brakeLight) parts.push('стоп-сигнал');
    if (signals.alert) {
      parts.push('тревога: препятствие ' + (hasNumber(signals.distanceM)
        ? fmt(signals.distanceM, 2) + ' м' : 'близко') + ' по курсу');
    } else if (hasNumber(signals.distanceM)) {
      parts.push('по курсу ' + fmt(signals.distanceM, 2) + ' м');
    }
    box.textContent = 'Автосигналы: ' + (parts.length ? parts.join(' · ') : (signals.reason || 'ожидание'));
    box.dataset.tone = signals.alert ? 'err' : (signals.brakeLight ? 'warn' : '');
    if (signals.error) box.textContent += ' · плата: ' + signals.error;
  }

  function renderLights(data) {
    renderSignals(data);
    const lights = data.lights || {};
    const buttons = document.querySelectorAll ? document.querySelectorAll('[data-light]') : [];
    Array.prototype.forEach.call(buttons, (button) => {
      const name = button.getAttribute('data-light');
      const on = lights[name] === true;
      button.setAttribute('aria-pressed', on ? 'true' : 'false');
      button.dataset.state = on ? 'on' : 'off';
      // Габариты живут на ленте: без неё кнопку не обещаем.
      button.disabled = name === 'dim' && data.stripEnabled === false;
      button.title = button.disabled ? 'лента не подключена' : (LIGHT_TITLES[name] || name);
    });
    const stripNote = $('sm-strip-note');
    if (stripNote) stripNote.hidden = data.stripEnabled !== false;
    // Плата сама сообщает число диодов (nleds). Если оно не 73 — так и пишем:
    // лента могла быть обрезана или удлинена при монтаже.
    const leds = Number(data.stripLeds);
    const ledsNote = $('sm-strip-leds');
    if (ledsNote) {
      ledsNote.textContent = Number.isFinite(leds) && leds > 0
        ? 'плата сообщает: ' + leds + ' диодов'
          + (leds === 73 ? '' : ' — ожидалось 73, проверьте монтаж')
        : 'плата сообщает: старый прошивный протокол без счётчика';
    }
    const modeButtons = document.querySelectorAll ? document.querySelectorAll('[data-strip-mode]') : [];
    Array.prototype.forEach.call(modeButtons, (button) => {
      button.disabled = data.stripEnabled === false;
      button.title = button.disabled ? 'лента не подключена' : 'режим ленты на всё днище';
    });
    const slider = $('sm-dim');
    if (slider && hasNumber(data.dim)) {
      if (String(slider.value) !== String(data.dim)) slider.value = String(data.dim);
      setText($('sm-dim-value'), data.dim);
    }
  }

  /* Карточки карт: список приходит от платы (кадры @CARDINFO). */
  function cardSignature(list) {
    return list.map((item) => item.uid + ':' + item.role).join(',');
  }

  function renderScans(data) {
    const select = $('sm-scans');
    if (!select) return;
    const scans = Array.isArray(data.recentCards) ? data.recentCards : (data.lastCard ? [data.lastCard] : []);
    const key = scans.map(s => s.uid + ':' + s.atMs).join(',');
    if (key === state.scansKey) return;
    state.scansKey = key;
    const prompt = document.createElement('option');
    prompt.value = '';
    prompt.textContent = scans.length ? 'Выберите считанный UID…' : 'Поднесите одну карту';
    const options = scans.slice().reverse().map(scan => {
      const opt = document.createElement('option');
      opt.value = scan.uid;
      opt.textContent = scan.uid + ' · ' + (scan.reason === 'unknown' ? 'не записана' : roleTitle(scan.role));
      return opt;
    });
    // Только явный выбор копирует UID в форму. Новое чтение его не заменяет.
    select.replaceChildren(prompt, ...options);
  }

  function renderCards(data) {
    renderScans(data);
    const list = Array.isArray(data.cardList) ? data.cardList : [];
    // Считыватель можно погасить (нагрев). Показываем это прямо: иначе «карты
    // не читаются» выглядит как поломка, а не как решение оператора.
    const reader = $('sm-rfid-state');
    if (reader) {
      const on = data.rfidOn;
      reader.textContent = on === true ? 'включён' : on === false ? 'выключен' : '—';
      reader.dataset.state = on === true ? 'on' : on === false ? 'off' : '';
    }
    setText($('sm-cards-count'), hasNumber(data.cards) ? data.cards : '—');
    const rfid = $('sm-rfid');
    const last = data.lastCard;
    if (rfid) {
      let text = 'карта: —';
      if (last) {
        const done = last.action === 'open' ? 'отсек открыт'
          : last.action === 'close' ? 'отсек закрыт'
            : last.action === 'enroll' ? 'карта записана'
              : 'отказ' + (last.reason && last.reason !== 'none'
                ? ': ' + (last.reasonTitle || last.reason) : '');
        text = 'карта ' + last.uid + ' (' + roleTitle(last.role) + ') — ' + done;
      }
      rfid.textContent = text;
      rfid.dataset.tone = last ? (last.granted ? 'ok' : 'err') : '';
    }

    const box = $('sm-card-list-box');
    if (!box) return;
    const signature = cardSignature(list) + '|' + (data.cardListKnown ? 'known' : 'unknown');
    if (signature === state.lastCardSignature) return;
    state.lastCardSignature = signature;

    const rows = list.map((item) => {
      const row = document.createElement('li');
      row.className = 'card-row';
      row.setAttribute('data-uid', item.uid);
      row.setAttribute('data-role', item.role);
      const uid = document.createElement('span');
      uid.className = 'card-uid';
      uid.textContent = item.uid;
      const role = document.createElement('span');
      role.className = 'card-role';
      role.textContent = roleTitle(item.role);
      const flip = document.createElement('button');
      flip.type = 'button';
      flip.className = 'btn btn--tiny';
      flip.setAttribute('data-card-action', 'role');
      flip.setAttribute('data-uid', item.uid);
      flip.setAttribute('data-role', item.role === 'admin' ? 'user' : 'admin');
      flip.textContent = item.role === 'admin' ? 'сделать пользователем' : 'сделать администратором';
      const del = document.createElement('button');
      del.type = 'button';
      del.className = 'btn btn--tiny btn--danger';
      del.setAttribute('data-card-action', 'del');
      del.setAttribute('data-uid', item.uid);
      del.textContent = 'удалить';
      row.appendChild(uid);
      row.appendChild(role);
      row.appendChild(flip);
      row.appendChild(del);
      return row;
    });
    if (!rows.length) {
      const empty = document.createElement('li');
      empty.className = 'card-empty';
      empty.textContent = data.cardListKnown ? 'карт нет' : 'список не загружен';
      box.replaceChildren(empty);
      return;
    }
    box.replaceChildren.apply(box, rows);
  }

  function renderLog(data) {
    const list = $('sm-log');
    if (!list) return;
    const notes = (Array.isArray(data.events) ? data.events : [])
      .filter((event) => event && event.kind === 'note' && event.text)
      .slice(-6)
      .reverse();
    const items = notes.map((event) => {
      const li = document.createElement('li');
      li.textContent = event.text;
      return li;
    });
    if (items.length) list.replaceChildren.apply(list, items);
    else {
      const li = document.createElement('li');
      li.textContent = 'сообщений нет';
      list.replaceChildren(li);
    }
  }

  function render(data) {
    state.data = data || {};
    const safe = state.data;
    renderStatus(safe);
    renderCompartment(safe);
    renderWindow(safe);
    renderCards(safe);
    const imuValid = safe.ok === true && !safe.stale && Number(safe.protocol) === 6 &&
      !(Number(safe.errorsMask || 0) & 1) &&
      !(Array.isArray(safe.errors) && safe.errors.indexOf('MPU6050') !== -1);
    const magValid = imuValid && !(Number(safe.errorsMask || 0) & 2) &&
      !(Array.isArray(safe.errors) && safe.errors.indexOf('HMC5883L') !== -1);
    renderCompass({...safe, heading: magValid ? safe.heading : null,
      roll: imuValid ? safe.roll : null, pitch: imuValid ? safe.pitch : null,
      gyroZ: imuValid ? safe.gyroZ : null});
    renderAttitude(safe);
    renderBarometer(safe);
    renderLights(safe);
    renderLog(safe);
  }

  /* -------------------------------------------------------------- запросы */
  async function load() {
    if (state.busy) return;
    state.busy = true;
    const controller = typeof AbortController === 'function' ? new AbortController() : null;
    const timeout = controller ? setTimeout(() => controller.abort(), 3000) : 0;
    try {
      const response = await fetch('api/sensor_module', {
        cache: 'no-store', signal: controller ? controller.signal : undefined,
      });
      const body = await response.json();
      if (!body || body.ok !== true) throw new Error('сервер не отдал состояние');
      render(body.data || {});
    } catch (err) {
      const previous = state.data ? state.data.configured : null;
      render({ configured: previous, ok: false,
               error: 'нет ответа сервера: ' + String((err && err.message) || err) });
    } finally {
      if (timeout) clearTimeout(timeout);
      state.busy = false;
    }
  }

  async function post(url, body) {
    const token = await csrfToken();
    const headers = { 'Content-Type': 'application/json', 'X-Robot-Control': 'sensors' };
    if (token) headers['X-CSRF-Token'] = token;
    const response = await fetch(url, {
      method: 'POST',
      headers,
      body: JSON.stringify(body || {}),
    });
    let payload = {};
    try {
      payload = await response.json();
    } catch (err) {
      payload = {};
    }
    if (!response.ok || payload.ok === false) {
      if (response.status === 400) controlSession = null;
      throw new Error(payload.error || ('HTTP ' + response.status));
    }
    if (payload.data) render(payload.data);
    return payload;
  }

  async function act(label, url, body) {
    try {
      await post(url, body);
      message(label + ': команда отправлена', 'ok');
      if (url === 'api/sensor_module/buzz') setText($('sm-buzz-msg'), 'Команда отправлена. Подтверждение звука проверьте на роботе.');
    } catch (err) {
      message(label + ': ' + String((err && err.message) || err), 'err');
      if (url === 'api/sensor_module/buzz') setText($('sm-buzz-msg'), 'Не удалось отправить сигнал: ' + String((err && err.message) || err));
    }
    await load();
  }

  function toggleLight(button) {
    if (!button || button.disabled) return;
    const name = button.getAttribute('data-light');
    const on = button.getAttribute('aria-pressed') !== 'true';
    act('свет — ' + (LIGHT_TITLES[name] || name), 'api/sensor_module/lights',
        { light: name, on });
  }

  function requirePin(what) {
    if (pin()) return true;
    // Без PIN сервер всё равно откажет: не тратим запрос впустую.
    message(what + ' требует PIN кейса', 'err');
    return false;
  }

  function cardCommand(label, body) {
    if (!requirePin('Изменение списка карт')) return;
    body.pin = pin();
    act('карты: ' + label, 'api/sensor_module/cards', body);
  }

  /* ------------------------------------------------------------ обработчики */
  function bind() {
    const lights = document.querySelectorAll ? document.querySelectorAll('[data-light]') : [];
    Array.prototype.forEach.call(lights, (button) => {
      button.addEventListener('click', () => toggleLight(button));
    });

    const off = $('sm-lights-off');
    if (off) off.addEventListener('click', () => act('свет', 'api/sensor_module/lights',
                                                     { all: true, on: false }));

    // Проверка зуммера: только короткий тон. Свет, замок и карты не трогаются,
    // поэтому PIN не нужен — это динамик, а не доступ.
    const buzz = $('sm-buzz');
    if (buzz) buzz.addEventListener('click', () => act('сигнал зуммера', 'api/sensor_module/buzz', {}));

    // Считыватель карт: питание антенны. PIN не нужен — это нагрев, не доступ.
    const rfidOff = $('sm-rfid-off');
    if (rfidOff) rfidOff.addEventListener('click', () => act('считыватель карт',
                                                            'api/sensor_module/rfid', { on: false }));
    const rfidOn = $('sm-rfid-on');
    if (rfidOn) rfidOn.addEventListener('click', () => act('считыватель карт',
                                                           'api/sensor_module/rfid', { on: true }));

    const stripModes = document.querySelectorAll ? document.querySelectorAll('[data-strip-mode]') : [];
    Array.prototype.forEach.call(stripModes, (button) => {
      button.addEventListener('click', () => {
        if (button.disabled) return;
        act('режим ленты — ' + button.textContent, 'api/sensor_module/strip',
            { mode: button.getAttribute('data-strip-mode') });
      });
    });

    const dim = $('sm-dim');
    if (dim) {
      dim.addEventListener('change', () => {
        const level = Number(dim.value);
        setText($('sm-dim-value'), level);
        act('яркость габаритов', 'api/sensor_module/lights', { dim: level });
      });
    }

    // Отсек: открытие (держится до карты или «Закрыть») и закрытие.
    const open = $('sm-lock-open');
    if (open) {
      open.addEventListener('click', () => {
        if (!requirePin('Открытие отсека')) return;
        act('отсек', 'api/sensor_module/lock', { hold: true, pin: pin() });
      });
    }
    const close = $('sm-lock-close');
    if (close) close.addEventListener('click', () => act('отсек', 'api/sensor_module/lock',
                                                         { open: false }));

    // Карты: добавить с ролью, записать с платы с ролью, обновить, очистить.
    const scans = $('sm-scans');
    if (scans) scans.addEventListener('change', () => {
      if (scans.value) $('sm-card-uid').value = scans.value;
    });
    const add = $('sm-card-add');
    if (add) {
      add.addEventListener('click', () => {
        const field = $('sm-card-uid');
        const uid = field && field.value ? field.value.trim().toUpperCase() : '';
        if (!/^(?:[0-9A-F]{8}|[0-9A-F]{14}|[0-9A-F]{20})$/.test(uid)) {
          message('UID карты — 8, 14 или 20 hex-знаков, например A1B2C3D4', 'err');
          return;
        }
        cardCommand('добавить ' + uid, { action: 'add', uid: uid, role: roleField() });
      });
    }
    const learn = $('sm-card-learn');
    if (learn) {
      learn.addEventListener('click', () => cardCommand('записать с платы',
                                                        { action: 'learn', role: roleField() }));
    }
    const list = $('sm-card-list');
    if (list) {
      list.addEventListener('click', () => act('карты: список', 'api/sensor_module/cards',
                                               { action: 'list' }));
    }
    const clear = $('sm-card-clear');
    if (clear) {
      clear.addEventListener('click', () => cardCommand('очистить', { action: 'clear' }));
    }

    // Кнопки в строках списка: сменить роль или удалить карту.
    const box = $('sm-card-list-box');
    if (box && box.addEventListener) {
      box.addEventListener('click', (event) => {
        const target = event && event.target;
        if (!target || !target.getAttribute) return;
        const action = target.getAttribute('data-card-action');
        const uid = target.getAttribute('data-uid');
        if (!action || !uid) return;
        if (action === 'role') {
          cardCommand('роль ' + uid, { action: 'role', uid: uid,
                                       role: target.getAttribute('data-role') || 'user' });
        } else if (action === 'del') {
          cardCommand('удалить ' + uid, { action: 'del', uid: uid });
        }
      });
    }

    // Окно погрузки: открытие требует PIN, закрытие — нет.
    const load = $('sm-cargo-load');
    if (load) {
      load.addEventListener('click', () => {
        if (!requirePin('Окно погрузки')) return;
        act('окно погрузки', 'api/sensor_module/cargo', { kind: 'load', pin: pin() });
      });
    }
    const unload = $('sm-cargo-unload');
    if (unload) {
      unload.addEventListener('click', () => {
        if (!requirePin('Окно выгрузки')) return;
        act('окно выгрузки', 'api/sensor_module/cargo', { kind: 'unload', pin: pin() });
      });
    }
    const end = $('sm-cargo-end');
    if (end) end.addEventListener('click', () => act('окно погрузки', 'api/sensor_module/cargo',
                                                     { kind: 'end' }));

    const mag = {'sm-cal-start': 'start', 'sm-cal-stop': 'stop', 'sm-cal-reset': 'reset'};
    Object.keys(mag).forEach((id) => {
      const button = $(id);
      if (!button) return;
      button.addEventListener('click', () => act('калибровка компаса', 'api/sensor_module/mag',
                                                 { action: mag[id] }));
    });
  }

  function init() {
    bind();
    load();
    if (typeof setInterval === 'function') state.timer = setInterval(load, POLL_MS);
  }

  const api = {init, load, render};
  if (typeof window !== 'undefined') window.RCSensors = api;
  if (typeof module !== 'undefined' && module.exports) module.exports = api;

  if (typeof document !== 'undefined' && document.readyState === 'complete') init();
  else if (typeof document !== 'undefined' && document.addEventListener) {
    document.addEventListener('DOMContentLoaded', init);
  }
})();
