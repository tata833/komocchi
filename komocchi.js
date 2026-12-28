// こもっち 共通処理（本サイト index.html と 編集ページ の両方が読み込む）
// ファーム ble_match_atom.ino v5（プロトコル v=4）と合わせてある
(function () {
  const SERVICE_UUID = 'b5f3a1c0-4d2e-4f8a-9c1b-2a7e3d5f6a01';
  const CONFIG_UUID  = 'b5f3a1c1-4d2e-4f8a-9c1b-2a7e3d5f6a01';
  const STATUS_UUID  = 'b5f3a1c2-4d2e-4f8a-9c1b-2a7e3d5f6a01';
  const DEBUG_UUID   = 'b5f3a1c3-4d2e-4f8a-9c1b-2a7e3d5f6a01';
  const NQ = 12;       // バッジに送れる枠の数（ファームの NQ）。質問は最大12問
  const LED_NUM = 24;  // リングのLED数（ファームの LED_NUM）
  const CHUNK = 18;    // 1回の書き込みサイズ（テストプログラムで実績のある値）

  // 色番号（ファームの colorOf と同じ並び）
  const PALETTE = {
    1: { name: '赤', hex: '#ff3b3b' }, 2: { name: '緑', hex: '#34d058' },
    3: { name: '青', hex: '#3b82ff' }, 4: { name: '黄', hex: '#ffc400' },
    5: { name: '紫', hex: '#a64dff' }, 6: { name: '水色', hex: '#22c8ff' },
    7: { name: '白', hex: '#ffffff' }, 8: { name: '橙', hex: '#ff7a1a' },
  };

  // ---------- データ ----------
  // 選択肢は "文字" でも {label, color, leds} でもよい → すべてオブジェクトにそろえる
  function normalize(data) {
    data.questions = (data.questions || []).map((q, qi) => ({
      id: q.id || 'q' + (qi + 1),
      type: q.type === 'multi' ? 'multi' : 'single',
      max: q.max || 0,
      title: Array.isArray(q.title) ? q.title : String(q.title || '').split('\n'),
      hint: q.hint || '',
      summary: q.summary || null,
      color: q.color || 7,
      leds: q.leds || [],
      choices: (q.choices || []).map(c => typeof c === 'string' ? { label: c } : { ...c }),
    }));
    data.ring = Object.assign({ startAngle: 0, clockwise: true }, data.ring || {});
    data.device = Object.assign({ label: 'こもっち', prefixes: ['KOMOCCHI', 'MyDevice'] }, data.device || {});
    // イベントID: 同じIDのバッジ同士だけ照合する（未設定ならイベント名を使う）
    data.eventId = String(data.eventId || data.event || 'komocchi');
    // 照合の設定: 電波の強さ(dBm, 0に近いほど近い)・明るさ。照合の相手は、互いに最も近い1人だけ
    data.match = Object.assign({ near: -61, exit: -76, brightness: 60 }, data.match || {});
    // 表示形式: mode 'count'=①一致した数だけ光る / 'color'=②質問ごとの色で光る
    //   countColor: ①の色。①では、共通点が0個のときも1個と同じ光り方をする（ファームが行う）
    data.display = Object.assign({ mode: 'count', countColor: 7 }, data.display || {});
    // なくした機能の設定（気配・範囲内の全員との照合・0個の表示・話しかけOK/NG）が古いデータに残っていたら消す
    delete data.match.aura; delete data.match.group; delete data.display.zeroAsOne; delete data.features;
    return data;
  }

  // 質問 → バッジの枠。single: 1問=1枠（回答=番号+1） / multi: 選択肢1つ=1枠（選んだら1）
  function buildSlots(data) {
    const slots = [];
    let error = '';
    data.questions.forEach((q, qi) => {
      if (q.type === 'multi') q.choices.forEach((_, ci) => slots.push({ qi, ci }));
      else slots.push({ qi, ci: null });
      if (q.type === 'single' && q.choices.length > 15) error = `Q${qi + 1} の選択肢が15個を超えています`;
      if (!q.choices.length) error = `Q${qi + 1} に選択肢がありません`;
    });
    if (!data.questions.length) error = '質問が1つもありません';
    if (slots.length > NQ) error = `バッジの枠が ${slots.length} 個必要です（上限 ${NQ}）`;
    return { slots, error };
  }

  // 枠ごとの「光らせるLED」と「色」
  //   色は質問ごとに1色（どの選択肢で一致しても、その質問の色で光る）
  //   leds  single: 選んだ選択肢の leds（なければ質問の leds） / multi: その選択肢の leds（なければ質問の leds）
  function slotLook(data, slot, chosen) {
    const q = data.questions[slot.qi];
    const ci = slot.ci != null ? slot.ci : chosen;
    const c = ci != null ? q.choices[ci] || {} : {};
    return {
      leds: (c.leds && c.leds.length ? c.leds : q.leds) || [],
      color: q.color || 7,
    };
  }

  // answers: { [質問id]: 番号 | [番号...] } → 各枠の値(0〜15)
  function nibbles(data, slots, answers) {
    return slots.map(s => {
      const q = data.questions[s.qi];
      const a = answers[q.id];
      if (q.type === 'multi') return Array.isArray(a) && a.includes(s.ci) ? 1 : 0;
      return typeof a === 'number' ? a + 1 : 0;
    });
  }

  const maskHex = leds => {
    let m = 0n;
    for (const n of leds) if (n >= 0 && n < LED_NUM) m |= 1n << BigInt(n);
    return m.toString(16).padStart(10, '0');
  };

  // イベントID → 16bit（FNV-1a を半分に畳む）。0は「未設定」と区別するため使わない
  function eventHash(id) {
    let h = 0x811c9dc5;
    for (const b of new TextEncoder().encode(String(id || ''))) { h ^= b; h = Math.imul(h, 0x01000193) >>> 0; }
    const x = ((h >>> 16) ^ (h & 0xffff)) || 1;
    return x.toString(16).padStart(4, '0');
  }

  // 照合の設定を、ファームが受け付ける範囲にそろえる（t=近く,切れる は dBm の絶対値）
  function matchParams(data) {
    const m = data.match || {};
    const abs = (v, d) => Math.round(Math.abs(+v || d));
    const near = Math.min(100, Math.max(30, abs(m.near, 61)));
    const exit = Math.min(105, Math.max(near + 3, abs(m.exit, 76)));
    const b = Math.min(255, Math.max(5, Math.round(+m.brightness || 60)));
    return { near, exit, b, g: 0 };   // g: 0=互いに最も近い1人とだけ照合
  }

  // 表示形式の設定を、ファームの値にそろえる
  function displayParams(data, slots) {
    const d = data.display || {};
    return {
      d: d.mode === 'count' ? 0 : 1,
      k: Math.min(8, Math.max(1, +d.countColor || 7)),
      s: Math.min(NQ, Math.max(1, slots.length)),
    };
  }

  // ファームの parseConfig 形式:
  //   v=4;e=<4桁>;a=<12桁>;c=<12桁>;m=<10桁×12>;t=<近く>,<切れる>;b=<明るさ>;g=<0|1>;d=<0|1>;k=<色>;s=<区画数>
  function encodeConfig(data, slots, answers) {
    const nib = nibbles(data, slots, answers);
    let a = '', c = '', m = '';
    for (let s = 0; s < NQ; s++) {
      if (!slots[s] || !nib[s]) { a += '0'; c += '0'; m += '0'.repeat(10); continue; }
      const q = data.questions[slots[s].qi];
      const look = slotLook(data, slots[s], q.type === 'single' ? answers[q.id] : null);
      a += nib[s].toString(16);
      c += look.color.toString(16);
      m += maskHex(look.leds);
    }
    const p = matchParams(data), dp = displayParams(data, slots);
    return `v=4;e=${eventHash(data.eventId)};a=${a};c=${c};m=${m};t=${p.near},${p.exit};b=${p.b};g=${p.g}` +
      `;d=${dp.d};k=${dp.k};s=${dp.s}`;
  }

  // 仮想の相手（sim=<12桁>）
  function encodeSim(data, slots, answers) {
    const nib = nibbles(data, slots, answers);
    return 'sim=' + Array.from({ length: NQ }, (_, s) => (nib[s] || 0).toString(16)).join('');
  }

  // "a=XXXXXXXXXXXX" → answers（v4ファームの8桁も読める）
  function decodeAnswers(data, slots, text) {
    const mt = /a=([0-9a-fA-F]{8,12})/.exec(text || '');
    if (!mt) return null;
    const nib = [...mt[1]].map(ch => parseInt(ch, 16));
    const answers = {};
    slots.forEach((s, i) => {
      const q = data.questions[s.qi];
      if (q.type === 'multi') {
        answers[q.id] = answers[q.id] || [];
        if (nib[i] === 1) answers[q.id].push(s.ci);
      } else if (nib[i] > 0 && nib[i] <= q.choices.length) answers[q.id] = nib[i] - 1;
    });
    return answers;
  }

  // ①個数表示: リングを枠の数で区切り、0番から n 区画を点灯（ファームの drawCount と同じ）
  function countFills(data, slots, n) {
    const fills = new Array(LED_NUM).fill(null);
    const segs = Math.max(1, Math.min(NQ, slots.length));
    const to = Math.round(Math.min(n, segs) * LED_NUM / segs);
    const hex = (PALETTE[(data.display || {}).countColor] || PALETTE[7]).hex;
    for (let i = 0; i < to; i++) fills[i] = hex;
    return fills;
  }

  // 全問一致したときの光り方（LED番号 → 色）
  function previewFills(data, slots, answers) {
    const nib = nibbles(data, slots, answers);
    if ((data.display || {}).mode === 'count') return countFills(data, slots, nib.filter(Boolean).length);
    const fills = new Array(LED_NUM).fill(null);
    slots.forEach((s, i) => {
      if (!nib[i]) return;
      const q = data.questions[s.qi];
      const look = slotLook(data, s, q.type === 'single' ? answers[q.id] : null);
      look.leds.forEach(n => { if (n >= 0 && n < LED_NUM) fills[n] = PALETTE[look.color].hex; });
    });
    return fills;
  }

  // 24個を枠の数で均等に分けて、連続した区間を割り当てる
  function autoAssign(data) {
    const { slots } = buildSlots(data);
    if (!slots.length) return;
    slots.forEach((s, i) => {
      const from = Math.round(i * LED_NUM / slots.length);
      const to = Math.round((i + 1) * LED_NUM / slots.length);
      const leds = Array.from({ length: to - from }, (_, k) => from + k);
      const q = data.questions[s.qi];
      if (q.type === 'multi') q.choices[s.ci].leds = leds;
      else { q.leds = leds; q.choices.forEach(c => delete c.leds); }
    });
  }

  // ---------- 絵 ----------
  function ledXY(ring, i, r, cx, cy) {
    const deg = ring.startAngle + (ring.clockwise ? 1 : -1) * i * 360 / LED_NUM;
    const rad = deg * Math.PI / 180;
    return [cx + Math.sin(rad) * r, cy - Math.cos(rad) * r];
  }

  // ロゴ: 2つの弧と2つの円
  let uid = 0;
  function logoSVG(cls = '', title = '') {
    const id = 'lg' + (++uid);
    return `<svg class="${cls}" viewBox="0 0 200 160" ${title ? `role="img" aria-label="${title}"` : 'aria-hidden="true"'}>
      <defs>
        <linearGradient id="${id}a" x1="0" y1="0" x2="1" y2="0"><stop offset="0" stop-color="#ff7448"/><stop offset="1" stop-color="#fb9a4c"/></linearGradient>
        <linearGradient id="${id}b" x1="0" y1="0" x2="1" y2="0"><stop offset="0" stop-color="#fbaa4a"/><stop offset="1" stop-color="#fbc145"/></linearGradient>
      </defs>
      <path d="M20 56 A68 68 0 0 1 130 56" fill="none" stroke="url(#${id}a)" stroke-width="20" stroke-linecap="round"/>
      <path d="M76 88 A54 54 0 0 0 182 88" fill="none" stroke="url(#${id}b)" stroke-width="20" stroke-linecap="round"/>
      <circle cx="33" cy="90" r="17" fill="#f2866d"/>
      <circle cx="166" cy="50" r="17" fill="#fbc145"/>
    </svg>`;
  }

  // バッジ本体（24個のLEDリング）。fills: LED番号ごとの色（null=消灯）
  function badgeSVG(ring, fills, cls = '') {
    const id = 'bd' + (++uid);
    const dots = Array.from({ length: LED_NUM }, (_, i) => {
      const [x, y] = ledXY(ring, i, 66, 100, 100);
      const c = fills && fills[i];
      return (c ? `<circle cx="${x.toFixed(1)}" cy="${y.toFixed(1)}" r="8" fill="${c}" opacity=".55" filter="url(#${id}g)"/>` : '') +
        `<circle cx="${x.toFixed(1)}" cy="${y.toFixed(1)}" r="5.5" fill="${c || '#ddd6ca'}"/>`;
    }).join('');
    return `<svg class="${cls}" viewBox="0 0 200 200" aria-hidden="true">
      <defs>
        <radialGradient id="${id}b" cx="40%" cy="35%" r="70%"><stop offset="0" stop-color="#fdfbf8"/><stop offset="1" stop-color="#eee8de"/></radialGradient>
        <filter id="${id}s" x="-30%" y="-30%" width="160%" height="170%"><feDropShadow dx="0" dy="8" stdDeviation="8" flood-color="#6f5d3f" flood-opacity=".18"/></filter>
        <filter id="${id}g" x="-100%" y="-100%" width="300%" height="300%"><feGaussianBlur stdDeviation="3"/></filter>
      </defs>
      <circle cx="100" cy="100" r="88" fill="url(#${id}b)" stroke="#e6e0d5" filter="url(#${id}s)"/>
      ${dots}
      <g transform="translate(64 72) scale(.36)" opacity=".9">${logoSVG().replace(/^<svg[^>]*>|<\/svg>\s*$/g, '')}</g>
    </svg>`;
  }

  // ---------- BLE ----------
  const hasBluetooth = () => !!(navigator.bluetooth && navigator.bluetooth.requestDevice);
  const enc = new TextEncoder(), dec = new TextDecoder();

  const byeHandlers = new WeakMap();
  const unitName = (data, no) => `${data.device.label}-${String(no).padStart(2, '0')}`;

  async function connectBadge(data, onDisconnect) {
    const filters = (data.device.prefixes || []).map(p => ({ namePrefix: p }));
    filters.push({ services: [SERVICE_UUID] });
    const device = await navigator.bluetooth.requestDevice({ filters, optionalServices: [SERVICE_UUID] });
    // 同じバッジにつなぎ直すと、前と同じ device が返る。前の切断の処理を外してから付ける（重なって動かないように）
    if (byeHandlers.has(device)) device.removeEventListener('gattserverdisconnected', byeHandlers.get(device));
    byeHandlers.delete(device);
    if (onDisconnect) { byeHandlers.set(device, onDisconnect); device.addEventListener('gattserverdisconnected', onDisconnect); }
    const server = await device.gatt.connect();
    const svc = await server.getPrimaryService(SERVICE_UUID);
    const cfg = await svc.getCharacteristic(CONFIG_UUID);
    const sts = await svc.getCharacteristic(STATUS_UUID);
    let dbg = null;
    try { dbg = await svc.getCharacteristic(DEBUG_UUID); } catch (e) {}
    // 本体の番号は、バッジの中の値を読む（端末が古い名前を覚えていることがあるため、画面に出る名前だけに頼らない）
    //   no: 1〜99 / 0=まだ番号がない / null=番号の設定に対応していない前のプログラム
    //   top: 0番の位置（0〜23） / null=0番の位置の設定に対応していない前のプログラム
    let no = null, top = null;
    try {
      const text = dec.decode(await cfg.readValue());
      const m = /;no=(\d\d)/.exec(text), p = /;top=(\d\d)/.exec(text);
      if (m) no = +m[1];
      if (p) top = +p[1];
    } catch (e) {}
    await sts.startNotifications();
    const badge = {
      device, cfg, sts, dbg,
      no, top,
      name: no ? unitName(data, no) : no === 0 ? data.device.label : device.name || '',
      // "!"〜"#" で分割送信し、バッジの返事（OK/ERR/SIM…）を待つ
      async send(text, timeout = 6000) {
        const reply = new Promise((resolve, reject) => {
          const t = setTimeout(() => reject(new Error('timeout')), timeout);
          sts.addEventListener('characteristicvaluechanged', e => {
            clearTimeout(t); resolve(dec.decode(e.target.value));
          }, { once: true });
        });
        const bytes = enc.encode('!' + text + '#');
        for (let i = 0; i < bytes.length; i += CHUNK) {
          const part = bytes.slice(i, i + CHUNK);
          if (cfg.writeValueWithResponse) await cfg.writeValueWithResponse(part);
          else await cfg.writeValue(part);
        }
        return reply;
      },
      async readAnswers() { return dec.decode(await cfg.readValue()); },
      async readDebug() { return dbg ? dec.decode(await dbg.readValue()) : ''; },
      disconnect() { try { device.gatt.connected && device.gatt.disconnect(); } catch (e) {} },
    };
    return badge;
  }

  function bleError(e) {
    if (e && e.name === 'NotFoundError') return 'バッジが選ばれませんでした。もう一度ボタンを押してください。';
    if (e && e.message === 'no-number') return 'このこもっちには、まだ番号がありません。「バッジ診断」タブで番号を設定してから、もう一度書き込んでください。';
    if (e && e.message === 'timeout') return 'バッジから返事がありません。近づけてもう一度お試しください。';
    if (e && String(e.message).startsWith('badge:')) return 'バッジが受け取れませんでした。もう一度お試しください。';
    return '接続できませんでした。バッジの電源とBluetoothを確認してください。';
  }

  // ---------- 集まった回答 ----------
  // 回答ページが保存し、運営ページの「回答」タブが読む（同じ端末・同じブラウザの中で受け渡す）
  //   { items: [{ id, ver, answers, sent, badge, resent }] }
  //   id=予約番号 / ver=答えたときの質問の版 / badge=書き込んだバッジの名前（未書き込みは ''） / resent=書き込んだあとに送り直した
  const LIST = 'komocchi5.list';
  function listLoad() {
    try {
      const l = JSON.parse(localStorage.getItem(LIST));
      if (l && Array.isArray(l.items)) return { items: l.items.filter(it => typeof it.id === 'string') };
    } catch (e) {}
    return { items: [] };
  }
  function listSave(list) {
    const text = JSON.stringify(list);
    localStorage.setItem(LIST, text);
    if (localStorage.getItem(LIST) !== text) throw new Error('save');
  }
  const listFind = id => listLoad().items.find(it => it.id === id) || null;
  // 予約番号をそろえる（全角→半角、空白を取る、英字は大文字）。使えない文字があれば '' を返す
  function cleanId(text) {
    const id = String(text || '').normalize('NFKC').replace(/\s/g, '').replace(/[‐‑–—−ー]/g, '-').toUpperCase();
    return /^[A-Z0-9-]{1,20}$/.test(id) ? id : '';
  }
  // 回答を送る。同じ予約番号の回答があれば、新しい回答に置き換える
  function listSend(ver, answers, id) {
    const list = listLoad();
    let it = list.items.find(x => x.id === id);
    if (it) it.resent = !!it.badge;
    else { it = { id, badge: '', resent: false }; list.items.push(it); }
    Object.assign(it, { ver, answers: JSON.parse(JSON.stringify(answers)), sent: Date.now() });
    listSave(list);
  }
  // バッジの中身が変わったときに呼ぶ。id=書き込んだ予約番号（消した・別の内容を入れたときは ''）
  // そのバッジに前に入っていた予約番号があれば返す
  function listWritten(badgeName, id) {
    const list = listLoad();
    let before = '';
    list.items.forEach(it => {
      if (it.id === id) { it.badge = badgeName; it.resent = false; }
      else if (it.badge === badgeName) { before = it.id; it.badge = ''; it.resent = false; }
    });
    listSave(list);
    return before;
  }

  // 本体の番号を変えたら、一覧に残っている名前も変える
  function listRename(from, to) {
    const list = listLoad();
    list.items.forEach(it => { if (it.badge === from) it.badge = to; else if (it.badge === to) { it.badge = ''; it.resent = false; } });
    listSave(list);
  }

  const esc = s => String(s).replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));

  window.K = {
    NQ, LED_NUM, PALETTE, normalize, buildSlots, slotLook, encodeConfig, eventHash, matchParams, displayParams, encodeSim, decodeAnswers,
    previewFills, countFills, autoAssign, ledXY, logoSVG, badgeSVG, hasBluetooth, connectBadge, bleError,
    listLoad, listSave, listFind, cleanId, listSend, listWritten, listRename, unitName, esc,
  };
})();
