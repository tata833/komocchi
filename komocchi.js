// こもっち 共通処理（回答ページ index.html と、運営ページの両方が読み込む）
// ファーム komocchi_v5.ino（プロトコル v=4）と合わせてある
(function () {
  const SERVICE_UUID = 'b5f3a1c0-4d2e-4f8a-9c1b-2a7e3d5f6a01';
  const CONFIG_UUID  = 'b5f3a1c1-4d2e-4f8a-9c1b-2a7e3d5f6a01';
  const STATUS_UUID  = 'b5f3a1c2-4d2e-4f8a-9c1b-2a7e3d5f6a01';
  const DEBUG_UUID   = 'b5f3a1c3-4d2e-4f8a-9c1b-2a7e3d5f6a01';
  const NQ = 12;       // 質問の数の上限（ファームの NQ）
  const NC = 15;       // 1問の選択肢の数の上限（回答を16進数1桁で送るため）
  const LED_NUM = 24;  // リングのLED数（ファームの LED_NUM）
  const CHUNK = 18;    // 1回の書き込みサイズ（テストプログラムで実績のある値）

  // 質問の色。番号はファームの colorOf と同じ
  const PALETTE = {
    1: { name: '赤', hex: '#ff3b3b' }, 2: { name: '緑', hex: '#34d058' },
    3: { name: '青', hex: '#3b82ff' }, 4: { name: '黄', hex: '#ffc400' },
    5: { name: '紫', hex: '#a64dff' }, 6: { name: '水色', hex: '#22c8ff' },
  };
  // 赤・黄・緑・水色・青・紫をくり返す。12問なら2周し、同じ色は必ず向かい合う
  // （白は共通点が0個と1個のときの光、オレンジは待機中の光と似ているので使わない）
  const COLOR_ORDER = [1, 4, 2, 6, 3, 5];

  // 質問ごとの色と、光らせるLED。24個を質問の数で均等に分け、0番から順に割り当てる
  function assignLook(questions) {
    const n = questions.length;
    questions.forEach((q, i) => {
      const from = Math.round(i * LED_NUM / n), to = Math.round((i + 1) * LED_NUM / n);
      q.leds = Array.from({ length: to - from }, (_, k) => from + k);
      q.color = COLOR_ORDER[i % COLOR_ORDER.length];
    });
    // 7問のときは、最後と最初が隣どうしで同じ赤になるので、最後を緑にする
    if (n > 1 && questions[n - 1].color === questions[0].color) questions[n - 1].color = 2;
  }

  // 質問ごとの光る場所と色の一覧（リングの絵と表）。回答ページの送信後の画面に出す
  // 場所と色は assignLook の結果をそのまま描くので、質問の数や文を変えると一緒に変わる
  // 0番のLEDが真上。そこから時計回り（ファームの hexLeds と同じ番号）
  function lookHTML(data) {
    const step = 360 / LED_NUM, R = 80;
    const arcs = data.questions.map(q => {
      const n = q.leds.length, gap = n < LED_NUM ? 0.14 : 0;
      return `<circle r="${R}" pathLength="${LED_NUM}" stroke="${PALETTE[q.color].hex}" stroke-dasharray="${n - gap} ${LED_NUM - n + gap}" transform="rotate(${-90 + (q.leds[0] - 0.5 + gap / 2) * step})"/>`;
    }).join('');
    const nums = data.questions.map((q, i) => {
      const t = (q.leds[0] + q.leds[q.leds.length - 1]) / 2 * step * Math.PI / 180, r = R + 29;
      return `<text x="${(r * Math.sin(t)).toFixed(1)}" y="${(-r * Math.cos(t)).toFixed(1)}">Q${i + 1}</text>`;
    }).join('');
    const rows = data.questions.map((q, i) => `<tr><td class="n">Q${i + 1}</td><td class="c"><i style="background:${PALETTE[q.color].hex}"></i></td><td class="q">${esc(q.title.join(''))}</td><td class="v">${PALETTE[q.color].name}</td></tr>`).join('');
    return `<div class="look">
      <svg viewBox="-126 -120 252 240" role="img" aria-label="リングの光る場所。紐の側を上にして、Q1が真上、そこから時計回りに番号順"><g fill="none" stroke-width="24">${arcs}</g><g class="nums">${nums}</g><path d="M0 -34 L9 -20 H-9 Z"/><text class="up" y="-4">紐の側</text><text class="up" y="16">が上</text></svg>
      <table><thead><tr><th colspan="3">質問</th><th>色</th></tr></thead><tbody>${rows}</tbody></table></div>`;
  }

  // ---------- データ ----------
  // questions.json を読んだあとの形にそろえる。選択肢は "文字" でも {label} でもよい
  function normalize(data) {
    data.questions = (data.questions || []).map((q, qi) => ({
      id: q.id || 'q' + (qi + 1),
      title: Array.isArray(q.title) ? q.title : String(q.title || '').split('\n'),
      hint: q.hint || '',
      choices: (q.choices || []).map(c => ({ label: typeof c === 'string' ? c : String(c.label || '') })),
    }));
    assignLook(data.questions);
    data.device = Object.assign({ label: 'KOMOCCHI', prefixes: ['KOMOCCHI'] }, data.device || {});
    // イベントID: 同じIDのこもっち同士だけ照合する（未設定ならイベント名を使う）
    data.eventId = String(data.eventId || data.event || 'komocchi');
    // 照合の設定: 電波の強さ(dBm, 0に近いほど近い)・明るさ。照合の相手は、互いに最も近い1人だけ
    const m = data.match || {};
    data.match = { near: m.near || -61, exit: m.exit || -76, brightness: m.brightness || 60 };
    // 古いデータに残っている、なくした設定を消す（光り方の形式、絵の向きなど）
    delete data.display; delete data.ring; delete data.features;
    return data;
  }

  // 公開してよい内容かを確かめる。問題があれば、その説明を返す
  function check(data) {
    const n = data.questions.length;
    if (!n) return '質問が1つもありません';
    if (n > NQ) return `質問が${n}問あります（最大${NQ}問）`;
    for (let i = 0; i < n; i++) {
      const c = data.questions[i].choices;
      if (!c.length) return `Q${i + 1} に選択肢がありません`;
      if (c.length > NC) return `Q${i + 1} の選択肢が${NC}個を超えています`;
    }
    return '';
  }

  // answers: { [質問id]: 選んだ選択肢の番号 } → 質問ごとの値（0=答えていない、1〜15=選んだ選択肢）
  const nibbles = (data, answers) => data.questions.map(q => typeof answers[q.id] === 'number' ? answers[q.id] + 1 : 0);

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
    return { near, exit, b };
  }

  // ファームの parseConfig 形式:
  //   v=4;e=<4桁>;a=<12桁>;c=<12桁>;m=<10桁×12>;t=<近く>,<切れる>;b=<明るさ>;g=0
  function encodeConfig(data, answers) {
    const nib = nibbles(data, answers);
    let a = '', c = '', m = '';
    for (let i = 0; i < NQ; i++) {
      const q = data.questions[i];
      if (!q || !nib[i]) { a += '0'; c += '0'; m += '0'.repeat(10); continue; }
      a += nib[i].toString(16);
      c += q.color.toString(16);
      m += maskHex(q.leds);
    }
    const p = matchParams(data);
    return `v=4;e=${eventHash(data.eventId)};a=${a};c=${c};m=${m};t=${p.near},${p.exit};b=${p.b};g=0`;
  }

  // 仮想の相手（sim=<12桁>）
  function encodeSim(data, answers) {
    const nib = nibbles(data, answers);
    return 'sim=' + Array.from({ length: NQ }, (_, i) => (nib[i] || 0).toString(16)).join('');
  }

  // "a=XXXXXXXXXXXX" → answers
  function decodeAnswers(data, text) {
    const mt = /a=([0-9a-fA-F]{8,12})/.exec(text || '');
    if (!mt) return null;
    const answers = {};
    data.questions.forEach((q, i) => {
      const v = parseInt(mt[1][i] || '0', 16);
      if (v > 0 && v <= q.choices.length) answers[q.id] = v - 1;
    });
    return answers;
  }

  // ---------- 絵 ----------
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
    if (e && e.name === 'NotFoundError') return 'こもっちが選ばれませんでした。もう一度ボタンを押してください。';
    if (e && e.message === 'no-number') return 'このこもっちには、まだ番号がありません。ページの一番下の「調整」で番号を設定してから、もう一度書き込んでください。';
    if (e && e.message === 'timeout') return 'こもっちから返事がありません。近づけてもう一度お試しください。';
    if (e && String(e.message).startsWith('badge:')) return 'こもっちが受け取れませんでした。もう一度お試しください。';
    return '接続できませんでした。こもっちの電源とBluetoothを確認してください。';
  }

  // ---------- 集まった回答 ----------
  // 回答ページが保存し、運営ページの「書き込み」タブが読む（同じ端末・同じブラウザの中で受け渡す）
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
    NQ, NC, LED_NUM, PALETTE, assignLook, lookHTML, normalize, check, encodeConfig, eventHash, matchParams, encodeSim, decodeAnswers,
    logoSVG, hasBluetooth, connectBadge, bleError,
    listLoad, listSave, listFind, cleanId, listSend, listWritten, listRename, unitName, esc,
  };
})();
