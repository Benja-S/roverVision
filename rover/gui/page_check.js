// rover/gui/page_check.js - DOM checks for index.html (keys, hold-to-drive, E-STOP paths, offline, XSS-safe log).
// Not part of pytest (needs Node + jsdom).  Run:  mkdir /tmp/jsd && cd /tmp/jsd && npm init -y && npm i jsdom
//   NODE_PATH=/tmp/jsd/node_modules node rover/gui/page_check.js        (prints "page checks: 30 passed, 0 failed")
// jsdom is not a browser: it proves our handlers cancel the keys and send the right messages, not how
// a real browser treats Space on a focused button. Re-check that by hand after changing key handling.
const { JSDOM } = require("jsdom");
const fs = require("fs");
const html = fs.readFileSync(require("path").join(__dirname, "index.html"), "utf8");
let pass = 0, fail = 0;
const ok = (c, m) => { if (c) pass++; else { fail++; console.log("FAIL:", m); } };

function boot() {
  const sent = [], fetches = [];
  const dom = new JSDOM(html, { runScripts: "dangerously", pretendToBeVisual: true, url: "http://localhost:8000/",
    beforeParse(w) {
      class WS { constructor(u){ this.url=u; this.readyState=0; WS.last=this; setTimeout(()=>{this.readyState=1; this.onopen&&this.onopen();},0);}
        send(d){ sent.push(JSON.parse(d)); } close(){ this.readyState=3; this.onclose&&this.onclose(); } }
      WS.OPEN = 1; w.WebSocket = WS;
      w.fetch = (u, o) => { fetches.push([u, o && o.method, o && o.headers]); return Promise.resolve({ json: () => Promise.resolve({ ok: true }) }); };
      w.HTMLElement.prototype.setPointerCapture = () => {};
    }});
  return { dom, w: dom.window, sent, fetches };
}
const tick = ms => new Promise(r => setTimeout(r, ms));
const key = (w, type, k, extra = {}) => { const e = new w.KeyboardEvent(type, { key: k, bubbles: true, cancelable: true, ...extra }); w.dispatchEvent(e); return e; };
const stateMsg = (over = {}) => ({ type: "state", t: 1000, mode: "manual", estop: false,
  ranges: { tof_cm: 31.24, sonar_cm: 47, servo_deg: 0, age_s: 0.1, stale: false },
  battery: { v: 8.1, ma: 230, age_s: 0.1, stale: false }, link: { ok: true, rtt_ms: 90 },
  guard_cm: 18, forward_hint: null, events: [{ t: 1000, level: "warn", msg: "<img src=x onerror=alert(1)>" }], ...over });

(async () => {
  // 1. rendering of live readings, and log text is not interpreted as HTML
  let { w, sent, fetches } = boot(); await tick(10);
  w.WebSocket.last.onmessage({ data: JSON.stringify(stateMsg()) });
  const d = w.document;
  ok(d.getElementById("v-tof").textContent.includes("31.2"), "tof shown");
  ok(d.getElementById("v-sonar").textContent.includes("47"), "sonar shown");
  ok(d.getElementById("v-bat").textContent.includes("8.10"), "battery shown");
  ok(d.querySelectorAll("#events img").length === 0 && d.getElementById("events").textContent.includes("<img"), "event text not parsed as HTML");
  ok(d.getElementById("clear").disabled === true, "clear disabled when not latched");

  // 2. no echo / stale / near states
  w.WebSocket.last.onmessage({ data: JSON.stringify(stateMsg({ ranges: { tof_cm: null, sonar_cm: 10, servo_deg: 0, age_s: 3, stale: true } })) });
  ok(d.getElementById("v-tof").textContent.includes("no target"), "null tof -> no target (not 0)");
  ok(d.getElementById("c-sonar").classList.contains("stale"), "stale class");
  w.WebSocket.last.onmessage({ data: JSON.stringify(stateMsg({ ranges: { tof_cm: null, sonar_cm: 10, servo_deg: 0, age_s: .1, stale: false } })) });
  ok(d.getElementById("c-sonar").classList.contains("near"), "near class below guard");

  // 3. E-STOP: Space and Escape, both paths, keyup default prevented
  sent.length = 0; fetches.length = 0;
  let e = key(w, "keydown", " ");
  ok(e.defaultPrevented, "space keydown prevented");
  ok(sent.some(m => m.type === "estop") && fetches.some(f => f[0] === "/api/estop" && f[1] === "POST"), "space -> estop via ws and http");
  ok(key(w, "keyup", " ").defaultPrevented, "space keyup prevented (a focused Clear button must not click)");
  sent.length = 0; fetches.length = 0; key(w, "keydown", "Escape");
  ok(sent.some(m => m.type === "estop") && fetches.length === 1, "escape -> estop");
  sent.length = 0; key(w, "keydown", " ", { repeat: true });
  ok(!sent.some(m => m.type === "estop"), "auto-repeat does not spam estop");

  // 4. Clear only enabled when latched, sends the header
  w.WebSocket.last.onmessage({ data: JSON.stringify(stateMsg({ mode: "estop", estop: true })) });
  ok(d.getElementById("clear").disabled === false, "clear enabled when latched");
  ok(d.getElementById("banner").className === "estop", "latched banner");
  fetches.length = 0; d.getElementById("clear").click();
  ok(fetches.length === 1 && fetches[0][0] === "/api/clear" && fetches[0][2]["X-Rover-GUI"] === "1", "clear posts with header");
  w.WebSocket.last.onmessage({ data: JSON.stringify(stateMsg()) });

  // 5. hold-to-drive via keyboard: repeats, stops on release, power from slider
  sent.length = 0; d.getElementById("power").value = "45"; d.getElementById("power").dispatchEvent(new w.Event("input"));
  key(w, "keydown", "ArrowUp");
  ok(sent.length === 1 && sent[0].type === "drive" && sent[0].dir === "forward" && sent[0].power === 45, "drive forward power 45");
  await tick(700);
  const drives = sent.filter(m => m.type === "drive").length;
  ok(drives >= 3, "repeats while held (got " + drives + ")");
  key(w, "keyup", "ArrowUp");
  ok(sent[sent.length - 1].type === "stop", "release sends stop");
  const n = sent.length; await tick(500);
  ok(sent.length === n, "nothing sent after release");

  // 6. two keys combine into a curve, releasing one leaves the other
  sent.length = 0; key(w, "keydown", "ArrowUp"); key(w, "keydown", "ArrowLeft");
  ok(sent.filter(m => m.type === "drive").map(m => m.dir).join() === "forward,forward-left", "keys combine into a curve");
  key(w, "keyup", "ArrowLeft");
  ok(sent[sent.length - 1].dir === "forward", "falls back to still-held key");
  key(w, "keyup", "ArrowUp");

  // 7. losing focus / hiding the tab stops driving
  sent.length = 0; key(w, "keydown", "d"); sent.length = 0; w.dispatchEvent(new w.Event("blur"));
  ok(sent.some(m => m.type === "stop"), "window blur stops");

  // 8. soft stop key and button
  sent.length = 0; key(w, "keydown", "x"); ok(sent.some(m => m.type === "stop"), "x = stop");

  // 9. pad button with pointer events
  sent.length = 0;
  const back = d.querySelector('[data-dir="back"]');
  back.dispatchEvent(new w.Event("pointerdown", { bubbles: true, cancelable: true }));
  ok(sent[0] && sent[0].dir === "back", "pointerdown drives back");
  back.dispatchEvent(new w.Event("pointerup", { bubbles: true }));
  ok(sent[sent.length - 1].type === "stop", "pointerup stops");

  // 10. disconnect: pad disabled, banner, drive keys do nothing harmful, E-STOP still uses HTTP
  w.WebSocket.last.close(); await tick(10);
  ok(d.getElementById("p-conn").textContent.includes("disconnected"), "pill shows disconnected");
  ok(d.querySelector('[data-dir="forward"]').disabled === true, "drive buttons disabled offline");
  fetches.length = 0; key(w, "keydown", " ");
  ok(fetches.some(f => f[0] === "/api/estop"), "estop still goes out over HTTP offline");
  await tick(1100);
  ok(w.WebSocket.last.readyState <= 1, "reconnects");
  console.log(`page checks: ${pass} passed, ${fail} failed`);
  process.exit(fail ? 1 : 0);
})();
