// End-to-end test of motor_gui.html in headless Chromium (Playwright).
//
//   A. Demo mode: connect, set-point, matrix test, trials, CSV export, screenshot.
//   B. Web Serial path: navigator.serial is mocked and piped to the REAL firmware
//      (dc_motor_pid.ino compiled for the PC by host_test/host_sim.cpp --realtime).
//
//   g++ -O2 -std=c++17 -pthread -I../../arduino/host_test ../../arduino/host_test/host_sim.cpp -o host_sim_rt
//   node gui_e2e_test.js ./host_sim_rt [screenshot.png]
const { chromium } = require("playwright");
const { spawn } = require("child_process");
const path = require("path");
const fs = require("fs");

const GUI = "file://" + path.resolve(__dirname, "..", "motor_gui.html");
const HOST_SIM = process.argv[2];
const SHOT = process.argv[3];
let failures = 0;
const check = (cond, msg) => { console.log((cond ? "PASS " : "FAIL ") + msg); if (!cond) failures++; };

async function tableRows(page, id) {
  return page.$$eval(`#${id} tbody tr`, (trs) => trs.map((tr) => [...tr.querySelectorAll("td")].map((td) => td.textContent.trim())));
}
async function waitStatus(page, re, ms) {
  await page.waitForFunction((src) => new RegExp(src).test(document.getElementById("testStatus").textContent), re.source, { timeout: ms });
}

(async () => {
  const browser = await chromium.launch();

  // ---------------------------------------------------------------- A. demo
  {
    const ctx = await browser.newContext({ viewport: { width: 1440, height: 1000 }, deviceScaleFactor: SHOT ? 2 : 1, acceptDownloads: true });
    const page = await ctx.newPage();
    const errors = [];
    page.on("pageerror", (e) => errors.push(e.message));
    page.on("console", (m) => { if (m.type() === "error") errors.push(m.text()); });
    await page.goto(GUI);
    const env = await page.evaluate(() => ({ secure: window.isSecureContext, serial: "serial" in navigator }));
    console.log("file:// secure context:", env.secure, " navigator.serial present (headless):", env.serial);
    await page.click("#btnDemo");
    await page.waitForFunction(() => Number(document.getElementById("vN").textContent) > 50, null, { timeout: 5000 });
    check(true, "demo telemetry flowing");
    await page.fill("#spInput", "90");
    await page.click("#btnSend");
    await page.waitForTimeout(2000);
    const ang = parseFloat(await page.textContent("#vAng"));
    check(Math.abs(ang - 90) < 1.0, `set-point 90 reached (angle ${ang})`);
    // invalid entry is clamped
    await page.fill("#spInput", "250"); await page.press("#spInput", "Enter");
    await page.waitForTimeout(300);
    check((await page.textContent("#spEcho")).startsWith("180.00"), "set-point 250 clamped to 180 (echo from board)");
    // matrix test
    await page.fill("#hold", "3");
    await page.click("#btnMatrix");
    await waitStatus(page, /Matrix test finished/, 40000);
    const rows = await tableRows(page, "tblMatrix");
    console.log("demo matrix:", JSON.stringify(rows));
    check(rows.length === 4 && rows.every((r) => parseFloat(r[1]) < 10 && parseFloat(r[2]) < 1.0), "demo matrix: 4 rows, OS<10 %, ts<1 s");
    // export matrix
    const [dl] = await Promise.all([page.waitForEvent("download"), page.click("#btnExportMatrix")]);
    const csv = fs.readFileSync(await dl.path(), "utf8");
    check(dl.suggestedFilename().startsWith("SIM_hw_matrix_") && /SIMULATED/.test(csv), `matrix CSV marked simulated (${dl.suggestedFilename()})`);
    check(csv.split("\n").filter((l) => /^[1-4],/.test(l)).length > 1000, "matrix CSV has the step data");
    // trials with presets
    await page.click("#tabTrial");
    for (const preset of ["8.54,0,0.28,250,0,0", "8.54,4.2,0.28,250,50,40"]) {
      await page.selectOption("#preset", preset);
      await page.waitForTimeout(400);
      await page.fill("#trFrom", "0"); await page.fill("#trTo", "90"); await page.fill("#trDur", "2.5");
      await page.click("#btnTrial");
      await waitStatus(page, /Trial \d+ finished/, 20000);
    }
    const trials = (await tableRows(page, "tblTrials")).filter((r) => r[0].startsWith("■"));
    console.log("demo trials:", JSON.stringify(trials));
    check(trials.length === 2 && trials[0][4] === "0/0" && trials[1][4] === "50/40", "trial rows record the gains/compensation used");
    // LaTeX dialog
    await page.click("#btnLatexMatrix");
    const tex = await page.inputValue("#dlgText");
    check(/\\to/.test(tex) && tex.split("\n").length >= 6, "LaTeX rows generated");
    await page.click("#dlgClose");
    // move to a nice pose for the screenshot
    await page.click("#tabMatrix");
    await page.fill("#spInput", "120"); await page.click("#btnSend");
    await page.waitForTimeout(1500);
    if (SHOT) { await page.screenshot({ path: SHOT, fullPage: true }); console.log("screenshot:", SHOT); }
    check(errors.length === 0, "no page/console errors" + (errors.length ? ": " + errors.join(" | ") : ""));
    await ctx.close();
  }

  // ------------------------------------------- B. Web Serial -> real firmware
  if (HOST_SIM) {
    const ctx = await browser.newContext({ viewport: { width: 1300, height: 900 } });
    const page = await ctx.newPage();
    const errors = [];
    page.on("pageerror", (e) => errors.push(e.message));
    let proc = null, pending = "", flushTimer = null;
    await page.exposeFunction("__hostOpen", () => {
      proc = spawn(HOST_SIM, ["--realtime", "120", "hw"]);
      proc.stdout.on("data", (b) => { pending += b.toString(); });
      flushTimer = setInterval(async () => {
        if (!pending) return;
        const chunk = pending; pending = "";
        try { await page.evaluate((s) => window.__serialPush(s), chunk); } catch (e) {}
      }, 20);
    });
    await page.exposeFunction("__hostWrite", (text) => { if (proc) proc.stdin.write(text); });
    await page.addInitScript(() => {
      let ctl = null;
      window.__serialPush = (s) => { if (ctl) ctl.enqueue(new TextEncoder().encode(s)); };
      const port = {
        readable: null, writable: null,
        async open() {
          this.readable = new ReadableStream({ start(c) { ctl = c; } });
          this.writable = new WritableStream({ write(chunk) { return window.__hostWrite(new TextDecoder().decode(chunk)); } });
          await window.__hostOpen();
        },
        async close() {},
      };
      Object.defineProperty(navigator, "serial", { value: { requestPort: async () => port, getPorts: async () => [port] } });
    });
    await page.goto(GUI);
    await page.click("#btnConnect");
    await page.waitForFunction(() => /Active on Arduino: Kp=8\.54, Ki=4\.2, Kd=0\.28/.test(document.getElementById("activeCfg").textContent), null, { timeout: 8000 });
    check(true, "Web Serial path: READY + I line parsed from real firmware");
    await page.waitForFunction(() => Number(document.getElementById("vN").textContent) > 100, null, { timeout: 5000 });
    await page.fill("#spInput", "120"); await page.click("#btnSend");
    await page.waitForTimeout(2000);
    const ang = parseFloat(await page.textContent("#vAng"));
    check(Math.abs(ang - 120) < 1.0, `firmware reached 120 deg via GUI (angle ${ang})`);
    await page.fill("#kp", "8"); await page.click("#btnGains");
    await page.waitForFunction(() => /Kp=8,/.test(document.getElementById("activeCfg").textContent), null, { timeout: 3000 });
    check(true, "K command round trip (active gains updated)");
    await page.fill("#kp", "8.54"); await page.click("#btnGains");
    await page.waitForTimeout(300);
    await page.fill("#hold", "3");
    await page.click("#btnMatrix");
    await waitStatus(page, /Matrix test finished/, 40000);
    const rows = await tableRows(page, "tblMatrix");
    console.log("firmware matrix via Web Serial:", JSON.stringify(rows));
    check(rows.length === 4 && rows.every((r) => isFinite(parseFloat(r[2]))), "matrix computed from firmware telemetry");
    await page.click("#btnDisconnect");
    check(errors.length === 0, "no page errors (serial path)" + (errors.length ? ": " + errors.join(" | ") : ""));
    clearInterval(flushTimer);
    if (proc) proc.kill();
    await ctx.close();
  }
  await browser.close();
  console.log(failures ? `${failures} CHECK(S) FAILED` : "ALL GUI CHECKS PASSED");
  process.exit(failures ? 1 : 0);
})().catch((e) => { console.error(e); process.exit(2); });
