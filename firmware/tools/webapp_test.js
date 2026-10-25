#!/usr/bin/env node
/*
 * The web app (sdcard/assets/js/main.js) without a browser: a stub DOM, WebSocket, joysticks and timers; a scenario of
 * robot messages and clicks; checks what the page shows and sends.
 *   node tools/webapp_test.js                 the scenario's checks
 *   node tools/webapp_test.js OTHER_MAIN.js   also run OTHER_MAIN.js (e.g. git show HEAD:firmware/sdcard/...) through
 *                                             the same scenario and compare every sent command and shown text
 * Node only, no packages.
 */
const fs = require("fs");
const path = require("path");
const vm = require("vm");

const IDS = ["mainContainer", "status", "enableButton", "quadButton", "levelButton", "danceControls", "danceButton", "tempoValue",
    "tempoSlider", "speedValue", "speedNote", "speedSlider", "stepValue", "stepNote", "stepSlider", "markButton",
    "stickModeButton", "lock", "lockTitle", "lockDetail", "lockStatus", "joystickLeft", "joystickRight"];
const SLIDERS = {tempoSlider: [60, 160, 120], speedSlider: [20, 160, 80], stepSlider: [10, 40, 15]};

function element(id) {
    const classes = new Set();
    const e = {
        id, children: [], listeners: {}, className: "",
        classList: {
            add: c => classes.add(c), remove: c => classes.delete(c), contains: c => classes.has(c),
            toggle: (c, on) => { (on === undefined ? !classes.has(c) : on) ? classes.add(c) : classes.delete(c); }
        },
        addEventListener(type, f) { this.listeners[type] = f; },
        append(...items) { for (const i of items) this.children.push(i); },
        set textContent(t) { this.children = t === "" ? [] : [String(t)]; },
        get textContent() { return this.children.map(c => typeof c === "string" ? c : c.textContent || "").join(""); },
        set innerHTML(h) { this.children = [String(h).replace(/<br>/g, "\n").replace(/<[^>]+>/g, "")]; },
        // what a person reads: text, a line break as \n
        text() { return this.children.map(c => typeof c === "string" ? c : c.tag === "br" ? "\n" : c.textContent).join(""); }
    };
    if (SLIDERS[id]) {
        // a range input: the value stays within min..max (as text, like the browser)
        let [min, max, value] = SLIDERS[id];
        Object.defineProperty(e, "min", {get: () => String(min), set: v => { min = Number(v); value = Math.max(min, value); }});
        Object.defineProperty(e, "max", {get: () => String(max), set: v => { max = Number(v); value = Math.min(max, value); }});
        Object.defineProperty(e, "value", {get: () => String(value), set: v => { value = Math.min(max, Math.max(min, Number(v))); }});
    }
    return e;
}

/** Runs main.js in a fresh page; returns the page's handles */
function page(source, storage) {
    const elements = {};
    for (const id of IDS) elements[id] = element(id);
    const timers = [];
    const sockets = [];
    let now = 1000000;
    const sticks = {left: [0, 0], right: [0, 0]};
    class WebSocket {
        constructor(url) { this.url = url; this.readyState = 0; this.sent = []; sockets.push(this); }
        send(text) { this.sent.push(JSON.parse(text)); }
    }
    WebSocket.OPEN = 1;
    const listeners = {};
    const context = {
        window: {location: {hostname: "192.168.4.1"}, addEventListener: (t, f) => { listeners[t] = f; }},
        document: {
            getElementById: id => elements[id],
            createElement: tag => { const e = element(); e.tag = tag; return e; }
        },
        localStorage: {getItem: k => k in storage ? storage[k] : null, setItem: (k, v) => { storage[k] = String(v); }},
        WebSocket,
        JoyStick: function (id) { const side = id === "joystickLeft" ? "left" : "right";
            this.GetX = () => String(sticks[side][0]); this.GetY = () => String(sticks[side][1]); },
        setInterval: (f, ms) => timers.push({f, ms, next: now + ms, repeat: true}),
        setTimeout: (f, ms) => timers.push({f, ms, next: now + ms, repeat: false}),
        Date: {now: () => now},
        console: {log() {}},
        JSON, Math, Number, String, Array, Object, Set
    };
    vm.createContext(context);
    vm.runInContext(source, context);
    listeners.load({});
    return {
        elements, sockets, sticks, storage,
        socket() { return sockets[sockets.length - 1]; },
        open() { const s = this.socket(); s.readyState = 1; s.onopen({}); },
        close() { const s = this.socket(); s.readyState = 3; s.onclose({}); },
        receive(type, data) { this.socket().onmessage({data: JSON.stringify({type, data})}); },
        click(id) { elements[id].listeners.click({}); },
        slide(id, value) { elements[id].value = value; elements[id].listeners.input({}); },
        advance(ms) {
            const end = now + ms;
            for (;;) {
                timers.sort((a, b) => a.next - b.next);
                const t = timers[0];
                if (!t || t.next > end) break;
                now = t.next;
                if (t.repeat) t.next += t.ms; else timers.shift();
                t.f();
            }
            now = end;
        },
        shown() {
            const out = {};
            for (const id of ["status", "lockTitle", "lockDetail", "lockStatus", "enableButton", "quadButton", "levelButton", "danceButton",
                "stickModeButton", "markButton", "speedValue", "speedNote", "stepValue", "stepNote", "tempoValue"]) {
                out[id] = elements[id].text();
            }
            out.locked = elements.mainContainer.classList.contains("locked");
            out.danceShown = elements.danceControls.classList.contains("shown");
            out.sliders = Object.keys(SLIDERS).map(id => [elements[id].min, elements[id].max, elements[id].value].join("/")).join(" ");
            return out;
        }
    };
}

const STATE = {mode: "walk", accepts: true, controller: "none", gaitStarted: true, posture: "standing", quadruped: false,
    dancing: false, height: 80.04, speedScale: 1, governor: 1, roll: 0, pitch: 0, stepHeight: 15, maxStepHeight: 30,
    control: true, battery: 7.61, batteryMin: 7.58, batteryLow: false, loopMs: 9.1, overruns: 0,
    blackbox: {state: "recording", file: 3, kb: 10, dropped: 0, marks: 0, errors: 0}, heapKb: 80};

/** The scenario: each step's sent commands and shown page */
function scenario(source) {
    const p = page(source, {"hexapod.maxSpeed": "120", "hexapod.tiltMode": "1"});
    const log = [];
    const step = (name) => {
        const sent = p.sockets.flatMap(s => s.sent.splice(0));
        log.push({name, sent: sent.map(m => { const d = {...m.data}; delete d.time; return {type: m.type, data: d}; }), shown: p.shown()});
    };
    step("loaded");
    p.open();
    p.advance(300);
    step("open, no state");
    p.receive("tokenInfo", {token: -1});
    p.receive("robotState", {...STATE, posture: "resting"});
    p.advance(120);
    step("walk, lying");
    p.receive("robotState", {...STATE, posture: "resting", imuCalibration: {state: "measuring", auto: true}});
    p.advance(60);
    step("levelling the IMU");
    p.receive("robotState", {...STATE, posture: "resting", imu: {state: "upsideDown"}});
    p.advance(60);
    step("upside down");
    p.receive("robotState", {...STATE, mode: "menu", servosOff: {reason: "tipped", angle: 110}});
    p.advance(60);
    step("servos off");
    p.receive("robotState", {...STATE, posture: "resting"});
    p.click("enableButton");
    p.sticks.left = [-30, 50];
    p.advance(120);
    step("STAND UP, walking");
    p.click("levelButton");
    p.receive("robotState", {...STATE, levelling: {roll: -25, pitch: 0, limited: true, frozen: false}});
    p.advance(60);
    step("LEVEL on, slope beyond range");
    p.receive("robotState", {...STATE, levelling: {roll: 0, pitch: 0, limited: false, frozen: false, noResponse: true}});
    p.advance(60);
    step("LEVEL on, body not answering");
    p.click("levelButton");
    p.receive("robotState", STATE);
    p.advance(60);
    step("LEVEL off");
    p.sticks.right = [50, 0];
    p.receive("robotState", {...STATE, governor: 0.5});
    p.advance(60);
    step("governor (tilt mode on)");
    p.click("stickModeButton");
    p.advance(250);   // the page refreshes its notes every 250 ms
    step("height / crab");
    p.slide("stepSlider", 35);
    p.slide("speedSlider", 40);
    p.advance(60);
    step("sliders: step over the robot's max");
    p.click("quadButton");
    p.receive("robotState", {...STATE, quadruped: true, batteryLow: true, battery: 6.6, batteryMin: 6.5});
    p.click("danceButton");
    p.advance(60);
    step("four legs, dance, battery low");
    p.click("markButton");
    p.receive("robotState", {...STATE, quadruped: true, blackbox: {...STATE.blackbox, marks: 1}});
    p.advance(60);
    step("marked");
    p.receive("robotState", {...STATE, controller: "simulator"});
    p.advance(60);
    step("the simulator controls");
    p.receive("robotState", {...STATE, mode: "menu"});
    p.advance(60);
    step("menu");
    p.advance(1500);
    step("state timed out");
    p.close();
    p.advance(2100);
    step("closed, reconnecting");
    return {log, page: p};
}

function check(name, ok, detail) {
    if (!ok) {
        console.log(`FAIL ${name}${detail !== undefined ? ": " + JSON.stringify(detail) : ""}`);
        process.exitCode = 1;
    }
}

const main = fs.readFileSync(path.join(__dirname, "..", "sdcard", "assets", "js", "main.js"), "utf8");
const {log} = scenario(main);
const at = name => log.find(s => s.name === name);

check("loaded: locked, no commands", at("loaded").shown.locked && at("loaded").sent.length === 0);
check("saved speed restored", at("loaded").shown.speedValue === "120", at("loaded").shown.speedValue);
check("saved tilt mode restored", at("loaded").shown.stickModeButton === "RIGHT: TILT");
check("no state: still locked, nothing sent", at("open, no state").shown.locked && at("open, no state").sent.length === 0);
const lying = at("walk, lying");
check("walk: unlocked", !lying.shown.locked);
check("lying: STAND UP offered", lying.shown.enableButton === "STAND UP");
check("lying: commands every 50 ms, inactive", lying.sent.length >= 2 && lying.sent.every(m => m.type === "controlUpdate" && !m.data.active));
check("status", lying.shown.status === "Lying · 80 mm · REC\n7.61 V (min 7.58)", lying.shown.status);
check("levelling shown", at("levelling the IMU").shown.status.startsWith("Lying · 80 mm · levelling the IMU, keep still"),
    at("levelling the IMU").shown.status);
check("upside down shown", at("upside down").shown.status.includes("UPSIDE DOWN"), at("upside down").shown.status);
check("servos off shown", at("servos off").shown.lockStatus.includes("SERVOS OFF: tipped over"), at("servos off").shown.lockStatus);
const walking = at("STAND UP, walking");
check("STAND UP: active with the sticks", walking.sent.length > 0 && walking.sent.every(m => m.data.active
    && m.data.joyLeft.x === -30 && m.data.joyLeft.y === 50 && m.data.maxSpeed === 120 && m.data.tilt === true));
check("governor note: tilt mode leaves the right x out", at("governor (tilt mode on)").shown.speedNote
    === "limited to ~30 mm/s (50 %) - the legs can't keep up", at("governor (tilt mode on)").shown.speedNote);
check("governor note: height / crab counts the right x", at("height / crab").shown.speedNote
    === "limited to ~42 mm/s (50 %) - the legs can't keep up", at("height / crab").shown.speedNote);
const levelOn = at("LEVEL on, slope beyond range");
check("LEVEL: sent and shown", levelOn.sent.length > 0 && levelOn.sent.every(m => m.data.level === true)
    && levelOn.shown.levelButton === "LEVEL: ON" && levelOn.shown.status.includes("slope beyond range"), levelOn);
check("LEVEL: body not answering", at("LEVEL on, body not answering").shown.status.includes("level: body not answering"),
    at("LEVEL on, body not answering"));
check("LEVEL off: sent", at("LEVEL off").sent.every(m => m.data.level === false) && at("LEVEL off").shown.levelButton === "LEVEL: OFF");
const steps = at("sliders: step over the robot's max");
check("step height capped by maxStepHeight", steps.shown.stepValue === "30" && steps.shown.stepNote === "max at this height (set 35)"
    && steps.sent.every(m => m.data.stepHeight === 30), steps.shown);
const four = at("four legs, dance, battery low");
check("dance shown on four legs", four.shown.danceShown && four.sent.some(m => m.data.dance && m.data.quadruped));
check("battery low", four.shown.status.endsWith("LOW 6.60 V (min 6.50)"), four.shown.status);
check("mark confirmed", at("marked").shown.markButton === "Marked #1", at("marked").shown.markButton);
const simulator = at("the simulator controls");
check("simulator: locked with the reason, nothing sent", simulator.shown.locked && simulator.sent.length === 0
    && simulator.shown.lockTitle === "The simulator controls the robot", simulator.shown);
check("menu: locked", at("menu").shown.lockTitle === "Walk mode is not active");
check("timeout: locked", at("state timed out").shown.lockTitle === "The robot does not report its state");
check("closed: reconnects", at("closed, reconnecting").shown.lockTitle === "No connection to the robot");

// the robot's limits move the sliders' ranges (a saved value outside is clamped)
const limited = page(main, {"hexapod.maxSpeed": "150"});
limited.open();
limited.receive("limits", {axis: 100, deadzone: 5, speed: [20, 140], stepHeight: [12, 30], tempo: [70, 150, 120]});
check("limits -> sliders", limited.shown().sliders === "70/150/120 20/140/140 12/30/15", limited.shown().sliders);

if (process.argv[2]) {
    // the same scenario through another version: every command and shown text the same
    const other = scenario(fs.readFileSync(process.argv[2], "utf8")).log;
    for (let k = 0; k < log.length; k++) {
        for (const what of ["sent", "shown"]) {
            const a = JSON.stringify(log[k][what]), b = JSON.stringify(other[k][what]);
            if (a !== b) {
                console.log(`DIFFERS at "${log[k].name}" (${what}):\n  this:  ${a}\n  other: ${b}`);
                process.exitCode = 1;
            }
        }
    }
}
if (!process.exitCode) {
    console.log("web app: all checks passed" + (process.argv[2] ? ", the same as " + process.argv[2] : ""));
}
