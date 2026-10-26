// The robot's remote (firmware docs/firmware.md "Protocol"): two joysticks and the buttons -> controlUpdate every
// 50 ms; robotState (every 200 ms), tokenInfo and limits from the robot -> what the page shows and locks.

// Two joy.js canvases need their own ids
let joyLeft = new JoyStick('joystickLeft', {title: 'canvasLeft'});
let joyRight = new JoyStick('joystickRight', {title: 'canvasRight'});

const GATEWAY = `ws://${window.location.hostname}/ws`;
/**
 * The robot is gone when its robotState is older than this, ms: it sends every 200 ms to the remote that controls it,
 * once a second to the others (observers - firmware web/network.cpp OBSERVER_STATE_EVERY)
 */
const STATE_TIMEOUT_MS = 1000;
const OBSERVER_STATE_TIMEOUT_MS = 3000;
/** Saved settings (localStorage) */
const SPEED_KEY = 'hexapod.maxSpeed';
const STEP_KEY = 'hexapod.stepHeight';
const TEMPO_KEY = 'hexapod.tempo';
const TILT_KEY = 'hexapod.tiltMode';
const LEVEL_KEY = 'hexapod.level';

/** The page's elements (onLoad) */
const el = {};

/** The connection and what the robot said */
const link = {
    websocket: null,
    connected: false,
    /** robotState (firmware web/remoteMessages.h), null until one arrives / after the connection dropped */
    state: null,
    stateTime: 0,
    /** tokenInfo: 1 = this page controls the robot, 0 = another remote, -1 = nobody (a command takes it then) */
    token: -1,
    /** "Mark in log": the robot's marks count before it - the next count confirms it arrived (null = none pending) */
    marksBefore: null
};

/** What the page asks for */
const controls = {
    /**
     * STAND UP / LIE DOWN: true = the robot stands up and follows the joysticks, false = it lies down on the
     * floor (and gets centred joysticks)
     */
    enabled: false,
    /** 4 LEGS: the front legs up, walking on the other four (taken over from the robot when the controls unlock) */
    quad: false,
    /** DANCE (four legs only): claws and body to the tempo, the right stick tilts the body */
    dance: false,
    /** The right stick tilts the body (roll / pitch) instead of walking sideways and changing the height */
    tilt: false,
    /** LEVEL: the IMU keeps the body level relative to gravity (the TILT stick then tilts from level) */
    level: false,
    /** The controls were locked on the last check (unlocking takes the robot's posture over) */
    wasLocked: true,
    /**
     * Step height slider range, mm - until the robot's limits message arrives (it sends its ranges on connecting);
     * the robot may allow less at the current height (robotState.maxStepHeight)
     */
    stepMin: 10,
    stepMax: 40
};

// ---------------------------------------------------------------- saved settings

function loadSetting(key) {
    try {
        return localStorage.getItem(key);
    } catch (e) {
        return null;   // storage blocked: the defaults
    }
}

function saveSetting(key, value) {
    try {
        localStorage.setItem(key, value);
    } catch (e) { /* storage blocked */ }
}

/** A slider that keeps its value (key): restored now, saved on every change, show() after both */
function persisted(slider, key, show) {
    let saved = loadSetting(key);
    if (saved !== null) {
        slider.value = saved;
    }
    show();
    slider.addEventListener('input', function () {
        show();
        saveSetting(key, slider.value);
    });
}

// ---------------------------------------------------------------- buttons

function setControlEnabled(enabled) {
    controls.enabled = enabled;
    el.enableButton.textContent = enabled ? "LIE DOWN" : "STAND UP";
    el.enableButton.classList.toggle("active", enabled);
    el.enableButton.classList.toggle("inactive", !enabled);
    el.main.classList.toggle("disabled", !enabled);
}

function setQuadMode(on) {
    controls.quad = on;
    el.quadButton.textContent = on ? "6 LEGS" : "4 LEGS";
    el.quadButton.classList.toggle("on", on);
}

function setDanceMode(on) {
    controls.dance = on;
    el.danceButton.textContent = on ? "STOP DANCE" : "DANCE";
    el.danceButton.classList.toggle("on", on);
}

function setTiltMode(on) {
    controls.tilt = on;
    el.stickModeButton.textContent = on ? "RIGHT: TILT" : "RIGHT: HEIGHT / CRAB";
    el.stickModeButton.classList.toggle("tilt", on);
    saveSetting(TILT_KEY, on ? "1" : "0");
}

function setLevelMode(on) {
    controls.level = on;
    el.levelButton.textContent = on ? "LEVEL: ON" : "LEVEL: OFF";
    el.levelButton.classList.toggle("on", on);
    saveSetting(LEVEL_KEY, on ? "1" : "0");
}

/** DANCE only on four legs: the controls show then, and the dance stops when the legs go down */
function showDance() {
    let state = link.state;
    let onFour = state !== null && state.mode === 'walk' && state.quadruped === true && controls.quad;
    el.danceControls.classList.toggle("shown", onFour);
    if (!onFour && controls.dance) {
        setDanceMode(false);
    }
}

function markInLog() {
    if (!link.connected) {
        return;
    }
    link.marksBefore = link.state && link.state.blackbox ? link.state.blackbox.marks : 0;
    link.websocket.send(JSON.stringify({type: "mark", data: {text: "web app"}}));
    el.markButton.textContent = "Marking...";
}

/** The robot's marks count went up: the mark arrived */
function showMark() {
    let state = link.state;
    if (link.marksBefore === null || !state || !state.blackbox) {
        return;
    }
    let marks = state.blackbox.marks;
    if (marks > link.marksBefore) {
        link.marksBefore = null;
        el.markButton.textContent = state.blackbox.state === 'recording' ? "Marked #" + marks : "Marked (not recording)";
        el.markButton.classList.add("done");
        setTimeout(function () {
            el.markButton.textContent = "Mark in log";
            el.markButton.classList.remove("done");
        }, 2000);
    }
}

// ---------------------------------------------------------------- sliders

function showSpeed() {
    el.speedValue.textContent = el.speedSlider.value;
}

/**
 * Step height to send, mm: the slider, but not above what the robot can lift at its current height
 * (robotState.maxStepHeight). The slider keeps the wish - it applies again when the body goes lower.
 */
function stepHeight() {
    let wanted = Number(el.stepSlider.value);
    if (link.state !== null && link.state.maxStepHeight !== undefined) {
        return Math.max(controls.stepMin, Math.min(wanted, Math.floor(link.state.maxStepHeight)));
    }
    return wanted;
}

function showStep() {
    let sent = stepHeight();
    let wanted = Number(el.stepSlider.value);
    el.stepValue.textContent = sent;
    el.stepNote.textContent = sent < wanted ? "max at this height (set " + wanted + ")" : "";
}

function showTempo() {
    el.tempoValue.textContent = el.tempoSlider.value;
}

/** The robot's ranges (limits message) -> the sliders: speed, step height, tempo (a saved value outside is clamped) */
function applyLimits(limits) {
    function range(slider, values) {
        if (Array.isArray(values) && values.length >= 2) {
            slider.min = values[0];
            slider.max = values[1];
        }
    }
    range(el.speedSlider, limits.speed);
    if (Array.isArray(limits.stepHeight) && limits.stepHeight.length >= 2) {
        controls.stepMin = limits.stepHeight[0];
        controls.stepMax = limits.stepHeight[1];
    }
    range(el.stepSlider, [controls.stepMin, controls.stepMax]);
    range(el.tempoSlider, limits.tempo);
    showTempo();
    showSpeed();
    showStep();
}

/**
 * The robot's speed governor (firmware gait/governor.h): when it slows the walk down, say so under the speed slider -
 * otherwise a slower robot than the slider looks like a fault
 */
function showGovernor() {
    let state = link.state;
    let governor = state && state.mode === 'walk' && state.governor !== undefined ? state.governor : 1;
    if (governor >= 0.97 || !controls.enabled) {
        el.speedNote.textContent = "";
        return;
    }
    // the commanded body speed like the firmware (gait/stickCommand.h): left y forward, right x sideways - not in
    // the stick mode TILT (the right stick tilts then)
    let limit = Number(el.speedSlider.value);
    let sideways = controls.tilt ? 0 : Number(joyRight.GetX());
    let speed = Math.min(limit, Math.hypot(sideways, Number(joyLeft.GetY())) / 100 * limit);
    let percent = Math.round(governor * 100);
    el.speedNote.textContent = speed > 5
        ? "limited to ~" + Math.round(speed * governor) + " mm/s (" + percent + " %) - the legs can't keep up"
        : "turning limited to " + percent + " % - the legs can't keep up";
}

// ---------------------------------------------------------------- lock and status

/**
 * [title, detail] if another remote controls the robot (firmware web/controlToken.h): the serial link and the
 * simulator come before this page; another page keeps it until it disconnects
 */
function controllerLock() {
    switch (link.state.controller) {
        case 'serial':
            return ["Controlled over USB", "A computer on the robot's serial port controls it"];
        case 'simulator':
            return ["The simulator controls the robot", "Untick \"Control robot\" in the simulator to drive from here"];
        case 'app':
            return link.token === 0 ? ["Another remote controls the robot", "It drives until it disconnects"] : null;
        default:
            return null;
    }
}

/** [title, detail] why the robot does not take commands from here, null if it does */
function lockReason() {
    if (!link.connected) {
        return ["No connection to the robot", "Connect to its Wi-Fi (H2S_HEX) - reconnecting..."];
    }
    let timeout = link.token === 1 ? STATE_TIMEOUT_MS : OBSERVER_STATE_TIMEOUT_MS;
    if (link.state === null || Date.now() - link.stateTime > timeout) {
        return ["The robot does not report its state", "Connection stalled - or the robot's firmware is older than this page"];
    }
    switch (link.state.mode) {
        case 'walk':
            return !link.state.accepts ? ["Walking could not start", "No reachable start pose - see the robot's display"]
                : controllerLock();
        case 'walkStarting':
            return ["Walk mode is starting...", "Hands off the robot"];
        case 'manualStarting':
        case 'manual':
            return ["Manual mode (simulator)", "The simulator sets the legs - switch to Walk there or in the robot's menu"];
        case 'calibration':
            return ["Servo calibration is running", "Hold the robot's joystick to go back to its menu, then pick Walk"];
        case 'servoTest':
            return ["Servo test is running", "Hold the robot's joystick to go back to its menu, then pick Walk"];
        default:
            return ["Walk mode is not active", "Pick \"Walk\" in the menu on the robot's display (its joystick: up/down, press)"];
    }
}

/** The robot's posture counts as up (on its legs or getting there): unlocking keeps it up (STAND UP pressed) */
function isUp(posture) {
    return posture === 'standing' || posture === 'standingUp' || posture === 'raisingLegs' || posture === 'loweringLegs';
}

/** Lock or unlock the controls (the overlay with the reason) - on every message and periodically (timeouts) */
function updateLock() {
    let reason = lockReason();
    let locked = reason !== null;
    el.main.classList.toggle("locked", locked);
    if (locked) {
        el.lockTitle.textContent = reason[0];
        el.lockDetail.textContent = reason[1];
        // the robot must not stand up by itself when walk mode becomes active - STAND UP again then
        if (controls.enabled) {
            setControlEnabled(false);
        }
    } else if (controls.wasLocked) {
        // walk mode just became active: the buttons show what the robot does
        setControlEnabled(isUp(link.state.posture));
        setQuadMode(link.state.quadruped === true);
    }
    controls.wasLocked = locked;
    showStatus();
}

const POSTURES = {resting: "Lying", standingUp: "Standing up...", standing: "Standing", lyingDown: "Lying down...",
    raisingLegs: "Raising the front legs...", loweringLegs: "Lowering the front legs..."};

/** The battery line into element: volts (the minimum of the last second), red when low */
function showBattery(element, state) {
    if (state.battery === null || state.battery === undefined) {
        element.append("battery ?");
        return;
    }
    let text = state.battery.toFixed(2) + " V (min " + state.batteryMin.toFixed(2) + ")";
    if (state.batteryLow) {
        let low = document.createElement("span");
        low.className = "low";
        low.textContent = "LOW " + text;
        element.append(low);
    } else {
        element.append(text);
    }
}

/**
 * The IMU's note (robotState imu / imuCalibration, firmware since 2026-10-25): its level calibration in progress - STAND
 * UP waits for it after power on, so the robot does not seem to ignore the button - or the robot tipped over / upside down
 */
function imuNote(state) {
    if (state.servosOff) {   // the robot cut its servos: tipped over (pick walk mode again once it stands)
        return " · SERVOS OFF: " + (state.servosOff.reason === 'tipped' ? "tipped over" : "tilt not held");
    }
    if (state.levelling && state.levelling.limited) {
        return " · slope beyond range";
    }
    if (state.levelling && state.levelling.frozen) {
        return " · level: no IMU";
    }
    if (state.imuCalibration && state.imuCalibration.state === 'measuring') {
        return " · levelling the IMU, keep still";
    }
    if (state.imu && state.imu.state === 'tipped') {
        return " · TIPPED OVER";
    }
    if (state.imu && state.imu.state === 'upsideDown') {
        return " · UPSIDE DOWN";
    }
    return "";
}

/** The robot's state under the buttons and on the lock overlay (text only - nothing from the robot as HTML) */
function showStatus() {
    let state = link.state;
    el.status.textContent = "";
    el.lockStatus.textContent = "";
    if (state === null || !link.connected) {
        el.status.textContent = "-";
        return;
    }
    showMark();
    showGovernor();
    showDance();
    if (state.mode === 'walk') {
        let tilt = state.roll !== undefined && (Math.abs(state.roll) >= 0.5 || Math.abs(state.pitch) >= 0.5)
            ? " · tilt " + state.roll.toFixed(0) + "° / " + state.pitch.toFixed(0) + "°" : "";
        let legs = state.dancing ? " dancing" : state.quadruped && state.posture === 'standing' ? " on four" : "";
        let recording = state.blackbox && state.blackbox.state === 'recording' ? " · REC" : "";
        el.status.append((POSTURES[state.posture] || state.posture) + legs + " · " + state.height.toFixed(0) + " mm"
            + tilt + imuNote(state) + recording, document.createElement("br"));
    }
    showBattery(el.status, state);
    el.lockStatus.append("robot: " + state.mode + imuNote(state) + " · ");
    showBattery(el.lockStatus, state);
}

// ---------------------------------------------------------------- the connection

function connect() {
    link.websocket = new WebSocket(GATEWAY);
    link.websocket.onopen = onOpen;
    link.websocket.onclose = onClose;
    link.websocket.onmessage = onMessage;
}

function onOpen() {
    link.connected = true;
    el.main.classList.remove('inactive');
    el.main.classList.add('active');
}

function onClose() {
    link.connected = false;
    link.state = null;
    link.token = -1;
    el.main.classList.add('inactive');
    el.main.classList.remove('active');
    // never resume walking by itself after the connection comes back (the robot lies down then)
    setControlEnabled(false);
    setTimeout(connect, 2000);
}

function onMessage(event) {
    let message;
    try {
        message = JSON.parse(event.data);
    } catch (e) {
        return;
    }
    if (message.type === 'robotState') {
        link.state = message.data;
        link.stateTime = Date.now();
        updateLock();
        showStep();
    } else if (message.type === 'tokenInfo') {
        link.token = message.data.token;
        updateLock();
    } else if (message.type === 'limits') {
        applyLimits(message.data);
    }
}

/**
 * controlUpdate (firmware web/remoteCommands.h), every 50 ms also when nothing changed: the robot treats a command
 * older than 500 ms as centred joysticks (a lost connection = stop). Nothing while locked: a page opened or reloaded
 * while the robot walks must not make it lie down before it knows the robot's posture (no commands = the robot stops
 * and keeps its posture).
 */
function sendControl() {
    if (link.websocket.readyState !== WebSocket.OPEN || lockReason() !== null) {
        return;
    }
    let enabled = controls.enabled;
    // joy.js returns the values as strings
    let axis = function (value) {
        return enabled ? Number(value) : 0;
    };
    link.websocket.send(JSON.stringify({
        type: "controlUpdate",
        data: {
            joyLeft: {x: axis(joyLeft.GetX()), y: axis(joyLeft.GetY())},
            joyRight: {x: axis(joyRight.GetX()), y: axis(joyRight.GetY())},
            // walking speed at full stick, mm/s (within the robot's limits.speed)
            maxSpeed: Number(el.speedSlider.value),
            // foot lift of the steps, mm (within limits.stepHeight; the robot lowers it where it can't lift)
            stepHeight: stepHeight(),
            // stand up and walk / lie down
            active: enabled,
            // the right stick tilts the body (the firmware maps it: x roll, y pitch, full = limits.tilt degrees)
            tilt: controls.tilt,
            // the front legs up, walking on four (applied once standing; lying down leaves it)
            quadruped: controls.quad,
            // on four legs: dance on the spot to the tempo (bpm), the right stick tilts
            dance: controls.dance,
            tempo: Number(el.tempoSlider.value),
            // the IMU levels the body (relative to gravity; the TILT stick tilts from level)
            level: controls.level,
            time: Date.now()
        }
    }));
}

window.addEventListener('load', onLoad);

function onLoad() {
    for (let id of ["enableButton", "quadButton", "levelButton", "danceButton", "danceControls", "stickModeButton", "markButton",
            "speedSlider", "speedValue", "speedNote", "stepSlider", "stepValue", "stepNote", "tempoSlider", "tempoValue",
            "status", "lockTitle", "lockDetail", "lockStatus"]) {
        el[id] = document.getElementById(id);
    }
    el.main = document.getElementById("mainContainer");

    el.enableButton.addEventListener('click', function () {
        setControlEnabled(!controls.enabled);
    });
    el.quadButton.addEventListener('click', function () {
        setQuadMode(!controls.quad);
    });
    el.levelButton.addEventListener('click', function () {
        setLevelMode(!controls.level);
    });
    el.danceButton.addEventListener('click', function () {
        setDanceMode(!controls.dance);
    });
    el.stickModeButton.addEventListener('click', function () {
        setTiltMode(!controls.tilt);
    });
    el.markButton.addEventListener('click', markInLog);
    setTiltMode(loadSetting(TILT_KEY) === "1");
    setLevelMode(loadSetting(LEVEL_KEY) === "1");

    el.stepSlider.min = controls.stepMin;
    el.stepSlider.max = controls.stepMax;
    persisted(el.speedSlider, SPEED_KEY, showSpeed);
    persisted(el.stepSlider, STEP_KEY, showStep);
    persisted(el.tempoSlider, TEMPO_KEY, showTempo);

    setControlEnabled(false);
    updateLock();
    setInterval(updateLock, 250);
    connect();
    setInterval(sendControl, 50);
}
