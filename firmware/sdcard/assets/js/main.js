// Two joy.js canvases need their own ids
let joyleft = new JoyStick('joystickLeft', {title: 'canvasLeft'});
let joyRight = new JoyStick('joystickRight', {title: 'canvasRight'});
const MODE = 'prod'; //dev/prod
const SPEED_KEY = 'hexapod.maxSpeed';
const STEP_KEY = 'hexapod.stepHeight';
/**
 * Step height slider range, mm - until the robot's limits message arrives (firmware web/remoteMessages.h; it sends
 * its ranges on connecting); the robot may allow less at the current height (robotState.maxStepHeight)
 */
let stepMin = 10;
let stepMax = 40;

var gateway = `ws://${window.location.hostname}/ws`;
var websocket;

let enableButton;
let speedSlider;
let speedValue;
let stepSlider;
let stepValue;
/**
 * STAND UP / LIE DOWN: true = the robot stands up and follows the joysticks, false = it lies down on the
 * floor (and gets centred joysticks)
 */
let controlEnabled = false;
/** 4 LEGS: the front legs up, walking on the other four (taken over from the robot when the controls unlock) */
let quadMode = false;
/** DANCE (four legs only): claws and body to the tempo, the right stick tilts the body */
let danceMode = false;
const TEMPO_KEY = 'hexapod.tempo';
/** The right stick tilts the body (roll / pitch) instead of walking sideways and changing the height */
let tiltMode = false;
const TILT_KEY = "hexapod.tiltMode";

function setQuadMode(on) {
    quadMode = on;
    let button = document.getElementById('quadButton');
    button.textContent = on ? "6 LEGS" : "4 LEGS";
    button.classList.toggle("on", on);
}

function setDanceMode(on) {
    danceMode = on;
    let button = document.getElementById('danceButton');
    button.textContent = on ? "STOP DANCE" : "DANCE";
    button.classList.toggle("on", on);
}

/** DANCE only on four legs: the controls show then, and the dance stops when the legs go down */
function showDance() {
    let onFour = robotState !== null && robotState.mode === 'walk' && robotState.quadruped === true && quadMode;
    document.getElementById('danceControls').classList.toggle("shown", onFour);
    if (!onFour && danceMode) {
        setDanceMode(false);
    }
}

function setTiltMode(on) {
    tiltMode = on;
    let button = document.getElementById('stickModeButton');
    button.textContent = on ? "RIGHT: TILT" : "RIGHT: HEIGHT / CRAB";
    button.classList.toggle("tilt", on);
    try { localStorage.setItem(TILT_KEY, on ? "1" : "0"); } catch (e) {}
}

/**
 * robotState from the robot (firmware web/dataPacketTypes/RobotStatePacket.h), sent every 200 ms.
 * The controls are locked unless the robot is in walk mode and the state is recent.
 */
const STATE_TIMEOUT_MS = 1000;
let connected = false;
let robotState = null;
let stateTime = 0;
let wasLocked = true;
/** tokenInfo: 1 = this page controls the robot, 0 = another remote, -1 = nobody (a command takes it then) */
let token = -1;

function initWebSocket() {
    console.log('Trying to open a WebSocket connection...');
    websocket = new WebSocket(gateway);
    websocket.onopen    = onOpen;
    websocket.onclose   = onClose;
    websocket.onmessage = onMessage;
}
function onOpen(event) {
    console.log('Connection opened');
    connected = true;
    let e = document.getElementById('mainContainer');
    e.classList.remove('inactive');
    e.classList.add('active');
}

function onClose(event) {
    console.log('Connection closed');
    connected = false;
    robotState = null;
    token = -1;
    let e = document.getElementById('mainContainer');
    e.classList.add('inactive');
    e.classList.remove('active');
    // never resume walking by itself after the connection comes back (the robot lies down then)
    setControlEnabled(false);
    setTimeout(initWebSocket, 2000);
}
function onMessage(event) {
    let message;
    try {
        message = JSON.parse(event.data);
    } catch (e) {
        return;
    }
    if (message.type === 'robotState') {
        robotState = message.data;
        stateTime = Date.now();
        updateLock();
        showStep();
    } else if (message.type === 'tokenInfo') {
        token = message.data.token;
        updateLock();
    } else if (message.type === 'limits') {
        applyLimits(message.data);
    }
}

/** The robot's ranges (limits message) -> the sliders: speed, step height, tempo (a saved value outside is clamped) */
function applyLimits(limits) {
    function range(slider, values) {
        if (Array.isArray(values) && values.length >= 2) {
            slider.min = values[0];
            slider.max = values[1];
        }
    }
    range(speedSlider, limits.speed);
    if (Array.isArray(limits.stepHeight) && limits.stepHeight.length >= 2) {
        stepMin = limits.stepHeight[0];
        stepMax = limits.stepHeight[1];
    }
    range(stepSlider, [stepMin, stepMax]);
    let tempoSlider = document.getElementById('tempoSlider');
    range(tempoSlider, limits.tempo);
    document.getElementById('tempoValue').textContent = tempoSlider.value;
    showSpeed();
    showStep();
}

/**
 * [title, detail] if another remote controls the robot (firmware web/controlToken.h): the serial link and the
 * simulator come before this page; another page keeps it until it disconnects
 */
function controllerLock() {
    switch (robotState.controller) {
        case 'serial':
            return ["Controlled over USB", "A computer on the robot's serial port controls it"];
        case 'simulator':
            return ["The simulator controls the robot", "Untick \"Control robot\" in the simulator to drive from here"];
        case 'app':
            return token === 0 ? ["Another remote controls the robot", "It drives until it disconnects"] : null;
        default:
            return null;
    }
}

/** [title, detail] why the robot does not take commands from here, null if it does */
function lockReason() {
    if (!connected) {
        return ["No connection to the robot", "Connect to its Wi-Fi (H2S_HEX) - reconnecting..."];
    }
    if (robotState === null || Date.now() - stateTime > STATE_TIMEOUT_MS) {
        return ["The robot does not report its state", "Connection stalled - or the robot's firmware is older than this page"];
    }
    switch (robotState.mode) {
        case 'walk':
            return !robotState.accepts ? ["Walking could not start", "No reachable start pose - see the robot's display"]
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

const POSTURES = {resting: "Lying", standingUp: "Standing up...", standing: "Standing", lyingDown: "Lying down...",
    raisingLegs: "Raising the front legs...", loweringLegs: "Lowering the front legs..."};

/**
 * The robot's speed governor (firmware GaitPlanner::governor): when it slows the walk down, say so under the
 * speed slider - otherwise a slower robot than the slider looks like a fault
 */
function showGovernor() {
    let note = document.getElementById('speedNote');
    let governor = robotState && robotState.mode === 'walk' && robotState.governor !== undefined ? robotState.governor : 1;
    if (governor >= 0.97 || !controlEnabled) {
        note.textContent = "";
        return;
    }
    // the commanded body speed like the firmware (GaitDriver::fromCommand): right x sideways, left y forward
    let limit = Number(speedSlider.value);
    let speed = Math.min(limit, Math.hypot(Number(joyRight.GetX()), Number(joyleft.GetY())) / 100 * limit);
    let percent = Math.round(governor * 100);
    note.textContent = speed > 5
        ? "limited to ~" + Math.round(speed * governor) + " mm/s (" + percent + " %) - the legs can't keep up"
        : "turning limited to " + percent + " % - the legs can't keep up";
}

/** "REC" while the black box records (firmware blackbox/blackbox.h) */
function recordingText(state) {
    return state.blackbox && state.blackbox.state === 'recording' ? ' · REC' : '';
}

/** "Mark in log": the marks count from the robot confirms it arrived */
let marksBefore = null;

function markInLog() {
    if (!connected) {
        return;
    }
    marksBefore = robotState && robotState.blackbox ? robotState.blackbox.marks : 0;
    websocket.send(JSON.stringify({type: "mark", data: {text: "web app"}}));
    let button = document.getElementById('markButton');
    button.textContent = "Marking...";
}

function showMark() {
    let button = document.getElementById('markButton');
    if (marksBefore === null || !robotState || !robotState.blackbox) {
        return;
    }
    let marks = robotState.blackbox.marks;
    if (marks > marksBefore) {
        marksBefore = null;
        button.textContent = robotState.blackbox.state === 'recording' ? "Marked #" + marks : "Marked (not recording)";
        button.classList.add("done");
        setTimeout(function () {
            button.textContent = "Mark in log";
            button.classList.remove("done");
        }, 2000);
    }
}

function batteryText(state) {
    if (state.battery === null || state.battery === undefined) {
        return "battery ?";
    }
    let text = state.battery.toFixed(2) + " V (min " + state.batteryMin.toFixed(2) + ")";
    return state.batteryLow ? '<span class="low">LOW ' + text + '</span>' : text;
}

/** Lock or unlock the controls; called on every robotState and periodically (timeouts) */
function updateLock() {
    let reason = lockReason();
    let locked = reason !== null;
    document.getElementById('mainContainer').classList.toggle("locked", locked);
    if (locked) {
        document.getElementById('lockTitle').textContent = reason[0];
        document.getElementById('lockDetail').textContent = reason[1];
        // the robot must not stand up by itself when walk mode becomes active - STAND UP again then
        if (controlEnabled) {
            setControlEnabled(false);
        }
    } else if (wasLocked) {
        // walk mode just became active: the button shows what the robot does
        setControlEnabled(robotState.posture === 'standing' || robotState.posture === 'standingUp'
            || robotState.posture === 'raisingLegs' || robotState.posture === 'loweringLegs');
        setQuadMode(robotState.quadruped === true);
    }
    wasLocked = locked;

    let status = document.getElementById('status');
    let lockStatus = document.getElementById('lockStatus');
    if (robotState !== null && connected) {
        let battery = batteryText(robotState);
        showMark();
        showGovernor();
        showDance();
        if (robotState.mode === 'walk') {
            let tilt = robotState.roll !== undefined && (Math.abs(robotState.roll) >= 0.5 || Math.abs(robotState.pitch) >= 0.5)
                ? " · tilt " + robotState.roll.toFixed(0) + "° / " + robotState.pitch.toFixed(0) + "°" : "";
            let legs = robotState.dancing ? " dancing" : robotState.quadruped && robotState.posture === 'standing' ? " on four" : "";
            status.innerHTML = (POSTURES[robotState.posture] || robotState.posture) + legs + " · "
                + robotState.height.toFixed(0) + " mm" + tilt + recordingText(robotState) + "<br>" + battery;
        } else {
            status.innerHTML = battery;
        }
        lockStatus.innerHTML = "robot: " + robotState.mode + " · " + battery;
    } else {
        status.textContent = "-";
        lockStatus.textContent = "";
    }
}

function setControlEnabled(enabled) {
    controlEnabled = enabled;
    enableButton.textContent = enabled ? "LIE DOWN" : "STAND UP";
    enableButton.classList.toggle("active", enabled);
    enableButton.classList.toggle("inactive", !enabled);
    document.getElementById('mainContainer').classList.toggle("disabled", !enabled);
}

function showSpeed() {
    speedValue.textContent = speedSlider.value;
}

/**
 * Step height to send, mm: the slider, but not above what the robot can lift at its current height
 * (robotState.maxStepHeight). The slider keeps the wish - it applies again when the body goes lower.
 */
function stepHeight() {
    let wanted = Number(stepSlider.value);
    if (robotState !== null && robotState.maxStepHeight !== undefined) {
        return Math.max(stepMin, Math.min(wanted, Math.floor(robotState.maxStepHeight)));
    }
    return wanted;
}

function showStep() {
    let sent = stepHeight();
    let wanted = Number(stepSlider.value);
    stepValue.textContent = sent;
    document.getElementById('stepNote').textContent = sent < wanted ? "max at this height (set " + wanted + ")" : "";
}

window.addEventListener('load', onLoad);

function onLoad(event) {
    enableButton = document.getElementById("enableButton");
    speedSlider = document.getElementById("speedSlider");
    speedValue = document.getElementById("speedValue");
    stepSlider = document.getElementById("stepSlider");
    stepValue = document.getElementById("stepValue");

    enableButton.addEventListener('click', function(){
        setControlEnabled(!controlEnabled);
    });
    document.getElementById('markButton').addEventListener('click', markInLog);
    document.getElementById('quadButton').addEventListener('click', function () {
        setQuadMode(!quadMode);
    });
    document.getElementById('danceButton').addEventListener('click', function () {
        setDanceMode(!danceMode);
    });
    let tempoSlider = document.getElementById('tempoSlider');
    try {
        let saved = localStorage.getItem(TEMPO_KEY);
        if (saved !== null) { tempoSlider.value = saved; }
    } catch (e) {}
    document.getElementById('tempoValue').textContent = tempoSlider.value;
    tempoSlider.addEventListener('input', function () {
        document.getElementById('tempoValue').textContent = tempoSlider.value;
        try { localStorage.setItem(TEMPO_KEY, tempoSlider.value); } catch (e) {}
    });
    document.getElementById('stickModeButton').addEventListener('click', function () {
        setTiltMode(!tiltMode);
    });
    let savedTilt = null;
    try { savedTilt = localStorage.getItem(TILT_KEY); } catch (e) {}
    setTiltMode(savedTilt === "1");
    setControlEnabled(false);
    updateLock();
    setInterval(updateLock, 250);

    try {
        let saved = localStorage.getItem(SPEED_KEY);
        if (saved !== null) { speedSlider.value = saved; }
    } catch (e) { /* storage blocked - keep the default */ }
    showSpeed();
    speedSlider.addEventListener('input', function(){
        showSpeed();
        try { localStorage.setItem(SPEED_KEY, speedSlider.value); } catch (e) {}
    });

    stepSlider.min = stepMin;
    stepSlider.max = stepMax;
    try {
        let saved = localStorage.getItem(STEP_KEY);
        if (saved !== null) { stepSlider.value = saved; }
    } catch (e) { /* storage blocked - keep the default */ }
    showStep();
    stepSlider.addEventListener('input', function(){
        showStep();
        try { localStorage.setItem(STEP_KEY, stepSlider.value); } catch (e) {}
    });

    initWebSocket();

    // controlUpdate (firmware web/dataPacketTypes/ControllUpdatePacket.h) every 50 ms, also when nothing
    // changed: the robot treats a command older than 500 ms as a centred joystick (lost connection = stop)
    setInterval(function(){
        if(MODE === "prod" && websocket.readyState !== WebSocket.OPEN){ return; }
        // nothing while locked: a page opened or reloaded while the robot walks must not make it lie down
        // before it knows the robot's posture (no commands = the robot stops and keeps its posture)
        if(MODE === "prod" && lockReason() !== null){ return; }
        // joy.js returns the values as strings
        let enabled = controlEnabled;
        let data = {
            type: "controlUpdate",
            data: {
                joyLeft: {x: enabled ? Number(joyleft.GetX()) : 0, y: enabled ? Number(joyleft.GetY()) : 0},
                joyRight: {x: enabled ? Number(joyRight.GetX()) : 0, y: enabled ? Number(joyRight.GetY()) : 0},
                // walking speed at full stick, mm/s (the robot clamps it to 20..160)
                maxSpeed: Number(speedSlider.value),
                // foot lift of the steps, mm (the robot clamps it to 10..40 and lowers it where it can't lift)
                stepHeight: stepHeight(),
                // stand up and walk / lie down
                active: enabled,
                // the right stick tilts the body (the firmware maps it: x roll, y pitch, full = 20 deg)
                tilt: tiltMode,
                // the front legs up, walking on four (applied once standing; lying down leaves it)
                quadruped: quadMode,
                // on four legs: dance on the spot to the tempo (bpm), the right stick tilts
                dance: danceMode,
                tempo: Number(document.getElementById('tempoSlider').value),
                time: Date.now()
            }
        }
        let stringData = JSON.stringify(data);
        if(MODE === "prod"){
            websocket.send(stringData);
        }else{
            console.log(stringData);
        }
    }, 50);
}
