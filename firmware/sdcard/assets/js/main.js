// Two joy.js canvases need their own ids
let joyleft = new JoyStick('joystickLeft', {title: 'canvasLeft'});
let joyRight = new JoyStick('joystickRight', {title: 'canvasRight'});
const MODE = 'prod'; //dev/prod
const SPEED_KEY = 'hexapod.maxSpeed';

var gateway = `ws://${window.location.hostname}/ws`;
var websocket;

let enableButton;
let speedSlider;
let speedValue;
/**
 * STAND UP / LIE DOWN: true = the robot stands up and follows the joysticks, false = it lies down on the
 * floor (and gets centred joysticks)
 */
let controlEnabled = false;

function initWebSocket() {
    console.log('Trying to open a WebSocket connection...');
    websocket = new WebSocket(gateway);
    websocket.onopen    = onOpen;
    websocket.onclose   = onClose;
    websocket.onmessage = onMessage;
}
function onOpen(event) {
    console.log('Connection opened');
    let e = document.getElementById('mainContainer');
    e.classList.remove('inactive');
    e.classList.add('active');
}

function onClose(event) {
    console.log('Connection closed');
    let e = document.getElementById('mainContainer');
    e.classList.add('inactive');
    e.classList.remove('active');
    // never resume walking by itself after the connection comes back (the robot lies down then)
    setControlEnabled(false);
    setTimeout(initWebSocket, 2000);
}
function onMessage(event) {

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

window.addEventListener('load', onLoad);

function onLoad(event) {
    enableButton = document.getElementById("enableButton");
    speedSlider = document.getElementById("speedSlider");
    speedValue = document.getElementById("speedValue");

    enableButton.addEventListener('click', function(){
        setControlEnabled(!controlEnabled);
    });
    setControlEnabled(false);

    try {
        let saved = localStorage.getItem(SPEED_KEY);
        if (saved !== null) { speedSlider.value = saved; }
    } catch (e) { /* storage blocked - keep the default */ }
    showSpeed();
    speedSlider.addEventListener('input', function(){
        showSpeed();
        try { localStorage.setItem(SPEED_KEY, speedSlider.value); } catch (e) {}
    });

    initWebSocket();

    // controlUpdate (firmware web/dataPacketTypes/ControllUpdatePacket.h) every 50 ms, also when nothing
    // changed: the robot treats a command older than 500 ms as a centred joystick (lost connection = stop)
    setInterval(function(){
        if(MODE === "prod" && websocket.readyState !== WebSocket.OPEN){ return; }
        // joy.js returns the values as strings
        let enabled = controlEnabled;
        let data = {
            type: "controlUpdate",
            data: {
                joyLeft: {x: enabled ? Number(joyleft.GetX()) : 0, y: enabled ? Number(joyleft.GetY()) : 0},
                joyRight: {x: enabled ? Number(joyRight.GetX()) : 0, y: enabled ? Number(joyRight.GetY()) : 0},
                // walking speed at full stick, mm/s (the robot clamps it to 20..160)
                maxSpeed: Number(speedSlider.value),
                // stand up and walk / lie down
                active: enabled,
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
