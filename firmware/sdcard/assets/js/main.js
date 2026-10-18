let joyleft = new JoyStick('joystickLeft');
let joyRight = new JoyStick('joystickRight');
const MODE = 'prod'; //dev/prod


var gateway = `ws://${window.location.hostname}/ws`;
var websocket;

let enableButton;
let hexState = false;

function initWebSocket() {
    console.log('Trying to open a WebSocket connection...');
    websocket = new WebSocket(gateway);
    websocket.onopen    = onOpen;
    websocket.onclose   = onClose;
    websocket.onmessage = onMessage; // <-- add this line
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
    setTimeout(initWebSocket, 2000);
}
function onMessage(event) {

}

window.addEventListener('load', onLoad);

function onLoad(event) {
    initWebSocket();

    enableButton = document.getElementById("enableButton");
    enableButton.addEventListener('click', function(){
        if(hexState){
            enableButton.textContent = "ON"
            enableButton.classList.remove("active")
            enableButton.classList.add("inactive");
        }else{
            enableButton.textContent = "OFF"
            enableButton.classList.add("active");
            enableButton.classList.remove("inactive");
        }
        hexState =!hexState;
    });
    enableButton.textContent = "ON"
    enableButton.classList.add("inavtive");

    // controlUpdate (firmware web/dataPacketTypes/ControllUpdatePacket.h) every 50 ms, also when nothing
    // changed: the robot treats a command older than 500 ms as a centred joystick (lost connection = stop)
    setInterval(function(){
        if(MODE === "prod" && websocket.readyState !== WebSocket.OPEN){ return; }
        let data = {
            type: "controlUpdate",
            data: {
                // joy.js returns the values as strings
                joyLeft: {x: Number(joyleft.GetX()), y: Number(joyleft.GetY())},
                joyRight: {x: Number(joyRight.GetX()), y: Number(joyRight.GetY())},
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
