#include <PololuMaestro.h>

#define RXD2 16
#define TXD2 17

//Servo pulses => 750 - 2250 us
//Value of 4 is 1 us
#define SERVO_MIN = 750
#define SERVO_MAX = 2250
//Servo movement for maestro
#define MAESTRO_SERVO_MIN = SERVO_MIN*4
#define MAESTRO_SERVO_MAX = SERVO_MAX*4

#define SERVO(x) ( (((SERVO_MAX-SERVO_MIN)*(x/100))+SERVO_MIN)*4 )

MiniMaestro maestro(Serial2);

// the setup function runs once when you press reset or power the board
void setup() {
  // initialize digital pin LED_BUILTIN as an output.
  Serial2.begin(9600);
  Serial.begin(9600);
}

// the loop function runs over and over again forever
void loop() {
  if(Serial.available() > 0){
    String received = Serial.
    String output = "> " + received;
    Serial.println(output);
  }
  //Serial.println("Hello");
  /*maestro.setSpeed(2,0);
  maestro.setAcceleration(2, 0);
  maestro.setTarget(2, 6000);
  delay(2000);

  // Configure channel 0 to move slowly and smoothly.
  maestro.setSpeed(2, 10);
  maestro.setAcceleration(2,127);

  // Set the target of channel 0 to 1750 us, and wait 2 seconds.
  maestro.setTarget(2, 7000);
  delay(2000);

  // Configure channel 0 to go more quickly and smoothly.
  maestro.setSpeed(2, 20);
  maestro.setAcceleration(2,5);

  // Set the target of channel 0 to 1250 us, and wait 2 seconds.
  maestro.setTarget(2, 5000);
  delay(2000);*/
}
