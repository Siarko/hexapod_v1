//JOYSTICK PINS
#define JOY_UP 36
#define JOY_DOWN 32
#define JOY_LEFT 39
#define JOY_RIGHT 35
#define JOY_PRESS 34 

// leg lengths in 0.1 mm (old Leg class); the gait code uses Gait::RobotGeometry (mm)
#define COXA_LENGTH_DMM 270
#define FEMUR_LENGTH_DMM 425
#define TIBIA_LENGTH_DMM 890
//Servo pulses => 750 - 2250 us
//Value of 4 is 1 us
#define SERVO_MIN 750
#define SERVO_MAX 2250
#define SERVO_MOVEMENT_ANGLE 145
#define SERVO_FREQUENCY 50
//Servo movement for maestro
#define MAESTRO_SERVO_MIN SERVO_MIN*4
#define MAESTRO_SERVO_MAX SERVO_MAX*4

//LEG SERVO DEFINITION
#define COXA_1 15
#define COXA_2 11
#define COXA_3 8
#define COXA_4 5
#define COXA_5 2
#define COXA_6 17

#define FEMUR_1 13
#define FEMUR_2 9
#define FEMUR_3 7
#define FEMUR_4 4
#define FEMUR_5 1
#define FEMUR_6 12

#define TIBIA_1 14
#define TIBIA_2 10
#define TIBIA_3 6
#define TIBIA_4 3
#define TIBIA_5 0
#define TIBIA_6 16

//LEG SERVO ANGLE OFFSET - servo command at geometric angle 0, degrees
//(on-board calibration 2026-10-18 after re-seating the horns; NVS overrides these if saved)
#define OFFSET_COXA_1 73.0
#define OFFSET_COXA_2 73.0
#define OFFSET_COXA_3 78.0
#define OFFSET_COXA_4 73.0
#define OFFSET_COXA_5 69.0
#define OFFSET_COXA_6 79.0

#define OFFSET_FEMUR_1 85.0
#define OFFSET_FEMUR_2 88.0
#define OFFSET_FEMUR_3 82.0
#define OFFSET_FEMUR_4 80.0
#define OFFSET_FEMUR_5 82.0
#define OFFSET_FEMUR_6 86.0

#define OFFSET_TIBIA_1 14.0
#define OFFSET_TIBIA_2 19.0
#define OFFSET_TIBIA_3 11.5
#define OFFSET_TIBIA_4 19.0
#define OFFSET_TIBIA_5 8.0
#define OFFSET_TIBIA_6 9.0

//LEG SERVO DIRECTIONS - true = servo turns the other way than the kinematics' positive direction
//(servo test 2026-10-18: all legs behave the same; a growing coxa command turns clockwise seen
//from above, the kinematics count counter-clockwise -> every coxa inverted)
#define INVERT_COXA_1 true
#define INVERT_COXA_2 true
#define INVERT_COXA_3 true
#define INVERT_COXA_4 true
#define INVERT_COXA_5 true
#define INVERT_COXA_6 true

#define INVERT_FEMUR_1 false
#define INVERT_FEMUR_2 false
#define INVERT_FEMUR_3 false
#define INVERT_FEMUR_4 false
#define INVERT_FEMUR_5 false
#define INVERT_FEMUR_6 false

#define INVERT_TIBIA_1 false
#define INVERT_TIBIA_2 false
#define INVERT_TIBIA_3 false
#define INVERT_TIBIA_4 false
#define INVERT_TIBIA_5 false
#define INVERT_TIBIA_6 false

//LEG POSITIONS - firmware leg number (1-6) at each place on the body, seen from above with the front up.
//Used by the gait (the planner numbers the legs around the body: left front, left middle, left back,
//right back, right middle, right front). 0 = not known yet -> no walking, the legs are not driven.
//(user 2026-10-18: legs 1-6 go clockwise seen from above, starting at the right front)
#define LEG_LEFT_FRONT 6
#define LEG_LEFT_MIDDLE 5
#define LEG_LEFT_BACK 4
#define LEG_RIGHT_BACK 3
#define LEG_RIGHT_MIDDLE 2
#define LEG_RIGHT_FRONT 1

//BATTERY SENSE - VBAT -> zener -> divider -> ADC (docs/firmware.md "Board hardware")
#define BATTERY_SENSE_PIN 33
//cells in series: 2S -> 0 dB ADC attenuation (pin < ~0.4 V), 3S -> 11 dB
#define BATTERY_CELLS 2
//VBAT = BATTERY_OFFSET_V + BATTERY_SCALE * V_pin. Calibrated 2026-10-18 against a lab supply, 5 points
//7.0-8.4 V, fit error +-0.03 V (the schematic's nominal 6.8 / 4.24 read 0.3-0.4 V high: at ~40 uA the
//zener conducts from ~6.3 V). Measurable from ~6.7 V (ADC raw 0 below).
#define BATTERY_OFFSET_V 6.301f
#define BATTERY_SCALE 4.929f

//BODY HEIGHTS (coxa plane above the floor), mm
//lying on the belly - measure on the robot; the rest pose lifts the feet 2 mm above the floor from there
#define BODY_REST_HEIGHT 20.0f
//after standing up (50 until 2026-10-19 - user: 80)
#define BODY_STAND_HEIGHT 80.0f
