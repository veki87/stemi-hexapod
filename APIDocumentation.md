# STEMI Hexapod v2 API documentation #

Library that includes everything you need to get your STEMI hexapod walking and dancing using your mobile app :)

## LED ##

#### Functions for animated led colors. Combine these functions to get LED animations: ####

```c++
void setLed(Color color);
```
* Examples:
```c++
robot.setLed(CYAN);
```
* Arguments:
    * Color

---

```c++
void setLed(Color primarClr, Color secondarClr, uint8_t spreadRatio, int16_t direction);
```
* Exaples:
```c++
robot.setLed(PURPLE, YELLOW, 50, 30);  
robot.setLed(PURPLE, YELLOW, 50, LED_L1_ANGLE);
```
* Arguments:
    * Color,
    * Color,
    * [0,100] %,
    * [-180, 180] °

---

```c++
void setLedRotationSpeed(int8_t rotationSpeed);
```
* Example:
```c++
robot.setLedRotationSpeed(50);
```
* Units:
    * [-100,100] %

---

```c++
void setLedBlinkingSpeed(uint8_t blinkingSpeed);
```
* Example:
```c++
robot.setLedBlinkingSpeed(50);
```
* Arguments:
    * [0,100] %

---

#### Functions for static led colors - without animations (rotation and blinking don’t work when combined with these functions): ####

```c++
void setLedStatic(uint8_t ledNo, Color color);
```
* Examples:
```c++
robot.setLedStatic(4, RED);
robot.setLedStatic(LED_L2, BLUE);
```
* Arguments:
    * [0,5] led number,
    * Color

---

```c++
void setLedStatic(Color color);
```
* Examples:
```c++
robot.setLedStatic(RED);
```
* Arguments:
    * Color

---

#### Possible inputs for: ``` Color ``` ####
```c++
RED = { 255, 0, 0 };
GREEN = { 0, 255, 0 };
BLUE = { 0, 0, 255 };
YELLOW = { 255, 242, 0 };
PURPLE = { 255, 0, 255 };
CYAN = { 0, 255, 255 };
WHITE = { 255, 255, 255 };
ORANGE = { 255, 60, 0 };
BLACK = { 0, 0, 0 };
```

#### Possible inputs for: ``` ledNo ``` ####
```c++
LED_R1 = 0
LED_R2 = 1
LED_R3 = 2
LED_L1 = 5
LED_L2 = 4
LED_L3 = 3
```

#### Possible inputs for: ``` direction ``` ####
```c++
LED_R1_ANGLE  = -30
LED_R2_ANGLE = -90
LED_R3_ANGLE = -120
LED_L1_ANGLE = 30
LED_L2_ANGLE = 90
LED_L3_ANGLE = 120
```

# Movement #

```c++
void move(userPresetInputData movement, float duration = MOVE_DURATION_DEFAULT);
```
* Examples:
```c++
robot.move(FORWARD, 500);
```
* Arguments:
    * movement,
    * milliseconds (Note: duration can be specified but is not obligatory, default is infinite = -1)

---

```c++
void move(uint8_t linearVelocity, int16_t direction, int8_t angularVelocity, float duration = MOVE_DURATION_DEFAULT);
```
* Examples:
```c++
robot.move(40, 0, 0); //move forward infinitely, or until other command is called
robot.move(0, 0, 40); //rotate to the left infinitely, or until other command is called
robot.move(40, 0, 0, 5000) //move forward for 5000 miliseconds
```
* Arguments:
    * [0,100] %,
    * [-180,180] °,
    * [-100,100] %,
    * milliseconds (Note: duration can be specified but is not obligatory, default is infinite = -1)

---

```c++
void rotate(userPresetInputData rotation, float duration = MOVE_DURATION_DEFAULT);
```
* Examples:
```c++
robot.rotate(LEFT, 5000);
```
* Arguments:
    * movement,
    * milliseconds (Note: duration can be specified but is not obligatory, default is infinite = -1)

---

```c++
void tilt(userPresetInputData tiltation);
```
* Examples:
```c++
robot.tilt(LEFT);
```
* Arguments:
    * tiltation

---

```c++
void tilt(int8_t rotationXNew, int8_t rotationYNew, int8_t rotationZNew);
```
* Examples:
```c++
robot.tilt(30, 0 , 50);
```
* Arguments:
    * [-100,100] %,
    * [-100,100] %,
    * [-100,100] %
    Note: check robot axes

---

```c++
void stretch(userPresetInputData stretchment);
```
* Examples:
```c++
robot.stretch(LEFT);
```
* Arguments:
    * stretchment

---

```c++
void stretch(int8_t translationXNew, int8_t treanslationYNew);
```
* Examples:
```c++
robot.tilt(30, 0);
```
* Arguments:
    * [-100,100] %,
    * [-100,100] %
    Note: check robot axes

---

```c++
void setHeight(uint8_t height);
```
* Examples:
```c++
robot.setHeight(30);
```
* Arguments:
    * [0,100] %

---

#### Possible inputs for: ``` userPresetInputData (movement, tiltation, stretchment) ``` ####
```
FORWARD
BACKWARD
RIGHT
LEFT
RESET
```

---

## Single leg control ##

Every leg can be taken out of the walking engine and controlled on its own, by foot position or by joint angles.
All functions return immediately; the leg moves smoothly to the target in the given time (default 500 ms).
See the example "File > Examples > STEMI-hexapod > Leg-control".

```c++
void moveLeg(uint8_t leg, float x, float y, float z, uint16_t duration = 500);
```
Moves the foot to an offset from its standing (home) position. A foot that starts on the ground is lifted on the way, so it does not drag.
* Examples:
```c++
robot.moveLeg(LEG_R1, 0, 2, 6);       // lift the front right foot 6 cm, 2 cm forward
robot.moveLeg(LEG_L1, -2, 3, 6, 300); // move it in 300 ms
```
* Arguments:
    * leg,
    * [-6,6] cm, x - to the right of the robot,
    * [-6,6] cm, y - to the front of the robot,
    * [-2,8] cm, z - up from the ground,
    * milliseconds

---

```c++
void setLegAngles(uint8_t leg, float hip, float knee, float foot, uint16_t duration = 500);
```
Sets the joint angles of the leg directly.
* Examples:
```c++
robot.setLegAngles(LEG_L2, 0, 60, -60, 800); // femur up, tibia pointing outwards
```
* Arguments:
    * leg,
    * [-90,90] °, hip - positive turns the leg counterclockwise (seen from above),
    * [-90,90] °, knee - femur angle, positive is up, 0 is horizontal,
    * [-180,0] °, foot - tibia angle relative to the femur, 0 is straight, negative bends down,
    * milliseconds

---

```c++
void releaseLeg(uint8_t leg, uint16_t duration = 500); // moves the leg back home and returns it to the walking engine
void releaseAllLegs(uint16_t duration = 500);
bool isLegFree(uint8_t leg);   // true while the leg is controlled by the user
bool isLegMoving(uint8_t leg); // true until the leg reaches its target
```
* Examples:
```c++
robot.moveLeg(LEG_R1, 0, 2, 6);
delay(40);
while (robot.isLegMoving(LEG_R1)) delay(20); // wait until the leg is there
robot.releaseLeg(LEG_R1);
```

#### Walking with free legs ####
* No free legs: normal walking.
* Both front legs (`LEG_R1` + `LEG_L1`) or both back legs (`LEG_R3` + `LEG_L3`) free: the robot moves the other four feet under its center of mass and walks on them with a four leg gait. `move()` and `rotate()` work as usual.
* Any other combination: the robot stands on the remaining legs, `move()` and `rotate()` are ignored until the legs are released.

Free legs should be set while the robot is standing. A robot standing on fewer than five legs, other than the front or back pair, may not be stable.

#### Possible inputs for: ``` leg ``` ####
```c++
LEG_R1 = 0 // front right
LEG_R2 = 1 // middle right
LEG_R3 = 2 // back right
LEG_L1 = 3 // front left
LEG_L2 = 4 // middle left
LEG_L3 = 5 // back left
```

---

## Board version ##

The library detects the robot's PCB at startup and adapts battery measurement and touch pads to it.
```c++
robot.boardVersion // BOARD_LEGACY (battery measured on ADC) or BOARD_FUEL_GAUGE (2023 PCB with MAX17048 fuel gauge)
```

---

## Startup and power ##

Servos can draw more current than a weaker battery can deliver. If they do, the supply drops and the ESP32 resets. To avoid this, the robot starts its servos gradually and limits how fast they move. This behaviour is the same on both board versions.

#### Power on sequence ####

1. The battery voltage is measured with the servos off. Below 3.65 V the servos stay off and the robot enters `ROBOT_BATTERY_EMPTY_MODE`, with red blinking LEDs.
2. The servo supply is switched on gradually. The servo power switch gets a PWM signal whose duty cycle rises from 0 to 100 % over 200 ms, so the capacitors of all 18 servos do not charge in one current spike.
3. The legs are enabled one at a time, every 250 ms, in the order R1, R2, R3, L1, L2, L3, and the extra servo last. A servo that gets no pulse yet is limp and draws almost no current. The whole start takes about 2 seconds.

#### Limited speed ####

* Body pose changes, such as a dance move to the other side, are limited to 7.5 cm/s for translation and 0.75 rad/s for rotation.
* Each servo is limited to 0.20 rad per 20 ms, and to 0.08 rad per 20 ms when the battery is low.

#### Protection against a reset loop ####

If the robot resets within 3 seconds after its servos were switched on, it counts this as a failed servo start. After two failed starts in a row, the next boot keeps the servos off and enters `ROBOT_BATTERY_EMPTY_MODE` with **orange** blinking LEDs. A red blinking LED means the battery is empty. The next restart tries again normally.
```c++
robot.powerSafeMode // true when the servos were kept off after repeated failed starts
```
Switching the robot off and on again within those 3 seconds also counts as a failed start. When this happens twice in a row, the third start is orange. One restart clears it.

#### Serial output at startup ####

At 115200 baud the robot prints the reset reason, its name and the battery voltage at startup. After a failed servo start it also reports how far that start got:
```
Reset reason: power on
Previous servo start ended in a reset (1 in a row), right after servo power on, before any servo got a pulse
Name: "Mysterious Ash"
Battery voltage at start: 4.05 V
```
The report says `right after servo power on, before any servo got a pulse`, `after N of 6 legs were enabled` or `after all servos were enabled`.

#### Settings ####

All values are in `src/SharedData.h`:
```
SERVO_POWER_RAMP_MS 200       // servo supply ramp time
SERVO_SOFT_START_STEP_MS 250  // delay between enabling two legs
POSE_MAX_STEP_CM 0.15         // max body translation per 20 ms
POSE_MAX_STEP_RAD 0.015       // max body rotation per 20 ms
SERVO_SLEW_NORMAL 0.20        // max servo angle change per 20 ms [rad]
SERVO_SLEW_LOW_BATTERY 0.08   // the same, when the battery is low
POWER_FAIL_LIMIT 2            // failed servo starts in a row before the servos stay off
SERVO_START_WINDOW_MS 3000    // a reset within this time after servo power on is a failed start
MIN_TURN_ON_VOLTAGE 3.65      // minimum battery voltage to switch the servos on
```

---

## Robot name ##

Each robot has a fixed name, for example "Mysterious Ash". The name is generated from the ESP32 MAC address on every boot, so it is always the same for one robot. It is never stored, and it cannot be changed: a name written over BLE is ignored, and so is a name stored by older firmware. The robot advertises itself over BLE as "STEMI Hexapod " followed by its name.

---

## Modes ##


```c++
int8_t getMode(); //Returns ID of current mode
void enterUserMode(); //Enters user mode
void exitUserMode(); //Enters walking mode
```

#### Possible modes: ####

```
ROBOT_USER_MODE -1
ROBOT_STANDBY_MODE 0
ROBOT_WALK_MODE 1
ROBOT_DANCE_MODE 2
ROBOT_SETUP_MODE 10
ROBOT_CALIBRATION_MODE 11
ROBOT_BATTERY_EMPTY_MODE 12
```

---

## Touch sensors ##

```c++
uint8_t getTouchPattern(); //Returns touch pattern if pressed, else it returns 0 or TOUCH_000.
```
* Examples:
```c++
int touchPattern = robot.getTouchPattern();
```

#### Possible ```touchPattern``` values: ####
```
TOUCH_000 0
TOUCH_X00 1
TOUCH_0X0 2
TOUCH_XX0 3
TOUCH_00X 4
TOUCH_X0X 5
TOUCH_0XX 6
TOUCH_XXX 7
```

---

## Battery ##
```c++
float getBatteryVoltage(); //returns current battery voltage
uint8_t getBatteryPercentage(); // returns current battery percentage
```

---

## Data ##
All user input data is stored in ```userInputData```, an object made out of the following structure:
```c++
struct InputData
{
	// Movement - inherited from MovementData
    uint8_t linearVelocity; // [0,100]%
	int16_t direction; // [-180,180]degree
	int8_t  angularVelocity; // [-100,100]%

	// Pose - inherited from PoseData
	int8_t translationX; // [-100,100]%
	int8_t translationY; // [-100,100]%
	int8_t translationZ; // [-100,100]%
	int8_t rotationX; // [-100,100]%
	int8_t rotationY; // [-100,100]%
	int8_t rotationZ; // [-100,100]%
	int8_t poseSpeed; // [0,100]% - temporary [99,30]

    // Led - inherited from LedData
	uint8_t ledPrimarClr[3]; // [255]r, [255]g, [255]b
	uint8_t ledSecondarClr[3]; // [255]r, [255]g, [255]b
	int16_t ledDiretion; // [-180,180]degree
	uint8_t ledSpreadRatio; // [0,100]%
	int8_t ledRotationSpeed; // [-100,100]%
	uint8_t ledBlinkingSpeed; // [0,100]%
	uint8_t ledManualClr[6][3]; // 6x [255]r, [255]g, [255]b
	int8_t ledMode; // [manual, parametric]mode

	// Misc - additional data
	// int8_t robotMode; //[check ROBOT_XX_MODE macros]mode
	int8_t moveDuration = 0; // seconds of current command execution [-2 = already written, -1 = inf, 0 = go home, 1-100 = seconds to move]
	int8_t gaitID = 3; //[0,5]gait
	uint8_t stepHeight = 50; // [0,100]%
	bool servoPower = 1; // [on,off]power
};
```
Example for accesing:
```c++
int8_t poseSpeedstate = robot.userInputData.poseSpeed;
int8_t linearVelocityRead = robot.userInputData.linearVelocity;
```
