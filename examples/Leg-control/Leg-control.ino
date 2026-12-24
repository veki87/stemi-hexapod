/*
  STEMI hexapod - single leg control example

  Touch the middle pad to start the demo:
    1. wave with the front right leg (foot position control)
    2. lift the middle left leg and point it with joint angles
    3. put both legs back to walking
    4. free both front legs and walk forward on the other four
    5. release all legs

  Legs: LEG_R1, LEG_R2, LEG_R3 (front, middle, back right), LEG_L1, LEG_L2, LEG_L3
  moveLeg(leg, x, y, z, ms)        - foot offset from its standing position [cm]
                                     x right, y forward, z up
  setLegAngles(leg, hip, knee, foot, ms) - joint angles [degrees]
  releaseLeg(leg, ms)              - back to the standing position, walking again
*/

#include "Hexapod.h"
SharedData robot;
Hexapod hexapod;

void setup()
{
	Serial.begin(115200);
	hexapod.init(ROBOT_USER_MODE);
	robot.setLed(GREEN);
	robot.setHeight(50);
}

void waitForLeg(uint8_t leg)
{
	delay(40); // let the walking engine pick up the command
	while (robot.isLegMoving(leg))
		delay(20);
}

void wave(uint8_t leg)
{
	robot.moveLeg(leg, 0, 2, 6, 600); // lift the foot 6 cm and a bit forward
	waitForLeg(leg);
	for (int i = 0; i < 3; i++)
	{
		robot.moveLeg(leg, 3, 3, 6, 300);
		waitForLeg(leg);
		robot.moveLeg(leg, -2, 3, 6, 300);
		waitForLeg(leg);
	}
}

void demo()
{
	Serial.println("1. wave with the front right leg");
	robot.setLed(CYAN);
	wave(LEG_R1);
	robot.releaseLeg(LEG_R1, 600);
	waitForLeg(LEG_R1);

	Serial.println("2. middle left leg with joint angles");
	robot.setLed(PURPLE);
	robot.setLegAngles(LEG_L2, 0, 60, -60, 800); // femur up, tibia pointing outwards
	waitForLeg(LEG_L2);
	robot.setLegAngles(LEG_L2, 30, 60, -60, 500); // hip +30: counterclockwise from above = backward for a left leg
	waitForLeg(LEG_L2);
	robot.setLegAngles(LEG_L2, -30, 60, -60, 800); // hip -30: forward
	waitForLeg(LEG_L2);

	Serial.println("3. back to walking");
	robot.releaseLeg(LEG_L2, 800);
	waitForLeg(LEG_L2);

	Serial.println("4. front legs up, walk forward on four legs");
	robot.setLed(YELLOW);
	robot.moveLeg(LEG_R1, 0, 1, 5, 800);
	robot.moveLeg(LEG_L1, 0, 1, 5, 800);
	waitForLeg(LEG_R1);
	delay(1500); // the other legs step under the center of mass
	robot.move(FORWARD, 3000);
	delay(4500);

	Serial.println("5. release all legs");
	robot.releaseAllLegs(800);
	waitForLeg(LEG_R1);
	waitForLeg(LEG_L1);
	robot.setLed(GREEN);
	Serial.println("done");
}

void loop()
{
	if (robot.getTouchPattern() == TOUCH_0X0)
		demo();
	delay(20);
}
