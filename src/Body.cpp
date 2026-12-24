/*

This file is part of STEMI hexapod library.

Copyright (C) 2017 STEMI d.o.o.
Authors: Luka Fucek, et al.
Contact: info@stemi.education
Web: https://www.stemi.education/

STEMI hexapod library is free software exclusively
for non-commercial activities.

In case of developing any comercial activities involving STEMI
hexapod library please contact stemi.education for providing custom
license at: info@stemi.education.

For non-commercial activities you can redistribute it and/or modify it
under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License,
or (at your option) any later version.

STEMI hexapod library is
distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with STEMI hexapod library.
If not, see http://www.gnu.org/licenses/.

For additional information please check http://www.stemi.education.

*/

#include "Body.h"

static double absolute(double number)
{
	return number >= 0 ? number : -number;
}

Body::Body()
{
	double ad[2], a[3], dim[3];
	
	ts = 1.0 / robot.PMParam.freq;

	trCurrent[0] = robot.moveCtrl.poseVector[0];
	trCurrent[1] = robot.moveCtrl.poseVector[1];
	trCurrent[2] = robot.moveCtrl.poseVector[2];
	trCurrent[3] = robot.moveCtrl.poseVector[3];
	trCurrent[4] = robot.moveCtrl.poseVector[4];
	trCurrent[5] = robot.moveCtrl.poseVector[5];
	for (int i = 0; i < 6; i++)
		trPrev[i] = trCurrent[i];

	dim[0] = robot.PMParam.dim[0]; dim[1] = robot.PMParam.dim[1]; dim[2] = robot.PMParam.dim[2]; // body: [x1, x2, y]
	a[0] = robot.PMParam.a[0]; a[1] = robot.PMParam.a[1]; a[2] = robot.PMParam.a[2];

	//Legs initialisation
	ad[0] = dim[0]; ad[1] = dim[2];
	legs[0].init("R1", PI / 4, ad, a, trCurrent, robot.PMParam.freq);

	ad[0] = dim[1]; ad[1] = 0;
	legs[1].init("R2", 0.0, ad, a, trCurrent, robot.PMParam.freq);

	ad[0] = dim[0]; ad[1] = -dim[2];
	legs[2].init("R3", -PI / 4, ad, a, trCurrent, robot.PMParam.freq);

	ad[0] = -dim[0]; ad[1] = dim[2];
	legs[3].init("L1", 3.0*PI / 4, ad, a, trCurrent, robot.PMParam.freq);

	ad[0] = -dim[1]; ad[1] = 0;
	legs[4].init("L2", PI, ad, a, trCurrent, robot.PMParam.freq);

	ad[0] = -dim[0]; ad[1] = -dim[2];
	legs[5].init("L3", -3.0*PI / 4, ad, a, trCurrent, robot.PMParam.freq);

	setGaitUpDown(gait.selectSequence(robot.PMParam.gaitID));
	setGaitCurFi(gait.selectStart(robot.PMParam.gaitID));

	setStepHight(robot.PMParam.stepHeight);
	for (int i = 0; i < nLegs; i++)
	{
		legHome[i][0] = legs[i].wsCenter[0];
		legHome[i][1] = legs[i].wsCenter[1];
		legHomeRadius[i] = legs[i].wsRadius;
	}

	//setMoveParam(0, PI / 2, 0, 0);

	maxAllowedSpeed = 30;

}

float Body::saturate(float value, float minimum, float maximum)
{
	return minn(maximum, maxx(minimum, value));
}

void Body::IK() {
	for (int i = 0; i < nWalkingLegs; i++) legs[walkingLegsMap[i]].IK();
}

void Body::packQArray() //pack all the q's into one array
{
	for (int i = 0; i < nLegs*3; i++) robot.servoCtrl.servoAngles[i] = legs[i / 3].q[i % 3];
}

void Body::setTr(double trNew[6]) {
	for (int i = 0; i < nLegs; i++) legs[i].setTr(trNew);
}

void Body::printq() {
	for (int i = 0; i < nLegs; i++) legs[i].printq();
}

void Body::printc() {
	for (int i = 0; i < nLegs; i++)
	{
		legs[i].printq();
	}
}

//-----------GAIT and WS-----------------

void Body::setWs(double wsScalar)
{
	for (int i = 0; i < nWalkingLegs; i++) legs[walkingLegsMap[i]].setWs(wsScalar);
}

void Body::calcAll()
{
	for (int i = 0; i < nWalkingLegs; i++) legs[walkingLegsMap[i]].calcAll();
}

void Body::calcHomeAll()
{
	for (int i = 0; i < nWalkingLegs; i++) legs[walkingLegsMap[i]].calcHomeAll();
}

void Body::incGaitFi(double gaitStep)
{
	for (int i = 0; i < nWalkingLegs; i++)
	{
		legs[walkingLegsMap[i]].incGaitCurFi(gaitStep);
		gaitCurFi = legs[walkingLegsMap[i]].gaitCurFi;
	}
}

void Body::setGaitUpDown(double gaitArray[12])
{
	for (int i = 0; i < nWalkingLegs; i++)
	{
		legs[walkingLegsMap[i]].setGaitUpDown(gaitArray[walkingLegsMap[i] * 2] * PI / 3.0, gaitArray[walkingLegsMap[i] * 2 + 1] * PI / 3.0);
		//TODO zasto se upisuju krivi FIjevi? ispi�i i quadWaveBase pa provjeri
	}
}

void Body::setGaitCurFi(double gaitCurFiNew)
{
	for (int i = 0; i < nWalkingLegs; i++)
	{
		legs[walkingLegsMap[i]].setGaitCurFi(gaitCurFiNew*PI / 3.0);
		gaitCurFi = legs[walkingLegsMap[i]].gaitCurFi;
	}
}

void Body::setMoveParam(double speedNew, double fiNew, double deltaFiNew) {
	speed = speedNew;
	double moveCenterNew[2];
	deltaFiNew = -deltaFiNew; //added quickfix to fit rotation acording to the right hand rule, left should be positive, right should be negative
	moveDeltaFi = deltaFiNew == 0 ? speed / robot.PMParam.freq / 100000 : deltaFiNew / robot.PMParam.freq;

	double r = deltaFiNew == 0 ? 100000 : absolute(speedNew) / deltaFiNew;
	moveCenterNew[0] = r*cos(fiNew - PI / 2);
	moveCenterNew[1] = r*sin(fiNew - PI / 2);

	for (int i = 0; i < nWalkingLegs; i++) legs[walkingLegsMap[i]].setMoveParam(moveCenterNew, moveDeltaFi); //TODO wrapper
}

void Body::setHomeParam(double moveDeltaNew) {
	for (int i = 0; i < nWalkingLegs; i++) legs[walkingLegsMap[i]].setHomeParam(moveDeltaNew);
}

void Body::setStepHight(double stepHightNew) {
	for (int i = 0; i < nWalkingLegs; i++) legs[walkingLegsMap[i]].setStepHight(stepHightNew);
}

void Body::scaleStepFi() {
	double minScale = 9999.9;
	double maxCurSpeed = -9999.9;
	for (int i = 0; i < nWalkingLegs; i++)
		if (legs[walkingLegsMap[i]].gaitState)
			minScale = minn(minScale, legs[walkingLegsMap[i]].stepScalePlus);

	gaitDeltaFi = absolute(moveDeltaFi / minScale);
	slowingScale = 1;

	double preFootholdHight = robot.PMParam.stepHeight, preFootholdScaler = 1.3;

	for (int i = 0; i < nWalkingLegs; i++)
		if (!legs[walkingLegsMap[i]].gaitState)
			maxCurSpeed = maxx(maxCurSpeed, (legs[walkingLegsMap[i]].pathToFoothold + legs[walkingLegsMap[i]].c[2] * preFootholdScaler) / (legs[walkingLegsMap[i]].gaitNext / gaitDeltaFi*ts));

	if (maxCurSpeed > maxAllowedSpeed) //if leg speed is higher than allowed
	{
		//At least ne of the legs in the air is too fast - slowing down with slowingScale
		slowingScale = maxAllowedSpeed / maxCurSpeed;
		gaitDeltaFi = absolute(gaitDeltaFi*maxAllowedSpeed / maxCurSpeed);
	}
}

void Body::scaleHomeStep() {
	double maxScale = -9999.9;

	for (int i = 0; i < nWalkingLegs; i++)
		if (!legs[walkingLegsMap[i]].gaitState && !legs[walkingLegsMap[i]].checkHomeMark())
			maxScale = maxx(maxScale, legs[walkingLegsMap[i]].stepScalePlus);

	bool gateStateAll = 1;
	for (int i = 0; i < nWalkingLegs; i++)
		gateStateAll = gateStateAll && legs[walkingLegsMap[i]].gaitState;

	if (gateStateAll)
		gaitDeltaFi = 4 * ts; // scalar speeds up the period when all legs are grounded
	else

		if (maxScale > 0.0)
			gaitDeltaFi = absolute(8 / robot.PMParam.freq / maxScale); //scalar speeds up the legs traveling to the home position

}

void Body::move() {
	calcAll();
	scaleStepFi();


	if (gaitDeltaFi < 1.5)
	{
		for (int i = 0; i < nWalkingLegs; i++) legs[walkingLegsMap[i]].move(gaitDeltaFi, slowingScale);
		incGaitFi(gaitDeltaFi);
	}
	else
	{
		Serial.println("GG"); //gaitDeltaFi too high - wierd math happened - BLOCKING
	}
}

bool Body::checkHomeMark() {

	bool homeMarkAll = 1;
	for (int i = 0; i < nWalkingLegs; i++)
		homeMarkAll = homeMarkAll && legs[walkingLegsMap[i]].checkHomeMark();
	return homeMarkAll;
}

void Body::home(float moveDeltaNew) {
	if (!checkHomeMark())
	{
		setHomeParam(moveDeltaNew);
		calcHomeAll();
		scaleHomeStep();

		for (int i = 0; i < nWalkingLegs; i++) legs[walkingLegsMap[i]].home(gaitDeltaFi);

		incGaitFi(gaitDeltaFi);
	}
	else {
		//All legs are at home position
		setCground();
		for (int i = 0; i < nWalkingLegs; i++) legs[walkingLegsMap[i]].gaitState = 1;
		setGaitCurFi(gait.selectStart(currentGaitID));
	}
}

void Body::run() 
{
	updateFreeLegs();
	currentGaitID = gaitOverride >= 0 ? gaitOverride : robot.PMParam.gaitID;
	setGaitUpDown(gait.selectSequence(currentGaitID));
	if (walkingAllowed)
		setMoveParam(robot.moveCtrl.linearVelocity, robot.moveCtrl.direction, robot.moveCtrl.angularVelocity);
	else
		setMoveParam(0, PI / 2, 0); // free legs do not allow walking - stand still

	if (robot.moveCtrl.timeout > 0) robot.moveCtrl.timeout--; //check the duration of the command and reduce nMove
	else if (robot.moveCtrl.timeout == 0)
	{
		setMoveParam(0, PI / 2, 0); //if nMove == 0 go to home ... no command present
		//robot.moveCtrl.poseVector[0];
		//robot.moveCtrl.poseVector[1] = 0;
		//robot.moveCtrl.poseVector[2] = 0; STAVITI DA BUDE U CTRL
		//robot.moveCtrl.poseVector[3] = 0;
		//robot.moveCtrl.poseVector[4] = 0;
		//robot.moveCtrl.poseVector[5] = 0;
	}

	//setWs(0.85);
	trPT1(); //smooth the tr tranistion
	setTr(trCurrent); //set the smoothed tr 




	if (speed || moveDeltaFi)
	{
		//Serial.println("M");
		move();
		//printc();
	}
	else
	{
		//Serial.println("H");
		home(0.001);
		//printc();
	}
	IK();
	moveFreeLegs();
	packQArray();
}

void Body::setCground() {
	for (int i = 0; i < nWalkingLegs; i++) legs[walkingLegsMap[i]].setCground();
}

float PT1(float input, float valuePrev, float alpha) {
	return alpha*valuePrev + (1 - alpha)*(input);
}
void Body::trPT1() {
	trCurrent[0] = PT1(robot.moveCtrl.poseVector[0], trCurrent[0], robot.PMParam.poseChangeSpeed);
	trCurrent[1] = PT1(robot.moveCtrl.poseVector[1], trCurrent[1], robot.PMParam.poseChangeSpeed - 0.02);
	trCurrent[2] = PT1(robot.moveCtrl.poseVector[2], trCurrent[2], robot.PMParam.poseChangeSpeed - 0.02);
	trCurrent[3] = PT1(robot.moveCtrl.poseVector[3], trCurrent[3], robot.PMParam.poseChangeSpeed);
	trCurrent[4] = PT1(robot.moveCtrl.poseVector[4], trCurrent[4], robot.PMParam.poseChangeSpeed);
	trCurrent[5] = PT1(robot.moveCtrl.poseVector[5], trCurrent[5], robot.PMParam.poseChangeSpeed);

	// PT1 makes its biggest step right when a new pose arrives (a dance move to the other
	// side moves all 18 loaded servos at once): cap the body speed to limit the current peak
	for (int i = 0; i < 6; i++)
	{
		float maxStep = i < 3 ? POSE_MAX_STEP_CM : POSE_MAX_STEP_RAD;
		float delta = trCurrent[i] - trPrev[i];
		if (delta > maxStep)
			trCurrent[i] = trPrev[i] + maxStep;
		else if (delta < -maxStep)
			trCurrent[i] = trPrev[i] - maxStep;
		trPrev[i] = trCurrent[i];
	}
}
//-------------------------BT

void Body::moveOneLegGlobal(uint8_t legNo, float pointNew[3])
{
	double point[3] = {pointNew[0], pointNew[1], pointNew[2]};
	legs[legNo].setC(point);
	legs[legNo].IK();
}

//-------------------------single leg control
#define LEG_LIFT_HEIGHT 2.0 // cm - foot lift when a leg moves away from the ground

static const uint8_t FRONT_LEGS = (1 << LEG_R1) | (1 << LEG_L1);
static const uint8_t BACK_LEGS = (1 << LEG_R3) | (1 << LEG_L3);

void Body::updateFreeLegs()
{
	LegCommand command;
	for (uint8_t i = 0; i < nLegs; i++)
	{
		robot.getLegCommand(i, &command);
		if (command.sequence == legSequence[i])
			continue;
		legSequence[i] = command.sequence;
		legStep[i] = 0;
		legSteps[i] = maxx(1, (int)(command.duration * robot.PMParam.freq / 1000.0));
		legLift[i] = false;

		if (command.mode == LEG_MODE_WALKING) // release
		{
			if (legMode[i] == LEG_MODE_WALKING)
				continue;
			legReleasing[i] = true;
			if (legMode[i] == LEG_MODE_ANGLES)
			{
				// interpolate the joints to the angles of the home position
				double cSaved[3] = { legs[i].c[0], legs[i].c[1], legs[i].c[2] };
				double qSaved[3] = { legs[i].q[0], legs[i].q[1], legs[i].q[2] };
				double home[3] = { legHome[i][0], legHome[i][1], 0 };
				legs[i].setC(home);
				legs[i].IK();
				for (int k = 0; k < 3; k++)
				{
					legStart[i][k] = qSaved[k];
					legTarget[i][k] = legs[i].q[k];
				}
				legs[i].setQ(qSaved);
				legs[i].setC(cSaved);
			}
			else
			{
				for (int k = 0; k < 3; k++)
					legStart[i][k] = legs[i].c[k];
				legTarget[i][0] = legHome[i][0];
				legTarget[i][1] = legHome[i][1];
				legTarget[i][2] = 0;
			}
		}
		else if (command.mode == LEG_MODE_POSITION)
		{
			legReleasing[i] = false;
			legMode[i] = LEG_MODE_POSITION;
			for (int k = 0; k < 3; k++)
				legStart[i][k] = legs[i].c[k];
			legTarget[i][0] = legHome[i][0] + command.target[0];
			legTarget[i][1] = legHome[i][1] + command.target[1];
			legTarget[i][2] = command.target[2];
			// foot on the ground moving sideways: lift it on the way so it does not drag
			double distanceXY = sqrt(pow(legTarget[i][0] - legStart[i][0], 2) + pow(legTarget[i][1] - legStart[i][1], 2));
			legLift[i] = legStart[i][2] < 0.3 && distanceXY > 0.3;
		}
		else if (command.mode == LEG_MODE_ANGLES)
		{
			legReleasing[i] = false;
			legMode[i] = LEG_MODE_ANGLES;
			for (int k = 0; k < 3; k++)
			{
				legStart[i][k] = legs[i].q[k];
				legTarget[i][k] = command.target[k];
			}
		}
	}

	uint8_t mask = 0;
	for (uint8_t i = 0; i < nLegs; i++)
		if (legMode[i] != LEG_MODE_WALKING)
			mask |= 1 << i;
	if (mask != freeLegMask)
		configureWalkingLegs(mask);
}

void Body::moveFreeLegs()
{
	LegCommand command;
	for (uint8_t i = 0; i < nLegs; i++)
	{
		if (legMode[i] == LEG_MODE_WALKING)
			continue;
		if (legStep[i] < legSteps[i])
			legStep[i]++;
		double s = (double)legStep[i] / legSteps[i];
		double e = s * s * (3 - 2 * s); // smoothstep: starts and stops softly
		double value[3];
		for (int k = 0; k < 3; k++)
			value[k] = legStart[i][k] + (legTarget[i][k] - legStart[i][k]) * e;

		if (legMode[i] == LEG_MODE_ANGLES)
		{
			legs[i].setQ(value);
			legs[i].FK(); // keep c in sync, so a following moveLeg starts from here
		}
		else
		{
			if (legLift[i])
				value[2] += LEG_LIFT_HEIGHT * sin(PI * s);
			legs[i].setC(value);
			legs[i].IK();
		}

		bool moving = legStep[i] < legSteps[i];
		if (!moving && legReleasing[i])
		{
			// back home: hand the leg over to the walking engine
			legReleasing[i] = false;
			legMode[i] = LEG_MODE_WALKING;
			double home[3] = { legHome[i][0], legHome[i][1], 0 };
			legs[i].setC(home);
			legs[i].IK();
			legs[i].groundLevel = 0;
			legs[i].homeMark = 1;
		}
		robot.getLegCommand(i, &command);
		if (command.sequence == legSequence[i]) // no newer command waiting
			robot._setLegState(i, legMode[i], moving);
	}
}

void Body::restoreDefaultWs(uint8_t leg)
{
	legs[leg].wsCenter[0] = legHome[leg][0];
	legs[leg].wsCenter[1] = legHome[leg][1];
	legs[leg].wsRadius = legHomeRadius[leg];
}

void Body::configureWalkingLegs(uint8_t freeMask)
{
	// walking legs, in the original order of walkingLegsMap
	const uint8_t order[6] = { 1, 2, 4, 5, 0, 3 };
	uint8_t n = 0;
	for (uint8_t k = 0; k < nLegs; k++)
		if (!(freeMask & (1 << order[k])))
			walkingLegsMap[n++] = order[k];
	nWalkingLegs = n;
	for (uint8_t k = 0; k < nLegs; k++) // free legs fill the rest, the map stays a permutation
		if (freeMask & (1 << order[k]))
			walkingLegsMap[n++] = order[k];

	// walking is only stable with all legs, or with the front or the back pair free
	walkingAllowed = freeMask == 0 || freeMask == FRONT_LEGS || freeMask == BACK_LEGS;
	gaitOverride = freeMask == FRONT_LEGS ? 5 : (freeMask == BACK_LEGS ? 6 : -1);

	// standing on 4 legs: move the remaining feet under the center of mass
	uint8_t newWsProfile = 0;
	if ((freeMask & FRONT_LEGS) == FRONT_LEGS)
		newWsProfile = 1;
	else if ((freeMask & BACK_LEGS) == BACK_LEGS)
		newWsProfile = 2;

	if (newWsProfile != wsProfile)
	{
		for (uint8_t i = 0; i < nLegs; i++)
			restoreDefaultWs(i);
		if (newWsProfile == 1)
		{
			legs[LEG_R2].setCustomWs(0, 3, 0.7, 0.6);
			legs[LEG_L2].setCustomWs(0, 3, 0.7, 0.6);
			legs[LEG_R3].setCustomWs(3, 3, 1, 1);
			legs[LEG_L3].setCustomWs(-3, 3, 1, 1);
		}
		else if (newWsProfile == 2)
		{
			legs[LEG_R2].setCustomWs(0, -3, 0.7, 0.6);
			legs[LEG_L2].setCustomWs(0, -3, 0.7, 0.6);
			legs[LEG_R1].setCustomWs(3, -3, 1, 1);
			legs[LEG_L1].setCustomWs(-3, -3, 1, 1);
		}
		for (uint8_t k = 0; k < nWalkingLegs; k++)
			legs[walkingLegsMap[k]].homeMark = 0; // step to the new foot positions
		wsProfile = newWsProfile;
	}
	freeLegMask = freeMask;
}
