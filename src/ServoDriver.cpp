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

#include "ServoDriver.h"

ServoDriver::ServoDriver()
{
	delay(200);
	storageInit();
	loadCalibrationData();
}

// Switching the servo supply on at once charges the capacitors of all 18 servos in one
// current spike, which resets the ESP32 on a weak battery (seen on the legacy board, before
// any servo got a pulse). PWM the power switch with a rising duty cycle instead.
void ServoDriver::rampServoPower()
{
	ledcSetup(SERVO_POWER_LEDC_CHANNEL, SERVO_POWER_RAMP_FREQ, 8);
	ledcAttachPin(SERVO_POWER_PIN, SERVO_POWER_LEDC_CHANNEL);
	const int steps = 50;
	for (int i = 1; i <= steps; i++)
	{
		ledcWrite(SERVO_POWER_LEDC_CHANNEL, i * 255 / steps);
		delay(SERVO_POWER_RAMP_MS / steps);
	}
	// set the GPIO output register high first, so the pin does not glitch low on detach
	digitalWrite(SERVO_POWER_PIN, HIGH);
	ledcDetachPin(SERVO_POWER_PIN);
}

void ServoDriver::servoPower(bool power)
{
	pinMode(SERVO_POWER_PIN, OUTPUT);	  // Servo power enable
	digitalWrite(SERVO_POWER_PIN, power); // LOW for disable, HIGH for enable
}

// Turning all servos on at once draws a current peak that a weak battery cannot
// deliver: the supply sags and the ESP32 resets. Enable one leg at a time instead.
void ServoDriver::updateSoftStart()
{
	bool power = robot.servoCtrl.power;
	if (power && !lastPower)
	{
		// no pulses on any servo before the supply is switched on
		sc.enabledStages = 0;
		float hold[18] = {0};
		sc.moveAllServos(hold);
		if (!startMarked)
		{
			// written before power on, while the supply is still unloaded
			Preferences start;
			start.begin("power", false);
			start.putBool("starting", true);
			start.putUChar("stage", 0);
			start.end();
			markedStage = 0;
			startMarked = true;
		}
		powerOnTime = millis();
		lastAnglesValid = false;
	}
	if (!power)
		lastAnglesValid = false;
	if (power && !lastPower)
	{
		rampServoPower();
		powerOnTime = millis(); // leg stages count from a fully powered supply
	}
	lastPower = power;
	servoPower(power);

	if (!power)
		return;
	uint32_t elapsed = millis() - powerOnTime;
	uint32_t stages = elapsed / SERVO_SOFT_START_STEP_MS;
	sc.enabledStages = stages > SERVO_STAGES ? SERVO_STAGES : stages;

	// remember how far the start got: after a reset the next boot reports it
	if (startMarked && !stableMarked && sc.enabledStages != markedStage)
	{
		Preferences start;
		start.begin("power", false);
		start.putUChar("stage", sc.enabledStages);
		start.end();
		markedStage = sc.enabledStages;
	}

	// servos started without a reset: clear the flag and the failed start counter
	if (startMarked && !stableMarked && elapsed > SERVO_START_WINDOW_MS)
	{
		Preferences start;
		start.begin("power", false);
		start.putBool("starting", false);
		start.putUChar("failed", 0);
		start.end();
		stableMarked = true;
	}
}

// Limit how far a servo may be commanded in one tick: many servos jumping at once
// (e.g. when a dance starts) stall and draw their peak current together.
void ServoDriver::limitSlew(float angles[18])
{
	if (lastAnglesValid && sc.enabledStages >= SERVO_STAGES)
	{
		float maxStep = robot.battery.state <= BATTERY_LOW_STATE ? SERVO_SLEW_LOW_BATTERY : SERVO_SLEW_NORMAL;
		for (int i = 0; i < 18; i++)
		{
			float delta = angles[i] - lastAngles[i];
			if (delta > maxStep)
				angles[i] = lastAngles[i] + maxStep;
			else if (delta < -maxStep)
				angles[i] = lastAngles[i] - maxStep;
		}
	}
	for (int i = 0; i < 18; i++)
		lastAngles[i] = angles[i];
	lastAnglesValid = true;
}

int ServoDriver::servoWrite()
{
	updateSoftStart();

	// SERVO MODES
	float calibratedServos[18];
	switch (robot.servoCtrl.mode)
	{
	case SERVO_CALIBRATION_MODE:

		for (int i = 0; i < 6; i++)
		{
			calibratedServos[i * 3] = 0 + robot.servoCtrl.calibrationOffsetBytes[i * 3] / 100.0 * 0.2;
			calibratedServos[i * 3 + 1] = 0 + robot.servoCtrl.calibrationOffsetBytes[i * 3 + 1] / 100.0 * 0.2;
			calibratedServos[i * 3 + 2] = -PI / 2 + robot.servoCtrl.calibrationOffsetBytes[i * 3 + 2] / 100.0 * 0.2;
		}
		sc.moveAllServos(calibratedServos);

		if (robot.servoCtrl.nudge > -1) // if nudge is required for some servo layer
		{
			int delayTime = 10;
			// Serial.println(calibrationServoLayerSelected);
			float nudgeAmmount = 0.1; // radians
			for (int j = 0; j < 20; j++)
			{
				for (int i = 0; i < 18; i++)
				{
					if (i % 3 == robot.servoCtrl.nudge)
						calibratedServos[i] += nudgeAmmount / delayTime;
				}
				sc.moveAllServos(calibratedServos);
				delay(delayTime);
			}
			for (int j = 0; j < 40; j++)
			{
				for (int i = 0; i < 18; i++)
				{
					if (i % 3 == robot.servoCtrl.nudge)
						calibratedServos[i] -= nudgeAmmount / delayTime;
				}
				sc.moveAllServos(calibratedServos);
				delay(delayTime);
			}
			for (int j = 0; j < 20; j++)
			{
				for (int i = 0; i < 18; i++)
				{
					if (i % 3 == robot.servoCtrl.nudge)
						calibratedServos[i] += nudgeAmmount / delayTime;
				}
				sc.moveAllServos(calibratedServos);
				delay(delayTime);
			}
			robot.servoCtrl.nudge = -1;
		}
		break;
	case SERVO_WALKING_MODE:
		// add calibration data:
		for (int i = 0; i < 18; i++)
		{
			calibratedServos[i] = robot.servoCtrl.servoAngles[i] + robot.servoCtrl.calibrationOffsetBytes[i] / 100.0 * 0.2;
			// Serial.print(calibratedServos[i]);
			// Serial.print(" ");
		}
		// Serial.println();
		limitSlew(calibratedServos);
		sc.moveAllServos(calibratedServos, robot.servoCtrl.extraServoAngle);
		break;
	}
	return 0;
}

void ServoDriver::storageInit()
{
	preferences.begin("my-app", false);
}

void ServoDriver::storeCalibrationData()
{
	preferences.putBytes("calibData", robot.servoCtrl.calibrationOffsetBytes, 18);
}

void ServoDriver::loadCalibrationData()
{
	size_t len = preferences.getBytes("calibData", robot.servoCtrl.calibrationOffsetBytes, 18);

	if (!len)
	{
		Serial.println("Servo calibration data not stored");
		Serial.println("Loading default numbers: ");
		for (int i = 0; i < 18; i++)
		{
			robot.servoCtrl.calibrationOffsetBytes[i] = 0;
			Serial.print(robot.servoCtrl.calibrationOffsetBytes[i]);
			Serial.print(" ");
		}
		Serial.println();
	}
	else
	{
		Serial.println("Servo calibration data loaded:");
		for (int i = 0; i < 18; i++)
		{
			Serial.print(robot.servoCtrl.calibrationOffsetBytes[i]);
			Serial.print(" ");
		}
		Serial.println();
	}
}

void setMuxChannel(int channel)
{
	digitalWrite(PIN_A, bitRead(channel, 0));
	digitalWrite(PIN_B, bitRead(channel, 1));
	digitalWrite(PIN_C, bitRead(channel, 2));
}

void ServoDriver::analyseServo()
{
	// TODO
	return;
	for (int i = 0; i < 7; i++)
	{
		setMuxChannel(i);
		Serial.print((float)((float)analogRead(PIN_AD) / 4095.0) / 3.3 * 0.1 * 50 * 1000);
		Serial.print(" ");
	}
	setMuxChannel(7);
	float voltage = (float)((float)analogRead(35) / 4095.0) * 3.3 * 2;
	Serial.println(voltage);
}
