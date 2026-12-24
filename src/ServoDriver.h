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


#ifndef SERVODRIVER_H
#define SERVODRIVER_H

#include "SharedData.h"
#include "ServoController.h"
#include "Preferences.h"


class ServoDriver
{
public:
	ServoDriver();

	//Servo power
	void servoPower(bool power); //turn the servos on = 1 or off =0
	void rampServoPower(); //switch the servo supply on gradually

	int servoWrite();

	//Power stability: soft start and slew limit
	void updateSoftStart();
	void limitSlew(float angles[18]);
	bool lastPower = false;
	uint32_t powerOnTime = 0;
	bool startMarked = false;
	uint8_t markedStage = 0;
	bool stableMarked = false;
	float lastAngles[18] = {0};
	bool lastAnglesValid = false;

	hw_timer_t * timer = NULL;
	float servoCurrent[7] = {0};
	int servoCurrentCount[7] = {0};

	//Servos
	ServoController sc;

	//Permanent storage
	Preferences preferences;
	void storageInit();
	void storeCalibrationData();
	void loadCalibrationData();
	void analyseServo();
};
#endif
