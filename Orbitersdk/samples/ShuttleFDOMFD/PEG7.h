/****************************************************************************
  This file is part of Shuttle FDO MFD for Orbiter Space Flight Simulator
  Copyright (C) 2026 Niklas Beug

  PEG-7 Targeting (Header)

  This program is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with this program.  If not, see <https://www.gnu.org/licenses/>.
  **************************************************************************/

#include "Orbitersdk.h"

class PEG7
{
public:
	PEG7();
	int BurnPrediction(VECTOR3 RGD, VECTOR3 VGD, double TGD, VECTOR3 EXT_DV_LVLH, double FT, double VEX, double M);
	void GetOutput(VECTOR3& RP, VECTOR3& VD, VECTOR3& VGO, double& TGO, double& MBO);
protected:
	// Burnout position vector
	VECTOR3 RP;
	// Burnout velocity vector
	VECTOR3 VD;
	// Inertial velocity-to-be-gained
	VECTOR3 VGO;
	// Burn time
	double TGO;
	// Burnout mass
	double MBO;
};