/****************************************************************************
  This file is part of Shuttle FDO MFD for Orbiter Space Flight Simulator
  Copyright (C) 2026 Niklas Beug

  PEG-7 Targeting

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

#include "PEG7.h"
#include "OrbMech.h"

PEG7::PEG7()
{
	RP = VD = VGO = _V(0, 0, 0);
	TGO = MBO = 0.0;
}

int PEG7::BurnPrediction(VECTOR3 RGD, VECTOR3 VGD, double TGD, VECTOR3 EXT_DV_LVLH, double FT, double VEX, double M)
{
	double ATR, VGOMAG, VRATIO;

	// Inertial burn vector
	VGO = tmul(OrbMech::LVLH_Matrix(RGD, VGD), EXT_DV_LVLH);

	// Initial thrust acceleration
	ATR = FT / M;

	// Total DV
	VGOMAG = length(VGO);
	VRATIO = VGOMAG / (6.0 * VEX);
	TGO = VGOMAG / (ATR * (1.0 + 3.0 * VRATIO + 3.0 * VRATIO * VRATIO));

	// Burnout state prediction
	RP = RGD - VGO * TGO * 0.5;
	VD = VGD + VGO;
	MBO = M - FT / VEX * TGO;

	return 0;
}

void PEG7::GetOutput(VECTOR3& RP, VECTOR3& VD, VECTOR3& VGO, double& TGO, double& MBO)
{
	RP = this->RP;
	VD = this->VD;
	VGO = this->VGO;
	TGO = this->TGO;
	MBO = this->MBO;
}