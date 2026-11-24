/****************************************************************************
  This file is part of Shuttle FDO MFD for Orbiter Space Flight Simulator
  Copyright (C) Niklas Beug

  FDO MFD Utilities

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

#pragma once

#include <stdio.h> 
#include <string>

class FDODefs
{
public:
	typedef enum { NOTHRU, PX4, PX3, PX2, MXL, YL, MYL, ZH, ZL, MZH, MZL, M1, M2, OL, OR, OBP } THRUSTERS;
	typedef enum { NOGUID, M50, PEG7, RES, PEG4A, PEG4D, BFI } GUID;

	static void GetMTTThrusterType(char* buf, FDODefs::THRUSTERS type)
	{
		if (type == FDODefs::THRUSTERS::PX4)
		{
			sprintf_s(buf, 100, "PX4");
		}
		else if (type == FDODefs::THRUSTERS::PX3)
		{
			sprintf_s(buf, 100, "PX3");
		}
		else if (type == FDODefs::THRUSTERS::PX2)
		{
			sprintf_s(buf, 100, "PX2");
		}
		else if (type == FDODefs::THRUSTERS::MXL)
		{
			sprintf_s(buf, 100, "MXL");
		}
		else if (type == FDODefs::THRUSTERS::YL)
		{
			sprintf_s(buf, 100, "YL");
		}
		else if (type == FDODefs::THRUSTERS::MYL)
		{
			sprintf_s(buf, 100, "MYL");
		}
		else if (type == FDODefs::THRUSTERS::ZH)
		{
			sprintf_s(buf, 100, "ZH");
		}
		else if (type == FDODefs::THRUSTERS::ZL)
		{
			sprintf_s(buf, 100, "ZL");
		}
		else if (type == FDODefs::THRUSTERS::MZH)
		{
			sprintf_s(buf, 100, "MZH");
		}
		else if (type == FDODefs::THRUSTERS::M1)
		{
			sprintf_s(buf, 100, "M1");
		}
		else if (type == FDODefs::THRUSTERS::M2)
		{
			sprintf_s(buf, 100, "M2");
		}
		else if (type == FDODefs::THRUSTERS::OL)
		{
			sprintf_s(buf, 100, "OL");
		}
		else if (type == FDODefs::THRUSTERS::OR)
		{
			sprintf_s(buf, 100, "OR");
		}
		else if (type == FDODefs::THRUSTERS::OBP)
		{
			sprintf_s(buf, 100, "OBP");
		}
		else
		{
			sprintf_s(buf, 100, "");
		}
	}

	static FDODefs::THRUSTERS GetMTTThrusterType(const std::string& type)
	{
		if (type == "PX4") return FDODefs::THRUSTERS::PX4;
		else if (type == "PX3") return FDODefs::THRUSTERS::PX3;
		else if (type == "PX2") return FDODefs::THRUSTERS::PX2;
		else if (type == "MXL") return FDODefs::THRUSTERS::MXL;
		else if (type == "YL") return FDODefs::THRUSTERS::YL;
		else if (type == "MYL") return FDODefs::THRUSTERS::MYL;
		else if (type == "ZH") return FDODefs::THRUSTERS::ZH;
		else if (type == "ZL") return FDODefs::THRUSTERS::ZL;
		else if (type == "MZH") return FDODefs::THRUSTERS::MZH;
		else if (type == "MZL") return FDODefs::THRUSTERS::MZL;
		else if (type == "M1") return FDODefs::THRUSTERS::M1;
		else if (type == "OL") return FDODefs::THRUSTERS::OL;
		else if (type == "OR") return FDODefs::THRUSTERS::OR;
		else if (type == "OBP") return FDODefs::THRUSTERS::OBP;
		else return FDODefs::THRUSTERS::NOTHRU;
	}
};