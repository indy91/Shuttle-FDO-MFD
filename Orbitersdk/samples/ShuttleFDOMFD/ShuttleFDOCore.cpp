/****************************************************************************
  This file is part of Shuttle FDO MFD for Orbiter Space Flight Simulator
  Copyright (C) 2019 Niklas Beug

  Shuttle FDO MFD Core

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
#include "ShuttleFDOCore.h"
#include "PEG4D.h"
#include "fdoutils.h"
#include "papi.h"

static DWORD WINAPI OMPMFD_Trampoline(LPVOID ptr) {
	ShuttleFDOCore *core = (ShuttleFDOCore *)ptr;
	return(core->subThread());
}

const double PITCH_BIAS = 15.82*RAD;
const double YAW_BIAS = 6.5*RAD;

DMTINPUT::DMTINPUT()
{
	GuidanceMode = 1;
	DV_PEG7 = _V(0, 0, 0);
	C1 = 0.0;
	C2 = 0.0;
	HT = 0.0;
	THETA = 0.0;
	PRPLT = 0.0;
	TV_ROLL = 0.0;
	thrusters = FDODefs::THRUSTERS::OBP;
}

OMPManeuverConstraintsTableGUI::OMPManeuverConstraintsTableGUI()
{
	MCT.table.reserve(OMP::MAX_MANEUVERS);

	tableRow = 0;
	tableCol = 0;
	scrollOffset = 0;
	currentZone = UIZone::HEADER;
	headerCol = HeaderField::TABLE_NAME;
	OverWriteMCT = false;
}

// Convert tableCol to GUI grid
void ColToIntGrid(int col, int &icol, int &irow)
{
	if (col < 4)
	{
		icol = (col / 2);
		irow = (col % 2);
		return;
	}

	icol = ((col - 4) % 6) + 2;
	irow = ((col - 4) / 6);
}

// Convert GUI grid to tableCol
int IntGridToCol(int icol, int irow)
{
	if (icol < 2)
	{
		return (icol * 2) + irow;
	}

	return 4 + (irow * 6) + (icol - 2);
}

void OMPManeuverConstraintsTableGUI::Up()
{
	if (currentZone == UIZone::HEADER)
	{
		if (headerCol == HeaderField::COMMENT) headerCol = HeaderField::TABLE_NAME;
		return;
	}

	int icol = 0, irow = 0;
	ColToIntGrid(tableCol, icol, irow);

	if (irow > 0)
	{
		irow--;
		tableCol = IntGridToCol(icol, irow);
		return;
	}

	/*
	// If inside Secondaries rows 2 or 3 (Cols 10..21), move up one sub-line inside the same maneuver!
	if (tableCol >= 10)
	{
		tableCol -= 6;
		return;
	}
	*/

	// Otherwise, move to previous maneuver row or exit to Header
	if (tableRow > 0)
	{
		tableRow--;
		if (tableCol < 4)
		{
			tableCol++;
		}
		else
		{
			tableCol += 12;
		}
		
		syncViewport();
	}
	else
	{
		currentZone = UIZone::HEADER;
		headerCol = HeaderField::COMMENT;
	}
}

void OMPManeuverConstraintsTableGUI::Down()
{
	if (currentZone == UIZone::HEADER)
	{
		if (headerCol == HeaderField::TABLE_NAME)
		{
			headerCol = HeaderField::COMMENT;
		}
		else
		{
			currentZone = UIZone::TABLE_GRID;
			tableRow = scrollOffset;
		}
		return;
	}

	int icol = 0, irow = 0;
	ColToIntGrid(tableCol, icol, irow);

	if (irow < ((icol < 2) ? 1 : 2))
	{
		irow++;
		tableCol = IntGridToCol(icol, irow);
		return;
	}

	// Allow scrolling through active maneuvers + 1 blank slot at the end (up to 40)
	size_t maxReachableRow = min(MCT.table.size(), OMP::MAX_MANEUVERS - 1);
	size_t bottomVisible = scrollOffset + VISIBLE_ROWS - 1;
	size_t limit = min(max(maxReachableRow, bottomVisible), OMP::MAX_MANEUVERS - 1);

	if (tableRow < limit) {
		tableRow++;
		
		if (tableCol < 4)
		{
			tableCol--;
		}
		else
		{
			tableCol -= 12;
		}

		syncViewport();
	}
}

void OMPManeuverConstraintsTableGUI::Left()
{
	if (currentZone == UIZone::TABLE_GRID)
	{
		int icol = 0, irow = 0;
		ColToIntGrid(tableCol, icol, irow);

		if (tableCol == 16)
		{
			// Special case
			tableCol = 3;
		}
		else if (icol > 0)
		{
			icol--;
			tableCol = IntGridToCol(icol, irow);
		}

		//if (tableCol > 0) tableCol--;
	}
}

void OMPManeuverConstraintsTableGUI::Right()
{
	if (currentZone == UIZone::TABLE_GRID)
	{
		int icol = 0, irow = 0;
		ColToIntGrid(tableCol, icol, irow);

		if (icol < 7)
		{
			icol++;
			tableCol = IntGridToCol(icol, irow);
		}

		//if (tableCol + 1 < MAX_TABLE_COLS) tableCol++;
	}
}

void OMPManeuverConstraintsTableGUI::syncViewport()
{
	if (tableRow < scrollOffset)
	{
		scrollOffset = tableRow;
	}
	else if (tableRow >= scrollOffset + VISIBLE_ROWS)
	{
		scrollOffset = tableRow - VISIBLE_ROWS + 1;
	}
}

std::string OMPManeuverConstraintsTableGUI::readTableField(const OMP::ManeuverConstraintsInput& m, size_t col) const
{
	if (col == 0) return m.name;
	else if (col == 1) return m.type;
	else if (col == 2) return m.thresholdType;
	else if (col == 3) return m.thresholdValue;

	// Secondaries
	size_t secIdx = (col - 4) / 2;
	bool isValue = ((col - 4) % 2) == 1;

	const auto& sec = m.secondaries[secIdx];

	if (isValue) return sec.value;
	return sec.type;
}

void OMPManeuverConstraintsTableGUI::Edit()
{
	bool TableNameInput(void* id, char* str, void* data);
	bool CommentInput(void* id, char* str, void* data);
	bool ManeuverTypeInput(void* id, char* str, void* data);
	bool ManeuverNameInput(void* id, char* str, void* data);
	bool ThresholdTypeInput(void* id, char* str, void* data);
	bool ThresholdValueInput(void* id, char* str, void* data);
	bool SecondaryTypeInput(void* id, char* str, void* data);
	bool SecondaryValueInput(void* id, char* str, void* data);

	char Buffer[128];

	if (currentZone == UIZone::HEADER)
	{
		if (headerCol == HeaderField::TABLE_NAME)
		{
			sprintf_s(Buffer, "%s", MCT.header.name.c_str());
			oapiOpenInputBox("Name of MCT:", TableNameInput, Buffer, 20, (void*)this);
		}
		else
		{
			sprintf_s(Buffer, "%s", MCT.header.comment.c_str());
			oapiOpenInputBox("Comment:", CommentInput, Buffer, 35, (void*)this);
		}
	}
	else
	{
		// Resize array
		if (tableRow >= MCT.table.size() && tableRow < OMP::MAX_MANEUVERS)
		{
			MCT.table.resize(tableRow + 1);
		}

		if (tableCol == 0)
		{
			// Maneuver type
			sprintf_s(Buffer, "%s", MCT.table[tableRow].type.c_str());
			oapiOpenInputBox("Type of maneuver:", ManeuverTypeInput, Buffer, 20, (void*)this);
		}
		else if (tableCol == 1)
		{
			// Maneuver name
			sprintf_s(Buffer, "%s", MCT.table[tableRow].name.c_str());
			oapiOpenInputBox("Name of maneuver:", ManeuverNameInput, Buffer, 20, (void*)this);
		}		
		else if (tableCol == 2)
		{
			// Threshold type
			sprintf_s(Buffer, "%s", MCT.table[tableRow].thresholdType.c_str());
			oapiOpenInputBox("Type of threshold:", ThresholdTypeInput, Buffer, 20, (void*)this);
		}
		else if (tableCol == 3)
		{
			// Threshold value
			sprintf_s(Buffer, "%s", MCT.table[tableRow].thresholdValue.c_str());
			oapiOpenInputBox("Threshold value (Format: either XXX.XXX or DDD:HH:MM:SS.SS):", ThresholdValueInput, Buffer, 20, (void*)this);
		}
		else if ((tableCol % 2) == 0)
		{
			// Secondary type
			sprintf_s(Buffer, "%s", MCT.table[tableRow].secondaries[GetSelectedSecondary()].type.c_str());
			oapiOpenInputBox("Type of secondary constraint:", SecondaryTypeInput, Buffer, 20, (void*)this);
		}
		else
		{
			// Secondary value
			sprintf_s(Buffer, "%s", MCT.table[tableRow].secondaries[GetSelectedSecondary()].value.c_str());
			oapiOpenInputBox("Secondary constraint value (Format: either XXX.XXX or DDD:HH:MM:SS.SS):", SecondaryValueInput, Buffer, 20, (void*)this);
		}
	}
}

void OMPManeuverConstraintsTableGUI::Insert()
{
	if (currentZone != UIZone::TABLE_GRID || MCT.table.size() >= OMP::MAX_MANEUVERS) return;
	size_t pos = min(tableRow, MCT.table.size());
	MCT.table.insert(MCT.table.begin() + pos, OMP::ManeuverConstraintsInput{});
}

void OMPManeuverConstraintsTableGUI::Delete()
{
	bool ManeuverDeletionInput(void* id, char* str, void* data);

	oapiOpenInputBox("Delete specified maneuver (0 to delete all maneuvers):", ManeuverDeletionInput, 0, 20, (void*)this);
}

bool OMPManeuverConstraintsTableGUI::Verify()
{
	OMP::ManeuverConstraintsTable out_temp;
	std::string errormessage;
	bool result;

	result = OMP::OrbitalManeuverProcessor::ParseManeuverConstraintsTable(MCT, out_temp, errormessage);

	if (result)
	{
		MCTStatus = errormessage;
	}
	else
	{
		MCTStatus = "MCT ok";
	}
	return result;
}

void OMPManeuverConstraintsTableGUI::Load()
{
	// Load file
	char Buffer[256];

	sprintf_s(Buffer, ".\\Config\\MFD\\ShuttleFDOMFD\\OMP\\MCT\\%s.txt", MCT.header.name.c_str());

	std::ifstream myfile;

	myfile.open(Buffer);

	if (!myfile.is_open())
	{
		MCTStatus = "File not found";
		return;
	}

	std::vector<std::string> data;

	std::string line;
	while (std::getline(myfile, line))
	{
		data.push_back(line);
	}

	myfile.close();

	OMP::OrbitalManeuverProcessor::ConvertFileToMCTStrings(data, MCT);

	MCTStatus = "File " + MCT.header.name + " loaded";
}

void OMPManeuverConstraintsTableGUI::Save()
{
	// Convert to file
	char Buffer[256];
	std::vector<std::string> data;

	OMP::OrbitalManeuverProcessor::ConvertMCTStringsToFile(MCT, data);

	std::ofstream myfile;

	sprintf_s(Buffer, ".\\Config\\MFD\\ShuttleFDOMFD\\OMP\\MCT\\%s.txt", MCT.header.name.c_str());

	if (OverWriteMCT == false)
	{
		std::ifstream infile(Buffer);

		if (infile.good())
		{
			// File already exists
			MCTStatus = "Overwrite file " + MCT.header.name + "?";
			// Set flag
			OverWriteMCT = true;
			return;
		}
	}

	myfile.open(Buffer);

	if (!myfile.is_open())
	{
		MCTStatus = "File could not be opened";
		return;
	}

	for (unsigned i = 0; i < data.size(); i++)
	{
		if (i != 0) myfile << std::endl;
		myfile << data[i];
	}

	myfile.close();

	MCTStatus = "File " + MCT.header.name + " saved";
	OverWriteMCT = false;
}

bool OMPManeuverConstraintsTableGUI::SetTableName(char* str)
{
	size_t len = strlen(str);

	if (len == 0 || len > 10) return false;

	MCT.header.name.assign(str);
	OverWriteMCT = false;
	return true;
}

bool OMPManeuverConstraintsTableGUI::SetComment(char* str)
{
	size_t len = strlen(str);

	if (len == 0 || len > 64) return false;

	MCT.header.comment.assign(str);
	return true;
}

bool OMPManeuverConstraintsTableGUI::SetManeuverType(char* str)
{
	// Check if the maneuver type is valid
	OMP::OMPDefs::MANTYPE man = OMP::GetOPMManeuverType(str);

	if (man == OMP::OMPDefs::NOMAN)
	{
		return false;
	}

	MCT.table[tableRow].type.assign(str);

	return true;
}

bool OMPManeuverConstraintsTableGUI::SetManeuverName(char* str)
{
	size_t len = strlen(str);

	if (len == 0 || len > 10) return false;

	MCT.table[tableRow].name.assign(str);

	return true;
}

bool OMPManeuverConstraintsTableGUI::SetThresholdType(char* str)
{
	// Check if the maneuver type is valid
	OMP::OMPDefs::THRESHOLD thres = OMP::GetOPMThresholdType(str);

	if (thres == OMP::OMPDefs::THRESHOLD::NOTHR)
	{
		return false;
	}

	MCT.table[tableRow].thresholdType.assign(str);

	return true;
}

bool OMPManeuverConstraintsTableGUI::SetThresholdValue(char* str)
{
	size_t len = strlen(str);

	if (len == 0 || len > 16) return false;

	MCT.table[tableRow].thresholdValue.assign(str);

	return true;
}

bool OMPManeuverConstraintsTableGUI::SetSecondaryType(char* str)
{
	// Empty string is valid
	if (strlen(str) > 0)
	{
		// Check if the secondary type is valid
		OMP::OMPDefs::SECONDARIES sec = OMP::GetSecondaryType(str);

		if (sec == OMP::OMPDefs::SECONDARIES::NOSEC)
		{
			return false;
		}
	}

	int j = GetSelectedSecondary();

	MCT.table[tableRow].secondaries[j].type.assign(str);

	return true;
}

bool OMPManeuverConstraintsTableGUI::SetSecondaryValue(char* str)
{
	size_t len = strlen(str);

	if (len > 16) return false;

	int j = GetSelectedSecondary();

	MCT.table[tableRow].secondaries[j].value.assign(str);

	return true;
}

bool OMPManeuverConstraintsTableGUI::ProcessManeuverDeletion(char* str)
{
	int num;

	if (sscanf_s(str, "%d", &num) == 1)
	{
		if (num < 0)
		{
			return false;
		}
		else if (num == 0)
		{
			// Delete all maneuvers
			MCT.table.clear();
			scrollOffset = 0;
		}
		else
		{
			if (num > MCT.table.size())
			{
				return false;
			}

			// Delete specified maneuver
			MCT.table.erase(MCT.table.begin() + num - 1);
			scrollOffset = 0;
		}
		return true;
	}

	return false;
}

bool TableNameInput(void* id, char* str, void* data)
{
	return ((OMPManeuverConstraintsTableGUI*)data)->SetTableName(str);
}

bool CommentInput(void* id, char* str, void* data)
{
	return ((OMPManeuverConstraintsTableGUI*)data)->SetComment(str);
}

bool ManeuverTypeInput(void* id, char* str, void* data)
{
	return ((OMPManeuverConstraintsTableGUI*)data)->SetManeuverType(str);
}

bool ManeuverNameInput(void* id, char* str, void* data)
{
	return ((OMPManeuverConstraintsTableGUI*)data)->SetManeuverName(str);
}

bool ThresholdTypeInput(void* id, char* str, void* data)
{
	return ((OMPManeuverConstraintsTableGUI*)data)->SetThresholdType(str);
}

bool ThresholdValueInput(void* id, char* str, void* data)
{
	return ((OMPManeuverConstraintsTableGUI*)data)->SetThresholdValue(str);
}

bool SecondaryTypeInput(void* id, char* str, void* data)
{
	return ((OMPManeuverConstraintsTableGUI*)data)->SetSecondaryType(str);
}

bool SecondaryValueInput(void* id, char* str, void* data)
{
	return ((OMPManeuverConstraintsTableGUI*)data)->SetSecondaryValue(str);
}

bool ManeuverDeletionInput(void* id, char* str, void* data)
{
	return ((OMPManeuverConstraintsTableGUI*)data)->ProcessManeuverDeletion(str);
}

int OMPManeuverConstraintsTableGUI::GetSelectedSecondary()
{
	size_t secIdx = (tableCol - 4) / 2;

	return secIdx;
}

ShuttleFDO_GCore::ShuttleFDO_GCore()
{
	Persistant = false;
	ErrorCode = 0;
	useNonSphericalGravity = true;

	shuttle = NULL;
	shuttlenumber = -1;

	targetnumber = -1;
	target = NULL;

	OBJHANDLE hTarget = oapiGetVesselByName("ISS");
	if (hTarget)
	{
		target = oapiGetVesselInterface(hTarget);
		for (unsigned i = 0; i < oapiGetVesselCount(); i++)
		{
			if (hTarget == oapiGetVesselByIndex(i))
			{
				targetnumber = i;
			}
		}
	}
}

ShuttleFDO_GCore::~ShuttleFDO_GCore()
{

}

void ShuttleFDO_GCore::SaveState(FILEHANDLE scn)
{
	if (!Persistant) return;

	char cbuf[255];

	papiWriteScenario_bool(scn, "PERSISTANT", Persistant);

	if (sescnst.GMTBASE != 0.0)
	{
		sprintf_s(cbuf, 255, "%d %d %d %d %d %lf %lf", sescnst.Year, sescnst.Month, sescnst.Day, sescnst.Hours, sescnst.Minutes, sescnst.launchdateSec, sescnst.EDT);
		oapiWriteScenario_string(scn, "SESSIONCONSTANTS", cbuf);
	}
	papiWriteScenario_bool(scn, "NONSPHERICAL", useNonSphericalGravity);

	if (shuttle)
		oapiWriteScenario_string(scn, "SHUTTLE", shuttle->GetName());
	if (target)
		oapiWriteScenario_string(scn, "TARGET", target->GetName());
}

void ShuttleFDO_GCore::LoadState(FILEHANDLE scn)
{
	char* line;

	char cbuf[128] = "";

	while (oapiReadScenario_nextline(scn, line))
	{
		if (!strnicmp(line, "END", 3))
			break;

		papiReadScenario_bool(line, "PERSISTANT", Persistant);
		if (!_strnicmp(line, "SESSIONCONSTANTS", 16))
		{
			sscanf_s(line + 16, "%d %d %d %d %d %lf %lf", &sescnst.Year, &sescnst.Month, &sescnst.Day, &sescnst.Hours, &sescnst.Minutes, &sescnst.launchdateSec, &sescnst.EDT);
			SetLaunchDay(sescnst.Year, sescnst.Month, sescnst.Day, sescnst.EDT);
			SetLaunchTime(sescnst.Hours, sescnst.Minutes, sescnst.launchdateSec);
		}
		papiReadScenario_bool(line, "NONSPHERICAL", useNonSphericalGravity);
		if (papiReadScenario_string(line, "SHUTTLE", cbuf))
		{
			OBJHANDLE hShuttle = oapiGetVesselByName(cbuf);
			if (hShuttle)
			{
				shuttle = oapiGetVesselInterface(hShuttle);
				for (unsigned i = 0; i < oapiGetVesselCount(); i++)
				{
					if (hShuttle == oapiGetVesselByIndex(i))
					{
						shuttlenumber = i;
					}
				}
			}
		}
		if (papiReadScenario_string(line, "TARGET", cbuf))
		{
			OBJHANDLE hTarget = oapiGetVesselByName(cbuf);
			if (hTarget)
			{
				target = oapiGetVesselInterface(hTarget);
				for (unsigned i = 0; i < oapiGetVesselCount(); i++)
				{
					if (hTarget == oapiGetVesselByIndex(i))
					{
						targetnumber = i;
					}
				}
			}
		}
	}
}

void ShuttleFDO_GCore::SetLaunchDay()
{
	int year, month, day, hour, minute;
	double MJD, second;

	MJD = oapiGetSimMJD();

	OrbMech::mjd2date(MJD, year, month, day, hour, minute, second);

	SetLaunchDay(year, month, day, 0.0);
}

void ShuttleFDO_GCore::SetLaunchDay(int Year, int Month, int Day, double EDT)
{
	// Calculate day-of-year
	int DOY = OrbMech::dayofyear(Year, Month, Day);

	SetLaunchDay(Year, DOY, EDT);
}

void ShuttleFDO_GCore::SetLaunchDay(int Year, int DayOfYear, double EDT)
{
	double stemp;
	int Ytemp, htemp, mtemp;

	// Calculate base MJD
	sescnst.GMTBASE = OrbMech::Date2MJD(Year, DayOfYear, 0, 0, 0.0) + EDT / (24.0 * 3600.0);
	// Calculate month and day of month
	OrbMech::mjd2date(sescnst.GMTBASE, Ytemp, sescnst.Month, sescnst.Day, htemp, mtemp, stemp);

	// TEG to J2000 ecliptic (left handed)
	MATRIX3 M_EFTOECL_AT_EPOCH = OrbMech::GetRotationMatrix(sescnst.GMTBASE);
	// M50 to J2000 (left handed)
	MATRIX3 M_M50TOECL = OrbMech::GetObliquityMatrix(33281.923357);
	// TEG to M50 (right handed)
	sescnst.M_TEG_TO_M50 = OrbMech::MatrixRH_LH(mul(OrbMech::tmat(M_M50TOECL), M_EFTOECL_AT_EPOCH));
	// TEG to J2000 ecliptic (right handed)
	sescnst.M_TEG_TO_J2000 = OrbMech::MatrixRH_LH(M_EFTOECL_AT_EPOCH);

	sescnst.Year = Year;
	sescnst.DayOfYear = DayOfYear;
	sescnst.EDT = EDT;

	ErrorCode = 0;
}

void ShuttleFDO_GCore::SetLaunchTime(int H, int M, double S)
{
	//Launch time
	sescnst.GMTLO = (double)(H * 3600 + M * 60) + S;

	sescnst.Hours = H;
	sescnst.Minutes = M;
	sescnst.launchdateSec = S;
}

ShuttleFDOCore::ShuttleFDOCore(VESSEL* v, ShuttleFDO_GCore* gc)
{
	vessel = v;
	GC = gc;

	hEarth = oapiGetObjectByName("Earth");

	GC->shuttlenumber = -1;
	GC->shuttle = vessel;

	OBJHANDLE hShuttle = GC->shuttle->GetHandle();
	for (unsigned i = 0; i < oapiGetVesselCount(); i++)
	{
		if (hShuttle == oapiGetVesselByIndex(i))
		{
			GC->shuttlenumber = i;
		}
	}

	//LoadPlanC();

	DMT_MNVR = 0;
	GC->useNonSphericalGravity = vessel->NonsphericalGravityEnabled();
	chaserSVOption = false;

	subThreadMode = 0;
	subThreadStatus = 0;

	MTTSlotData[0].SLOT = 1;
	MTTSlotData[0].thrusters = FDODefs::THRUSTERS::OBP;
	MTTSlotData[0].guid = FDODefs::GUID::PEG7;
	MTTSlotData[0].ITER = false;
	MTTSlotData[0].IMP = true;
	MTTSlotData[0].RREF = true;
	MTTSlotData[0].ROLL = 0;

	MTTSlotData[1].SLOT = 2;
	MTTSlotData[1].thrusters = FDODefs::THRUSTERS::OBP;
	MTTSlotData[1].guid = FDODefs::GUID::PEG7;
	MTTSlotData[1].ITER = false;
	MTTSlotData[1].IMP = true;
	MTTSlotData[1].RREF = true;
	MTTSlotData[1].ROLL = PI;

	MTTSlotData[2].SLOT = 3;
	MTTSlotData[2].thrusters = FDODefs::THRUSTERS::OL;
	MTTSlotData[2].guid = FDODefs::GUID::PEG7;
	MTTSlotData[2].ITER = false;
	MTTSlotData[2].IMP = true;
	MTTSlotData[2].RREF = true;
	MTTSlotData[2].ROLL = 0;

	MTTSlotData[3].SLOT = 4;
	MTTSlotData[3].thrusters = FDODefs::THRUSTERS::OL;
	MTTSlotData[3].guid = FDODefs::GUID::PEG7;
	MTTSlotData[3].ITER = false;
	MTTSlotData[3].IMP = true;
	MTTSlotData[3].RREF = true;
	MTTSlotData[3].ROLL = PI;

	MTTSlotData[4].SLOT = 5;
	MTTSlotData[4].thrusters = FDODefs::THRUSTERS::OR;
	MTTSlotData[4].guid = FDODefs::GUID::PEG7;
	MTTSlotData[4].ITER = false;
	MTTSlotData[4].IMP = true;
	MTTSlotData[4].RREF = true;
	MTTSlotData[4].ROLL = 0;

	MTTSlotData[5].SLOT = 6;
	MTTSlotData[5].thrusters = FDODefs::THRUSTERS::OR;
	MTTSlotData[5].guid = FDODefs::GUID::PEG7;
	MTTSlotData[5].ITER = false;
	MTTSlotData[5].IMP = true;
	MTTSlotData[5].RREF = true;
	MTTSlotData[5].ROLL = PI;

	MTTSlotData[6].SLOT = 7;
	MTTSlotData[6].thrusters = FDODefs::THRUSTERS::PX2;
	MTTSlotData[6].guid = FDODefs::GUID::PEG7;
	MTTSlotData[6].ITER = false;
	MTTSlotData[6].IMP = true;
	MTTSlotData[6].RREF = true;
	MTTSlotData[6].ROLL = 0;

	MTTSlotData[7].SLOT = 8;
	MTTSlotData[7].thrusters = FDODefs::THRUSTERS::PX2;
	MTTSlotData[7].guid = FDODefs::GUID::PEG7;
	MTTSlotData[7].ITER = false;
	MTTSlotData[7].IMP = true;
	MTTSlotData[7].RREF = true;
	MTTSlotData[7].ROLL = PI;

	MTTSlotData[8].SLOT = 9;
	MTTSlotData[8].thrusters = FDODefs::THRUSTERS::PX2;
	MTTSlotData[8].guid = FDODefs::GUID::PEG7;
	MTTSlotData[8].ITER = false;
	MTTSlotData[8].IMP = false;
	MTTSlotData[8].RREF = true;
	MTTSlotData[8].ROLL = 0;

	MTTSlotData[9].SLOT = 10;
	MTTSlotData[9].thrusters = FDODefs::THRUSTERS::OL;
	MTTSlotData[9].guid = FDODefs::GUID::PEG7;
	MTTSlotData[9].ITER = false;
	MTTSlotData[9].IMP = false;
	MTTSlotData[9].RREF = true;
	MTTSlotData[9].ROLL = 0;

	DMT.BURN_ATT = _V(0, 0, 0);
	sprintf_s(DMT.CODE, "");
	DMT.DVTOT = 0.0;
	DMT.PEG4_C1 = 0.0;
	DMT.PEG4_C2 = 0.0;
	DMT.PEG4_HT = 0.0;
	DMT.PEG4_PRPLT = 0.0;
	DMT.PEG4_THETAT = 0.0;
	DMT.PEG7_DV = _V(0, 0, 0);
	DMT.TGO = 0.0;
	DMT.TGT_HA = 0.0;
	DMT.TGT_HP = 0.0;
	DMT.TIG = 0.0;
	DMT.TRIMS_LY = 0.0;
	DMT.TRIMS_P = 0.0;
	DMT.TRIMS_RY = 0.0;
	DMT.TV_ROLL = 0.0;
	DMT.VGO = _V(0, 0, 0);
	DMT.WEIGHT = 0.0;
	DMT.GMTI = 0.0;
	DMT.PETI = 0.0;
	DMT.DV_M = 0.0;

	LWP_Settings.NS = 0;
	LWP_Settings.TSTART = -5.0 * 60.0;
	LWP_Settings.TEND = 5.0 * 60.0;
	LWP_Settings.DTOPT = -(5.0 * 60.0 + 40.0);
	LWP_Settings.WRAP = 0;
	LWP_Settings.NEGTIV = 0;
	LWP_Settings.GAMINS = 0.6 * RAD;
	LWP_Settings.LATLS = 28.6084030 * RAD;
	LWP_Settings.LONGLS = -80.6232502 * RAD;
	LWP_Settings.PFA = 14.4 * RAD;
	LWP_Settings.PFT = 8.0 * 60.0 + 39.0;
	LWP_Settings.RINS = 21241700.0 * 0.3048;
	LWP_Settings.VINS = 25818.88 * 0.3048;//25928.0*0.3048;
	LWP_Settings.YSMAX = 14.0 * RAD;
	LWP_Settings.DELNO = 0.0;
	LWP_Settings.CWHT = 251679.0 * LBM2KG;
	LWP_Settings.OMS1.DTIG = 2.0 * 60.0;
	LWP_Settings.OMS1.HTGT = 120.0 * 1852.0;
	LWP_Settings.OMS1.THETA = 133.0 * RAD;
	LWP_Settings.OMS1.C1 = 0.0;
	LWP_Settings.OMS1.C2 = 0.0;
	LWP_Settings.OMS2.DTIG = 29.0 * 60.0 + 18.0;
	LWP_Settings.OMS2.HTGT = 111.0 * 1852.0;
	LWP_Settings.OMS2.THETA = 315.0 * RAD;
	LWP_Settings.OMS2.C1 = 0.0;
	LWP_Settings.OMS2.C2 = 0.0;
	LWP_Settings.DirectInsertion = true;

	LWP_LaunchSite = 1;

	DOPS_GETS = DOPS_GETF = 0.0;
	DOPS_InitialRev = 1;
	DOPS_MaxXRNG = 800.0;
	DOPS_ConUS = true;
	DOPS_Page = DOPS_MaxPage = 0;

	dmpTransferFlag = false;
	DeorbitManeuverPlanningProcessor::ReadDMPLandingSiteData(dmpData.LST);

	// Standard DCT tables setup

	dmpData.Constraints[1].INGPR = FDODefs::THRUSTERS::OL;
	dmpData.Constraints[2].MM304_PHI = -90.0;
	dmpData.Constraints[3].PLSID = dmpData.Constraints[4].PLSID = dmpData.Constraints[5].PLSID = "KSC15";
	dmpData.Constraints[3].RLSID = dmpData.Constraints[4].RLSID = dmpData.Constraints[5].RLSID = "KSC33";
	dmpData.Constraints[4].INGPR = FDODefs::THRUSTERS::OL;
	dmpData.Constraints[5].MM304_PHI = -90.0;

	// SUPERSIGHTER

	// Mount matrices
	InstMountMat[0].Comment = "BODY";
	InstMountMat[0].MAT = _M(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
	InstMountMat[1].Comment = "-Z ST";
	InstMountMat[1].MAT = _M(6.785415503147796e-04, 9.994101000000000e-01, -3.433550476597798e-02, 9.992193315146595e-01, 6.786000000000000e-04, 3.949847324552144e-02,
		3.949856503135383e-02, -3.433550000000000e-02, -9.986294484825460e-01);
	InstMountMat[2].Comment = "-Y ST";
	InstMountMat[2].MAT = _M(-0.983041134482076, -0.183385190013243, 0.0, 0.0, 0.0, -1.0, 0.183385190013243, -0.983041134482076, 0.0);

	// Instruments
	IDT[0].BuildInstrumentData("+X BODY (R,P)", 121, 1, 0.0, 0.0, 0.0, 0.0, 360.0, 0.0, 180.0, 0);
	IDT[1].BuildInstrumentData("-Z STAR TRACKER", 453, 2, 0.0, 0.0, 0.0, -5.0, 5.0, -5.0, 5.0, 1);
	IDT[2].BuildInstrumentData("-Y STAR TRACKER", 453, 3, 0.0, 0.0, 0.0, -5.0, 5.0, -5.0, 5.0, 1);
	IDT[3].BuildInstrumentData("+X BODY (P,Y)", 231, 1, 0.0, 0.0, 0.0, 0.0, 360.0, -90.0, 90.0, 0);
	IDT[11].BuildInstrumentData("+X COAS", 231, 1, 0.0, 0.0, 0.0, -10.0, 10.0, -10.0, 10.0, 1);
	IDT[12].BuildInstrumentData("-Z COAS", 243, 1, 90.0, 90.0, 90.0, -10.0, 10.0, -10.0, 10.0, 1);
	IDT[17].BuildInstrumentData("KU BAND ANT", 321, 1, 180.0, 270.0, 0.0, -180.0, 180.0, -80.0, 80.0, 0);

	IDT_Input_Num = 1;
	IDT_Input_Type = 0;
	GTF_Input_Num = 1;

	// Ground Targets (for now just the STDN sites)
	GTF.Set(1, "Antigua", 17.137222, -61.775833, 0.0 / OrbMech::FPS2MPS); // TBD
	GTF.Set(2, "Ascension", -7.94354, -14.37105, 528.0 / OrbMech::FPS2MPS);
	GTF.Set(3, "Bermuda", 32.36864, -64.68563, -33.0 / OrbMech::FPS2MPS);
	GTF.Set(4, "Goldstone", 35.33820, -116.87421, 919.0 / OrbMech::FPS2MPS);
	GTF.Set(5, "Grand Bahama", 26.62022, -78.35825, 0.0 / OrbMech::FPS2MPS); // TBD
	GTF.Set(6, "Guam", 13.30929, 144.73694, 116.0 / OrbMech::FPS2MPS);
	GTF.Set(7, "Hawaii", 21.44719, -157.76307, 1139.0 / OrbMech::FPS2MPS);
	GTF.Set(8, "Madrid", 40.45443, -4.16990, 808.0 / OrbMech::FPS2MPS);
	GTF.Set(9, "Merritt", 28.40433, -80.60192, -55.0 / OrbMech::FPS2MPS);
	GTF.Set(10, "Santiago", -33.1489208, -70.6683031, 730.0 / OrbMech::FPS2MPS);
	GTF.Set(11, "Vandenberg", 34.74007, -120.61909, 0.0 / OrbMech::FPS2MPS); // TBD

	// Initialize celestial targets
	ReadStarCatalog(CTF);

	CO_MON_Time = 0.0;
	CO_MON_Stop_Option = 0;
	CO_MON_Stop_Value_NM = 0.0;
	CO_MON_Stop_Value_DEG = 0.0;
}

ShuttleFDOCore::~ShuttleFDOCore()
{

}

void ShuttleFDOCore::MinorCycle(double SimT, double SimDT, double mjd)
{

}

void ShuttleFDOCore::CalcMCT()
{
	startSubthread(1);
}

SV ShuttleFDOCore::StateVectorCalc(VESSEL *v, double SVGMT)
{
	VECTOR3 R, V;
	double dt;
	SV sv, sv1;

	v->GetRelativePos(hEarth, R);
	v->GetRelativeVel(hEarth, V);
	sv.GMT = (oapiGetSimMJD() - GC->sescnst.GMTBASE)*24.0*3600.0;

	sv.R = _V(R.x, R.z, R.y);
	sv.V = _V(V.x, V.z, V.y);

	//Use TEG coordinate system
	sv.R = tmul(GC->sescnst.M_TEG_TO_J2000, sv.R);
	sv.V = tmul(GC->sescnst.M_TEG_TO_J2000, sv.V);

	sv.mass = v->GetMass();

	if (SVGMT != 0.0)
	{
		dt = SVGMT - sv.GMT;
		sv1 = coast_auto(sv, dt, GC->useNonSphericalGravity);
	}
	else
	{
		sv1 = sv;
	}

	return sv1;
}

void ShuttleFDOCore::CalculateOMPPlan()
{
	GC->MCT_GUI.MCTStatus = "";

	if (GC->shuttle == NULL)
	{
		GC->MCT_GUI.MCTStatus = "Error: select Shuttle vessel";
		return;
	}
	if (GC->target == NULL)
	{
		GC->MCT_GUI.MCTStatus = "Error: select target vessel";
		return;
	}

	OMP::OrbitalManeuverProcessor omp(GC->sescnst);

	OMP::OMPInputs OMPIn;
	OMP::OMPOutputs OMPOut;
	std::string errormessage;

	if (OMP::OrbitalManeuverProcessor::ParseManeuverConstraintsTable(GC->MCT_GUI.MCT, OMPIn.MCT, errormessage))
	{
		GC->MCT_GUI.MCTStatus = errormessage;
		return;
	}

	if (chaserSVOption)
	{
		OMPIn.CHASER = sv_chaser;
		OMPIn.OMPChaserFile.assign("LWP");
	}
	else
	{
		OMPIn.CHASER = StateVectorCalc(GC->shuttle);
		OMPIn.OMPChaserFile.assign(GC->shuttle->GetName());
	}
	OMPIn.TARGET = StateVectorCalc(GC->target);
	OMPIn.OMPTargetFile.assign(GC->target->GetName());
	OMPIn.useNonSphericalGravity = GC->useNonSphericalGravity;
	OMPIn.PRINT = false;
	OMPIn.DEBUG = false; // TBD

	// Run calculation
	omp.Calculate(OMPIn, OMPOut);

	GC->MCT_GUI.MCTStatus = OMPOut.ErrorMessage;

	ManeuverEvaluationTable = OMPOut.ManeuverEvaluationTable;

	char Buffer[256];
	for (unsigned i = 0; i < OMPOut.DebugOutput.size(); i++)
	{
		sprintf_s(Buffer, OMPOut.DebugOutput[i].c_str());
		oapiWriteLog(Buffer);
	}
}

void ShuttleFDOCore::CalcLaunchTime()
{
	startSubthread(2);
}

void ShuttleFDOCore::CalcDeorbitOpportunities()
{
	startSubthread(3);
}

void ShuttleFDOCore::CalcDMP()
{
	startSubthread(4);
}

void ShuttleFDOCore::CalcLTP()
{
	startSubthread(5);
}

void ShuttleFDOCore::ExportLTP()
{
	VECTOR3 IYD, IYD_OMS1, IYD_OMS2;
	double T_GMTLO_REF, T_ET_SEP;

	T_GMTLO_REF = LTP_Output.GMTLO + GC->sescnst.DayOfYear * 24.0*3600.0;
	T_ET_SEP = LTP_Output.MET_MECO + 12.0;

	IYD = mul(GC->sescnst.M_TEG_TO_M50, LTP_Output.IY_MECO);
	IYD_OMS1 = mul(GC->sescnst.M_TEG_TO_M50, LTP_Output.IY_OMS1);
	IYD_OMS2 = mul(GC->sescnst.M_TEG_TO_M50, LTP_Output.IY_OMS2);

	//LAUNCH TARGETING LOAD
	//T_GMTLO_REF, IY_MIN_EF, IYD, IYD_NOM, DELTA_PSI, DELTA_NODE_PHASE, T_GMTLO_PHASE

	//LAUNCH TARGETING LOAD OMS TGT
	//IYD_OMS1, IYD_OMS2, DTIG_OMS1, HTGT_OMS1, THETA_OMS1, C1_OMS1, C2_OMS1, DTIG_OMS2, HTGT_OMS2, THETA_OMS2, C1_OMS2, C2_OMS2

	std::ofstream file;

	file.open("FDOLaunchTargeting.txt");

	if (file.is_open() == false) return;

	char Buffer[256];

	sprintf_s(Buffer,"Shuttle launch targeting for %04d-%02d-%02d", GC->sescnst.Year, GC->sescnst.Month, GC->sescnst.Day);
	file << Buffer << std::endl;
	OrbMech::MET2String(Buffer, LTP_Output.GMTLO);
	file << "GMTLO = " << Buffer << std::endl;
	file << std::endl;

	//Target vectors at T-9min and T-31sec
	OrbMech::SV sv_T_t9min, sv_T_t31sec, sv_T_t9min_J2000_lh, sv_T_t31sec_J2000_lh;
	double gmt_t9min, gmt_t31sec;

	gmt_t9min = LTP_Output.GMTLO - (9.0 * 60.0 + 0.1);
	gmt_t31sec = LTP_Output.GMTLO - 31.0;

	sv_T_t9min = OrbMech::coast(LTP_Output.sv_T, gmt_t9min - LTP_Output.sv_T.GMT);
	sv_T_t31sec = OrbMech::coast(LTP_Output.sv_T, gmt_t31sec - LTP_Output.sv_T.GMT);

	sv_T_t9min_J2000_lh = sv_T_t9min;
	sv_T_t31sec_J2000_lh = sv_T_t31sec;

	sv_T_t9min_J2000_lh.R = mul(GC->sescnst.M_TEG_TO_J2000, sv_T_t9min.R);
	sv_T_t9min_J2000_lh.V = mul(GC->sescnst.M_TEG_TO_J2000, sv_T_t9min.V);
	sv_T_t31sec_J2000_lh.R = mul(GC->sescnst.M_TEG_TO_J2000, sv_T_t31sec.R);
	sv_T_t31sec_J2000_lh.V = mul(GC->sescnst.M_TEG_TO_J2000, sv_T_t31sec.V);

	sv_T_t9min_J2000_lh.R = _V(sv_T_t9min_J2000_lh.R.x, sv_T_t9min_J2000_lh.R.z, sv_T_t9min_J2000_lh.R.y);
	sv_T_t9min_J2000_lh.V = _V(sv_T_t9min_J2000_lh.V.x, sv_T_t9min_J2000_lh.V.z, sv_T_t9min_J2000_lh.V.y);

	sv_T_t31sec_J2000_lh.R = _V(sv_T_t31sec_J2000_lh.R.x, sv_T_t31sec_J2000_lh.R.z, sv_T_t31sec_J2000_lh.R.y);
	sv_T_t31sec_J2000_lh.V = _V(sv_T_t31sec_J2000_lh.V.x, sv_T_t31sec_J2000_lh.V.z, sv_T_t31sec_J2000_lh.V.y);

	file << "Target state vector for scenario (T-9min):" << std::endl;
	sprintf_s(Buffer, "RPOS %lf %lf %lf", sv_T_t9min_J2000_lh.R.x, sv_T_t9min_J2000_lh.R.y, sv_T_t9min_J2000_lh.R.z);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "RVEL %lf %lf %lf", sv_T_t9min_J2000_lh.V.x, sv_T_t9min_J2000_lh.V.y, sv_T_t9min_J2000_lh.V.z);
	file << Buffer << std::endl;
	file << std::endl;

	file << "Target state vector for scenario (T-31sec):" << std::endl;
	sprintf_s(Buffer, "RPOS %lf %lf %lf", sv_T_t31sec_J2000_lh.R.x, sv_T_t31sec_J2000_lh.R.y, sv_T_t31sec_J2000_lh.R.z);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "RVEL %lf %lf %lf", sv_T_t31sec_J2000_lh.V.x, sv_T_t31sec_J2000_lh.V.y, sv_T_t31sec_J2000_lh.V.z);
	file << Buffer << std::endl;
	file << std::endl;

	file << "I-Loads:" << std::endl;
	file << "DELTA_NODE_PHASE = 0.013526" << std::endl; //TBD
	file << "DELTA_PSI = 0.0" << std::endl; //TBD
	file << "EFPSW = FALSE" << std::endl;
	file << "GAMD = " << LTP_Output.G_MECO * RAD << std::endl;
	file << "GAMDN = " << LTP_Output.G_MECO * RAD << std::endl;
	file << "IYD = " << IYD.x << " " << IYD.y << " " << IYD.z << std::endl;
	file << "IYD_NOM = " << IYD.x << " " << IYD.y << " " << IYD.z << std::endl;
	sprintf_s(Buffer, "IYD_OMS1 = %lf %lf %lf", IYD_OMS1.x, IYD_OMS1.y, IYD_OMS1.z);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "IYD_OMS2 = %lf %lf %lf", IYD_OMS2.x, IYD_OMS2.y, IYD_OMS2.z);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "DTIG_OMS1 = %lf", LTP_Output.TIG_MPS - T_ET_SEP);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "HTGT_OMS1 = %lf", LTP_Output.OMS1.HTGT / 0.3048);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "THETA_OMS1 = %lf", LTP_Output.OMS1.THETA);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "C1_OMS1 = %lf", LTP_Output.OMS1.C1 / 0.3048);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "C2_OMS1 = %lf", LTP_Output.OMS1.C2);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "DTIG_OMS2 = %lf", LTP_Output.TIG_OMS2 - T_ET_SEP);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "HTGT_OMS2 = %lf", LTP_Output.OMS2.HTGT / 0.3048);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "THETA_OMS2 = %lf", LTP_Output.OMS2.THETA);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "C1_OMS2 = %lf", LTP_Output.OMS2.C1 / 0.3048);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "C2_OMS2 = %lf", LTP_Output.OMS2.C2);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "RDMAG = %lf", LTP_Output.R_MECO * 1852.0 / 0.3048);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "RDNOM = %lf", LTP_Output.R_MECO * 1852.0 / 0.3048);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "T_GMTLO_PHASE = %lf", 365.0*24.0*3600.0);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "T_GMTLO_REF = %lf", T_GMTLO_REF);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "VDMAG = %lf", LTP_Output.V_MECO);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "VDNOM = %lf", LTP_Output.V_MECO);
	file << Buffer << std::endl;
	sprintf_s(Buffer, "NODE_SLOPE = 0.0");
	file << Buffer << std::endl;

	file.close();
}

int ShuttleFDOCore::subThread()
{
	GC->ErrorCode = 0;

	//Do nothing if mission not initialized
	if (GC->sescnst.GMTBASE == 0.0)
	{
		GC->ErrorCode = 1;
		subThreadStatus = 0;
		if (hThread != NULL) { CloseHandle(hThread); }
		return(0);
	}

	int Result = 0;

	subThreadStatus = 2; // Running
	switch (subThreadMode) {
	case 0: // Test
		Sleep(5000); // Waste 5 seconds
		Result = 0;  // Success (negative = error)
		break;
	case 1: //Maneuver Plan
	{
		CalculateOMPPlan();

		Result = 0;
	}
	break;
	case 2: //Launch Window Processor
	{
		SV sv_T;

		sv_T = StateVectorCalc(GC->target);

		if (GC->useNonSphericalGravity)
		{
			LWP_Settings.SVPROP = 1;
		}
		else
		{
			LWP_Settings.SVPROP = 0;
		}
		LWP_Settings.TPLANE = sv_T.GMT;
		LWP_Settings.TRGVEC = sv_T;
		LWP_Settings.LOT = 6;
		LWP_Settings.LW = 2;
		LWP_Settings.lwp_table = &LWP_Output;

		LWP.Init(LWP_Settings);
		LWP.LWP();

		LWP_Settings.GMTLOR = LWP_Output.GMTOPT;

		Result = 0;
	}
	break;
	case 3: //Deorbit Opportunities
	{
		LandingOpportunitiesProcessor lop(GC->sescnst);
		LOPTInput opt;

		ReadDOPSLandingSiteData(opt.sites, DOPS_ConUS);

		if (opt.sites.size() > 0)
		{
			opt.sv_in = StateVectorCalc(vessel);
			opt.GETS = DOPS_GETS;
			opt.GETF = DOPS_GETF;
			opt.INORB = DOPS_InitialRev;
			opt.SVPROP = GC->useNonSphericalGravity;
			opt.XRNG = DOPS_MaxXRNG;

			lop.LOPT(opt, DODS_Output);

			DOPS_Page = DOPS_MaxPage = 0;
			if (DODS_Output.data.size() > 0)
			{
				DOPS_MaxPage = (DODS_Output.data.size() - 1) / 25;
			}
		}
	}
	break;
	case 4: //Deorbit Maneuver Planning
	{
		dmpTransferFlag = false;

		DeorbitManeuverPlanningProcessor dmp(GC->sescnst);

		dmpInputs.INTEGF = GC->useNonSphericalGravity;
		dmpInputs.sv = StateVectorCalc(vessel);
		dmpInputs.tab = &dmpData;

		dmp.Run(dmpInputs);
	}
	break;
	case 5: //Launch Targeting Processor
	{
		SV sv_T;

		sv_T = StateVectorCalc(GC->target);

		if (GC->useNonSphericalGravity)
		{
			LWP_Settings.SVPROP = 1;
		}
		else
		{
			LWP_Settings.SVPROP = 0;
		}
		LWP_Settings.TRGVEC = sv_T;
		LWP_Settings.LW = 1;
		LWP_Settings.LOT = 1;
		LWP_Settings.DELNO = 0.0;
		LWP_Settings.ltp_table = &LTP_Output;

		LWP.Init(LWP_Settings);
		LWP.LWP();

		//Post insertion state vector processing
		//Store SV
		sv_chaser = LWP.LWPSV.sv_P_MPS_Dump;
		chaserSVOption = true;

		//Save launch time
		int hh, mm;
		double ss;

		OrbMech::days2hms(LWP_Settings.GMTLOR / 24.0 / 3600.0, hh, mm, ss);
		GC->SetLaunchTime(hh, mm, ss);

		Result = 0;
	}
	break;
	case 6: // Supersighter
	{
		if (GC->shuttle == NULL)
		{
			Result = 0;
			break;
		}

		Supersighter ss;

		SSInputs.IDT = IDT;
		SSInputs.IMT = InstMountMat;
		SSInputs.CTF = &CTF;
		SSInputs.GTF = &GTF;
		SSInputs.sescnst = &GC->sescnst;
		SSInputs.sv0 = StateVectorCalc(GC->shuttle);
		if (GC->target)
		{
			SSInputs.sv_T = StateVectorCalc(GC->target);
		}
		else
		{
			SSInputs.sv_T.GMT = 0.0; // Signals Supersighter that target is invalid
		}
		SSInputs.useNonSphericalGravity = GC->useNonSphericalGravity;

		ss.RUN(SSInputs, SSOutputs);

		Result = 0;
	}
	break;
	case 7: // Checkout Monitor
	{
		if (GC->shuttle == NULL)
		{
			Result = 0;
			break;
		}
		OrbMech::SV sv1;
		double ConditionValue;
		
		sv1 = StateVectorCalc(GC->shuttle);

		CheckoutMonitor cm(GC->sescnst);

		if (CO_MON_Stop_Option == 0)
		{
			// Unused
			ConditionValue = 0.0;
		}
		else if (CO_MON_Stop_Option == 1 || CO_MON_Stop_Option == 2)
		{
			ConditionValue = CO_MON_Stop_Value_NM * 1852.0;
		}
		else
		{
			ConditionValue = CO_MON_Stop_Value_DEG * RAD;
		}

		cm.RUN(sv1, GC->GMTfromGET(CO_MON_Time), CO_MON_Stop_Option, ConditionValue, GC->useNonSphericalGravity, CO_DISP);

		Result = 0;
	}
	break;
	}

	subThreadStatus = Result;
	if (hThread != NULL) { CloseHandle(hThread); }

	return(0);
}

int ShuttleFDOCore::startSubthread(int fcn) {
	if (subThreadStatus < 1) {
		// Punt thread
		subThreadMode = fcn;
		subThreadStatus = 1; // Busy
		DWORD id = 0;
		hThread = CreateThread(NULL, 0, OMPMFD_Trampoline, this, 0, &id);
	}
	else {
		//Kill thread
		DWORD exitcode = 0;
		if (TerminateThread(hThread, exitcode))
		{
			subThreadStatus = 0;
			if (hThread != NULL) { CloseHandle(hThread); }
		}
		return(-1);
	}
	return(0);
}

void ShuttleFDOCore::ReadDOPSLandingSiteData(std::vector<LOPTSite> &sites, bool FirstThreeSites) const
{
	sites.clear();

	std::ifstream myfile;
	myfile.open(".\\Config\\MFD\\ShuttleFDOMFD\\DOPSLandingSites.txt");
	if (myfile.is_open())
	{
		char Buffer[128];
		LOPTSite temp;

		std::string line;
		while (std::getline(myfile, line))
		{
			if (sscanf(line.c_str(), "%s %lf %lf %lf %d", Buffer, &temp.lat, &temp.lng, &temp.rad, &temp.timezone) == 5)
			{
				temp.name.assign(Buffer);
				temp.lat *= RAD;
				temp.lng *= RAD;
				sites.push_back(temp);
				if (FirstThreeSites && sites.size() >= 3) break;
			}
		}
	}
}

void ShuttleFDOCore::ReadStarCatalog(CelestialTargetFile& file) const
{
	std::ifstream myfile;
	CelestialTargetFileEntry temp;
	double RA, DEC;
	int num;

	// Null all data
	for (int i = 0; i < 400; i++)
	{
		file.stars[i].MAG = 0.0;
		sprintf_s(file.stars[i].Name, "");
		file.stars[i].u_vec = _V(0, 0, 1);
	}

	myfile.open(".\\Config\\MFD\\ShuttleFDOMFD\\StarCatalog.txt");

	if (myfile.is_open() == false) return;

	std::string line;
	while (std::getline(myfile, line))
	{
		if (sscanf_s(line.c_str(), "%d;%[^;];%lf;%lf;%lf", &num, temp.Name, 31, &RA, &DEC, &temp.MAG) == 5)
		{
			temp.u_vec = OrbMech::r_from_latlong(DEC * RAD, RA * RAD);
			if (num < 1 || num > 400) continue;
			file.stars[num - 1] = temp;
		}
	}

	myfile.close();
}

bool ShuttleFDOCore::MET2MTT()
{
	if (ManeuverEvaluationTable.Maneuvers.size() < 1) return false;

	ManeuverTransferTable.clear();

	MANTRANSDATA man;

	for (unsigned i = 0;i < ManeuverEvaluationTable.Maneuvers.size();i++)
	{
		man.MNVR = i + 1;
		man.NAME = ManeuverEvaluationTable.Maneuvers[i].type;
		man.COMMENT = ManeuverEvaluationTable.Maneuvers[i].name;
		LoadMTTSlotData(man, 1);

		ManeuverTransferTable.push_back(man);
	}
	return true;
}

void ShuttleFDOCore::LoadMTTSlotData(MANTRANSDATA &man, int slot)
{
	if (slot < 1 || slot > 10) return;

	man.SLOT = slot;
	man.thrusters = MTTSlotData[slot - 1].thrusters;
	man.guid = MTTSlotData[slot - 1].guid;
	man.ITER = MTTSlotData[slot - 1].ITER;
	man.IMP = MTTSlotData[slot - 1].IMP;
	man.RREF = MTTSlotData[slot - 1].RREF;
	man.ROLL = MTTSlotData[slot - 1].ROLL;
}

void ShuttleFDOCore::ChangeMTTManeuverSlot(unsigned mnvr, int slot)
{
	LoadMTTSlotData(ManeuverTransferTable[mnvr], slot);
}

bool ShuttleFDOCore::ModifyMTTManeuverData(unsigned mnvr, const std::string& type, const std::string& value)
{
	if (mnvr < 1 || mnvr > ManeuverTransferTable.size()) return false;

	MANTRANSDATA* data = &ManeuverTransferTable[mnvr - 1];

	if (type == "THR")
	{
		FDODefs::THRUSTERS thr = GetMTTThrusterType(value);
		if (thr == FDODefs::THRUSTERS::NOTHRU) return false;

		data->SLOT = 0;
		data->thrusters = thr;
		return true;
	}
	else if (type == "GUID")
	{
		FDODefs::GUID guid = GetMTTGuidanceType(value);
		if (guid == FDODefs::GUID::NOGUID) return false;

		data->SLOT = 0;
		data->guid = guid;
		return true;
	}
	else if (type == "ITER")
	{
		bool iter;

		if (value == "YES") iter = true;
		else if (value == "NO") iter = false;
		else return false;

		data->SLOT = 0;
		data->ITER = iter;
		return true;
	}
	else if (type == "IMP")
	{
		bool IMP;

		if (value == "OPT") IMP = true;
		else if (value == "IMP") IMP = false;
		else return false;

		data->SLOT = 0;
		data->IMP = IMP;
		return true;
	}
	else if (type == "RREF")
	{
		bool RREF;

		if (value == "TVR") RREF = true;
		else if (value == "ADI") RREF = false;
		else return false;

		data->SLOT = 0;
		data->RREF = RREF;
		return true;
	}
	else if (type == "ROLL")
	{
		double roll;

		if (sscanf_s(value.c_str(), "%lf", &roll) == 1)
		{
			if (roll >= 0.0 && roll <= 360.0)
			{
				data->SLOT = 0;
				data->ROLL = roll * RAD;
				return true;
			}
		}
	}
	
	return false;
}

void ShuttleFDOCore::ExecuteMTT()
{
	//Sanity checks
	if (ManeuverTransferTable.size() < 1) return;
	if (ManeuverEvaluationTable.Maneuvers.size() < 1) return;
	if (ManeuverTransferTable.size() != ManeuverEvaluationTable.Maneuvers.size()) return;

	DMTInputTable.clear();

	DMTINPUT man;
	SV sv_cur, sv_tig;
	double dt, F, isp, dt_burn, W_dot, cutoff_mass;

	for (unsigned i = 0;i < ManeuverTransferTable.size();i++)
	{
		//Get state vector before maneuver
		sv_cur = ManeuverEvaluationTable.Maneuvers[i].sv_before;
		//Get thruster data
		GetThrusterData(ManeuverTransferTable[i].thrusters, F, isp);
		W_dot = F / isp;
		//Inertial DV
		man.DV_PEG7 = ManeuverEvaluationTable.Maneuvers[i].V_after - ManeuverEvaluationTable.Maneuvers[i].sv_before.V;
		// Set PEG-7 flag
		man.GuidanceMode = 1;
		//Calculate burn time
		dt_burn = sv_cur.mass / W_dot * (1.0 - exp(-length(man.DV_PEG7) * W_dot / F));
		//Estimate cutoff mass
		cutoff_mass = sv_cur.mass - W_dot * dt_burn;

		//Very small burn, bypass logic
		if (ManeuverEvaluationTable.Maneuvers[i].DVMag < 0.1)
		{
			sv_tig = sv_cur;
		}
		else
		{
			if (ManeuverTransferTable[i].IMP)
			{
				//Balance DV before and after impulsive TIG
				double S, A, B, dt_tig;
				S = F / W_dot;
				A = S * log(sv_cur.mass / cutoff_mass);
				B = (sv_cur.mass / W_dot)*A - S * dt_burn;
				dt_tig = -B / A;

				sv_tig = OrbMech::coast_auto(sv_cur, dt_tig, GC->useNonSphericalGravity);
			}
			else
			{
				sv_tig = sv_cur;
			}
		}

		man.sv_tig = sv_tig;

		man.TV_ROLL = ManeuverTransferTable[i].ROLL;
		man.thrusters = ManeuverTransferTable[i].thrusters;
		man.comment = ManeuverTransferTable[i].COMMENT;

		DMTInputTable.push_back(man);
	}
}

void ShuttleFDOCore::CalcDMT()
{
	if (DMT_MNVR < 1 || DMT_MNVR > DMTInputTable.size()) return;

	DMTINPUT input = DMTInputTable[DMT_MNVR - 1];
	SV sv_cut;
	MATRIX3 Rot;
	VECTOR3 CG, u_A, DV_LVLH, DV_iner_act;
	double F, isp, P, LY, RY;
	char Buffer[100], Buffer2[100];

	//Column 1
	DMT.GMTI = input.sv_tig.GMT;
	DMT.PETI = GC->GETfromGMT(input.sv_tig.GMT);

	//PAD Data
	GetDMTThrusterType(Buffer, input.thrusters);
	GetDMTManeuverID(Buffer2, input.comment.c_str());

	sprintf_s(DMT.CODE, "%sE%02d%s", Buffer, DMT_MNVR, Buffer2);
	DMT.TV_ROLL = input.TV_ROLL*DEG;

	GetThrusterData(input.thrusters, F, isp);

	// CG location in inches
	CG = _V(1071.75429, 0.0, 364.71665); // TBD

	OrbMech::ShuttleBodyBurnDirection(input.thrusters, CG, u_A, P, LY, RY);

	if (input.thrusters == FDODefs::THRUSTERS::OBP || input.thrusters == FDODefs::THRUSTERS::OL || input.thrusters == FDODefs::THRUSTERS::OR)
	{
		DMT.TRIMS_P = P * DEG;
		DMT.TRIMS_LY = LY * DEG;
		DMT.TRIMS_RY = RY * DEG;
	}
	else
	{
		// RCS
		DMT.TRIMS_P = 0.0;
		DMT.TRIMS_LY = 0.0;
		DMT.TRIMS_RY = 0.0;
	}
	DMT.WEIGHT = input.sv_tig.mass / LBM2KG;
	DMT.TIG = GC->GETfromGMT(input.sv_tig.GMT);

	Rot = OrbMech::LVLH_Matrix(input.sv_tig.R, input.sv_tig.V);

	if (input.GuidanceMode == FDODefs::GUID::PEG4D)
	{
		// PEG-4D
		DMT.PEG4_C1 = input.C1 / FPS2MPS;
		DMT.PEG4_C2 = input.C2;
		DMT.PEG4_HT = input.HT / NM2M;
		DMT.PEG4_PRPLT = input.PRPLT / LBM2KG;
		DMT.PEG4_THETAT = input.THETA * DEG;

		// Simulate burn
		PEG4D peg4;
		VECTOR3 VGO, REI, VEI, VMISS;
		double TGO, MBO, DT, FWYAW;

		peg4.OMSBurnPrediction(input.sv_tig.R, input.sv_tig.V, input.sv_tig.GMT, input.C1, input.C2, input.HT, input.THETA, input.PRPLT, F, isp, input.sv_tig.mass);

		peg4.GetOutput(sv_cut.R, sv_cut.V, VGO, TGO, MBO, DT, REI, VEI, FWYAW, VMISS);
		sv_cut.GMT = input.sv_tig.GMT + TGO;
		sv_cut.mass = MBO;

		DV_LVLH = mul(Rot, VGO) / FPS2MPS;
		DV_iner_act = VGO;

		DMT.PEG7_DV = DV_LVLH;
	}
	else
	{
		// PEG-7
		DMT.PEG4_C1 = 0.0;
		DMT.PEG4_C2 = 0.0;
		DMT.PEG4_HT = 0.0;
		DMT.PEG4_PRPLT = 0.0;
		DMT.PEG4_THETAT = 0.0;

		// Simulate burn

		// Convert to LVLH
		DV_LVLH = mul(Rot, input.DV_PEG7) / FPS2MPS;

		// Round this, so that it agrees with the input for the Shuttle computer
		DV_LVLH.x = round(DV_LVLH.x * 10.0) / 10.0;
		DV_LVLH.y = round(DV_LVLH.y * 10.0) / 10.0;
		DV_LVLH.z = round(DV_LVLH.z * 10.0) / 10.0;

		// Actual inertial DV vector
		DV_iner_act = tmul(Rot, DV_LVLH) * FPS2MPS;

		DMT.PEG7_DV = DV_LVLH;
	}

	VECTOR3 u_D, VEC_BOD, VEC_M50, RORB, VORB, Att;

	u_D = unit(DV_iner_act);
	VEC_BOD = u_A;
	RORB = TEG2M50(input.sv_tig.R);
	VORB = TEG2M50(input.sv_tig.V);
	VEC_M50 = TEG2M50(u_D);

	Att = OrbMech::MatrixToPYRAngles(OrbMech::BurnAttitude(RORB, VORB, input.TV_ROLL, VEC_M50, VEC_BOD));

	DMT.BURN_ATT = Att * DEG;
	DMT.DVTOT = DMT.DV_M = length(DV_iner_act) / FPS2MPS;

	DMT.TGO = isp / F * input.sv_tig.mass*(1.0 - exp(-length(DV_iner_act) / isp));
	DMT.VGO = u_A*DMT.DVTOT;

	sv_cut = PoweredFlightProcessor(input.sv_tig, DV_iner_act, F, isp, GC->useNonSphericalGravity);

	double apo, peri;

	if (GC->useNonSphericalGravity)
	{
		ApsidesMagnitudeDetermination(sv_cut, apo, peri);
	}
	else
	{
		OrbMech::periapo(sv_cut.R, sv_cut.V, OrbMech::mu_Earth, apo, peri);
	}

	DMT.TGT_HA = (apo - OrbMech::EARTH_RADIUS_EQUATOR) / 1852.0;
	DMT.TGT_HP = (peri - OrbMech::EARTH_RADIUS_EQUATOR) / 1852.0;
}

void ShuttleFDOCore::GetThrusterData(FDODefs::THRUSTERS type, double &F, double &isp)
{
	if (type == FDODefs::THRUSTERS::OBP)
	{
		F = 2.0*OMS_THRUST;
		isp = OMS_ISP0;
	}
	else if (type == FDODefs::THRUSTERS::OL || type == FDODefs::THRUSTERS::OR)
	{
		F = OMS_THRUST;
		isp = OMS_ISP0;
	}
	else
	{
		isp = RCS_ISP0;
		if (type == FDODefs::THRUSTERS::PX2) F = 2.0*RCS_THRUST;
		else if (type == FDODefs::THRUSTERS::PX3) F = 3.0*RCS_THRUST;
		else if (type == FDODefs::THRUSTERS::PX3) F = 4.0*RCS_THRUST;
		else if (type == FDODefs::THRUSTERS::MXL) F = 2.0*RCS_THRUST;
		else if (type == FDODefs::THRUSTERS::YL) F = 2.0*RCS_THRUST;
		else if (type == FDODefs::THRUSTERS::MYL) F = 2.0*RCS_THRUST;
		else if (type == FDODefs::THRUSTERS::ZH) F = 3.0*RCS_THRUST;
		else if (type == FDODefs::THRUSTERS::ZL) F = 4.0*RCS_THRUST;
		else if (type == FDODefs::THRUSTERS::MZL) F = 6.0*RCS_THRUST;
		else if (type == FDODefs::THRUSTERS::MZH) F = 2.0*RCS_THRUST;
		else F = 2.0*RCS_THRUST;
	}
}

void ShuttleFDOCore::GetMTTThrusterType(char *buf, FDODefs::THRUSTERS type)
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

FDODefs::THRUSTERS ShuttleFDOCore::GetMTTThrusterType(const std::string& type) const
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

void ShuttleFDOCore::GetMTTGuidanceType(char* buf, FDODefs::GUID type) const
{
	if (type == FDODefs::GUID::M50)
	{
		sprintf_s(buf, 100, "M50");
	}
	else if (type == FDODefs::GUID::PEG7)
	{
		sprintf_s(buf, 100, "P7");
	}
	else
	{
		sprintf_s(buf, 100, "");
	}
}

FDODefs::GUID ShuttleFDOCore::GetMTTGuidanceType(const std::string& type) const
{
	if (type == "M50") return FDODefs::GUID::M50;
	else if (type == "P7") return FDODefs::GUID::PEG7;
	else return FDODefs::GUID::NOGUID;
}

void ShuttleFDOCore::GetDMTThrusterType(char *buf, FDODefs::THRUSTERS type)
{
	if (type == FDODefs::THRUSTERS::PX4 || type == FDODefs::THRUSTERS::PX3)
	{
		sprintf_s(buf, 100, "XH");
	}
	else if (type == FDODefs::THRUSTERS::PX2)
	{
		sprintf_s(buf, 100, "XL");
	}
	else  if (type == FDODefs::THRUSTERS::ZL)
	{
		sprintf_s(buf, 100, "ZL");
	}
	else if (type == FDODefs::THRUSTERS::MXL)
	{
		sprintf_s(buf, 100, "MX");
	}
	else if (type == FDODefs::THRUSTERS::YL)
	{
		sprintf_s(buf, 100, "YL");
	}
	else if (type == FDODefs::THRUSTERS::MYL)
	{
		sprintf_s(buf, 100, "MY");
	}
	else if (type == FDODefs::THRUSTERS::ZH)
	{
		sprintf_s(buf, 100, "ZH");
	}
	else if (type == FDODefs::THRUSTERS::MZH)
	{
		sprintf_s(buf, 100, "ZM");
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
		sprintf_s(buf, 100, "BP");
	}
	else
	{
		sprintf_s(buf, 100, "");
	}
}

void ShuttleFDOCore::GetDMTManeuverID(char *buf, const char *name)
{
	if (strcmp(name, "OMS-1") == 0)
	{
		sprintf_s(buf, 100, "O1");
	}
	else if (strcmp(name, "OMS-2") == 0)
	{
		sprintf_s(buf, 100, "O2");
	}
	else if (strlen(name) >= 2)
	{
		sprintf_s(buf, 100, "%.2s", name);
	}
	else
	{
		sprintf_s(buf, 100, "");
	}
}

void ShuttleFDOCore::TransferDMPToDMT(int sol)
{
	DMPOutputTable* tab = &dmpData.OutputData[sol - 1];

	if (tab->ErrorCode != 0) return;

	DMTInputTable.clear();

	DMTINPUT temp;

	temp.sv_tig = tab->transferData.sv_TIG;
	temp.GuidanceMode = tab->transferData.guidanceFlag;
	temp.DV_PEG7 = tab->transferData.PEG7_DV;
	temp.C1 = tab->transferData.PEG4_C1;
	temp.C2 = tab->transferData.PEG4_C2;
	temp.HT = tab->transferData.PEG4_HT;
	temp.THETA = tab->transferData.PEG4_THETAT;
	temp.PRPLT = tab->transferData.PEG4_PL;
	temp.TV_ROLL = tab->transferData.TV_ROLL;
	temp.thrusters = tab->transferData.thruster;
	temp.comment = "DO";

	DMTInputTable.push_back(temp);

	dmpTransferFlag = true;
}

MATRIX3 MATRIX(VECTOR3 A, VECTOR3 B, VECTOR3 C)
{
	return _M(A.x, A.y, A.z, B.x, B.y, B.z, C.x, C.y, C.z);
}

SV ShuttleFDOCore::PoweredFlightProcessor(SV sv_tig, VECTOR3 DV_iner, double f_T, double v_ex, bool nonspherical)
{
	SV sv_cut;
	double t_go;

	OrbMech::poweredflight(sv_tig.R, sv_tig.V, f_T, v_ex, sv_tig.mass, DV_iner, nonspherical, sv_cut.R, sv_cut.V, sv_cut.mass, t_go);
	sv_cut.GMT = sv_tig.GMT + t_go;
	return sv_cut;
}

VECTOR3 ShuttleFDOCore::TEG2M50(VECTOR3 v_TEG)
{
	return mul(GC->sescnst.M_TEG_TO_M50, v_TEG);
}

MATRIX3 ShuttleFDOCore::TEG_to_EF_Matrix(double gmt) const
{
	double CL, SL;

	CL = cos(gmt * OrbMech::w_Earth);
	SL = sin(gmt * OrbMech::w_Earth);

	return _M(CL, SL, 0.0, -SL, CL, 0.0, 0.0, 0.0, 1.0);
}