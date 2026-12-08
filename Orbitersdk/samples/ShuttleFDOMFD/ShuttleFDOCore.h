/****************************************************************************
  This file is part of Shuttle FDO MFD for Orbiter Space Flight Simulator
  Copyright (C) 2019 Niklas Beug

  Shuttle FDO MFD Core (Header)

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

#include "MFDButtonPage.hpp"
#include "ShuttleFDOMFDButtons.h"
#include "LWP.h"
#include "DeorbitOpportunities.h"
#include "DMP.h"
#include "OrbitalManeuverProcessor.h"
#include "OrbMech.h"
#include "InstrumentDefinitionTable.h"
#include "Supersighter.h"
#include "CheckoutMonitor.h"

using namespace OrbMech;

const double OMS_THRUST = 26700.0;
const double OMS_ISP0 = 316 * 9.80665;
const double RCS_THRUST = 7740.0;
const double RCS_ISP0 = OMS_ISP0;

struct MANTRANSDATA
{
	int MNVR;
	std::string NAME;
	std::string COMMENT;
	int SLOT;
	FDODefs::THRUSTERS thrusters;
	FDODefs::GUID guid;
	bool ITER;
	bool IMP;
	bool RREF;
	double ROLL;
};

struct MTTSLOTDATA
{
	int SLOT;
	FDODefs::THRUSTERS thrusters;
	FDODefs::GUID guid;
	//false = no, true = yes
	bool ITER;
	//false = IMP, true = OPT
	bool IMP;
	//false = ADI, true = TVR
	bool RREF;
	double ROLL;
};

struct DMTINPUT
{
	DMTINPUT();

	SV sv_tig;
	int GuidanceMode;	// 0 = M50 (TBD), 1 = PEG-7, 2 = Residuals (TBD), 3 = PEG-4A (TBD), 4 = PEG-4D, 5 = Body Fixed Inertial (TBD)
	VECTOR3 DV_PEG7;	// DV for PEG-7 guidance (TBD: Current inertial!), m/s
	// PEG-4
	double C1;		// LTVC V-intercept, m/s
	double C2;		// LGRVC slope, nd
	double HT;		// Target height, meters
	double THETA;	// Target theta, rad
	double PRPLT;	// Burnoff propellant, kg
	double TV_ROLL;
	FDODefs::THRUSTERS thrusters;
	std::string comment;
};

struct DetailedManeuverTable
{
	double GMTI;
	double PETI;
	double DV_M;
	char CODE[11];
	double TV_ROLL;
	double TRIMS_P;
	double TRIMS_LY;
	double TRIMS_RY;
	double WEIGHT;
	double TIG;
	double PEG4_C1;
	double PEG4_C2;
	double PEG4_HT;
	double PEG4_THETAT;
	double PEG4_PRPLT;
	VECTOR3 PEG7_DV;
	VECTOR3 BURN_ATT;
	double DVTOT;
	double TGO;
	VECTOR3 VGO;
	double TGT_HA;
	double TGT_HP;
};

class OMPManeuverConstraintsTableGUI
{
	const size_t VISIBLE_ROWS = 7;
	const size_t MAX_TABLE_COLS = 22;
public:
	// Screen Zones & Field Identifiers
	enum class UIZone
	{
		HEADER,
		TABLE_GRID
	};

	enum class HeaderField
	{
		TABLE_NAME = 0,
		COMMENT = 1
	};

	OMPManeuverConstraintsTableGUI();

	void Up();
	void Down();
	void Left();
	void Right();

	void Edit();
	void Insert();
	void Delete();
	
	bool Verify();

	void Load();
	void Save();

	bool SetTableName(char* str);
	bool SetComment(char* str);
	bool SetManeuverType(char* str);
	bool SetManeuverName(char* str);
	bool SetThresholdType(char* str);
	bool SetThresholdValue(char* str);
	bool SetSecondaryType(char* str);
	bool SetSecondaryValue(char* str);
	bool ProcessManeuverDeletion(char* str);

	OMP::ManeuverConstraintsTableInput MCT;
	std::string MCTStatus;

	int GetSelectedSecondary();

	void syncViewport();
	std::string readTableField(const OMP::ManeuverConstraintsInput& m, size_t col) const;

	// Cursor and viewpoint state
	size_t tableRow = 0;		// 0 .. 39 (actual maneuver index)
	size_t tableCol = 0;		// 0 .. 21
	size_t scrollOffset = 0;    // 0 .. 33 (top visible row)
	UIZone currentZone;
	HeaderField headerCol;

	bool OverWriteMCT;// For overwrite prompt
};

// Only exists once
class ShuttleFDO_GCore
{
public:
	ShuttleFDO_GCore();
	~ShuttleFDO_GCore();

	void SaveState(FILEHANDLE scn);
	void LoadState(FILEHANDLE scn);

	void SetLaunchDay();
	void SetLaunchDay(int Year, int Month, int Day, double EDT);
	void SetLaunchDay(int Year, int DayOfYear, double EDT);
	void SetLaunchTime(int H, int M, double S);
	double GETfromGMT(double GMT) { return GMT - sescnst.GMTLO; }
	double GMTfromGET(double GET) { return GET + sescnst.GMTLO; }

	// Data
	bool Persistant; // Save data if true
	bool useNonSphericalGravity;
	int ErrorCode; // 0 = no error, 1 = launch day not initialized
	OMPManeuverConstraintsTableGUI MCT_GUI;

	// Session Constants
	OrbMech::SessionConstants sescnst;

	// Vessel data
	VESSEL* target;
	int targetnumber;
	VESSEL* shuttle;
	int shuttlenumber;
};

// Only exists once per vessel
class ShuttleFDOCore {
public:
	ShuttleFDOCore(VESSEL* v, ShuttleFDO_GCore* gc);
	~ShuttleFDOCore();

	void MinorCycle(double SimT, double SimDT, double mjd);
	int subThread();
	int startSubthread(int fcn);

	void CalcMCT();
	void CalcLaunchTime();
	bool MET2MTT();
	void LoadMTTSlotData(MANTRANSDATA &man, int slot);
	bool ModifyMTTManeuverData(unsigned mnvr, const std::string& type, const std::string& value);
	void ExecuteMTT();
	void CalcDMT();
	void CalcDeorbitOpportunities();
	void CalcDMP();
	void CalcLTP();
	void ExportLTP();

	void ChangeMTTManeuverSlot(unsigned mnvr, int slot);

	void GetMTTThrusterType(char *buf, FDODefs::THRUSTERS type);
	FDODefs::THRUSTERS GetMTTThrusterType(const std::string &type) const;
	void GetMTTGuidanceType(char* buf, FDODefs::GUID type) const;
	FDODefs::GUID GetMTTGuidanceType(const std::string& type) const;

	void GetDMTThrusterType(char *buf, FDODefs::THRUSTERS type);
	void GetDMTManeuverID(char *buf, const char *name);
	void TransferDMPToDMT(int sol);

	SV StateVectorCalc(VESSEL *v, double SVGMT = 0.0);
	SV PoweredFlightProcessor(SV sv_tig, VECTOR3 DV_iner, double f_T, double v_ex, bool nonspherical);

	OMP::MANEVALTABLE ManeuverEvaluationTable;
	std::vector<MANTRANSDATA> ManeuverTransferTable;
	std::vector<DMTINPUT> DMTInputTable;
	MTTSLOTDATA MTTSlotData[10];
	DetailedManeuverTable DMT;

	unsigned DMT_MNVR;

	// SUPERSIGHTER
	int IDT_Input_Num;
	std::string IDT_Input_Comment;
	int IDT_Input_Type;
	InstrumentDefinitionTableEntry IDT_Input;
	InstrumentDefinitionTable IDT[25];
	CelestialTargetFile CTF;
	CelestialTargetFileEntry CTF_Input;
	GroundTargetFile GTF;
	int GTF_Input_Num;
	GroundTargetFileEntry GTF_Input;
	SupersighterInputs SSInputs;
	SupersighterOutputs SSOutputs;
	InstrumentMountMatrix InstMountMat[16];

	// CHECKOUT MONITOR
	double CO_MON_Time;
	int CO_MON_Stop_Option; // 0 = Time, 1 = Radius, 2 = Altitude, 3 = flight-path angle, 4 = argument of latitude, 5 = longitude, 6 = latitude
	double CO_MON_Stop_Value_NM; // For Altitude and radius
	double CO_MON_Stop_Value_DEG; // For latitude, longitude, flight-path-angle, argument of latitude
	CheckoutMonitorDisplay CO_DISP;

	// SUBTHREAD MANAGEMENT
	HANDLE hThread;
	int subThreadMode;										// What should the subthread do?
	int subThreadStatus;									// 0 = done/not busy, 1 = busy, negative = done with error

	ShuttleFDO_GCore* GC;
	VESSEL* vessel;

	//false = vessel, true = LWP
	bool chaserSVOption;
	LWPSettings LWP_Settings;
	LWPOutput LWP_Output;
	LTPOutput LTP_Output;
	//0 = manual, 1 = LC-39A, 2 = LC-39B, 3 = SLC-6
	int LWP_LaunchSite;

	//Deorbit Opportunities
	double DOPS_GETS;
	double DOPS_GETF;
	int DOPS_InitialRev;
	double DOPS_MaxXRNG;
	bool DOPS_ConUS; //True = only use three main landing sites on the continental US, false = use full list
	LOPTOutput DODS_Output;
	int DOPS_Page, DOPS_MaxPage;

	//Deorbit Maneuver Planning
	DMPInputs dmpInputs;
	DMPDataTables dmpData;
	bool dmpTransferFlag;	// True if successfully transfered to DMT

	OBJHANDLE hEarth;
protected:
	void CalculateOMPPlan();
	void GetThrusterData(FDODefs::THRUSTERS type, double &F, double &isp);
	void ReadDOPSLandingSiteData(std::vector<LOPTSite> &sites, bool FirstThreeSites) const;
	void ReadStarCatalog(CelestialTargetFile& file) const;

	VECTOR3 TEG2M50(VECTOR3 v_TEG);
	MATRIX3 TEG_to_EF_Matrix(double gmt) const;

	SV sv_chaser;

	LaunchWindowProcessor LWP;
};