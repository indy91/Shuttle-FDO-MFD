/****************************************************************************
  This file is part of Shuttle FDO MFD for Orbiter Space Flight Simulator
  Copyright (C) Niklas Beug

  Deorbit Maneuver Processor (Header)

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

#include "Orbitersdk.h"
#include "OrbMech.h"
#include <vector>
#include <string>
#include "fdoutils.h"

struct DMPSite //Runway threshold
{
	std::string name;
	double Lat = 0.0;
	double Lng = 0.0;
	double Alt = 0.0;
	double Azi = 0.0;
};

struct DeorbitConstraints
{
	DeorbitConstraints();

	double TDOOR;				// Time before D/O TIG that the payload bay doors (PLBD) are to be closed
	FDODefs::THRUSTERS INGPR;	// Primary thruster
	FDODefs::THRUSTERS INGBU;	// Backup thruster
	int TRIMS;					// 0 = system parameters, 1 = computed
	int PROPUSAGE;				// 1 = fuel wasting, 2 = in-plane
	FDODefs::GUID GUIDMODE;		// PEG-4D or PEG-7
	double TVROLL;				// Thrust vector roll at TIG, degrees
	double C1;					// First guess value for C1. Usually set to zero.
	double C2;					// First guess value for C2. Usually set to zero.
	double REI;					// First guess value for REI. Usually set to zero.
	double TFF;					// Time of free fall from burnout (B/O) to EI, seconds
	double MM303_DT;			// Time from B/O to MM303, seconds
	double MM304_DT;			// Time from MM304 to EI, seconds
	double MM303_ALPHA;			// Angle of attack at MM303, degrees
	double MM304_ALPHA;			// Angle of attack at MM304, degrees
	double MM303_BETA;			// Angle of sideslip at MM303, degres
	double MM304_BETA;			// Angle of sideslip at MM304, degress
	double MM303_PHI;			// Bank angle at MM303, degrees
	double MM304_PHI;			// Bank angle at MM304, degrees
	int NCYCLE;					// Number of guidance cycles following closed loop guidance	initiation during which a zero deg roll command is output
	double D23C;				// Targeted drag acceleration at velocity VB1 (17,000 fps), ft/sec^2
	int ELEVON_SCHEDULE;		// TBD
	int ATMOS;					// Atmospheric wind model
	double VR;					// Redesignation velocity, ft/s
	std::string PLSID;			// Primary runway identifier
	int PLS_APPR;				// 0 = HAC overhead, 1 = straight-in
	std::string RLSID;			// Redesignation runway identifier
	int RLS_APPR;				// 0 = HAC overhead, 1 = straight-in
};

struct DTMOptions
{
	//TIG mode selected flag. 0 = TIG fixed, 1 = TIG free
	int ITIGFR = 1;
	//Deorbit ignition time (for TIG fixed)
	double TIG = 0.0;
	//Deorbit threshold time (for TIG free)
	double TTHRSH = 0.0;
	//Propellant use mode (1 = fuel wasting, 2 = in-plane)
	int IFUEL = 2;
	//Weight of OMS to be burned
	double WCGOMS = 0.0;
	//Primary and backup engine config
	FDODefs::THRUSTERS INGPR = FDODefs::THRUSTERS::OBP, INGBU = FDODefs::THRUSTERS::OL;
	//Ordinate intercept on VV-VH target line
	double C1IP = 0.0;
	//Slope of the VV-VH target line
	double C2IP = 0.0;
	//Minimum allowed free fall time
	double TFFMIN = 9.0 * 60.0;
	//Range target from EI to landing site
	double RNGIP = 0.0;
	//PEG guidance option
	FDODefs::GUID KDGUID = FDODefs::GUID::PEG4D;

	//DTMVEC
	//Input state vector
	double TIMEC;
	VECTOR3 XYZI;
	VECTOR3 XYZID;
	double CD;
	double AREA;
	//Weight
	double WT;
	// Mass Properties
	VECTOR3 CG; // Center of gravity location, inches

	//false = conic, true = integrated
	bool INTEGF;
	//Print options. 0 = final print only, 1 = final print with flag settings, 2 = interim printing with flags
	int IPOUT = 0;
	//Landing site geodetic latitude
	double TLATD;
	//Landing site geodetic longitude
	double TLONG;
	//Landing site geodetic altitude
	double TALTD;
	//Landing site azimuth
	double RAZ;
	//OMS one engine thrust
	double FOMS = 6000.0 * 4.44822;
	//RCS four engine thrust
	double FRCS = 3614.74 * 4.44822;
	//OMS one engine flow rate
	double XMDOMS = 19.157088 * 0.45359237;
	//RCS four engine flow rate
	double XMDRCS = 13.623 * 0.45359237;

	// Additional inputs from DCT
	DeorbitConstraints* DCT;
};

struct DMPOutputTransferTable
{
	OrbMech::SV sv_TIG;
	FDODefs::GUID guidanceFlag; // PEG4 or PEG7
	FDODefs::THRUSTERS thruster; // OBP, OL, OR, PX4

	double PEG4_C1 = 0.0;
	double PEG4_C2 = 0.0;
	double PEG4_HT = 0.0;
	double PEG4_THETAT = 0.0;
	double PEG4_PL = 0.0;

	VECTOR3 PEG7_DV = _V(0, 0, 0);

	double TV_ROLL = 0.0;
};

struct DMPOutputTable
{
	DMPOutputTable();

	int ErrorCode; // -1 = no data, 0 = good data, >0 = error

	// TARGETING DATA
	DMPOutputTransferTable transferData;

	// DISPLAY DATA

	// Sequence number
	int SEQ;
	// GMT of input vector
	double GMTV;
	// MET of vector time
	double METV;
	// TIG mode selected flag
	std::string TGMD;
	// Propellant usage
	std::string PROPUSAGE;
	// PEG guidance option
	std::string GMODE;
	// TBD: RELMAT
	// DCT Column number
	int COL;
	// Primary engine config
	std::string THRPR;
	// Primary engine config
	std::string THRBU;
	double ROLLTIG;	// Roll TIG, degrees
	double PREBANK;	// Prebank at MM304, degrees
	VECTOR3 BurnAtt_I; // Inertial attitude (RPY) at ignition, degrees
	VECTOR3 BurnAtt_H; // LVLH attitude (RPY) at ignition, degrees
	double GMT_MM303;		// GMT at MM303, seconds
	VECTOR3 MM303_Att_I; // Inertial attitude (RPY) at MM303, degrees
	VECTOR3 MM303_Att_H; // LVLH attitude (RPY) at MM303, degrees
	double GMT_MM304;		// GMT at MM304, seconds
	VECTOR3 MM304_Att_I; // Inertial attitude (RPY) at MM304, degrees
	VECTOR3 MM304_Att_H; // LVLH attitude (RPY) at MM304, degrees

	// OMS trims
	std::string TRIMS_SRC;
	double TRIMS_LP;
	double TRIMS_RP;
	double TRIMS_LY;
	double TRIMS_RY;

	// Threshold
	double MET_TIG_THRESH;
	// GMT TIG
	double GMT_TIG;
	// MET TIG
	double MET_TIG;

	double WTIG;	// Weight at TIG, lbs
	double DVIMP;	// Impulsive DV, ft/s
	double HIG;		// Height of ignition, NM
	double TA;		// True anomaly at ignition, deg

	// PEG4 targets
	// ft/s
	double PEG4_C1;
	// nd
	double PEG4_C2;
	double PEG4_HT;
	double PEG4_THETAT;
	double PEG4_PL;

	// PEG 7 targets
	VECTOR3 PEG7_DV_LVLH; // ft/s

	// Primary
	std::string PLSID;
	double DVT_PR;	// Primary solution total DV, ft/s
	double WPBO;	// Primary solution weight at burnout, lbs
	double OFUP;	// Primary solution weight burned, lbs
	double HP_PR;
	double DTB_PR;
	double TFF_PR;
	double OOP_PR;
	double GMTEI_PR;
	double METEI_PR;
	double VEI_PR_ETG;
	double GEI_PR_ETG;
	double REI_PR_ETG;
	double VEI_PR_ACT;
	double GEI_PR_ACT;
	double REI_PR_ACT;
	char XR_PR_DIR; // L or R
	double XR_PR;

	// Backup
	std::string RLSID;
	double DVT_BU;	// Backup solution total DV, ft/s
	double WBBO;	// Backup solution weight at burnout, lbs
	double OFUB;	// Backup solution weight burned, lbs
	double HP_BU;
	double DTB_BU;	// Backup burn time, seconds
	double TFF_BU;
	double OOP_BU;
	double GMTEI_BU;
	double METEI_BU;
	double VEI_BU_ETG;
	double GEI_BU_ETG;
	double REI_BU_ETG;
	double VEI_BU_ACT;
	double GEI_BU_ACT;
	double REI_BU_ACT;
	char XR_BU_DIR; // L or R
	double XR_BU;

	// Error and diagnostic
	std::string ErrorMessage;
	int MDIAG;		// Max iterations diagnostics flag
	int BDIAG;		// PEG diagnostics
	int TDIAG;		// TFF diagnostics
	int VDIAG;		// Vector acceptability
};

struct DMPDataTables
{
	// 6 constraint tables, 1 landing site table, 20 outputs

	DeorbitConstraints Constraints[6];
	std::vector<DMPSite> LST;
	DMPOutputTable OutputData[20];
	int SeqCounter = 1; // Continuous sequence counter
};

struct DMPInputs
{
	DMPInputs();

	// MANUAL INPUTS
	// TIG mode selected flag. 0 = TIG fixed, 1 = TIG free
	int ITIGFR;
	// Deorbit ignition time (MET, for TIG fixed)
	double TIG;
	// Deorbit threshold time (MET, for TIG free)
	double TTHRSH;
	// Weight of OMS to be burned
	double WCGOMS;
	// Selected constraints table (1-6)
	int COL;
	// Output solution (1-20)
	int SOL;

	// false = conic, true = integrated
	bool INTEGF;

	// SV
	OrbMech::SV sv;

	// Mass Properties
	VECTOR3 CG; // Center of gravity location, inches

	// DATA
	DMPDataTables* tab = NULL;
};

// Wrapper class around DTM
class DeorbitManeuverPlanningProcessor
{
public:
	DeorbitManeuverPlanningProcessor(OrbMech::SessionConstants& scnst);

	void Run(const DMPInputs& in);

	// Utility function to load the landing site table
	static int ReadDMPLandingSiteData(std::vector<DMPSite>& sites);
protected:
	int GetLandingSite(const std::string& name, const std::vector<DMPSite>& LST, DMPSite& site) const;

	OrbMech::SessionConstants& sesconst;
};

// Deorbit Targeting Module
class DTM
{
public:
	DTM(OrbMech::SessionConstants& scnst);

	void Executive(const DTMOptions& opt, DMPOutputTable& res);
protected:
	//DTM2 executive routine (TIG free)
	void DTM2(DMPOutputTable& res);
	//DTM4 executive routine (TIG fixed)
	void DTM3(DMPOutputTable& res);
	//DTM4 executive routine (impulsive minimum DV solution)
	void DTM4();
	//DTM5 executive routine (basic targeting)
	void DTM5();
	//DTM6 executive routine (equal yaw angle)
	void DTM6();
	//DTM7 executive routine (prime and backup solution)
	void DTM7();
	//DTM8 executive routine (equal OMS)
	void DTM8();
	//DTM9 executive routine (increase backup system freefall time)
	void DTM9();

	//DTM14 executive routine (offset targeting)
	void DTM14();

	//Finite burn
	void DTT3();
	//Out of plane direction
	void DTT4();
	//Equal yaw angle or OMS usage between primary and backup system
	void DTT5();

	//Segment 1
	//Initialization and units conversion task
	void DTT1();
	void GEOD(double GHD, double GPHID, double& GR, double& GPHIC);

	//Segment 2
	//Minimum DV
	void DTT2();
	//Minimization routine
	void GLPRP();

	//Segment 6
	//Error messages
	void DTMER(DMPOutputTable& res);

	//Segment 7
	//Propagate state vector to ignition time or to entry interface
	void DTT7();
	void UPDTV(VECTOR3 RS, VECTOR3 VS, double TS, double TF, VECTOR3& RF, VECTOR3& VF);

	//Segment 8
	//LVLH reference frame
	void DTT8();

	//In-plane position at EI
	void DTT10();
	double HLIP(VECTOR3 U);

	//Segment 11
	//Impulsive burn deorbit solution
	void DTT11();
	//Conic intercept
	void LTVCN(double C1, double C2, VECTOR3 R0, VECTOR3 R1, VECTOR3 XNUNIT, double& DELTAT, int& KFLAG, VECTOR3& V0, VECTOR3& V1);

	//PEG
	void DTT12();
	//void PGSUP();
	//void H2M50(double THETA, double &DTHETA, VECTOR3 &RT);
	//void PGOP3();
	//void INI1();
	//void PRDT6();
	//void CORT7();
	//void LTVCN2(double C1, double C2, VECTOR3 R0, VECTOR3 R1, VECTOR3 XNUNIT, double &THETA, int &KFLAG, VECTOR3 &V0);
	//double HELIP(VECTOR3 R);
	//void SUPRG(double DT, VECTOR3 DVS, double J2FLAG, VECTOR3 &RF, double TF, double TI, VECTOR3 &VF);

	//Segment 13
	//Entry range
	void DTT13();
	//Geodetic latitude, longitude, altitude to Earth fixed position vector
	VECTOR3 GD2EF(double GLAT, double GLON, double ALT);
	//Earth fixed to topodetic
	MATRIX3 EF2TD(double GLAT, double XLON);
	//Rotation matrix
	MATRIX3 ROTMX(double ANGLE, int IAXIS);
	//Earth-relative velocity
	VECTOR3 VREL(VECTOR3 R, VECTOR3 V);
	//Earth-fixed to M50
	MATRIX3 EF2MF(double TIME);
	//Earth-fixed to geodetic
	void EF2GD(VECTOR3 R, double& GLAT, double& XLON, double& XALT);
	void EGRT();

	//Segment 14
	//Entry range
	void DTT14();
	void FVE(double VE, double& DTAE, double& FPAE);
	void UpdateC1C2(double VE, double& C1, double& C2);

	//Null range error
	void DTT15();
	//Null range error, too
	void DTT16();
	//End task for DTM5
	void DTT17();
	//Free-fall time constraint iteration
	void DTT18();
	//Advance TIG by one period
	void DTT21();
	//Initialization routine offset targeting
	void DTT22();
	//Correction factor offset target
	void DTT23();
	//State extrapolation with J2
	//void SUPRJ();
	//Gravity routine
	VECTOR3 GRAVJ(VECTOR3 RF, double J2);
	//Crossrange
	void DTT24();
	//Output
	// void DTMOT(DMPResults& res);
	//User display
	// void DTMPR(DMPResults& res);
	// New output calculations
	void DTMNEW(DMPOutputTable& res);

	DTMOptions opt;
	char DebugBuffer[256];

	//Flags

	//Abort selection flag, always 0
	int IAME;
	//Range adjustment pass flag (false = not first pass, true = first pass)
	bool IBTR;
	//ETG call select flag (false = no ETG call, true = call ETG)
	bool ICALL;
	//DTM main routine pass flag. 1 = first pass, >1 TIG & threshold pass
	int IDTM;
	//ETG final call flag (false = ETG approximate mode, true = ETG precise mode)
	bool IFINAL;
	//Free flight predictor route flag (false = EI, true = TIG)
	bool IFFPTM;
	//Impulsive solution flag (0 = finite burn, 1 = impulsive)
	bool IMPULS;
	//DTM error message flag
	int IMSG;
	//ETG precision mode flag (false = approximate range solution, true = precise range solution)
	bool IPRETG;
	//ETG range selection flag (false = use ETG computed range, true = use input range, C1, C2)
	bool IPRNG;
	//GOLPAR status flag
	int JJ;
	//DTM iteration counter
	int NCNT;
	//DTT21 iteration counter
	int NCNT1;
	//DTT5 iteration counter
	int NCNT2;
	//DTM8 iteration counter
	int NCNT3;
	//DTM4 iteration counter
	int NCNT4;
	//System selection flag (1 = primary, 2 = backup)
	int NSYS;
	//Max iterations diagnostics flag
	int MITER;
	// 0 = Normal solution, 1 = no physical solution in LTVCON, 2 = hyperbolic trajectory in LTVCON, 3 = VGO=0, 4 = max iter exceeded, 5 = input thrusters N/a for PEG guidance
	int KFLAG;
	// Processing location ident
	int PFLAG;
	//Iterations required in DTT7 to converge on TEI for offset targeting
	int XOFCN;
	//Steering mode flag (false = nominal PEG4 turning rate, true = zero turning rate for inertial hold) - Same as KSTEER
	bool KDSTER;
	//Shallow target line flag, always 0
	bool INCR;
	//Free fall time constraint flag (1 = normal solution, 2 = TFF forced to constraint, 3 = DV exceeds DV available, 4 = TFF constraint exceeded)
	int ITFF;
	//DTT5 pass flag (0 = first pass set ITIGFR = 2, 1 = first pass computations, >1 = second or greater pass)
	int ITIGG;
	//Compute C2 flag
	bool IC2FLG;
	//PEG initial pass flag. 0 = no initialization, 1 = first pass initialization
	bool KINIT;
	//Weight of fuel to be burned x SBD
	double WCG;
	//PEG entry interface altitude
	double HTGT;
	//Desired transfer angle TIG to EI
	double THETAT;

	//GOLPAR historical data array (0 = lower bound angle, 1 = upper bound angle, 2 = , 6 = DV, 7 = DV)
	double AAA[10];
	//Past value of THETEI in minimum DV search
	double THEPEI;
	//Orbital rate
	double THETD;
	//TIG to EI transfer angle
	double THETEI;
	//Position vector at TIG
	VECTOR3 RAAA;
	//Velocity vector at TIG
	VECTOR3 VA;
	//Burnout vector
	VECTOR3 RDA, VDA;
	//Time of burnout
	double TP;
	//Time of entry interface
	double TT;
	//EI position and velocity vector (post offset targeting)
	VECTOR3 RENK, VENK;
	//LVLH downrange, out of plane, and radial unit vectors
	VECTOR3 UXDTM, UYDTM, UZDTM;
	//Unit vector at entry interface
	VECTOR3 UEI;
	//EI position vector
	VECTOR3 RTA;
	//Velocity vector at EI
	VECTOR3 VTAA;
	//Intercept and slope of the V(V)-V(H) target line
	double CA[2];
	//Coast time from burnout to EI
	double DTCOST;
	//Impulsive DV
	double DVIMP;
	//Unit vector in impulsive thrust direction
	VECTOR3 UFIMP;
	//Angle from burnout to EI
	double THEBO;
	//Time at EI (pre offset targeting)
	double TEIS;
	//EI position vector (pre offset targeting)
	VECTOR3 REIS;
	//EI velocity vector (pre offset targeting)
	VECTOR3 VEIS;
	//Magnitude of REIS vector
	double REISM;
	//Time at EI (post offset targeting)
	double TEINK;
	//Earth fixed position vector
	VECTOR3 RLS;
	//Earth rotation angle at initial input vector time
	double ERAI;
	//Earth fixed entry interface position vector
	VECTOR3 XYZEN;
	//Earth fixed to runway matrix
	MATRIX3 REC;
	//Earth radius at landing site
	double RCHMAG;
	//EGTR computed range, nautical miles
	double TRANG;
	//V-rho topodetic
	VECTOR3 VRHOTD;
	//Variable to compute sign of THETLS
	double DELAZ;
	//Actual range angle EI to landing site
	double THETLS;
	//Required entry range from DTT14, meters
	double ETGRNG;
	// Desired entry interface velocity
	double VEIM;
	//Desired range angle EI to landing site
	double THELSD;
	//Relative closing rate between the vehicle and landing site
	double THETDR;
	//Primary system thrust
	double FPR;
	//Backup system thrust
	double FBU;
	//Primary system flow rate
	double WDPR;
	//Backup system flow rate
	double WDBU;
	//Convergence criteria for VMISS
	double SMISS;
	//Primary and backup DV available
	double DVOBPR, DVOBBU;
	//DT between TIG and TTHRSH
	double DTTHRS;
	//Sign of out of plane burn direction
	double SBD;
	//TIG adjust parameter = DWBU-DWPR
	double DY2;
	//Previous value of DY2
	double DY1;
	//Minimum value of denominator in equal OMS logic
	double TGDMN;
	//Initial slope for equal OMS yaw logic
	double TGSLPP;
	//Previous value of TIG
	double TIG1;
	//Primary and backup systems weight of propellant expended
	double DWPR, DWBU;
	//Burnout weight
	double WBO;
	//Required entry flight path angle
	double GAMETG;
	//Angle from EI to landing site
	double DTHELS;
	//Flight path angle error used in offset targeting
	double DGAM;
	//C1 offset value
	double DC11;
	//Conic horizontal and vertical velocity components at entry interface
	double VHS, VVS;
	//Burn DT
	double TGO;
	//Step size for gravity prediction
	//double DTAVG;
	//Geocentric latitude
	double TLATC;
	//Time of closest approach
	double TC;
	//Crossrange in NM
	double CRSRNG;
	//Downrange in NM
	double DNRNG;
	double THETA_DOT;

	//COMMON

	//Unit vector in thrust direction computed in PEG. COM(16)
	VECTOR3 ATP;
	//Unit vector in thrust direction for backup system. COM(19)
	VECTOR3 ATPBU;
	//Unit vector in thrust direction for primary system. COM(22)
	VECTOR3 ATPPR;
	//Engine configuration flag in PEG
	// int KDTHR;
	//PEG TIG state initialization flag ICOM(794)
	//bool KITER = true;

	//Backup system deorbit Delta-V. COM(111)
	double DVBU;
	//Prime system deorbit Delta-V. COM(112)
	double DVPR;
	//Thrust of selected system in PEG COM(135)
	double FT;
	//Out of plane fuel wasting angle COM(151)
	double FWYAW;
	//Backup system out of plane yaw angle. COM(405)
	double PSIBU;
	//Primary system out of plane yaw angle. COM(406)
	double PSIPR;
	//Backup system free fall time. COM(492)
	double TFFBU;
	//Primary system free fall time. COM(494)
	double TFFPR;
	//Total effective exhaust veloicty COM(550)
	double VEXX;
	//Inertial Delta-V components COM(553)
	VECTOR3 VG;
	//Impulsive Delta-V magnitude COM(556)
	double VGIMP;
	//Magnitude of VG from PEG COM(557)
	double VGMAG;
	//LVLH DV component COM(561-563)
	VECTOR3 VGO;

	OrbMech::SessionConstants& sesconst;

	//Constants
	//Distance from runway to TAEM alinement circle
	const double DBARR = 31993.0 * 0.3048;
	//Alinement circle radius
	const double RTURNN = 20000.0 * 0.3048;

	//Range convergence tolerance (0.00935 deg)
	const double RNGTOL = 1.44862e-4; // Source: FDO Console Handbook Volume IV, PDF page 171
	//Tolerance used for increasing free fall time
	const double TFFTOL = 10.0;
	//Initial value of TIG adjustment
	const double DTIGO = 100.0;
	//Maximum value of TIG adjustment
	const double DTGMAX = 240.0; // Source: FDO Console Handbook Volume IV, PDF page 171

	//Weight tolerance on equal OMS check (50 lbs)
	const double DWTOL = 50.0 * 0.45359237; // Source: FDO Console Handbook Volume IV, PDF page 171
	//Tolerance on equal yaw angle check (0.5 deg)
	const double DSITOL = 8.72664e-03; // Source: FDO Console Handbook Volume IV, PDF page 171
	//Tolerance on gamma convergence (0.001 deg)
	const double GAMTOL = 1.74532e-5;
	//GOLPAR constants array (1°, 1°, DVMAX, 30 deg minimum, 350 deg maximum)
	const double SSS[5] = { 0.01745329, 0.01745329, 5000.0 * 0.3048, 5.23598e-1, 6.10865e0 }; // Source: FDO Console Handbook Volume IV, PDF page 171
	//Maximum iterations during initialization
	const int NMAX1 = 50; // Source: FDO Console Handbook Volume IV, PDF page 171
	//Number of steps used in gravity prediction
	const int NSEG = 20;
	//Factor for computing the damping factor applied to VMISS for correcting VGO
	const double RHOI = 0.75;
	//PEG convergence factor
	const double SMISSI = 0.001;
	//Guidance delta time before thrust termination
	const double TGOMIN = 6.0;
	//Circular orbit rate multiplier for PEG
	const double XLD = 0.0;
	//Maximum time step for gravity prediction
	const double DTMAXX = 25.0;
	//Minimum time step for gravity prediction
	const double DTMINN = 2.0;
	//GOLPAR constant
	const double GGOL = 0.381966;
	//OMS propellant tolerance
	const double WBIAS = 192.38 * 0.45359237;
	//Initial theta EI for TIG fixed mode (115 deg)
	const double THEIIP = 2.00712;

	//Crossrange computation tolerance
	const double CRTOL = 0.0001;
	//Minimum denominator in crossrange logic
	const double TDENMN = 0.0001;
	//Initial delta time in crossrange logic
	const double DTCR0 = 10.0;
	//Minimum denominator in equal OMS logic
	const double TGDOMS = 1.0;
	//Minimum denominator in equal out-of-plane angle logic (0.1 deg)
	const double TGDSI = 0.001745329;
	//Bias time for minimum DV TIG free solution
	const double TTHRB = 60.0;
	//Initial slope for equal OMS prediction
	const double TGSLPV = 10.0;
	//Initial slope for equal yaw angle logic
	const double TGSLPY = 572.96;
	//DTM iteration limit
	const int NCMAX = 20;
	//Unit vector in direction of Earth pole
	const VECTOR3 POLE = _V(0, 0, 1);
	const MATRIX3 TM502I = _M(1, 0, 0, 0, 1, 0, 0, 0, 1);

	//From FDS document
	//const double FVECON_VEL[5] = { 25600.0*0.3048, 25700.0*0.3048, 25727.87*0.3048, 25800.0*0.3048, 25900.0*0.3048 };
	//const double FVECON_FPA[5] = { -0.01782556, -0.02034792, -0.02096274, -0.02253098, -0.02447867 };
	//const double FVECON_RNGG[5] = { 24926650.0*0.3048, 24847060.0*0.3048, 24864070.0*0.3048, 24873190.0*0.3048, 24984800.0*0.3048 }; //FDS
	//const int FVECON_LENGTH = 5;

	const double FVECON_VEL[3] = { 25200.0 * 0.3048, 25729.0 * 0.3048, 26415.0 * 0.3048 }; //Simple curve fit for steep target line 
	const double FVECON_FPA[3] = { -0.4 * RAD, -1.19 * RAD, -2.05 * RAD }; //Simple curve fit for steep target line 
	const double FVECON_RNGG[3] = { 4400.0 * 1852.0, 26479710.0 * 0.3048, 4400.0 * 1852.0 }; //Based on STS-1 figure
	const int FVECON_LENGTH = 3;

	//Global constants
	const double POLRAD = 6.37101e6;
	const double EQRAD = 6.37101e6;
	const double EIALT = 400000.0 * 0.3048;
	const double XMU = 398600439968871.2;
	const double ELLIPT = 0.0;
	const double EARTHR = PI2 / 86164.10132;
	const double XJ2 = 1082.6269e-6;
	const double AMILE = 1852.0;
};
