/****************************************************************************
  This file is part of Shuttle FDO MFD for Orbiter Space Flight Simulator
  Copyright (C) Niklas Beug

  Deorbit Maneuver Processor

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

#include "DMP.h"
#include "PEG4D.h"
#include "PEG7.h"

DeorbitConstraints::DeorbitConstraints()
{
	// Typical column 1

	TDOOR = 2.0 * 3600.0 + 40.0 * 60.0;
	INGPR = FDODefs::THRUSTERS::OBP;
	INGBU = FDODefs::THRUSTERS::OL;
	TRIMS = 0;
	PROPUSAGE = 2;
	GUIDMODE = FDODefs::GUID::PEG4D;
	TVROLL = 180.0;
	C1 = 0.0;
	C2 = 0.0;
	REI = 0.0;
	TFF = 9.0 * 60.0;
	MM303_DT = 2.0 * 60.0;
	MM304_DT = 5.0 * 60.0;
	MM303_ALPHA = 40.0;
	MM304_ALPHA = 40.0;
	MM303_BETA = 0.0;
	MM304_BETA = 0.0;
	MM303_PHI = 0.0;
	MM304_PHI = 0.0;
	NCYCLE = 8;
	D23C = 28.27;
	ELEVON_SCHEDULE = -3;
	ATMOS = 5;
	VR = 0.0;
	PLSID = "EDW22";
	PLS_APPR = 0;
	RLSID = "EDW04";
	RLS_APPR = 0;
}

DMPOutputTable::DMPOutputTable()
{
	ErrorCode = -1;
	SEQ = 0;
	GMTV = 0.0;
	METV = 0.0;
	COL = 0;
	ROLLTIG = 0.0;
	PREBANK = 0.0;
	BurnAtt_H = BurnAtt_I = _V(0, 0, 0);
	MM303_Att_H = MM303_Att_I = MM304_Att_H = MM304_Att_I = _V(0, 0, 0);
	MET_TIG_THRESH = 0.0;
	GMT_TIG = 0.0;
	MET_TIG = 0.0;
	GMT_MM303 = 0.0;
	GMT_MM304 = 0.0;
	TRIMS_LP = 0.0;
	TRIMS_RP = 0.0;
	TRIMS_LY = 0.0;
	TRIMS_RY = 0.0;
	WTIG = 0.0;
	DVIMP = 0.0;
	HIG = 0.0;
	TA = 0.0;
	PEG4_C1 = 0.0;
	PEG4_C2 = 0.0;
	PEG4_HT = 0.0;
	PEG4_THETAT = 0.0;
	PEG4_PL = 0.0;
	PEG7_DV_LVLH = _V(0, 0, 0);
	DVT_PR = 0.0;
	WPBO = 0.0;
	OFUP = 0.0;
	HP_PR = 0.0;
	DTB_PR = 0.0;
	TFF_PR = 0.0;
	OOP_PR = 0.0;
	GMTEI_PR = 0.0;
	METEI_PR = 0.0;
	VEI_PR_ETG = 0.0;
	GEI_PR_ETG = 0.0;
	REI_PR_ETG = 0.0;
	VEI_PR_ACT = 0.0;
	GEI_PR_ACT = 0.0;
	REI_PR_ACT = 0.0;
	XR_PR = 0.0;
	XR_PR_DIR = ' ';
	DVT_BU = 0.0;
	WBBO = 0.0;
	OFUB = 0.0;
	HP_BU = 0.0;
	DTB_BU = 0.0;
	TFF_BU = 0.0;
	OOP_BU = 0.0;
	GMTEI_BU = 0.0;
	METEI_BU = 0.0;
	VEI_BU_ETG = 0.0;
	GEI_BU_ETG = 0.0;
	REI_BU_ETG = 0.0;
	VEI_BU_ACT = 0.0;
	GEI_BU_ACT = 0.0;
	REI_BU_ACT = 0.0;
	XR_BU = 0.0;
	XR_BU_DIR = ' ';
	MDIAG = 0;
	BDIAG = 0;
	TDIAG = 0;
	VDIAG = 0;
}

DMPInputs::DMPInputs()
{
	ITIGFR = 1;
	TIG = 0.0;
	TTHRSH = 0.0;
	WCGOMS = 0.0;
	COL = 1;
	SOL = 1;
	INTEGF = false;

	CG = _V(1071.75429, 0.0, 364.71665);
}

DeorbitManeuverPlanningProcessor::DeorbitManeuverPlanningProcessor(OrbMech::SessionConstants& scnst) : sesconst(scnst)
{

}

void DeorbitManeuverPlanningProcessor::Run(const DMPInputs& in)
{
	// Get constraints table
	if (in.COL < 1 || in.COL > 6)
	{
		// Error return
		return;
	}
	DeorbitConstraints* dct = &in.tab->Constraints[in.COL - 1];

	// Sanity check solution number
	if (in.SOL < 1 || in.SOL > 20)
	{
		// Error return
		return;
	}

	DMPOutputTable* data = &in.tab->OutputData[in.SOL - 1];

	// Get landing site
	DMPSite site;
	if (GetLandingSite(dct->PLSID, in.tab->LST, site))
	{
		// Error: Landing site not found
		data->ErrorMessage = "DTM: Landing site not in table (Error)";
		return;
	}

	DTMOptions opt;

	opt.ITIGFR = in.ITIGFR;
	if (in.ITIGFR == 0)
	{
		opt.TIG = in.TIG + sesconst.GMTLO;
		opt.TTHRSH = 0.0;
	}
	else
	{
		opt.TIG = 0.0;
		opt.TTHRSH = in.TTHRSH + sesconst.GMTLO;
	}
	opt.IFUEL = dct->PROPUSAGE;
	opt.WCGOMS = in.WCGOMS;
	opt.INGPR = dct->INGPR;
	opt.INGBU = dct->INGBU;
	opt.C1IP = dct->C1;
	opt.C2IP = dct->C2;
	opt.TFFMIN = dct->TFF;
	opt.RNGIP = dct->REI;
	opt.KDGUID = dct->GUIDMODE;

	opt.TIMEC = in.sv.GMT;
	opt.XYZI = in.sv.R;
	opt.XYZID = in.sv.V;
	opt.CD = 2.0;
	opt.AREA = 0.0; // TBD
	opt.WT = in.sv.mass;
	opt.CG = in.CG;
	opt.INTEGF = in.INTEGF;
	opt.IPOUT = 0; // TBD: From constants file
	opt.TLATD = site.Lat;
	opt.TLONG = site.Lng;
	opt.TALTD = site.Alt;
	opt.RAZ = site.Azi;

	opt.DCT = dct;

	DTM dtm(sesconst);

	DMPOutputTable res;
	dtm.Executive(opt, res);

	// Store results
	*data = res;
	data->SEQ = in.tab->SeqCounter;
	in.tab->SeqCounter++;
	data->COL = in.COL;
}

int DeorbitManeuverPlanningProcessor::ReadDMPLandingSiteData(std::vector<DMPSite>& sites)
{
	sites.clear();

	std::ifstream myfile;
	myfile.open(".\\Config\\MFD\\ShuttleFDOMFD\\LandingSites.txt");
	if (myfile.is_open())
	{
		char Buffer[128];
		DMPSite temp;

		std::string line;
		while (std::getline(myfile, line))
		{
			if (sscanf(line.c_str(), "%s %lf %lf %lf %lf", Buffer, &temp.Lat, &temp.Lng, &temp.Alt, &temp.Azi) == 5)
			{
				temp.name.assign(Buffer);
				temp.Lat *= RAD;
				temp.Lng *= RAD;
				temp.Azi *= RAD;
				sites.push_back(temp);
			}
		}
	}
	return 0;
}

int DeorbitManeuverPlanningProcessor::GetLandingSite(const std::string& name, const std::vector<DMPSite>& LST, DMPSite& site) const
{
	unsigned i;
	for (i = 0; i < LST.size(); i++)
	{
		if (LST[i].name == name)
		{
			site = LST[i];
			return 0;
		}
	}
	return 1;
}

DTM::DTM(OrbMech::SessionConstants& scnst) : sesconst(scnst)
{
	VEIM = 0.0;
	PFLAG = 0;
}

void DTM::Executive(const DTMOptions& opt, DMPOutputTable& res)
{
	//Null some variables
	for (int i = 0; i < 10; i++)
	{
		AAA[i] = 0.0;
	}
	PFLAG = 0;

	//Save options
	this->opt = opt;

	IDTM = 0;
DMP_DTM_1:
	IDTM++;
	if (IDTM != 1)
	{
		this->opt.TIG = this->opt.TTHRSH;
		this->opt.ITIGFR = 0;
	}
	//Initialization and units conversion task
	res.ErrorMessage = "";
	DTT1();
	PFLAG = 1; // Initialization complete
	if (IMSG > 0)
	{
		goto DMP_DTM_4;
	}
	if (this->opt.ITIGFR == 1)
	{
		//Compute a TIG free solution
		DTM2(res);
	}
	else
	{
		//Compute a TIG fixed solution
		DTM3(res);
	}
	PFLAG = 2;
	if (IMSG > 0) goto DMP_DTM_4;
DMP_DTM_2:
	if (this->opt.TIG < this->opt.TTHRSH)
	{
		//Return for a TIG fixed solution
		goto DMP_DTM_1;
	}
	//Compute offset targets
	DTM14();
	if (IMSG > 6)
	{
		//PEG error
		goto DMP_DTM_4;
	}
	//Compute crossrange
	DTT24();
	if (this->opt.ITIGFR == 2)
	{
		//Set to TIG free mode
		this->opt.ITIGFR = 1;
	}
	//Compute LVLH components of primary system DV
	VGO = mul(OrbMech::LVLH_Matrix(RAAA, VA), VG);
	// Build output table
	DTMNEW(res);
	//Build position/velocity phase tables and summary table
	// DTMOT(res);
	//Print primary solution output display
	// DTMPR(res);
	//PEG guidance used to compute backup solution
	NSYS = 2; // TBD: Is this the right place for this?
	DTT12();
	if (IMSG > 6)
	{
		//PEG error
		goto DMP_DTM_4;
	}
	//Add J2 effects to the R and V vector
	//SUPRJ();
	//Integrate precise burnout state to EI
	DTT7();
	//Compute crossrange
	DTT24();
	//Compute EI range with EGTR
	DTT13();
DMP_DTM_4:
	//Write error message condition detected
	DTMER(res);
	if (IMSG == 0 || IMSG == 4 || IMSG == 5)
	{
		//No fatal error
		if (IMSG == 4 || IMSG == 5)
		{
			IMSG = 0;
			goto DMP_DTM_2;
		}
	}
	// Build output table
	DTMNEW(res);
	// Build position/velocity phase tables and summary table
	// DTMOT(res);
	// Print backup solution output display
	// DTMPR(res);
}

void DTM::DTM2(DMPOutputTable& res)
{
	//Compute an in-plane minimum DV solution
	DTM4();
	//Check for errors and print user message
	DTMER(res);
	if (IMSG != 0) return;
	//Compute crossrange and time of closest approach
	DTT24();
	//Estimate TIG and theta_EI for primary min DV solution
	DTT3();
DMP_DTM2_1:
	//Increment TIG by orbit period
	DTT21();
	//Check for error condition and print user message
	DTMER(res);
	//Search next rev if minimum DV TIG is within small bias of TTHRSH
	if (opt.TIG < opt.TTHRSH + TTHRB)
	{
		goto DMP_DTM2_1;
	}
	if (opt.IFUEL == 1)
	{
		//Initialize out-of-plane burn direction
		SBD = 1.0;
		//Compute equal yaw solution for input C1, C2 and range
		DTM6();
		//Check for error conditions and print user messages
		DTMER(res);
		if (IMSG == 1) return;
		//Compute time of closest approach to landing site
		DTT24();
		//Compute the out of plane burn direction to reduce crossrange
		DTT4();
		//Use ETG computed targets
		IPRNG = false;
		//Compute equal yaw angle solution using approx. ETG mode
		DTM6();
		//Check for error conditions and print user messages
		DTMER(res);
		if (IMSG == 1) return;
		if (abs(DWBU - DWPR) < DWTOL)
		{
			if (DTCOST < opt.TFFMIN)
			{
				//Backup free-fall time violation

				//Compute solution with new TIG to increase TFF in backup solution
				DTM9();
				//Check for error conditions and print user message
				DTMER(res);
				if (IMSG == 1 || IMSG == 6) return;
			}
		}
		else
		{
			//Use input targets
			SBD = 0.0;
			IPRNG = true;
			//Compute inplane equal OMS solution with input C1,C2 and range
			DTM8();
			//Check for error conditions and print user message
			DTMER(res);
			if (IMSG == 1)return;
		}
	}
	else
	{
		//Compute in-plane equal OMS solution for input C1, C2, range
		DTM8();
		//Check for error conditions and print user messages
		DTMER(res);
		if (IMSG == 1) return;
	}
	//Use ETG compute targets
	IPRNG = false;
	//Compute in-plane equal OMS solution using approx ETG mode
	DTM8();
	//Check for error conditions and print user messages
	DTMER(res);
	if (IMSG == 1) return;
	if (TFFBU < opt.TFFMIN)
	{
		ITFF = 4;
		IMSG = 5;
	}
	if (opt.TIG < opt.TTHRSH) goto DMP_DTM2_1;
	//Call ETG in precise mode
	IFINAL = true;
	ICALL = true;
	//Prime and backup solutions with precise ETG
	DTM7();
}

void DTM::DTM3(DMPOutputTable& res)
{
	//Compute transfer angle to satisfy input range with impulsive data
	DTM5();
	//Check for error conditions and print user message
	DTMER(res);
	if (IMSG != 0.0) return;
	//Compute crossrange and time of closest approach
	DTT24();
	//Finite burn with ETG computed range
	IMPULS = false;
	IPRNG = false;
	if (opt.IFUEL == 1)
	{
		//Compute out of plane burn direction
		DTT4();
	}
	//Compute prime and backup solutions using approx. ETG mode
	DTM7();
	if (TFFBU < opt.TFFMIN)
	{
		//Free fall constraint violation
		ITFF = 4;
		IMSG = 5;
	}
	//Call ETG in precise mode
	IFINAL = true;
	ICALL = true;
	if (IAME != 2)
	{
		//Compute prime and backup solutions using precise ETG mode
		DTM7();
	}
}

void DTM::DTM4()
{
	JJ = 1;
	IMPULS = true;
	opt.ITIGFR = 1;
	NCNT4 = 0;
	while (!(JJ == 0 || NCNT4 >= NCMAX))
	{
		//Predict theta_EI and TIG for impulsive minimum DV
		DTT2();
		NCNT4++;
		//Compute impulsive solution and ensure compatible V, gamma, range at EI using input data
		DTM5();
		if (IMSG > 6 || IMSG == 1)
		{
			break;
		}
	}
	if (NCNT4 >= NCMAX)
	{
		//Max iterations exceeded
		MITER = 2;
		IMSG = 1;
		IMPULS = false;
	}
}

void DTM::DTM5()
{
	NCNT2 = 0;
	NSYS = 1;
DTM_DTM5_1:
	if (opt.ITIGFR == 1)
	{
		//Compute TIG to null the range error
		DTT15();
		NCNT2++;
	}
	//Integrate state to TIG
	DTT7();
	//Compute LVLH coordinates at TIG
	DTT8();
DTM_DTM5_2:
	if (opt.ITIGFR != 1)
	{
		NCNT2++;
		//Compute theta_EI to null the range error
		DTT16();
	}
	//Compute inplane target at EI
	DTT10();
	if (IMPULS)
	{
		//LTVCON of PEG
		DTT11();
	}
	else
	{
		//PEG guidance
		DTT12();
	}
	//Predict EI range
	DTT13();
	//Compute C1, C2, range
	DTT14();

	if (opt.IPOUT == 2)
	{
		sprintf_s(DebugBuffer, "DTM5: NCNT2 %d THETLS %lf THELSD %lf RNGTOL %lf", NCNT2, THETLS * DEG, THELSD * DEG, RNGTOL);
		oapiWriteLog(DebugBuffer);
	}

	if (!(abs(THETLS - THELSD) < RNGTOL || NCNT2 >= NCMAX))
	{
		if (opt.ITIGFR == 1)
		{
			goto DTM_DTM5_1;
		}
		else
		{
			goto DTM_DTM5_2;
		}
	}
	if (NCNT2 >= NCMAX)
	{
		MITER = 3;
		IMSG = 1;
	}
	else
	{
		//End task for basic target routine
		DTT17();
	}
}

void DTM::DTM6()
{
	IMPULS = false; //Not in the document
	ITIGG = 0;
	NCNT = 0;
	TGSLPP = TGSLPY;
	TGDMN = TGDSI;
	do
	{
		//Compute TIG for equal yaw angles
		DTT5();
		NCNT++;
		//Compute the prime and backup system solutions
		DTM7();
		//Compute yaw angle delta
		DY2 = PSIBU - PSIPR;
	} while (abs(DY2) >= DSITOL);
	if (NCNT >= NCMAX)
	{
		MITER = 4;
		IMSG = 1;
	}
}

void DTM::DTM7()
{
	//Compute a primary system solution to ensure a compatible V,gamma,range at EI
	DTM5();
	//Update primary system entry range
	DTT13();
	//Compute primary system crossrange
	DTT24();
	//Use PEG to compute a backup system solution to targets computed by BTR
	DTT12();
	//Compute backup system crossrange
	DTT24();
	//Update backup system entry range
	DTT13();
}

void DTM::DTM8()
{
	ITIGG = 0;
	NCNT3 = 0;
	TGDMN = TGDOMS;
	TGSLPP = TGSLPV;
	do
	{
		//Compute TIG for equal OMS propellant usage
		DTT5();
		NCNT3++;
		//Compute prime and backup solution
		DTM7();
		//Compute TIG adjust parameter
		DY2 = DWBU - DWPR;
	} while (abs(DY2) >= DWTOL && NCNT3 < NCMAX);
	if (NCNT3 >= NCMAX)
	{
		MITER = 5;
		IMSG = 1;
	}
}

void DTM::DTM9()
{
	NCNT = 0;
	ITFF = 2;
	IMSG = 4;
	while ((TFFBU < opt.TFFMIN || TFFBU > opt.TFFMIN + TFFTOL) && NCNT < NCMAX)
	{
		//Compute TIG and THETEI to increase TFF
		DTT18();
		NCNT++;
		//Compute prime and backup solutions
		DTM7();
	}
	if (DWPR > opt.WCGOMS + WBIAS || DWBU > opt.WCGOMS + WBIAS)
	{
		//Set free fall constraint flag
		IMSG = 6;
		ITFF = 3;
	}
	if (NCNT >= NCMAX)
	{
		//Set error flags
		MITER = 6;
		IMSG = 1;
	}
}

void DTM::DTM14()
{
	IFFPTM = false;
	NCNT = 0;
	NSYS = 1;
	//Task to initiate offset targeting
	DTT22();
	do
	{
		NCNT++;
		if (NCNT != 1)
		{
			//Compute offset targets
			THETEI = THETEI + DTHELS;
			CA[0] = CA[0] + DC11;
		}
		//Burnout state using offset targets
		DTT12();
		//Precise burnout state prediction with J2
		//SUPRJ();
		//Integrate the burnout state to entry interface and save the state
		DTT7();
		//Compute the vertical velocity offset
		DTT23();
		//Compute EI range with offset targets
		DTT13();
		//Compute EI range offset
		DTHELS = THETLS - THELSD;
	} while ((abs(DTHELS) > RNGTOL || abs(DGAM) > GAMTOL) && NCNT < NCMAX);
	if (NCNT > NCMAX)
	{
		MITER = 8;
		IMSG = 1;
	}
}

double RLIMIT(double X, double XMIN, double XMAX)
{
	return min(XMAX, max(X, XMIN));
}

double SIGN(double a, double b)
{
	if (b < 0)
	{
		return -a;
	}
	return a;
}

void DTM::DTT3()
{
	double TBURNP;

	//Compute the primary system burn time to achieve DV
	TBURNP = opt.WT / WDPR * (1.0 - exp(-DVIMP * WDPR / FPR));
	//Estimate THETEI for a finite burn
	THETEI = THETEI + (TBURNP / 2.0 * THETD);
	//Estimate TIG for a finite burn
	opt.TIG = opt.TIG - TBURNP / 2.0;
}

void DTM::DTT4()
{
	VECTOR3 ULS;
	double TBURN, THHAFB, LAMDAI, ULSUY, ULSUX;

	//Compute downrange vector at TIG plus the time of one half the burn arc
	TBURN = opt.WT / WDPR * (1.0 - exp(-DVOBPR * WDPR / (FPR)));
	THHAFB = TBURN / 2.0 * THETD;
	UXDTM = UXDTM * cos(THHAFB) + UXDTM * sin(THHAFB);
	//Compute landing site longitude at time of closest approach
	LAMDAI = opt.TLONG + OrbMech::w_Earth * TC + ERAI;
	//Compute landing site unit vector at time of closest approach
	ULS = _V(cos(TLATC) * cos(LAMDAI), cos(TLATC) * sin(LAMDAI), sin(TLATC));
	//Compute burn direction parameter
	ULSUY = dotp(ULS, UYDTM);
	ULSUX = dotp(ULS, UXDTM);
	SBD = ULSUY * ULSUX;
	if (abs(SBD) <= 1.0e-7)
	{
		SBD = -1.0;
	}
	SBD = -OrbMech::sign(SBD);
	if (opt.IPOUT == 2)
	{
		sprintf_s(DebugBuffer, "DTT5: SBD %lf UX %lf %lf %lf ULS %lf %lf %lf TBURN %lf THHAFB %lf", SBD, UXDTM.x, UXDTM.y, UXDTM.z, ULS.x, ULS.y, ULS.z, TBURN, THHAFB);
		oapiWriteLog(DebugBuffer);
	}
}

void DTM::DTT5()
{
	if (ITIGG > 0)
	{
		double DTIG;

		if (ITIGG > 1)
		{
			double TGDEN, TGSLP;

			TGDEN = DY2 - DY1;
			if (abs(TGDEN) < TGDMN)
			{
				TGSLP = TGSLPP;
			}
			else
			{
				TGSLP = (opt.TIG - TIG1) / TGDEN;
				TGSLPP = TGSLP;
			}
			DTIG = DY2 * TGSLP;
			if (abs(DTIG) > DTGMAX)
			{
				DTIG = SIGN(DTGMAX, DTIG);
			}
		}
		else
		{
			DTIG = DTIGO;
		}
		TIG1 = opt.TIG;
		DY1 = DY2;
		opt.TIG = opt.TIG - DTIG;
		THETEI = THETEI + DTIG * THETD;
	}
	ITIGG++;
	opt.ITIGFR = 2;
}

void DTM::DTT1()
{
	IAME = 0;
	IBTR = true;
	ICALL = true;
	IFFPTM = true;
	IFINAL = false;
	IMPULS = true;
	INCR = false;
	IMSG = 0;
	NCNT1 = 0;
	IPRNG = true;
	ITFF = 1;
	SBD = 0.0;
	MITER = 0;
	KFLAG = 0;
	KDSTER = false;
	CA[0] = opt.C1IP;
	CA[1] = opt.C2IP;

	if (IDTM == 1)
	{
		ERAI = 0.0; // EARTHR * opt.TIMEC;
		THETEI = THEIIP;
	}
	else
	{
		THETEI = THETEI - DTTHRS * THETD;
	}
	if (opt.ITIGFR == 1)
	{
		opt.TIG = opt.TTHRSH;
	}
	//if (opt.KDGUID == 6)
	//{
	//	KDSTER = true;
	//	opt.KDGUID = 3;
	//}

	double F, WD;
	int KOMS, KRCS;

	for (int ICOUNT = 0; ICOUNT < 2; ICOUNT++)
	{
		//Initialize thrust mode and thruster configuration
		int KDTHR;
		if (ICOUNT == 1)
		{
			KDTHR = opt.INGBU;
		}
		else
		{
			KDTHR = opt.INGPR;
		}
		KOMS = 0;
		KRCS = 0;
		if (KDTHR == FDODefs::THRUSTERS::OBP)
		{
			KOMS = 2;
		}
		else if (KDTHR == FDODefs::THRUSTERS::OL || KDTHR == FDODefs::THRUSTERS::OR)
		{
			KOMS = 1;
		}
		else
		{
			KRCS = 1;
		}
		F = opt.FOMS * (double)KOMS + opt.FRCS * (double)KRCS;
		WD = opt.XMDOMS * (double)KOMS + opt.XMDRCS * (double)KRCS;

		if (ICOUNT == 1)
		{
			FBU = F;
			WDBU = WD;
		}
		else
		{
			FPR = F;
			WDPR = WD;
		}
	}

	SMISS = SMISSI;
	//Compute prime and backup system DV onboard
	DVOBPR = -FPR / WDPR * log((opt.WT - opt.WCGOMS) / opt.WT);
	DVOBBU = -FBU / WDBU * log((opt.WT - opt.WCGOMS) / opt.WT);
	//Compute orbit rate and closing rate between vehicle and landing site
	THETD = pow(2.0 * XMU / length(opt.XYZI) - pow(length(opt.XYZID), 2), 1.5) / XMU;
	UYDTM = unit(crossp(opt.XYZID, opt.XYZI));
	THETDR = THETD + EARTHR * UYDTM.z;
	//Compute initial value of THEPEI for minimum DV computation
	THEPEI = SSS[3] + GGOL * (SSS[4] - SSS[3]);

	//Compute the geocentric landing site location
	GEOD(opt.TALTD, opt.TLATD, RCHMAG, TLATC);

	//Check if input C2 is zero
	if (CA[1] == 0.0)
	{
		IC2FLG = true;
		UpdateC1C2(25601.0 * 0.3048, CA[0], CA[1]);
		//Also set as input
		opt.C1IP = CA[0];
		opt.C2IP = CA[1];
	}
	else
	{
		IC2FLG = false;
	}
	//Check if input range is zero
	if (opt.RNGIP == 0.0)
	{
		FVE(25601.0 * 0.3048, THELSD, GAMETG);
		opt.RNGIP = THELSD * RCHMAG;
	}

	//TBD: Dump all variables in COM and ICOM
}

void DTM::GEOD(double GHD, double GPHID, double& GR, double& GPHIC)
{
	GR = EQRAD + GHD;
	GPHIC = GPHID;

	/*double ESQ, SPHID, CPHID, T1, T2, T3, T4, T5;

	ESQ = 1.0 - POLRAD / EQRAD / EQRAD;
	SPHID = sin(GPHID);
	CPHID = cos(GPHID);
	T1 = ESQ * SPHID*CPHID / (1.0 - ESQ * SPHID*SPHID);
	T2 = cos(GPHID - T1);
	T3 = ESQ * T2*T2;
	T4 = POLRAD * (1.0 + 0.5*T3*0.375*T3*T3);
	T5 = T4 * T1 / (T4 + GHD);
	GR = T4 + GHD * (1.0 - 0.5*T1*T5);
	GPHIC = GPHID - T5;*/
}

void DTM::DTT2()
{
	//Find a minimum THETEI for the input DV
	GLPRP();
	opt.TIG = opt.TIG + (THEPEI - THETEI) / THETD;
	THEPEI = THETEI;
	if (opt.IPOUT == 2)
	{
		//Print TIG, THETEI, AAA, JJ
		sprintf_s(DebugBuffer, "DTT2: TIG %lf THETEI %lf AAA %lf %lf %lf %lf %lf", opt.TIG, THETEI, AAA[0], AAA[1], AAA[2], AAA[3], AAA[4]);
		oapiWriteLog(DebugBuffer);
		sprintf_s(DebugBuffer, "DTT2: AAA %lf %lf %lf %lf %lf JJ %d", AAA[5], AAA[6], AAA[7], AAA[8], AAA[9], JJ);
		oapiWriteLog(DebugBuffer);
	}
}

void DTM::GLPRP()
{
	if (JJ == 1)
	{
		//First entry
		AAA[9] = SSS[4] - SSS[3];
		AAA[8] = SSS[4] + AAA[9];
		AAA[4] = SSS[3] + GGOL * AAA[9];
		THETEI = AAA[4];
		AAA[3] = SSS[2];
		AAA[2] = SSS[2];
		AAA[1] = SSS[4];
		AAA[0] = SSS[3];
		JJ = 2;
		return;
	}
	else if (JJ == 2)
	{
		AAA[6] = DVIMP;
		AAA[5] = AAA[1] - GGOL * AAA[9];
		THETEI = AAA[5];
		AAA[9] = AAA[5] - AAA[0];
		JJ = 4;
		return;
	}
	AAA[JJ + 3] = DVIMP;
	JJ = 3;
	if (AAA[6] > AAA[7]) JJ = 4;
	AAA[9] = GGOL * (AAA[1] - AAA[0]);
	if (abs(AAA[9]) <= SSS[0])
	{
		//Solution converged
		THETEI = AAA[JJ + 1];
		JJ = 0;
		return;
	}

	double XMP, YMP;
	int L;

	//Move upper bound inward if JJ=3, move lower bound inward if JJ=4
	L = -JJ;
	AAA[L + 4] = AAA[L + 8];
	AAA[L + 8] = AAA[JJ + 1];
	XMP = AAA[JJ + 1];
	AAA[L + 6] = AAA[L + 10];
	AAA[L + 10] = AAA[JJ + 3];
	YMP = AAA[JJ + 3];

	//Compute the next value of THETEI
	AAA[JJ + 1] = AAA[JJ - 3] + GGOL * (AAA[L + 4] - AAA[JJ - 3]);
	THETEI = AAA[JJ + 1];

	//Has the minimum DV been bracketed between the computed values of DV and DVMAX?
	if (AAA[2] >= SSS[2]) return;
	if (AAA[3] >= SSS[2]) return;

	//Compute the parabolic prediction of the optimum value of THETEI
	double TAMP, TEMP, TIMP, TOMP;

	TAMP = AAA[0] * (AAA[3] - YMP);
	TEMP = XMP * (AAA[2] - AAA[3]);
	TIMP = AAA[1] * (YMP - AAA[2]);
	TOMP = TAMP + TEMP + TIMP;

	if (abs(TOMP) <= 0.0) return;

	double XP;
	XP = (AAA[0] * TAMP + XMP * TEMP + AAA[1] * TIMP) / (2.0 * TOMP);
	TEMP = abs(XP - AAA[8]);
	AAA[8] = XP;

	//Test for convergence
	if (TEMP > SSS[1]) return;

	//Parabolic prediction converged, set THETEI equal to the predicted value
	THETEI = XP;
	JJ = 0;
}

void DTM::DTMER(DMPOutputTable& res)
{
	char Buffer[128];

	res.ErrorCode = IMSG;

	switch (IMSG)
	{
	case 1:
		sprintf(Buffer, "DTM: Max iterations exceeded - MITER = %d (Error)", MITER);
		res.ErrorMessage.assign(Buffer);
		break;
	case 4:
		res.ErrorMessage = "DTM9: Free fall time force to TFFMIN constraint (Warning)";
		break;
	case 5:
		res.ErrorMessage = "DTM9: Free fall time constraint violated (Warning)";
		break;
	case 6:
		res.ErrorMessage = "DTM9: Free fall time forced to TFFMIN constraint - solution unacceptable in DV (Error)";
		break;
	case 7:
		res.ErrorMessage = "PEG: No physical solution found (Error)";
		break;
	case 8:
		res.ErrorMessage = "PEG: VGO equal zero (Error)";
		break;
	case 9:
		res.ErrorMessage = "PEG: No convergence - max iterations exceed (Error)";
		break;
	}

	// Write diagnostics
	res.MDIAG = MITER + 1;
	res.BDIAG = KFLAG + 1;
	res.TDIAG = ITFF;
	res.VDIAG = 1;
}

void DTM::DTT7()
{
	if (IFFPTM)
	{
		//TIG
		UPDTV(opt.XYZI, opt.XYZID, opt.TIMEC, opt.TIG, RAAA, VA);
		return;
	}

	//EI
	VECTOR3 URENK, UREIS;
	double ESQ, DR, RENKM, VSING, RES, HEIS, RERNK, HEINK, DHEI, DT;

	ESQ = 1.0 - POLRAD * POLRAD / EQRAD / EQRAD;
	XOFCN = 0;
	bool stop = false;
	while (stop == false)
	{
		XOFCN++;
		//Integrate PEG burnout state to 400k feet for offset targeting
		UPDTV(RDA, VDA, TP, TT, RENK, VENK);

		RTA = RENK;
		VTAA = VENK;

		//Compute radius error at EI
		REISM = length(REIS);
		RENKM = length(RENK);
		URENK = unit(RENK);
		VSING = dotp(VENK, URENK);
		DR = REISM - RENKM;

		//Check on radius error
		UREIS = unit(REIS);
		RES = EQRAD;// / sqrt(1.0 + (ESQ*pow(UREIS.z, 2)) / (1.0 - ESQ));
		HEIS = REISM - RES;
		RERNK = EQRAD;//TBD
		HEINK = RENKM - RERNK;
		DHEI = HEIS - HEINK;
		if (abs(DHEI) < 2.0 * 0.3048 || XOFCN > 10)
		{
			stop = true;
		}
		else
		{
			DT = DHEI / VSING;
			TT = TT + DT;
			DTCOST = TT - TP;
			TEINK = TT;
		}
	};
}

void DTM::UPDTV(VECTOR3 RS, VECTOR3 VS, double TS, double TF, VECTOR3& RF, VECTOR3& VF)
{
	OrbMech::SV sv0, sv1;

	sv0.R = RS;
	sv0.V = VS;
	sv0.GMT = TS;
	sv0.mass = 1.0;

	if (opt.INTEGF)
	{
		sv1 = OrbMech::coast(sv0, TF - TS);
	}
	else
	{
		sv1 = OrbMech::coast_osc(sv0, TF - TS, OrbMech::mu_Earth);
	}
	RF = sv1.R;
	VF = sv1.V;
}

void DTM::DTT8()
{
	UZDTM = -unit(RAAA);
	UYDTM = unit(crossp(VA, RAAA));
	UXDTM = crossp(UYDTM, UZDTM);
}

void DTM::DTT10()
{
	//Compute a unit vector in the direction of EI
	UEI = -UZDTM * cos(THETEI) + UXDTM * sin(THETEI);
	//Compute the EI position vector
	double REIMAG = EIALT + HLIP(UEI);
	RTA = UEI * REIMAG;
	if (opt.IPOUT == 2)
	{
		//TBD: Print UXDTM, UZDTM, THETEI, RTA, UEI, REIMAG
		sprintf_s(DebugBuffer, "DTT10: UXDTM %lf %lf %lf UZDTM %lf %lf %lf THETEI %lf", UXDTM.x, UXDTM.y, UXDTM.z, UZDTM.x, UZDTM.y, UZDTM.z, THETEI);
		oapiWriteLog(DebugBuffer);
		sprintf_s(DebugBuffer, "DTT10: RTA %lf %lf %lf UEI %lf %lf %lf REIMAG %lf", RTA.x, RTA.y, RTA.z, UEI.x, UEI.y, UEI.z, REIMAG);
		oapiWriteLog(DebugBuffer);
	}
}

double DTM::HLIP(VECTOR3 U)
{
	return EQRAD; //TBD
}

void DTM::DTT11()
{
	VECTOR3 UIN, VGOIMP, VTGIMP;

	//Define plane of conic transfer
	UIN = unit(crossp(RAAA, VA));
	//Compute a conic DV to achieve a target position at entry interface
	LTVCN(CA[0], CA[1], RAAA, RTA, UIN, DTCOST, KFLAG, VTGIMP, VTAA);
	if (opt.IPOUT == 2)
	{
		//TBD: Print RAAA, RTA, UIN, CA, VTGIMP, VTAA, DTCOST
		sprintf_s(DebugBuffer, "DTT11: RAAA %lf %lf %lf UIN %lf %lf %lf C1 %lf C2 %lf", RAAA.x, RAAA.y, RAAA.z, UIN.x, UIN.y, UIN.z, CA[0], CA[1]);
		oapiWriteLog(DebugBuffer);
		sprintf_s(DebugBuffer, "DTT11: VTGIMP %lf %lf %lf VTAA %lf %lf %lf DTCOST %lf", VTGIMP.x, VTGIMP.y, VTGIMP.z, VTAA.x, VTAA.y, VTAA.z, DTCOST);
		oapiWriteLog(DebugBuffer);
	}
	//Compute impulsive data quantities
	double RBODEI, RBOM, REIM;

	VGOIMP = VTGIMP - VA;
	VDA = VTGIMP;
	RDA = RAAA;
	DVIMP = length(VGOIMP);
	UFIMP = unit(VGOIMP);
	TT = opt.TIG + DTCOST;
	RBODEI = dotp(RAAA, RTA);
	RBOM = length(RAAA);
	REIM = length(RTA);
	THEBO = acos(RBODEI / (RBOM * REIM));

	DWPR = opt.WT * (1.0 - exp((-DVIMP * WDPR) / FPR));

	if (opt.IPOUT == 2)
	{
		sprintf_s(DebugBuffer, "DTT11: DWPR %lf THEBO %lf TT %lf DVIMP %lf VGOIMP %lf %lf %lf", DWPR, THEBO, TT, DVIMP, VGOIMP.x, VGOIMP.y, VGOIMP.z);
		oapiWriteLog(DebugBuffer);
		sprintf_s(DebugBuffer, "DTT11: VDA %lf %lf %lf RDA %lf %lf %lf", VDA.x, VDA.y, VDA.z, RDA.x, RDA.y, RDA.z);
		oapiWriteLog(DebugBuffer);
	}
}

double DMP_QM(double W, double WW)
{
	double F, V, X, FOLD;
	int LEVEL, BN, BD;

	F = V = X = 1.0;
	LEVEL = 3;
	BN = 0;
	BD = 15;
	do
	{
		FOLD = F;
		LEVEL = LEVEL + 2;
		BN = BN + LEVEL;
		BD = BD + 4 * LEVEL;
		X = (double)BD / ((double)(BD)-WW * X * (double)BN);
		V = (X - 1.0) * V;
		F = FOLD + V;
	} while (F != FOLD);
	return W + (1.0 - WW) * (5.0 - F * WW) / 15.0;
}

void DTM::LTVCN(double C1, double C2, VECTOR3 R0, VECTOR3 R1, VECTOR3 XNUNIT, double& DELTAT, int& KFLAG, VECTOR3& V0, VECTOR3& V1)
{
	VECTOR3 R0UNIT, R1UNIT, VTEMP;
	double R0MAG, R1MAG, CTHETA, STHETA, SX, XLAMBDA, RCIRCL, VCIRCL, CK, RX, AX, BX, CX, DX;
	int MAXCYC;

	//Set constants for normalizing, determine the transfer plane and transfer angle
	KFLAG = 0;
	MAXCYC = 60;
	R0MAG = length(R0);
	R1MAG = length(R1);
	R0UNIT = unit(R0);
	R1UNIT = unit(R1);
	CTHETA = dotp(R0UNIT, R1UNIT);
	VTEMP = crossp(R0UNIT, R1UNIT);
	STHETA = dotp(VTEMP, XNUNIT);
	VTEMP = R1 - R0;
	CX = length(VTEMP);
	SX = (R0MAG + R1MAG + CX) / 2.0;
	if (STHETA >= 0)
	{
		XLAMBDA = 1.0;
	}
	else
	{
		XLAMBDA = -1.0;
	}
	XLAMBDA = XLAMBDA * sqrt(1.0 - CX / SX);
	RCIRCL = SX / 2.0;
	VCIRCL = sqrt(XMU / RCIRCL);
	CK = STHETA / (1.0 - CTHETA);
	RX = R1MAG / R0MAG;

	//Set coefficients for quadratic equation solution
	AX = (RX - CTHETA) - C2 * STHETA;
	BX = -(C1 / VCIRCL) * STHETA;
	CX = -RCIRCL / R1MAG * (1.0 - CTHETA);
	DX = BX * BX - 4.0 * AX * CX;
	if (DX < 0.0)
	{
		KFLAG = 1;
		IMSG = 7;
		return;
	}

	double VH0TIL, VR0TIL, VH1TIL, VR1TIL, UX, WX, WW, QM;

	//Solve for initial and final velocity vectors
	VH1TIL = -2.0 * CX / (BX + sqrt(DX));
	VH0TIL = RX * VH1TIL;
	VR1TIL = C1 / VCIRCL + C2 * VH1TIL;
	VR0TIL = VR1TIL * CTHETA - (VH1TIL - (RCIRCL / R1MAG) / VH1TIL) * STHETA;
	VTEMP = crossp(XNUNIT, R0UNIT);
	V0 = (R0UNIT * VR0TIL + VTEMP * VH0TIL) * VCIRCL;
	VTEMP = crossp(XNUNIT, R1UNIT);
	V1 = (R1UNIT * VR1TIL + VTEMP * VH1TIL) * VCIRCL;

	//Transfer time
	UX = CK * (1.0 - (R0MAG / SX)) * VH0TIL - VR0TIL;
	if (UX <= -1.0)
	{
		KFLAG = 2;
		IMSG = 7;
		return;
	}

	//Compute intermediate variables for transfer time computation
	DX = sqrt(1.0 - XLAMBDA * XLAMBDA * (1.0 - UX * UX)) - XLAMBDA * UX;
	WX = sqrt((1.0 + XLAMBDA + UX * DX) / 2.0);
	WW = (WX - 1.0) / (WX + 1.0);

	QM = DMP_QM(WX, WW);
	DELTAT = (RCIRCL / VCIRCL) * (4.0 * DX * XLAMBDA + pow(DX / WX, 3) * QM);

	//Test
	//VECTOR3 R1test, V1test;
	//OrbMech::rv_from_r0v0(R0, V0, DELTAT, R1test, V1test, XMU);
	//double teest = 1.0;
}

void DTM::DTT12()
{
	VECTOR3 VMISS;
	double WD, VEX, DW, MBO, K_LAMDXZ;

	if (opt.IPOUT == 2)
	{
		sprintf_s(DebugBuffer, "PEG Inputs: RTIG %lf %lf %lf VTIG %lf %lf %lf WT %lf", RAAA.x, RAAA.y, RAAA.z, VA.x, VA.y, VA.z, opt.WT);
		oapiWriteLog(DebugBuffer);
		sprintf_s(DebugBuffer, "PEG Inputs: C1 %lf C2 %lf THETAT %lf TIG %lf POLE %lf %lf %lf WCG %lf", CA[0], CA[1], THETEI * DEG, opt.TIG, POLE.x, POLE.y, POLE.z, opt.WCGOMS * SBD);
		oapiWriteLog(DebugBuffer);
	}

	if (NSYS == 1)
	{
		FT = FPR;
		WD = WDPR;
	}
	else
	{
		FT = FBU;
		WD = WDBU;
	}

	VEX = FT / WD;

	KFLAG = 0;

	if (opt.KDGUID == FDODefs::GUID::PEG4D)
	{
		K_LAMDXZ = XLD;
	}
	else
	{
		K_LAMDXZ = 0.0;
	}

	PEG4D peg4(K_LAMDXZ, SMISSI);
	if (peg4.OMSBurnPrediction(RAAA, VA, opt.TIG, CA[0], CA[1], EIALT, THETEI, opt.WCGOMS * SBD, FT, VEX, opt.WT))
	{
		// No PEG 4 solution
		KFLAG = 4;
		IMSG = 9;
		return;
	}
	peg4.GetOutput(RDA, VDA, VG, TGO, MBO, DTCOST, RTA, VTAA, FWYAW, VMISS);

	VGMAG = length(VG);

	if (VGMAG <= 0)
	{
		KFLAG = 3;
		IMSG = 8;
		return;
	}

	ATP = unit(VG);
	DW = opt.WT - MBO;
	TP = opt.TIG + TGO;

	/*double WD, DW;

	if (NSYS == 1)
	{
		KDTHR = opt.INGPR;
		WD = WDPR;
	}
	else
	{
		KDTHR = opt.INGBU;
		WD = WDBU;
	}
	//Set up call to PEG guidance
	KINIT = true;
	WCG = opt.WCGOMS * SBD;
	HTGT = EIALT;
	THETAT = THETEI;
	KDSTER = 1;

	//Finite burn prediction using PEG guidance
	PGSUP();

	//OMS fuel weight expended
	VGMAG = length(VG);
	DW = opt.WT*(1.0 - exp(-VGMAG * WD / FT));*/

	if (NSYS == 1)
	{
		//Prime system
		DVPR = VGMAG;
		DWPR = DW;
		TFFPR = DTCOST;
		PSIPR = FWYAW;
		ATPPR = ATP;
	}
	else
	{
		//Backup system
		DVBU = VGMAG;
		DWBU = DW;
		TFFBU = DTCOST;
		PSIBU = FWYAW;
		ATPBU = ATP;
	}

	TT = TP + DTCOST;

	if (opt.IPOUT == 2)
	{
		sprintf_s(DebugBuffer, "PEG Outputs: TBO %lf RBO %lf %lf %lf VBO %lf %lf %lf", TP, RDA.x, RDA.y, RDA.z, VDA.x, VDA.y, VDA.z);
		oapiWriteLog(DebugBuffer);
		sprintf_s(DebugBuffer, "PEG Outputs: TEI %lf REI %lf %lf %lf VEI %lf %lf %lf", TT, RTA.x, RTA.y, RTA.z, VTAA.x, VTAA.y, VTAA.z);
		oapiWriteLog(DebugBuffer);
		sprintf_s(DebugBuffer, "PEG Outputs: WCG %lf VGO %lf %lf %lf TGO %lf FWYAW %lf DTCOST %lf", DW, VG.x, VG.y, VG.z, TGO, FWYAW, DTCOST); //DTAVG?
		oapiWriteLog(DebugBuffer);
		if (NSYS == 1)
		{
			sprintf_s(DebugBuffer, "PEG Outputs: DVPR %lf DWPR %lf PSIPR %lf TFFPR %lf", DVPR, DWPR, PSIPR, TFFPR);
		}
		else
		{
			sprintf_s(DebugBuffer, "PEG Outputs: DVBU %lf DWBU %lf PSIBU %lf TFFBU %lf", DVBU, DWBU, PSIBU, TFFBU);
		}
		oapiWriteLog(DebugBuffer);
		sprintf_s(DebugBuffer, "PEG Outputs: THETEI %lf TIG %lf VMISS %lf %lf %lf VGOMAG %lf", THETEI, opt.TIG, VMISS.x, VMISS.y, VMISS.z, VGMAG);
		oapiWriteLog(DebugBuffer);
		sprintf_s(DebugBuffer, "PEG Outputs: IMSG %d", IMSG);// "IYAW %d NCYC %d NMAX %d KDGUID %d KFLAG %d KCONV %d" IYAW, NCYC, NMAX, KDGUID, KFLAG, KCONV
		oapiWriteLog(DebugBuffer);
	}
}

void DTM::DTT13()
{
	MATRIX3 TEMPMX, TEMP, TEF2MF;
	VECTOR3 XNAVR, XNAVV, XYZEDN, TEMPVC;
	double GLAT, XLON, XALT, TSTATE, ERAEI;

	TSTATE = TT;
	ERAEI = EARTHR * TT + ERAI;
	XNAVR = tmul(TM502I, RTA);
	XNAVV = tmul(TM502I, VTAA);

	//Compute Earth fixed XYZ from geodetic lat and long
	RLS = GD2EF(opt.TLATD, opt.TLONG, opt.TALTD);
	//Compute topodetic transformation matrix from Earth fixed
	TEMPMX = EF2TD(opt.TLATD, opt.TLONG);
	//Compute a z-axis rotation matrix through angle RAZ
	TEMP = ROTMX(-opt.RAZ, 3);
	//EF to runway
	REC = mul(TEMP, TEMPMX);
	//Compute Earth relative velocity from EI vector
	XYZEDN = VREL(XNAVR, XNAVV);
	//Compute transformation matrix from Earth fixed to mean 50
	TEF2MF = EF2MF(TSTATE);
	//Convert M50 vector to Earth fixed
	XYZEN = tmul(TEF2MF, XNAVR);
	//Compute geodetic lat,long,alt from Earth fixed
	EF2GD(XYZEN, GLAT, XLON, XALT);
	//Convert Earth relative velocity vector to fixed?
	TEMPVC = tmul(TEF2MF, XYZEDN);
	//Compute transformation matrix from Earth fixed to topodetic
	TEMPMX = EF2TD(GLAT, XLON);
	//Convert Earth relative velocity vector to topodetic
	VRHOTD = mul(TEMPMX, TEMPVC);
	//Compute entry range
	EGRT();
	//Range in radians
	THETLS = TRANG * AMILE / RCHMAG;
	if (DELAZ < -PI05 || DELAZ > PI05)
	{
		THETLS = -THETLS;
	}
	if (opt.IPOUT == 2)
	{
		sprintf_s(DebugBuffer, "DTT13: TRANG %lf THETLS %lf ERAEI %lf DELAZ %lf RCHMAG %lf", TRANG, THETLS * DEG, ERAEI, DELAZ, RCHMAG);
		oapiWriteLog(DebugBuffer);
	}
}

VECTOR3 DTM::GD2EF(double GLAT, double GLON, double ALT)
{
	double CLAT, SLAT, DUM, DUM1, REFEQT;

	CLAT = cos(GLAT);
	SLAT = sin(GLAT);
	DUM = pow(1.0 - ELLIPT, 2);
	DUM1 = EQRAD / sqrt(CLAT * CLAT + DUM * SLAT * SLAT);
	REFEQT = (DUM1 + ALT) * CLAT;
	return _V(REFEQT * cos(GLON), REFEQT * sin(GLON), (DUM * DUM1 + ALT) * SLAT);
}

MATRIX3 DTM::EF2TD(double GLAT, double XLON)
{
	MATRIX3 TM;
	double CLON, SLON, CLAT, SLAT;

	CLON = cos(XLON);
	SLON = sin(XLON);
	CLAT = cos(GLAT);
	SLAT = sin(GLAT);

	TM.m11 = -SLAT * CLON;
	TM.m21 = -SLON;
	TM.m31 = -CLAT * CLON;
	TM.m12 = -SLAT * SLON;
	TM.m22 = CLON;
	TM.m32 = -CLAT * SLON;
	TM.m13 = CLAT;
	TM.m23 = 0.0;
	TM.m33 = -SLAT;
	return TM;
}

MATRIX3 DTM::ROTMX(double ANGLE, int IAXIS)
{
	if (IAXIS == 1)
	{
		return _M(1.0, 0.0, 0.0, 0.0, cos(ANGLE), -sin(ANGLE), 0.0, sin(ANGLE), cos(ANGLE));
	}
	else if (IAXIS == 2)
	{
		return _M(cos(ANGLE), 0.0, sin(ANGLE), 0.0, 1.0, 0.0, -sin(ANGLE), 0.0, cos(ANGLE));
	}
	else
	{
		return _M(cos(ANGLE), -sin(ANGLE), 0.0, sin(ANGLE), cos(ANGLE), 0.0, 0.0, 0.0, 1.0);
	}
}

VECTOR3 DTM::VREL(VECTOR3 R, VECTOR3 V)
{
	VECTOR3 VR;

	VR = crossp(POLE, R);
	VR = V - VR * EARTHR;
	return VR;
}

MATRIX3 DTM::EF2MF(double TIME)
{
	double XLAM = TIME * EARTHR + ERAI;
	MATRIX3 X = _M(cos(XLAM), -sin(XLAM), 0.0, sin(XLAM), cos(XLAM), 0.0, 0.0, 0.0, 1.0);
	return mul(OrbMech::tmat(TM502I), X);
}

void DTM::EF2GD(VECTOR3 R, double& GLAT, double& XLON, double& XALT)
{
	double FLATCON, A_0, R_XY, r, SIN_P, COS_P, RAD_P, DEL, DEL_LAT, PHI;

	FLATCON = 1.0 - pow(1.0 - ELLIPT, 2);
	A_0 = 1.0 - FLATCON;
	R_XY = R.x * R.x + R.y * R.y;
	r = sqrt(R_XY + R.z * R.z);
	SIN_P = R.z / r;
	COS_P = sqrt(R_XY) / r;
	RAD_P = EQRAD / sqrt(1.0 + FLATCON * SIN_P * SIN_P / A_0);
	DEL = FLATCON * SIN_P * COS_P / (1.0 - FLATCON * COS_P * COS_P);
	DEL_LAT = RAD_P * DEL / r;
	PHI = atan2(SIN_P, COS_P);
	GLAT = PHI + DEL_LAT;
	XLON = atan2(R.y, R.x);
	XALT = (r - RAD_P) / (1.0 - 0.5 * DEL * DEL_LAT);
}

void DTM::EGRT()
{
	VECTOR3 RC, XYZEA, RGEF, RG, HACEF, RCCEF, VNORM;
	double XWP2, XNEP, RVEHMG, T3, T4, BARVEH, SINB, T5, T6, BARCC, T7, CTHVC, STHVC, CTVWP1, SBARCR, A2, DVEWP1, T8, BARWP1, A3, DARC, RNGWP1, RNGWP2;

	//Find the center of heading alignment circle in runway coordinates
	XWP2 = 0.0;
	XNEP = -(DBARR - XWP2);
	RC.x = XNEP;
	RC.z = 0.0;
	XYZEA = XYZEN;
	RGEF = XYZEA - RLS;

	//Compute a topodetic position vector
	RG = mul(REC, RGEF);
	RC.y = SIGN(RTURNN, RG.y);
	HACEF = tmul(REC, RC);

	//Find bear vehicle
	RCCEF = RLS + HACEF;
	VNORM = crossp(XYZEA, RCCEF);
	RVEHMG = length(XYZEA);
	T3 = VNORM.z * RVEHMG;
	T4 = VNORM.x * XYZEA.y - VNORM.y * XYZEA.x;
	BARVEH = atan2(T3, T4);
	RCHMAG = length(RCCEF);
	SINB = RTURNN / RCHMAG;

	//Find bear vehicle to the center of heading alignment circle
	T5 = VNORM.z * RCHMAG;
	T6 = RCCEF.y * VNORM.x - VNORM.y * RCCEF.x;
	BARCC = atan2(T5, T6);
	if (BARCC < 0)
	{
		BARCC += PI2;
	}

	//Find cosine(THETA)
	T7 = dotp(XYZEA, RCCEF);
	CTHVC = T7 / (RVEHMG * RCHMAG);

	//Find the distance from vehicle to way point 1
	STHVC = sqrt(1.0 - CTHVC * CTHVC);
	CTVWP1 = CTHVC + 0.5 * CTHVC * SINB * SINB;
	SBARCR = SINB / STHVC;
	A2 = acos(RLIMIT(CTVWP1 * SBARCR, -1.0, 1.0));
	DVEWP1 = acos(RLIMIT(CTVWP1, -1.0, 1.0)) * RCHMAG;

	//Find the distance from vehicle to normal entry point
	T8 = asin(RLIMIT(SBARCR, -1.0, 1.0));
	BARWP1 = BARVEH - SIGN(T8, RC.y);
	A3 = PI05 - A2 + SIGN(opt.RAZ - BARCC, RC.y);
	if (A3 < -0.003)
	{
		A3 += PI2; //Only in MCC memo
	}
	DARC = A3 * RTURNN;
	RNGWP1 = (DVEWP1 + DARC) / AMILE;
	RNGWP2 = RNGWP1 + (XWP2 - XNEP) / AMILE;
	TRANG = RNGWP2;
	double PSI = atan2(VRHOTD.y, VRHOTD.x);
	DELAZ = PSI - BARWP1;
	if (abs(DELAZ) > PI)
	{
		DELAZ = DELAZ - PI2 * SIGN(1.0, DELAZ);
	}
	if (BARWP1 < 0)
	{
		BARWP1 += PI2;
	}
	if (PSI < 0)
	{
		PSI += PI2;
	}
	if (opt.IPOUT == 2)
	{
		sprintf_s(DebugBuffer, "EGRT: TRANG %lf DELAZ %lf", TRANG, DELAZ);
		oapiWriteLog(DebugBuffer);
	}
}

void DTM::DTT14()
{
	if (IPRNG)
	{
		ETGRNG = opt.RNGIP;
	}
	else
	{
		WBO = opt.WT - DWPR;
		if (IFINAL)
		{
			if (ICALL)
			{
				IPRETG = 1;
				VEIM = length(VTAA);
				FVE(VEIM, THELSD, GAMETG);
				ETGRNG = THELSD * RCHMAG;
				if (IC2FLG)
				{
					UpdateC1C2(VEIM, CA[0], CA[1]);
				}
				else
				{
					CA[0] = VEIM * sin(GAMETG) - CA[1] * cos(GAMETG);
				}
			}
		}
		else
		{
			if (ICALL)
			{
				IPRETG = 0;
				VEIM = length(VTAA);
				FVE(VEIM, THELSD, GAMETG);
				ETGRNG = THELSD * RCHMAG;
				if (IC2FLG)
				{
					UpdateC1C2(VEIM, CA[0], CA[1]);
				}
				else
				{
					CA[0] = VEIM * sin(GAMETG) - CA[1] * cos(GAMETG);
				}
			}
		}
		if (opt.IPOUT == 2)
		{
			sprintf_s(DebugBuffer, "DTT14: VEIM %lf GAMETG %lf THELSD %lf C1 %lf C2 %lf", VEIM, GAMETG, THELSD, CA[0], CA[1]); //TEIFVE?
			oapiWriteLog(DebugBuffer);
		}
	}
	//ICALL = false; //Don't do this for now
	THELSD = ETGRNG / RCHMAG;
}

void DTM::UpdateC1C2(double VE, double& C1, double& C2)
{
	double VV1, VV2, VH1, VH2, DTAE, FPAE;

	//Calculate data at desired velocity
	FVE(VE, DTAE, FPAE);
	VV1 = VE * sin(FPAE);
	VH1 = VE * cos(FPAE);

	//Bias velocity
	VE += 0.5;

	//Calculate data at bias velocity
	FVE(VE, DTAE, FPAE);
	VV2 = VE * sin(FPAE);
	VH2 = VE * cos(FPAE);

	//Calculate C1 and C2
	C1 = (VV2 * VH1 - VV1 * VH2) / (VH1 - VH2);
	C2 = (VV1 - C1) / VH1;
}

void DTM::FVE(double VE, double& DTAE, double& FPAE)
{
	double RAN, X;
	int i, j;

	FPAE = 0.0;
	RAN = 0.0;

	if (VE < FVECON_VEL[0] || VE > FVECON_VEL[FVECON_LENGTH - 1])
	{
		//TBD: Error message "Entry velocity out of range in FVE"
	}
	/*if (VE < FVECON_VEL[0])
	{
		VE = FVECON_VEL[0];
	}
	else if (VE > FVECON_VEL[FVECON_LENGTH - 1])
	{
		VE = FVECON_VEL[FVECON_LENGTH - 1];
	}*/

	for (j = 0; j < FVECON_LENGTH; j++)
	{
		X = 1.0;
		for (i = 0; i < FVECON_LENGTH; i++)
		{
			if (i != j)
			{
				X = X * (VE - FVECON_VEL[i]) / (FVECON_VEL[j] - FVECON_VEL[i]);
			}
		}
		RAN = RAN + X * FVECON_RNGG[j];
		FPAE = FPAE + X * FVECON_FPA[j];
	}
	DTAE = RAN / RCHMAG;
}

void DTM::DTT15()
{
	if (IBTR == 1)
	{
		IBTR = 0;
	}
	else
	{
		opt.TIG = opt.TIG + (THETLS - THELSD) / THETDR;
	}
}

void DTM::DTT16()
{
	if (IBTR == 1)
	{
		IBTR = 0;
	}
	else
	{
		THETEI = THETEI + THETLS - THELSD;
	}
}

void DTM::DTT17()
{
	//Save EI vector
	TEIS = TT;
	REIS = RTA;
	VEIS = VTAA;

	//Reset flags
	IBTR = 1;
	NSYS = 2;
}

void DTM::DTT18()
{
	double DTIG;

	//Increase TIG to increase free fall time
	DTIG = DTCOST - opt.TFFMIN - TFFTOL / 2.0;
	opt.TIG = opt.TIG + DTIG;
	//Compute THETEI for new TIG
	THETEI = THETEI - DTIG * THETD;
}

void DTM::DTT21()
{
	if (NCNT1 != 0)
	{
		opt.TIG = opt.TIG + PI2 / THETD;
		CA[0] = opt.C1IP;
		CA[1] = opt.C2IP;
		IPRNG = true;
		INCR = false;
	}
	NCNT1++;
	if (NCNT1 >= NCMAX)
	{
		MITER = 9;
		IMSG = 1;
	}
}

void DTM::DTT22()
{
	double VDR, VM, RM, GAMS;

	//Compute a conic gamma from the PEG EI vector
	VDR = dotp(VEIS, REIS);
	VM = length(VEIS);
	RM = length(REIS);
	GAMS = asin(VDR / VM / RM);

	//Compute conic vertical and horizontal EI velocities
	VVS = VM * sin(GAMS);
	VHS = VM * cos(GAMS);
}

void DTM::DTT23()
{
	double VENKM, RENKM, VDR, GAMENK, VVENK, VHENK, VVCOR, GAMCOR;

	//Compute EI gamma from vector integrated to EI
	VENKM = length(VENK);
	RENKM = length(RENK);
	VDR = dotp(VENK, RENK);
	GAMENK = asin(VDR / VENKM / RENKM);
	//Compute vertical and horizontal velocities at EI
	VVENK = VENKM * sin(GAMENK);
	VHENK = VENKM * cos(GAMENK);
	//Compute required gamma to lie on the VV-VH target line described by C1 and C2
	VVCOR = VVS + CA[1] * (VHENK - VHS);
	GAMCOR = asin(VVCOR / VENKM);
	//Compute gamma error and C1 correction
	DGAM = abs(GAMENK - GAMCOR);
	DC11 = VVCOR - VVENK;
}

/*void DTM::SUPRJ(VECTOR3 &RC2, VECTOR3 &VC2, double TGO)
{
	VECTOR3 DVS, GPREV, GFINAL;
	double TI, J2, DTSTEP, DTAVG;
	int NSTEPS;

	DVS = _V(0, 0, 0);
	TI = 0.0;
	J2 = 1.0;
	DTAVG = 2.0;
	NSTEPS = (int)(abs(TGO - TI) / DTAVG) + 1;
	DTSTEP = (TGO - TI) / (double)NSTEPS;

	GPREV = GRAVJ(RC2, J2);

	for (int i = 0;i < NSTEPS;i++)
	{
		RC2 = RC2 + (VC2 + GPREV * 0.5*DTSTEP)*DTSTEP;
		GFINAL = GRAVJ(RC2, J2);
		VC2 = VC2 + (GPREV + GFINAL)*0.5 + DVS;
		RC2 = RC2 + (GFINAL - GPREV)*DTSTEP*DTSTEP / 6.0 + DVS * 0.5*DTSTEP;
		GPREV = GFINAL;
	}
	if (opt.IPOUT == 2)
	{
		//TBD: Print RC2, VC2, TGO, DTAVG
	}
}*/

VECTOR3 DTM::GRAVJ(VECTOR3 RF, double J2)
{
	VECTOR3 UR, GRAV, GJ2;
	double RFMAG, SLAT, CK, CK1;

	//Compute magnitude and direction unit vector of the input vector
	RFMAG = length(RF);
	UR = unit(RF);
	//Compute intermediate variables for J2 GRAV update
	SLAT = dotp(POLE, UR);
	CK = XJ2 * XMU * EQRAD * EQRAD / pow(RFMAG, 4);
	CK1 = 0.5 * (15.0 * SLAT * SLAT - 3.0);
	//Compute spherical Earth gravity vector
	GRAV = -UR * XMU / pow(RFMAG, 2);
	//Compute gravity vector with J2 effects included
	GJ2 = (UR * CK1 - POLE * SLAT * 3.0) * CK;
	GRAV = GRAV + GJ2 * J2;
	return GRAV;
}

void DTM::DTT24()
{
	VECTOR3 UREI, H, UM, ULS, E, UR;
	double REA, THETDT, T, LAMDAI, THETA, ES, DELTAT, TSLP, TSLPP, ESPAST, TDEN, TPAST;

	//Compute local horizontal at EI
	UREI = unit(RTA);
	H = crossp(VTAA, RTA);
	H = unit(H);
	UM = crossp(UREI, H);
	UM = unit(UM);
	//Compute orbital rate
	REA = length(RTA);
	THETDT = sqrt(XMU / pow(REA, 3));
	NCNT = 0;
	T = THETLS / THETDT;
	//Predict time of closest approach
	TC = TT + T;
	//Predict landing site location at time of closest approach
	LAMDAI = opt.TLONG + EARTHR * TC + ERAI;
	ULS.x = cos(TLATC) * cos(LAMDAI);
	ULS.y = cos(TLATC) * sin(LAMDAI);
	ULS.z = sin(TLATC);
	//Compute closest approach test criteria
	THETA = THETDT * T;
	E = -UM * cos(THETA) + UREI * sin(THETA);
	ES = dotp(ULS, E);
	while (abs(ES) >= CRTOL)
	{
		if (NCNT == 0)
		{
			//First pass
			DELTAT = DTCR0;
			TSLPP = DTCR0 / ES;
		}
		else
		{
			TDEN = ES - ESPAST;
			if (abs(TDEN) < TDENMN)
			{
				TSLP = TSLPP;
			}
			else
			{
				TSLP = (T - TPAST) / (ES - ESPAST);
				TSLPP = TSLP;
			}
			DELTAT = -ES * TSLP;
		}
		//Save data for next pass
		TPAST = T;
		ESPAST = ES; //Document has -ES
		T = T + DELTAT;
		NCNT++;
		//Predict time of closest approach
		TC = TT + T;
		//Predict landing site location at time of closest approach
		LAMDAI = opt.TLONG + EARTHR * TC + ERAI;
		ULS.x = cos(TLATC) * cos(LAMDAI);
		ULS.y = cos(TLATC) * sin(LAMDAI);
		ULS.z = sin(TLATC);
		//Compute closest approach test criteria
		THETA = THETDT * T;
		E = -UM * cos(THETA) + UREI * sin(THETA);
		ES = dotp(ULS, E);
		if (NCNT >= NCMAX) break;
	}
	//Compute crossrange and downrange
	CRSRNG = asin(dotp(ULS, H)) * RCHMAG / AMILE;
	UR = UREI * cos(THETA) + UM * sin(THETA);
	DNRNG = acos(dotp(UR, UREI)) * RCHMAG / AMILE;
	if (opt.IPOUT == 2)
	{
		sprintf_s(DebugBuffer, "DTT24: TC %lf THETLS %lf THETDT %lf DELTAT %lf DTCR0 %lf T %lf CRSRNG %lf", TC, THETLS * DEG, THETDT, DELTAT, DTCR0, T, CRSRNG);
		oapiWriteLog(DebugBuffer);
	}
}

void DTM::DTMNEW(DMPOutputTable& res)
{
	// Variables that are available: NSYS

	char Buffer[128];

	if (NSYS == 1)
	{
		// Store targeting data
		res.transferData.sv_TIG.R = RAAA;
		res.transferData.sv_TIG.V = VA;
		res.transferData.sv_TIG.GMT = opt.TIG;
		res.transferData.sv_TIG.mass = opt.WT;
		res.transferData.guidanceFlag = opt.KDGUID;
		res.transferData.thruster = opt.INGPR;
		res.transferData.TV_ROLL = opt.DCT->TVROLL * RAD;

		if (opt.KDGUID == FDODefs::GUID::PEG4D)
		{
			res.transferData.PEG4_C1 = CA[0];
			res.transferData.PEG4_C2 = CA[1];
			res.transferData.PEG4_HT = EIALT;
			res.transferData.PEG4_THETAT = THETEI;
			res.transferData.PEG4_PL = opt.WCGOMS * SBD;
			res.transferData.PEG7_DV = _V(0, 0, 0);
		}
		else
		{
			res.transferData.PEG4_C1 = 0.0;
			res.transferData.PEG4_C2 = 0.0;
			res.transferData.PEG4_HT = 0.0;
			res.transferData.PEG4_THETAT = 0.0;
			res.transferData.PEG4_PL = 0.0;
			res.transferData.PEG7_DV = VGO;
		}

		// Store general parameters
		res.GMTV = opt.TIMEC;
		res.METV = opt.TIMEC - sesconst.GMTLO;

		if (opt.ITIGFR == 0)
		{
			res.TGMD = "FIXED";
		}
		else
		{
			res.TGMD = "FREE";
		}

		if (opt.IFUEL == 1)
		{
			res.PROPUSAGE = "WASTE";
		}
		else
		{
			res.PROPUSAGE = "IPLANE";
		}

		if (opt.KDGUID == FDODefs::GUID::PEG4D)
		{
			res.GMODE = "PEG4";
		}
		else
		{
			res.GMODE = "PEG7";
		}

		res.ROLLTIG = opt.DCT->TVROLL;
		res.PREBANK = opt.DCT->MM304_PHI;
		res.PLSID = opt.DCT->PLSID;
		res.RLSID = opt.DCT->RLSID;
		res.WTIG = opt.WT / OrbMech::LBM2KG;
		res.DVIMP = DVIMP / OrbMech::FPS2MPS;
		res.HIG = (length(RAAA) - OrbMech::EARTH_RADIUS_EQUATOR) / OrbMech::NM2M;

		OrbMech::OELEMENTS coe = OrbMech::coe_from_sv(RAAA, VA, OrbMech::mu_Earth);

		res.TA = coe.TA * DEG;

		FDODefs::GetMTTThrusterType(Buffer, opt.INGPR);
		res.THRPR.assign(Buffer);

		FDODefs::GetMTTThrusterType(Buffer, opt.INGBU);
		res.THRBU.assign(Buffer);

		if (opt.ITIGFR == 0)
		{
			res.MET_TIG_THRESH = 0.0;
		}
		else
		{
			res.MET_TIG_THRESH = opt.TTHRSH - sesconst.GMTLO;
		}

		// Primary only
		res.GMT_TIG = opt.TIG;
		res.MET_TIG = opt.TIG - sesconst.GMTLO;

		// PEG 4
		if (opt.KDGUID == FDODefs::GUID::PEG4D)
		{
			res.PEG4_C1 = CA[0] / 0.3048;
			res.PEG4_C2 = CA[1];
			res.PEG4_HT = EIALT / 1852.0;
			res.PEG4_THETAT = THETEI * DEG;
			res.PEG4_PL = opt.WCGOMS * SBD / OrbMech::LBM2KG;
			res.PEG7_DV_LVLH = VGO / OrbMech::FPS2MPS;
		}
		else
		{
			res.PEG4_C1 = 0.0;
			res.PEG4_C2 = 0.0;
			res.PEG4_HT = 0.0;
			res.PEG4_THETAT = 0.0;
			res.PEG4_PL = 0.0;
			res.PEG7_DV_LVLH = VGO / OrbMech::FPS2MPS;
		}

		// Primary solution
		res.DVT_PR = DVPR / OrbMech::FPS2MPS;
		res.WPBO = WBO / OrbMech::LBM2KG;
		res.OFUP = DWPR / OrbMech::LBM2KG;
		res.DTB_PR = TGO;
		res.OOP_PR = PSIPR * DEG;
		res.GMTEI_PR = TT;
		res.METEI_PR = TT - sesconst.GMTLO;
		res.VEI_PR_ETG = VEIM / 0.3048;
		res.GEI_PR_ETG = GAMETG * DEG;
		res.REI_PR_ETG = ETGRNG / OrbMech::NM2M;
		res.VEI_PR_ACT = length(VTAA) / 0.3048;
		res.GEI_PR_ACT = dotp(unit(RTA), unit(VTAA)) * DEG;
		res.REI_PR_ACT = TRANG;
		res.TFF_PR = TFFPR;

		if (CRSRNG < 0)
		{
			res.XR_PR_DIR = 'L';
		}
		else
		{
			res.XR_PR_DIR = 'R';
		}
		res.XR_PR = abs(CRSRNG);

		double r_apo, r_peri;
		OrbMech::periapo(RTA, VTAA, XMU, r_apo, r_peri);
		res.HP_PR = (r_peri - OrbMech::EARTH_RADIUS_EQUATOR) / 1852.0;

		// Predict MM303 and MM304 state vectors
		VECTOR3 R_MM303, V_MM303, R_MM304, V_MM304;

		res.GMT_MM303 = TP + opt.DCT->MM303_DT;
		UPDTV(RDA, VDA, TP, res.GMT_MM303, R_MM303, V_MM303);

		res.GMT_MM304 = TT - opt.DCT->MM304_DT;
		UPDTV(RTA, VTAA, TT, res.GMT_MM304, R_MM304, V_MM304);

		// Attitudes
		MATRIX3 M_B_TEG, M_B_M50;
		VECTOR3 u_A;
		double P, LY, RY;

		// Burn attitude
		OrbMech::ShuttleBodyBurnDirection(opt.INGPR, opt.CG, u_A, P, LY, RY);
		M_B_TEG = OrbMech::tmat(OrbMech::BurnAttitude(RAAA, VA, opt.DCT->TVROLL * RAD, unit(VG), u_A));
		M_B_M50 = mul(sesconst.M_TEG_TO_M50, M_B_TEG);
		res.BurnAtt_I = OrbMech::MatrixToPYRAngles(OrbMech::tmat(M_B_M50)) * DEG;
		res.BurnAtt_H = OrbMech::LVLHAttitude(RAAA, VA, M_B_TEG) * DEG;

		// Inertial attitude at initiation of MM303 to achieve the correct LVLH attitude at initiation of MM304
		M_B_TEG = OrbMech::MM304AttitudeMatrix(R_MM304, V_MM304, opt.DCT->MM303_ALPHA * RAD, opt.DCT->MM303_BETA * RAD, opt.DCT->MM303_PHI * RAD);
		M_B_M50 = mul(sesconst.M_TEG_TO_M50, M_B_TEG);
		res.MM303_Att_I = OrbMech::MatrixToPYRAngles(OrbMech::tmat(M_B_M50)) * DEG;
		res.MM303_Att_H = OrbMech::LVLHAttitude(R_MM303, V_MM303, M_B_TEG) * DEG;

		// Inertial attitude at initiation of MM304
		M_B_TEG = OrbMech::MM304AttitudeMatrix(R_MM304, V_MM304, opt.DCT->MM304_ALPHA * RAD, opt.DCT->MM304_BETA * RAD, opt.DCT->MM304_PHI * RAD);
		M_B_M50 = mul(sesconst.M_TEG_TO_M50, M_B_TEG);
		res.MM304_Att_I = OrbMech::MatrixToPYRAngles(OrbMech::tmat(M_B_M50)) * DEG;
		res.MM304_Att_H = OrbMech::LVLHAttitude(R_MM304, V_MM304, M_B_TEG) * DEG;

		if (opt.INGPR == FDODefs::THRUSTERS::OBP || opt.INGPR == FDODefs::THRUSTERS::OL || opt.INGPR == FDODefs::THRUSTERS::OR)
		{
			res.TRIMS_LP = res.TRIMS_RP = P * DEG;
			res.TRIMS_LY = LY * DEG;
			res.TRIMS_RY = RY * DEG;
		}
		else
		{
			res.TRIMS_LP = res.TRIMS_RP = res.TRIMS_LY = res.TRIMS_RY = 0.0;
		}
		if (opt.DCT->TRIMS == 0)
		{
			res.TRIMS_SRC = "SYSP PAR";
		}
		else
		{
			res.TRIMS_SRC = "COMPUTED";
		}
	}
	else
	{
		// Backup solution
		res.DVT_BU = DVBU / OrbMech::FPS2MPS;
		res.WBBO = WBO / OrbMech::LBM2KG;
		res.OFUB = DWBU / OrbMech::LBM2KG;
		res.DTB_BU = TGO;
		res.OOP_BU = PSIBU * DEG;
		res.GMTEI_BU = TT;
		res.METEI_BU = TT - sesconst.GMTLO;
		res.VEI_BU_ETG = VEIM / 0.3048;
		res.GEI_BU_ETG = GAMETG * DEG;
		res.REI_BU_ETG = ETGRNG / OrbMech::NM2M;
		res.VEI_BU_ACT = length(VTAA) / 0.3048;
		res.GEI_BU_ACT = dotp(unit(RTA), unit(VTAA)) * DEG;
		res.REI_BU_ACT = TRANG;
		res.TFF_BU = TFFBU;

		if (CRSRNG < 0)
		{
			res.XR_BU_DIR = 'L';
		}
		else
		{
			res.XR_BU_DIR = 'R';
		}
		res.XR_BU = abs(CRSRNG);

		double r_apo, r_peri;
		OrbMech::periapo(RTA, VTAA, XMU, r_apo, r_peri);
		res.HP_BU = (r_peri - OrbMech::EARTH_RADIUS_EQUATOR) / 1852.0;
	}
}