/****************************************************************************
  This file is part of Shuttle FDO MFD for Orbiter Spaceflight Simulator
  Copyright (C) 2019 Niklas Beug

  Shuttle FDO MFD Buttons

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

#include "MFDButtonPage.hpp"
#include "ShuttleFDOMFDButtons.h"
#include "ShuttleFDOMFD.h"

ShuttleFDOMFDButtons::ShuttleFDOMFDButtons()
{
	static const MFDBUTTONMENU mnu0[] =
	{
		{ "Config Menu", 0, 'S' },
		{ "Launch Window Processor", 0, 'L' },
		{ "Orbital Maneuver Processor", 0, 'O' },
		{ "Deorb Opportunities", 0, 'B' },
		{ "Deorb Plan", 0, 'T' },
		{ "MCC Displays", 0, 'E' },

		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
	};

	RegisterPage(mnu0, sizeof(mnu0) / sizeof(MFDBUTTONMENU));

	RegisterFunction("CFG", OAPI_KEY_S, &ShuttleFDOMFD::menuSetConfigurationMenu);
	RegisterFunction("LWP", OAPI_KEY_A, &ShuttleFDOMFD::menuSetLWPPage);
	RegisterFunction("OMP", OAPI_KEY_O, &ShuttleFDOMFD::menuSetOMPMenuPage);
	RegisterFunction("DOP", OAPI_KEY_B, &ShuttleFDOMFD::menuSetDOPSPage);
	RegisterFunction("DMP", OAPI_KEY_T, &ShuttleFDOMFD::menuSetDMPMenuPage);
	RegisterFunction("DIS", OAPI_KEY_E, &ShuttleFDOMFD::menuSetDisplaysPage);

	RegisterFunction("", OAPI_KEY_M, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_D, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_I, &ShuttleFDOMFD::menuVoid);


	static const MFDBUTTONMENU mnu1[] =
	{
		{ "Scroll up", 0, 'G' },
		{ "Scroll down", 0, 'H' },
		{ "Add Maneuver", 0, 'A' },
		{ "Add Threshold", 0, 'T' },
		{ "Add Secondary", 0, 'S' },
		{ "Delete maneuver", 0, 'D' },

		{ "Calculate plan", 0, 'C' },
		{ "Modify maneuver", 0, 'M' },
		{ "Delete secondary", 0, 'E' },
		{ "Insert maneuver", 0, 'I' },
		{ "Modify secondary", 0, 'F' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu1, sizeof(mnu1) / sizeof(MFDBUTTONMENU));

	RegisterFunction("UP", OAPI_KEY_G, &ShuttleFDOMFD::menuScrollMCTUp);
	RegisterFunction("DN", OAPI_KEY_H, &ShuttleFDOMFD::menuScrollMCTDown);
	RegisterFunction("ADD", OAPI_KEY_A, &ShuttleFDOMFD::menuAddOMPManeuver);
	RegisterFunction("THR", OAPI_KEY_T, &ShuttleFDOMFD::menuAddOMPThreshold);
	RegisterFunction("SEC", OAPI_KEY_S, &ShuttleFDOMFD::menuAddOMPSecondary);
	RegisterFunction("DEL", OAPI_KEY_D, &ShuttleFDOMFD::menuDeleteOMPManeuver);

	RegisterFunction("CLC", OAPI_KEY_C, &ShuttleFDOMFD::menuCalculateOMPPlan);
	RegisterFunction("MOD", OAPI_KEY_M, &ShuttleFDOMFD::menuModifyOMPManeuver);
	RegisterFunction("DES", OAPI_KEY_E, &ShuttleFDOMFD::menuDeleteOMPSecondary);
	RegisterFunction("INS", OAPI_KEY_I, &ShuttleFDOMFD::menuInsertOMPManeuver);
	RegisterFunction("MOS", OAPI_KEY_F, &ShuttleFDOMFD::menuModifySecondary);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetOMPMenuPage);


	static const MFDBUTTONMENU mnu2[] =
	{
		{ "Scroll up", 0, 'G' },
		{ "Scroll down", 0, 'H' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },

		{ "Transfer to MTT", 0, 'T' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, ' ' },
	};

	RegisterPage(mnu2, sizeof(mnu2) / sizeof(MFDBUTTONMENU));

	RegisterFunction("UP", OAPI_KEY_G, &ShuttleFDOMFD::menuScrollMETUp);
	RegisterFunction("DN", OAPI_KEY_H, &ShuttleFDOMFD::menuScrollMETDown);
	RegisterFunction("", OAPI_KEY_C, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_E, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_S, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_M, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("TRA", OAPI_KEY_T, &ShuttleFDOMFD::menuTransferToMTT);
	RegisterFunction("", OAPI_KEY_D, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_B, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_I, &ShuttleFDOMFD::menuSetOMPMenuPage);


	static const MFDBUTTONMENU mnu3[] =
	{
		{ "Set target", 0, 'T' },
		{ "Set launch site", 0, 'L' },
		{ "Set LS coordinates", 0, 'A' },
		{ "Launch direction", 0, 'D' },
		{ "Max yaw steering", 0, 'Y' },
		{ "Back to menu", 0, 'B' },

		{ "Set powered arc", 0, 'P' },
		{ "Set powered time", 0, 'F' },
		{ "Set insertion rad", 0, 'R' },
		{ "Set insertion vel", 0, 'V' },
		{ "Set insertion FPA", 0, 'H' },
		{ "Next page", 0, 'N' },
	};

	RegisterPage(mnu3, sizeof(mnu3) / sizeof(MFDBUTTONMENU));

	RegisterFunction("TGT", OAPI_KEY_T, &ShuttleFDOMFD::set_target);
	RegisterFunction("LS", OAPI_KEY_L, &ShuttleFDOMFD::menuLWPSetLS);
	RegisterFunction("LAT", OAPI_KEY_A, &ShuttleFDOMFD::menuLWPSetLSLatLng);
	RegisterFunction("AZI", OAPI_KEY_D, &ShuttleFDOMFD::menuLWPLaunchAzimuthDirectionFlag);
	RegisterFunction("YS", OAPI_KEY_Y, &ShuttleFDOMFD::menuLWPSetYS);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetMainMenu);

	RegisterFunction("PFA", OAPI_KEY_P, &ShuttleFDOMFD::menuLWPSetPFA);
	RegisterFunction("PFT", OAPI_KEY_F, &ShuttleFDOMFD::menuLWPSetPFT);
	RegisterFunction("RAD", OAPI_KEY_R, &ShuttleFDOMFD::menuLWPSetRAD);
	RegisterFunction("VEL", OAPI_KEY_V, &ShuttleFDOMFD::menuLWPSetVEL);
	RegisterFunction("FPA", OAPI_KEY_H, &ShuttleFDOMFD::menuLWPSetFPA);
	RegisterFunction("NXT", OAPI_KEY_N, &ShuttleFDOMFD::menuSetLWPPage2);


	static const MFDBUTTONMENU mnu4[] =
	{
		{ "Choose slot", 0, 'C' },
		{ "Modify data", 0, 'E' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },

		{ "Calculate", 0, 'D' },
		{ "Maneuver PAD", 0, 'T' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, ' ' },
	};

	RegisterPage(mnu4, sizeof(mnu4) / sizeof(MFDBUTTONMENU));

	RegisterFunction("SLO", OAPI_KEY_C, &ShuttleFDOMFD::menuMTTChangeSlot);
	RegisterFunction("MOD", OAPI_KEY_E, &ShuttleFDOMFD::menuMTTModify);
	RegisterFunction("", OAPI_KEY_S, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_M, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_B, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("EXE", OAPI_KEY_D, &ShuttleFDOMFD::menuExecuteMTT);
	RegisterFunction("PAD", OAPI_KEY_T, &ShuttleFDOMFD::menuSetDMTPage);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_I, &ShuttleFDOMFD::menuSetOMPMenuPage);


	static const MFDBUTTONMENU mnu5[] =
	{
		{ "Choose maneuver", 0, 'M' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },

		{ "Calculate DMT", 0, 'C' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu5, sizeof(mnu5) / sizeof(MFDBUTTONMENU));

	RegisterFunction("MNV", OAPI_KEY_M, &ShuttleFDOMFD::menuDMTChooseManeuver);
	RegisterFunction("", OAPI_KEY_E, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_S, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_D, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_I, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("CLC", OAPI_KEY_C, &ShuttleFDOMFD::menuCalcDMT);
	RegisterFunction("", OAPI_KEY_T, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetDisplaysPage);


	static const MFDBUTTONMENU mnu6[] =
	{
		{ "Set liftoff day", 0, 'S' },
		{ "Set launch time", 0, 'F' },
		{ "Ephemeris DT", 0, 'D' },
		{ "Gravity option", 0, 'G' },
		{ "Set chaser", 0, 'M' },
		{ "Set target", 0, 'T' },
		
		{ "Save to file", 0, 'A' },
		{ "Load from file", 0, 'L' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu6, sizeof(mnu6) / sizeof(MFDBUTTONMENU));

	RegisterFunction("DLO", OAPI_KEY_S, &ShuttleFDOMFD::menuSetLaunchDay);
	RegisterFunction("TLO", OAPI_KEY_F, &ShuttleFDOMFD::menuSetLaunchTime);
	RegisterFunction("EDT", OAPI_KEY_D, &ShuttleFDOMFD::menuSetEphemerisDT);
	RegisterFunction("GRA", OAPI_KEY_G, &ShuttleFDOMFD::menuCycleGravityOption);
	RegisterFunction("CHA", OAPI_KEY_M, &ShuttleFDOMFD::set_shuttle);
	RegisterFunction("TGT", OAPI_KEY_T, &ShuttleFDOMFD::set_target);

	RegisterFunction("SAV", OAPI_KEY_A, &ShuttleFDOMFD::menuSaveState);
	RegisterFunction("LOA", OAPI_KEY_L, &ShuttleFDOMFD::menuLoadState);
	RegisterFunction("", OAPI_KEY_I, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_C, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetMainMenu);


	static const MFDBUTTONMENU mnu7[] =
	{
		{ "DT ET SEP", 0, 'D' },
		{ "DV ET SEP", 0, 'V' },
		{ "DT MPS Dump", 0, 'T' },
		{ "DV MPS Dump", 0, 'M' },
		{ "", 0, ' ' },
		{ "Pre OMS-2 weight", 0, 'W' },

		{ "Set DTOPT", 0, 'O' },
		{ "Set window opening", 0, 'U' },
		{ "Set window closing", 0, 'C' },
		{ "Set phase flag", 0, 'P' },
		{ "Set wrap counter", 0, 'R' },
		{ "Next page", 0, 'N' },
	};

	RegisterPage(mnu7, sizeof(mnu7) / sizeof(MFDBUTTONMENU));

	RegisterFunction("DTE", OAPI_KEY_D, &ShuttleFDOMFD::menuLWPSetDTETSEP);
	RegisterFunction("DVE", OAPI_KEY_V, &ShuttleFDOMFD::menuLWPSetDVETSEP);
	RegisterFunction("DTM", OAPI_KEY_T, &ShuttleFDOMFD::menuLWPSetDTMPS);
	RegisterFunction("DVM", OAPI_KEY_M, &ShuttleFDOMFD::menuLWPSetDVMPS);
	RegisterFunction("", OAPI_KEY_L, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("WT", OAPI_KEY_W, &ShuttleFDOMFD::menuLWPSetWT);

	RegisterFunction("OPT", OAPI_KEY_O, &ShuttleFDOMFD::menuLWPSetDTOPT);
	RegisterFunction("DTO", OAPI_KEY_U, &ShuttleFDOMFD::menuLWPSetDTO);
	RegisterFunction("DTC", OAPI_KEY_C, &ShuttleFDOMFD::menuLWPSetDTC);
	RegisterFunction("PHA", OAPI_KEY_P, &ShuttleFDOMFD::menuLWPSetPHASEFLAG);
	RegisterFunction("WRA", OAPI_KEY_R, &ShuttleFDOMFD::menuLWPSetWRAPFLAG);
	RegisterFunction("NXT", OAPI_KEY_N, &ShuttleFDOMFD::menuLWPOMSTargetSetsPage);


	static const MFDBUTTONMENU mnu8[] =
	{
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },

		{ "Calculate LWP", 0, 'C' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
	};

	RegisterPage(mnu8, sizeof(mnu8) / sizeof(MFDBUTTONMENU));

	RegisterFunction("", OAPI_KEY_M, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_E, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_S, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_D, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_M, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetMainMenu);

	RegisterFunction("CLC", OAPI_KEY_C, &ShuttleFDOMFD::menuCalcLaunchTime);
	RegisterFunction("", OAPI_KEY_T, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("NXT", OAPI_KEY_H, &ShuttleFDOMFD::menuSetLTPPage);
	


	static const MFDBUTTONMENU mnu9[] =
	{
		{ "Initial rev counter", 0, 'I' },
		{ "MET for start of search", 0, 'S' },
		{ "MET for end of search", 0, 'E' },
		{ "Maximum crossrange", 0, 'X' },
		{ "ConUS or all sites", 0, 'I' },
		{ "", 0, ' ' },

		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu9, sizeof(mnu9) / sizeof(MFDBUTTONMENU));

	RegisterFunction("REV", OAPI_KEY_I, &ShuttleFDOMFD::menuDOPSSetRev);
	RegisterFunction("STA", OAPI_KEY_S, &ShuttleFDOMFD::menuDOPSSetGETS);
	RegisterFunction("END", OAPI_KEY_E, &ShuttleFDOMFD::menuDOPSSetGETF);
	RegisterFunction("XR", OAPI_KEY_X, &ShuttleFDOMFD::menuDOPSSetMaxXRNG);
	RegisterFunction("SIT", OAPI_KEY_I, &ShuttleFDOMFD::menuCycleDOPSSites);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("CLC", OAPI_KEY_C, &ShuttleFDOMFD::menuCalcDeorbitOpportunities);
	RegisterFunction("PAG", OAPI_KEY_T, &ShuttleFDOMFD::menuCycleDOPSPage);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetMainMenu);


	static const MFDBUTTONMENU mnu10[] =
	{
		{ "Fixed or free TIG", 0, 'F' },
		{ "Input TIG", 0, 'T' },
		{ "DCT column", 0, 'P' },
		{ "Solution number", 0, 'B' },
		{ "Propellant to be burned", 0, 'A' },
		{ "", 0, ' ' },

		{ "Calculate solution", 0, 'C' },
		{ "Deorbit Summary", 0, 'C' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu10, sizeof(mnu10) / sizeof(MFDBUTTONMENU));

	RegisterFunction("ITI", OAPI_KEY_F, &ShuttleFDOMFD::menuDMPCycleTIGOption);
	RegisterFunction("TIG", OAPI_KEY_S, &ShuttleFDOMFD::menuDMPInputTIG);
	RegisterFunction("COL", OAPI_KEY_P, &ShuttleFDOMFD::menuDMPDCTColumn);
	RegisterFunction("SOL", OAPI_KEY_T, &ShuttleFDOMFD::menuDMPSolutionNumber);
	RegisterFunction("WAS", OAPI_KEY_A, &ShuttleFDOMFD::menuDMPInputPropellantWaste);
	RegisterFunction("", OAPI_KEY_L, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("CLC", OAPI_KEY_C, &ShuttleFDOMFD::menuCalcDMP);
	RegisterFunction("SUM", OAPI_KEY_T, &ShuttleFDOMFD::menuSetDeorbitSummaryPage);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetDMPMenuPage);


	static const MFDBUTTONMENU mnu11[] =
	{
		{ "Input launch time", 0, 'M' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to LWP", 0, 'A' },

		{ "Calculate LTP", 0, 'C' },
		{ "Export solution", 0, 'T' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to main menu", 0, 'B' },
	};

	RegisterPage(mnu11, sizeof(mnu11) / sizeof(MFDBUTTONMENU));

	RegisterFunction("TLO", OAPI_KEY_M, &ShuttleFDOMFD::menuSetLTPLaunchTime);
	RegisterFunction("", OAPI_KEY_E, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_S, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_D, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_M, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_A, &ShuttleFDOMFD::menuSetLWPPage3);

	RegisterFunction("CLC", OAPI_KEY_C, &ShuttleFDOMFD::menuCalcLTP);
	RegisterFunction("EXP", OAPI_KEY_T, &ShuttleFDOMFD::menuExportLTP);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("MNU", OAPI_KEY_B, &ShuttleFDOMFD::menuSetMainMenu);


	static const MFDBUTTONMENU mnu12[] =
	{
		{ "", 0, ' ' },
		{ "TIG from ET sep", 0, 'E' },
		{ "C1 and C2", 0, 'S' },
		{ "Height in NM", 0, 'D' },
		{ "Angle from LS", 0, 'M' },
		{ "", 0, ' ' },

		{ "", 0, ' ' },
		{ "TIG from ET sep", 0, 'T' },
		{ "C1/2", 0, 'F' },
		{ "Height in NM", 0, 'G' },
		{ "Angle from LS", 0, 'H' },
		{ "Next page", 0, 'N' },
	};

	RegisterPage(mnu12, sizeof(mnu12) / sizeof(MFDBUTTONMENU));

	RegisterFunction("", OAPI_KEY_M, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("DTIG", OAPI_KEY_E, &ShuttleFDOMFD::menuSetLW_OMS1_DTIG);
	RegisterFunction("C1/2", OAPI_KEY_S, &ShuttleFDOMFD::menuSetLWOMS1_C1_C2);
	RegisterFunction("HT", OAPI_KEY_D, &ShuttleFDOMFD::menuSetLW_OMS1_HT);
	RegisterFunction("THT", OAPI_KEY_M, &ShuttleFDOMFD::menuSetLW_OMS1_Theta);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("", OAPI_KEY_C, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("DTIG", OAPI_KEY_T, &ShuttleFDOMFD::menuSetLW_OMS2_DTIG);
	RegisterFunction("C1/2", OAPI_KEY_F, &ShuttleFDOMFD::menuSetLWOMS2_C1_C2);
	RegisterFunction("HT", OAPI_KEY_G, &ShuttleFDOMFD::menuSetLW_OMS2_HT);
	RegisterFunction("THT", OAPI_KEY_H, &ShuttleFDOMFD::menuSetLW_OMS2_Theta);
	RegisterFunction("NXT", OAPI_KEY_N, &ShuttleFDOMFD::menuSetLWPPage3);


	static const MFDBUTTONMENU mnu13[] =
	{
		{ "Select solution", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },

		{ "Transfer to DMT", 0, 'T' },
		{ "Go to DMT", 0, 'F' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu13, sizeof(mnu13) / sizeof(MFDBUTTONMENU));

	RegisterFunction("SOL", OAPI_KEY_F, &ShuttleFDOMFD::menuSelectDODSolution);
	RegisterFunction("", OAPI_KEY_S, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_P, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_T, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_L, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("TRA", OAPI_KEY_T, &ShuttleFDOMFD::menuTransferDMPToDMT);
	RegisterFunction("DMT", OAPI_KEY_F, &ShuttleFDOMFD::menuSetDMTPage);
	RegisterFunction("", OAPI_KEY_C, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetDMPMenuPage);


	static const MFDBUTTONMENU mnu14[] =
	{
		{ "Constraints Page", 0, 'C' },
		{ "Evaluation Page", 0, 'E' },
		{ "Transfer Page", 0, 'M' },
		{ "" , 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },

		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu14, sizeof(mnu14) / sizeof(MFDBUTTONMENU));

	RegisterFunction("MCT", OAPI_KEY_C, &ShuttleFDOMFD::menuSetMCTPage);
	RegisterFunction("MET", OAPI_KEY_E, &ShuttleFDOMFD::menuSetMETPage);
	RegisterFunction("MTT", OAPI_KEY_M, &ShuttleFDOMFD::menuSetMTTPage);
	RegisterFunction("", OAPI_KEY_D, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_L, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("", OAPI_KEY_C, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_T, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetMainMenu);


	static const MFDBUTTONMENU mnu15[] =
	{
		{ "Supersighter Display", 0, 'C' },
		{ "Instrument Defintion", 0, 'E' },
		{ "Ground Targets", 0, 'M' },
		{ "Mount Matrix Table", 0, 'D' },
		{ "Detailed Maneuver Table", 0, 'L' },
		{ "Checkout Monitor", 0, 'A' },

		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu15, sizeof(mnu15) / sizeof(MFDBUTTONMENU));

	RegisterFunction("SS", OAPI_KEY_C, &ShuttleFDOMFD::menuSetSupersighterDisplayPage);
	RegisterFunction("IDT", OAPI_KEY_E, &ShuttleFDOMFD::menuSetInstrumentDefinitionPage);
	RegisterFunction("GT", OAPI_KEY_M, &ShuttleFDOMFD::menuSetGroundTargetPage);
	RegisterFunction("MNT", OAPI_KEY_D, &ShuttleFDOMFD::menuSetMountMatrixTablePage);
	RegisterFunction("DMT", OAPI_KEY_L, &ShuttleFDOMFD::menuSetDMTPage);
	RegisterFunction("CO", OAPI_KEY_A, &ShuttleFDOMFD::menuSetCheckoutMonitorPage);

	RegisterFunction("", OAPI_KEY_C, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_T, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetMainMenu);


	static const MFDBUTTONMENU mnu16[] =
	{
		{ "Set input", 0, 'S' },
		{ "Previous Item", 0, 'P' },
		{ "Next Item", 0, 'N' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },

		{ "Cycle between inputs and display", 0, 'C' },
		{ "Calculate", 0, 'T' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu16, sizeof(mnu16) / sizeof(MFDBUTTONMENU));

	RegisterFunction("SET", OAPI_KEY_C, &ShuttleFDOMFD::menuSetSupersighterInputs);
	RegisterFunction("<<", OAPI_KEY_P, &ShuttleFDOMFD::menuCycleMarkerDown);
	RegisterFunction(">>", OAPI_KEY_N, &ShuttleFDOMFD::menuCycleMarkerUp);
	RegisterFunction("", OAPI_KEY_D, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_L, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("PAG", OAPI_KEY_C, &ShuttleFDOMFD::menuCycleSubscreen);
	RegisterFunction("CLC", OAPI_KEY_T, &ShuttleFDOMFD::CalcSupersighter);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetDisplaysPage);


	static const MFDBUTTONMENU mnu17[] =
	{
		{ "Set input", 0, 'S' },
		{ "Previous Item", 0, 'P' },
		{ "Next Item", 0, 'N' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },

		{ "Cycle between inputs and display", 0, 'C' },
		{ "Calculate", 0, 'T' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu17, sizeof(mnu17) / sizeof(MFDBUTTONMENU));

	RegisterFunction("SET", OAPI_KEY_C, &ShuttleFDOMFD::menuSetIDTInputs);
	RegisterFunction("<<", OAPI_KEY_P, &ShuttleFDOMFD::menuCycleMarkerDown);
	RegisterFunction(">>", OAPI_KEY_N, &ShuttleFDOMFD::menuCycleMarkerUp);
	RegisterFunction("", OAPI_KEY_D, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_L, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("PAG", OAPI_KEY_C, &ShuttleFDOMFD::menuCycleSubscreen);
	RegisterFunction("CLC", OAPI_KEY_T, &ShuttleFDOMFD::IDTCalc);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetDisplaysPage);


	static const MFDBUTTONMENU mnu18[] =
	{
		{ "Stop option", 0, 'E' },
		{ "Desired time", 0, 'I' },
		{ "Stop value", 0, 'M' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },

		{ "Calculate display", 0, 'C' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu18, sizeof(mnu18) / sizeof(MFDBUTTONMENU));

	RegisterFunction("OPT", OAPI_KEY_E, &ShuttleFDOMFD::menuCycleCheckoutMonitorStopOption);
	RegisterFunction("THT", OAPI_KEY_I, &ShuttleFDOMFD::menuSetCheckoutMonitorTime);
	RegisterFunction("VAL", OAPI_KEY_M, &ShuttleFDOMFD::menuCycleCheckoutMonitorStopValue);
	RegisterFunction("", OAPI_KEY_D, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_L, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("CLC", OAPI_KEY_C, &ShuttleFDOMFD::CalcCheckoutMonitor);
	RegisterFunction("", OAPI_KEY_T, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetDisplaysPage);


	static const MFDBUTTONMENU mnu19[] =
	{
		{ "Set input", 0, 'S' },
		{ "Previous Item", 0, 'P' },
		{ "Next Item", 0, 'N' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },

		{ "Cycle between inputs and display", 0, 'C' },
		{ "Calculate", 0, 'T' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu19, sizeof(mnu19) / sizeof(MFDBUTTONMENU));

	RegisterFunction("SET", OAPI_KEY_C, &ShuttleFDOMFD::menuSetGroundTargetInputs);
	RegisterFunction("<<", OAPI_KEY_P, &ShuttleFDOMFD::menuCycleMarkerDown);
	RegisterFunction(">>", OAPI_KEY_N, &ShuttleFDOMFD::menuCycleMarkerUp);
	RegisterFunction("", OAPI_KEY_D, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_L, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("PAG", OAPI_KEY_C, &ShuttleFDOMFD::menuCycleSubscreen);
	RegisterFunction("CLC", OAPI_KEY_T, &ShuttleFDOMFD::GroundTargetCalc);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetDisplaysPage);


	static const MFDBUTTONMENU mnu20[] =
	{
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },

		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu20, sizeof(mnu20) / sizeof(MFDBUTTONMENU));

	RegisterFunction("", OAPI_KEY_C, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_P, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_N, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_D, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_L, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("", OAPI_KEY_C, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_T, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetDisplaysPage);


	static const MFDBUTTONMENU mnu21[] =
	{
		{ "DMP Inputs", 0, 'D' },
		{ "DCT Summary", 0, 'P' },
		{ "Deorbit Constraints", 0, 'E' },
		{ "Landing Site Table", 0, 'L' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },

		{ "Deorbit Summary", 0, 'C' },
		{ "Deorbit Digitals", 0, 'T' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu21, sizeof(mnu21) / sizeof(MFDBUTTONMENU));

	RegisterFunction("INP", OAPI_KEY_D, &ShuttleFDOMFD::menuSetDMPInputMenuPage);
	RegisterFunction("DCS", OAPI_KEY_P, &ShuttleFDOMFD::menuSetDCTSummaryPage);
	RegisterFunction("DCT", OAPI_KEY_E, &ShuttleFDOMFD::menuSetDCTPage);
	RegisterFunction("LST", OAPI_KEY_L, &ShuttleFDOMFD::menuSetLandingSiteTablePage);
	RegisterFunction("", OAPI_KEY_N, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("SUM", OAPI_KEY_C, &ShuttleFDOMFD::menuSetDeorbitSummaryPage);
	RegisterFunction("DOD", OAPI_KEY_T, &ShuttleFDOMFD::menuSetDMPSolutionPage);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetMainMenu);


	static const MFDBUTTONMENU mnu22[] =
	{
		{ "Scroll up", 0, 'C' },
		{ "Scroll down", 0, 'P' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },

		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu22, sizeof(mnu22) / sizeof(MFDBUTTONMENU));

	RegisterFunction("UP", OAPI_KEY_C, &ShuttleFDOMFD::menuScrollLSTUp);
	RegisterFunction("DWN", OAPI_KEY_P, &ShuttleFDOMFD::menuScrollLSTDown);
	RegisterFunction("", OAPI_KEY_L, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_D, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_N, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("", OAPI_KEY_C, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_T, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetDMPMenuPage);


	static const MFDBUTTONMENU mnu23[] =
	{
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },

		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu23, sizeof(mnu23) / sizeof(MFDBUTTONMENU));

	RegisterFunction("", OAPI_KEY_C, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_P, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_L, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_D, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_N, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("", OAPI_KEY_C, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_T, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetDMPMenuPage);


	static const MFDBUTTONMENU mnu24[] =
	{
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },

		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu24, sizeof(mnu24) / sizeof(MFDBUTTONMENU));

	RegisterFunction("INP", OAPI_KEY_C, &ShuttleFDOMFD::menuSetDCTInput);
	RegisterFunction("", OAPI_KEY_P, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_L, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_D, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_N, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("COL", OAPI_KEY_C, &ShuttleFDOMFD::menuCycleDisplayedDCTColumn);
	RegisterFunction("", OAPI_KEY_T, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetDMPMenuPage);


	static const MFDBUTTONMENU mnu25[] =
	{
		{ "Scroll up", 0, 'C' },
		{ "Scroll down", 0, 'P' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },

		{ "Deorbit Digitals", 0, 'C' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "", 0, ' ' },
		{ "Back to menu", 0, 'B' },
	};

	RegisterPage(mnu25, sizeof(mnu25) / sizeof(MFDBUTTONMENU));

	RegisterFunction("UP", OAPI_KEY_C, &ShuttleFDOMFD::menuScrollDeorbSummUp);
	RegisterFunction("DWN", OAPI_KEY_P, &ShuttleFDOMFD::menuScrollDeorbSummDown);
	RegisterFunction("", OAPI_KEY_L, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_D, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_N, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_A, &ShuttleFDOMFD::menuVoid);

	RegisterFunction("DOD", OAPI_KEY_C, &ShuttleFDOMFD::menuSetDMPSolutionPage);
	RegisterFunction("", OAPI_KEY_T, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_F, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_G, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("", OAPI_KEY_H, &ShuttleFDOMFD::menuVoid);
	RegisterFunction("BCK", OAPI_KEY_B, &ShuttleFDOMFD::menuSetDMPMenuPage);
}

bool ShuttleFDOMFDButtons::SearchForKeysInOtherPages() const
{
	return false;
}