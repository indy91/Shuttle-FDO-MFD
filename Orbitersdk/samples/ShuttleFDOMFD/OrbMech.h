/****************************************************************************
  This file is part of Shuttle FDO MFD for Orbiter Space Flight Simulator
  Copyright (C) 2019 Niklas Beug

  Shuttle FDO MFD Orbital Mechanics Calculations (Header)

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
#include "fdoutils.h"

namespace OrbMech
{
	//Matrix converting J2000 to M50 (right-handed)
	const MATRIX3 M_J2000_to_M50 = _M(9.999257079515327e-01, 1.218927600080109e-02, 1.132264483832182e-05, -1.117893818888212e-02,
		9.174139277929019e-01, -3.977772195998275e-01, -4.859003868607689e-03, 3.977475413402031e-01, 9.174820343958939e-01);

	const double LAUNCHSITE_LATITUDE[3] = { 28.60833333, 28.627, 34.580847 };
	const double LAUNCHSITE_LONGITUDE[3] = { -80.60416667, -80.621, -120.62595 };

	const double EARTH_RADIUS_EQUATOR = 6378166.0;	// Equatorial radius of Earth used in the FSSR, shape of actual Earth
	const double EARTH_RADIUS_ORBITER = 6.37101e6;	// Radius of the Earth in Orbiter, which still is always spherical
	const double EARTH_RADIUS_GRAV = 6378140.0;		// Radius of Earth used for gravity calculations
	const double mu_Earth = 398600439968871.2;
	const double J2_Earth = 1082.6269e-6;
	const double J3_Earth = -2.51e-6;
	const double J4_Earth = -1.60e-6;
	const double w_Earth = PI2 / 86164.10132;

	const double LBM2KG = 0.45359237;
	const double FPS2MPS = 0.3048;		//Feet to meters
	const double NM2M = 1852.0;			//Nautical miles to meters

	struct SV
	{
		VECTOR3 R = _V(0, 0, 0);
		VECTOR3 V = _V(0, 0, 0);
		double GMT = 0.0;
		double mass = 0.0;
	};

	struct SessionConstants
	{
		SessionConstants()
		{
			M_TEG_TO_M50 = M_TEG_TO_J2000 = _M(1, 0, 0, 0, 1, 0, 0, 0, 1);
			GMTBASE = EDT = GMTLO = launchdateSec = 0.0;
			Year = Month = Day = DayOfYear = Hours = Minutes = 0;
		}
		// MJD (TDB) at midnight GMT before launch, days
		double GMTBASE;
		// Ephemeris Time minus Universal Time, seconds
		double EDT;
		// Rotation matrix from TEG (true-equator and Greenwich meridian of date) to M50, right handed
		MATRIX3 M_TEG_TO_M50;
		// Rotation matrix from TEG (true-equator and Greenwich meridian of date) to J2000 ecliptic, right handed
		MATRIX3 M_TEG_TO_J2000;
		// GMT of liftoff on launch day, seconds
		double GMTLO;
		// Date
		int Year;
		int Month;
		int Day;
		int DayOfYear;
		int Hours;
		int Minutes;
		// Seconds of liftoff
		double launchdateSec;
	};

	struct InvariantElements
	{
		double TIMV = 0.0;
		double a = 0.0;
		double e = 0.0;
		double i = 0.0;
		double g = 0.0;
		double h = 0.0;
		double l = 0.0;
		double l_dot = 0.0;
		double g_dot = 0.0;
		double h_dot = 0.0;
		double CD = 0.0;
		double Area = 0.0;
		double Mass = 0.0;
		std::string VectorName;
	};

	struct OELEMENTS
	{
		double h = 0.0;
		double e = 0.0;
		double i = 0.0;
		double RA = 0.0;
		double w = 0.0;
		double TA = 0.0;
	};

	//Classical elements
	struct CELEMENTS
	{
		//Semi-major axis
		double a = 0.0;
		//Eccentricity
		double e = 0.0;
		//Inclination
		double i = 0.0;
		//Longitude of the ascending node
		double h = 0.0;
		//Argument of pericenter
		double g = 0.0;
		//Mean Anomaly
		double l = 0.0;

		CELEMENTS operator+(const CELEMENTS&) const;
		CELEMENTS operator-(const CELEMENTS&) const;
	};

	struct ITERSTATE
	{
		int s_F = 0;
		double p_H = 0.0;
		double c_I = 0.0;
		double dv = 0.0;
		double dvo = 0.0;
		double err = 0.0;
		double erro = 0.0;
		bool converged = false;
	};

	//Trajectory computations
	void EnckeIntegrator(VECTOR3 R0, VECTOR3 V0, double T0, double dt, VECTOR3 &R1, VECTOR3 &V1);
	void rv_from_r0v0(VECTOR3 R0, VECTOR3 V0, double t, VECTOR3 &R1, VECTOR3 &V1, double mu, double x = 0.0);
	double kepler_U(double dt, double ro, double vro, double a, double mu, double x0);
	void f_and_g(double x, double t, double ro, double a, double &f, double &g, double mu);
	void fDot_and_gDot(double x, double r, double ro, double a, double &fdot, double &gdot, double mu);
	double kepler_E(double e, double M, double error2 = 1.e-8);
	int time_theta(VECTOR3 R1, VECTOR3 V1, double dtheta, double mu, double& dt);
	int time_theta(VECTOR3 R1, VECTOR3 V1, double dtheta, double mu, VECTOR3& R2, VECTOR3& V2, double& dt);
	void f_and_g_ta(VECTOR3 R0, VECTOR3 V0, double dt, double &f, double &g, double mu);
	void fDot_and_gDot_ta(VECTOR3 R0, VECTOR3 V0, double dt, double &fdot, double &gdot, double mu);
	double period(VECTOR3 R, VECTOR3 V, double mu);
	double timetoapo(VECTOR3 R, VECTOR3 V, double mu, int s = 0);
	double timetoperi(VECTOR3 R, VECTOR3 V, double mu, int s = 0);
	double kepler_U_equation(double x, double ro, double vro, double a, double mu);
	void RADUP(VECTOR3 R_W, VECTOR3 V_W, VECTOR3 R_C, double mu, VECTOR3 &R_W1, VECTOR3 &V_W1);
	void ITER(double &c, int &s, double e, double &p, double &x, double &eo, double &xo, double dx0 = 1.0);
	VECTOR3 elegant_lambert(VECTOR3 R1, VECTOR3 V1, VECTOR3 R2, double dt, int N, bool prog, double mu);
	void periapo(VECTOR3 R, VECTOR3 V, double mu, double &apo, double &peri);

	//Analytical sun ephemeris
	VECTOR3 SUN(double MJD);
	VECTOR3 SUN(double GMTBASE, double GMT, const MATRIX3& RM);

	//Analytical moon ephemeris
	VECTOR3 MOON(double MJD);
	VECTOR3 MOON(double GMTBASE, double GMT, const MATRIX3& RM);

	void BrouwerSecularRates(CELEMENTS coe_osc, CELEMENTS coe_mean, double &l_dot, double &g_dot, double &h_dot);
	void poweredflight(VECTOR3 R, VECTOR3 V, double f_T, double v_ex, double m, VECTOR3 V_G, bool nonspherical, VECTOR3 &R_cutoff, VECTOR3 &V_cutoff, double &m_cutoff, double &t_go);
	VECTOR3 gravityroutine(VECTOR3 R, bool nonspherical);
	double GetSemiMajorAxis(VECTOR3 R, VECTOR3 V, double mu);
	double GetMeanMotion(VECTOR3 R, VECTOR3 V, double mu);
	//Apogee and Perigee Radius Magnitude
	void PCHAPE(double R1, double R2, double R3, double U1, double U2, double U3, double &RAP, double RPE);
	//Apogee/Perigee Magnitude Determination
	void ApsidesMagnitudeDetermination(SV sv0, double &r_A, double &r_P);
	void PIFAAP(double a, double e, double i, double f, double u, double r, double R_E, double &r_A, double &r_P);
	SV coast_auto(SV sv0, double dt, bool precision);
	SV coast(SV sv0, double dt);
	SV coast_osc(SV sv0, double dt, double mu);
	int GeneralTrajectoryPropagation(SV sv0, int opt, double param, double DN, bool precision, SV &sv1);
	InvariantElements CalculateInvariantElementsBlock(SV sv, double mu, double Area, bool precision);
	VECTOR3 PROJCT(VECTOR3 U1, VECTOR3 U2, VECTOR3 X);
	double PHSANG(VECTOR3 R, VECTOR3 V, VECTOR3 RD);
	double REVTIM(VECTOR3 R, VECTOR3 V, bool SPERT);
	// Line-of-sight with star
	bool LineOfSight(VECTOR3 R, VECTOR3 u_star, double R_E);

	//Conversions
	OELEMENTS coe_from_sv(VECTOR3 R, VECTOR3 V, double mu);
	void sv_from_coe(OELEMENTS el, double mu, VECTOR3 &R, VECTOR3 &V);
	CELEMENTS CartesianToKeplerian(VECTOR3 R, VECTOR3 V, double mu);
	double ArgLat(VECTOR3 R, VECTOR3 V);
	void KeplerianToCartesian(CELEMENTS coe, double mu, VECTOR3 &R, VECTOR3 &V);
	MATRIX3 GetRotationMatrix(double MJD_TDB, bool earth = true);
	MATRIX3 GetObliquityMatrix(double MJD_TDB, bool earth = true);
	VECTOR3 Polar2Cartesian(double r, double lat, double lng);
	VECTOR3 Polar2CartesianVel(double r, double lat, double lng, double r_dot, double lat_dot, double lng_dot);
	void PICSSC(bool vecinp, VECTOR3& R, VECTOR3& V, double& r, double& v, double& lat, double& lng, double& gamma, double& azi);
	VECTOR3 rhmul(const MATRIX3 &A, const VECTOR3 &b);
	VECTOR3 rhtmul(const MATRIX3 &A, const VECTOR3 &b);
	MATRIX3 MatrixRH_LH(MATRIX3 A);
	void REL_COMP(VECTOR3 R_T_INER, VECTOR3 V_T_INER, VECTOR3 &R_S_INER, VECTOR3 &R_REL);
	void REL_COMP(bool INER_TO_LVC, VECTOR3 R_T_INER, VECTOR3 V_T_INER, VECTOR3 &R_S_INER, VECTOR3 &V_S_INER, VECTOR3 &R_REL, VECTOR3 &V_REL);
	double MJDToDate(double MJD);
	//Rotation matrix from inertial to LVLH
	MATRIX3 LVLH_Matrix(VECTOR3 R, VECTOR3 V);
	//Rotation matrix from inertial to LOS
	MATRIX3 LOS_Matrix(VECTOR3 R_A, VECTOR3 V_A, VECTOR3 R_P, VECTOR3 V_P);
	int Date2JD(int Y, int M, int D);
	//Convert date to MJD
	double Date2MJD(int Y, int D, int H, int M, double S);
	void mjd2date(double mjd, int &year, int &month, int &day, int &hour, int &minute, double &second);
	void mjd2ydoy(double mjd, int &Y, int &D, int &H, int &M, double &S);
	double jd2mjd(double jd);
	double mjd2jd(double mjd);
	void jd2date(double jd, int &year, int &month, int &day);
	void days2hms(double days, int &hour, int &minute, double &second);
	int dayofyear(int year, int month, int day);
	bool isleapyear(int a);
	int GetEphemerisDT(double GMTBASE, double& EDT);
	CELEMENTS BrouwerMeanLongToOsculatingElements(CELEMENTS mean);
	CELEMENTS CartesianToBrouwerMeanLong(VECTOR3 R, VECTOR3 V, double mu);
	CELEMENTS OsculatingToBrouwerMeanLong(CELEMENTS osc, double mu);
	double MeanToTrueAnomaly(double meanAnom, double eccdp, double error2 = 1e-12);
	double TrueToMeanAnomaly(double ta, double eccdp);
	double TrueToEccentricAnomaly(double ta, double ecc);
	void latlong_from_r(VECTOR3 R, double &lat, double &lng);
	VECTOR3 r_from_latlong(double lat, double lng);
	VECTOR3 r_from_latlong(double lat, double lng, double r);
	MATRIX3 TEG_to_EF_Matrix(double w_E, double gmt);

	// ATTITUDE CALCULATIONS
	// Direction cosine matrix (body to inertial) given  angle-of-attack, sidelip and bank angle
	MATRIX3 MM304AttitudeMatrix(VECTOR3 R, VECTOR3 V, double aoa, double beta, double bank);
	// Rotation matrix from wind to body coordinate system using angle-of-attack and sideslip angles (wind -> body)
	MATRIX3 WindToBodyMatrix(double aoa, double beta);
	// Rotation matrix from wind to inertial coordinate system given position, velocity and bank angle
	MATRIX3 WindToInertialMatrix(VECTOR3 R, VECTOR3 V, double bank);

	// Attitude from inertial-to-body matrix
	VECTOR3 MatrixToPYRAngles(const MATRIX3& M_XXX_BY);
	// LVLH attitude
	VECTOR3 LVLHAttitude(const VECTOR3& R, const VECTOR3& V, const MATRIX3& M_BY_I);
	// Burn attitude as calculated by the Shuttle computer
	MATRIX3 BurnAttitude(const VECTOR3& RORB, const VECTOR3& VORB, double TV_ROLL, const VECTOR3& VEC_M50, const VECTOR3& VEC_BOD);
	// Calculates the OMS trim gimbal angles as a function of the Shuttle CG (in inches), either parellel or through the CG
	void OMSTVC(VECTOR3 CG, bool parallel, double& P, double& LY, double& RY);
	// Burn direction in body coordinates
	void ShuttleBodyBurnDirection(FDODefs::THRUSTERS thrusters, VECTOR3 CG, VECTOR3& u_A, double& P, double& LY, double& RY);

	//Math
	double stumpS(double z);
	double stumpC(double z);
	double power(double b, double e);
	template <typename T> int sign(T val);
	double cot(double a);
	double sec(double a);
	double acos2(double _X);
	double asin2(double _X);
	double fraction_an(int n);
	double fraction_ad(int n);
	double fraction_a(int n, double x);
	double fraction_b(int n, double x);
	double fraction_delta(int n, double x);
	double fraction_u(int n, double x);
	double fraction_pq(double x);
	double fraction_xi(double x);
	double calculateDifferenceBetweenAngles(double firstAngle, double secondAngle);
	double normalize_angle(const double value, const double start, const double end);
	MATRIX3 tmat(MATRIX3 a);

	//Output formatting
	void SS2HHMMSS(double val, double& hh, double& mm, double& ss);
	void GMT2String(char* buf, double GMT, int Day);
	void GMT2String2(char* buf, double GMT, int Day);
	void MET2String(char* buf, double MET);
	void MET2String2(char* buf, double MET);

	class CoastIntegrator
	{
	public:
		CoastIntegrator(VECTOR3 R0, VECTOR3 V0, double T0, double dt);
		~CoastIntegrator();
		bool iteration();

		VECTOR3 R2, V2;
	private:
		VECTOR3 f(VECTOR3 alpha, VECTOR3 R, VECTOR3 a_d) const;
		double fq(double q) const;
		VECTOR3 adfunc(VECTOR3 R) const;

		double R_E, mu;
		double K, dt_lim;
		double JCoeff[3];
		VECTOR3 R00, V00, R0, V0, R_CON, V_CON;
		double t_0, t, tau, t_F, x;
		VECTOR3 delta, nu;
		double rect1, rect2;
		VECTOR3 U_Z;
	};

	// Class for solving Kepler's problem with eccentric anomaly (beta) instead of time
	class KeplerBeta
	{
	public:
		KeplerBeta();

		void Init(const VECTOR3& R0, const VECTOR3& V0, double sqrt_mu);
		void Update(double beta, VECTOR3& R1, VECTOR3& V1, double& dt);
	protected:
		// Stored variables
		VECTOR3 R0, V0;
		double r0, alpha, sqrt_alpha, sigma, sqrt_mu;
		// Temporary variables
		double w, z, u, U0, U1, U2, r;
	};

	class PinesGravity
	{
	public:
		PinesGravity();
		VECTOR3 Calc(const MATRIX3& Rot, const VECTOR3& RSTATE, const double& MU, const double& R_E, const int& GMO, const int& GMD, const double* ZONAL, const double* CCOEF, const double* SCOEF);
	protected:
		VECTOR3 G_VEC, UR, R_EF;
		double R_INV, R0_ZERO, R0_N, F1, F2, F3, F4, DNM, MAT_A[8][2], ZETA_REAL[8], ZETA_IMAG[8], AUXILIARY;
		int I, J, L, N, N1;
	};

	struct CoastIntegratorNewInputs
	{
		CoastIntegratorNewInputs();

		VECTOR3 R0;
		VECTOR3 V0;
		double GMT0;
		// Minimum DT of integration
		double dt_min;
		// Maximum DT of integration
		double dt_max;
		// Step size control multiplier
		double HMULT;
		// K-Factor
		double KFactor;
		// Drag indicator
		bool DRAG;
		// Integration termination indicator (0 = Time, 1 = Radius, 2 = Altitude, 3 = flight-path angle, 4 = ascending node, 5 = longitude, 6 = latitude)
		int IntegTermInd;
		// Desired ending condition
		double STOPVA;
		// Gravity model. Maximum 7x7
		int GMD, GMO;
		// Constants
		OrbMech::SessionConstants* sescnst;
	};

	struct CoastIntegratorNewOutputs
	{
		VECTOR3 R1;
		VECTOR3 V1;
		double GMT1;
		int ISTOPS;
		int IERROR;
	};

	// Elliptical only, Encke-Beta, Nystrom, 7x7 gravity model, Sun+Moon gravity, TEG coordinate system
	class CoastIntegratorNew
	{
	public:
		CoastIntegratorNew();

		void CALC(const CoastIntegratorNewInputs& in, CoastIntegratorNewOutputs& out);
	protected:
		// Initialization function
		void Init(const CoastIntegratorNewInputs& in);

		// EDITOR
		void IntegrationTerminationControlRoutine();

		// INTEGRATION
		// Given H, update Y and YP
		void Step();
		void NystromLear();

		// ACCELERATIONS
		// Calculates YPP
		void EffectiveForcesRoutine();
		// Calculates RSTATE, VSTATE
		void UpdateState();
		// Given RSTATE, VSTATE, TIME, calculate disturbing acceleration A_D
		void AccelerationRoutine();
		// Given Y, YP, RSTATE, VSTATE, RTB, RDTB and A_D calculate YPP
		void CalculateSecondDerivative();
		VECTOR3 GeopotentialRoutine();
		VECTOR3 MoonAcceleration();
		VECTOR3 SunAcceleration();
		VECTOR3 DragAcceleration();
		void UpdateEphemerides();
		void Rectification();

		// UTILITIES
		// Encke function
		double fq(double q) const;

		KeplerBeta kepler;
		PinesGravity pines;

		// Integration step length. Beta step (Encke-Beta)
		double H;
		// Independent variable, beta since rectification
		double T;
		// Position deviation vector (Encke), dependent variable
		VECTOR3 Y;
		// Velocity deviation vector (Encke), first derivative
		VECTOR3 YP;
		// Pperturbed acceleration (Encke), second derivative
		VECTOR3 YPP;

		// STATE
		// Current position and velocity vector
		VECTOR3 RSTATE, VSTATE;
		// Time of initial state vector
		double TSTART;
		// Actual time associated with state
		double TIME;
		// Latest conic state vector propagated from R0, V0 (Encke)
		VECTOR3 RTB, RDTB;
		//Time of last rectification relative to TSTART (Encke)
		double TRECT;

		// INTERNAL
		// true = stop integration, false = continue
		bool IEND;
		// Encke Q
		double Q;
		// Length of RTB (Encke)
		double RTBMAG;
		// Sigma(?) of RTB, RDTB (Encke)
		double SIGMAC;
		// Time since rectification (Encke)
		double DELT;
		// Disturbing acceleration (without central body gravity)
		VECTOR3 A_D;
		// Runge-Kutta step
		double HRK;
		double HP, HD2, H2D2, H2D8, HD6;
		// Bounding flag. 0 = 1st pass, -1 = Not bounded, not first pass, 1 = Bounded
		int INITE;
		// true = parameters initialized. Reset for rectification or reference switch
		bool INITF;
		// Stored time of last EffectiveForcesRoutine initialization
		double TS;
		// Integration stop indicator (0 = Time, 1 = Radius, 2 = Altitude, 3 = flight-path angle, 4 = ascending node, 5 = longitude, 6 = latitude)
		int ISTOPS;
		// Function variable
		double FUNCT;
		// Difference between current and desired values
		double PNEW, POLD, GOLD;

		// DERIVED VARIABLES
		// Rotation from inertial to Earth-fixed coordinates
		MATRIX3 Rot;
		// Earth to Sun vector
		VECTOR3 R_ES;
		// Earth to Moon vector
		VECTOR3 R_EM;

		// INPUTS
		CoastIntegratorNewInputs inp;

		// CONSTANTS
		double MU, SQRT_MU, R_E, ZONAL[7], CCOEF[27], SCOEF[27];
		const double mu_Moon = 0.4902778e13;
		const double mu_Sun = 0.13271244e21;
		// Rectification thresholds
		const double EPSQR = 0.0001;
		const double EPSQV = 0.0001;
	};
}