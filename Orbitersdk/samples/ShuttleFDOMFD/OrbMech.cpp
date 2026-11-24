/****************************************************************************
  This file is part of Shuttle FDO MFD for Orbiter Space Flight Simulator
  Copyright (C) 2019 Niklas Beug

  Shuttle FDO MFD Orbital Mechanics Calculations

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
#include "OrbMech.h"

namespace OrbMech
{
	double power(double b, double e)
	{
		double res;

		res = 0;
		if (b < 0 && e != ceil(e)) {
			res = -pow(-b, e);
		}
		else {
			res = pow(b, e);
		}
		return res;
	}

	double cot(double a)
	{
		return cos(a) / sin(a);
	}

	double sec(double a)
	{
		return 1.0 / cos(a);
	}

	double acos2(double _X)
	{
		return acos(min(1.0, max(-1.0, _X)));
	}

	double asin2(double _X)
	{
		return asin(min(1.0, max(-1.0, _X)));
	}

	double stumpS(double z)
	{
		double s;

		s = 0;
		if (z > 0) {
			s = (sqrt(z) - sin(sqrt(z))) / OrbMech::power(sqrt(z), 3);
		}
		else if (z < 0) {
			s = (sinh(sqrt(-z)) - sqrt(-z)) / OrbMech::power(sqrt(-z), 3);
		}
		else {
			s = 1.0 / 6.0;
		}
		return s;
	}

	double stumpC(double z)
	{
		double c;
		c = 0;
		if (z > 0) {
			c = (1.0 - cos(sqrt(z))) / z;
		}
		else if (z < 0) {
			c = (cosh(sqrt(-z)) - 1.0) / (-z);
		}
		else {
			c = 0.5;
		}
		return c;
	}

	double fraction_an(int n)
	{
		if (n == 0)
		{
			return 4.0;
		}
		else
		{
			return fraction_an(n - 1) + (2.0*n + 1.0);
		}
	}

	double fraction_ad(int n)
	{
		if (n == 0)
		{
			return 15.0;
		}
		else
		{
			return fraction_ad(n - 1) + 4.0*(2.0*n + 1.0);
		}
	}

	double fraction_a(int n, double x)
	{
		if (n == 0)
		{
			return 1.0 / 5.0;
		}
		else
		{
			return -fraction_an(n) / fraction_ad(n)*x;
		}
	}

	double fraction_b(int n, double x)
	{
		return 1.0;
	}

	double fraction_delta(int n, double x)
	{
		if (n == 0)
		{
			return 1.0;
		}
		else
		{
			return 1.0 / (1.0 - fraction_a(n, x)*fraction_delta(n - 1, x));
		}
	}

	double fraction_u(int n, double x)
	{
		if (n == 0)
		{
			return 1.0 / 5.0;
		}
		else
		{
			return fraction_u(n - 1, x)*(fraction_delta(n, x) - 1.0);
		}
	}

	double fraction_pq(double x)
	{
		int n = 0;
		double u = 100.0;
		double pq = 0.0;

		while (abs(u) > 1e-9)
		{
			u = fraction_u(n, x);
			pq += u;
			n++;
		}
		return pq;
	}

	double fraction_xi(double x)
	{
		double eta, xi_eta, xi_x;

		eta = (sqrt(1.0 + x) - 1.0) / (sqrt(1.0 + x) + 1.0);
		xi_eta = fraction_pq(eta);
		xi_x = 1.0 / (8.0*(sqrt(1.0 + x) + 1.0))*(3.0 + xi_eta / (1.0 + eta * xi_eta));
		return xi_x;
	}

	MATRIX3 GetRotationMatrix(double MJD_TDB, bool earth)
	{
		double t0, T_p, L_0, e_rel, phi_0, T_s, e_ref, L_ref, L_rel, phi;
		MATRIX3 Rot1, Rot2, R_ref, Rot3, Rot4, R_rel, R_rot, R, Rot;

		if (earth)
		{
			t0 = 51544.5;								//LAN_MJD, MJD of the LAN in the "beginning"
			T_p = -9413040.4;							//Precession Period
			L_0 = 0.0;									//LAN in the "beginning"
			e_rel = 0.4090928023;						//Obliquity / axial tilt of the Earth in radians
			phi_0 = 4.88948754;							//Sidereal Rotational Offset
			T_s = 86164.10132 / 24.0 / 60.0 / 60.0;	//Sidereal Rotational Period
			e_ref = 0;									//Precession Obliquity
			L_ref = 0;									//Precession LAN
		}
		else
		{
			t0 = 51544.5;							//LAN_MJD, MJD of the LAN in the "beginning"
			T_p = -6793.219721;						//Precession Period
			L_0 = 1.71817749;						//LAN in the "beginning"
			e_rel = 0.02692416821;					//Obliquity / axial tilt of the Moon in radians
			phi_0 = 4.769465382;					//Sidereal Rotational Offset
			T_s = 2360588.15 / 24.0 / 60.0 / 60.0;	//Sidereal Rotational Period
			e_ref = 7.259562816e-005;				//Precession Obliquity
			L_ref = 0.4643456618;					//Precession LAN
		}

		Rot1 = _M(cos(L_ref), 0, -sin(L_ref), 0, 1, 0, sin(L_ref), 0, cos(L_ref));
		Rot2 = _M(1, 0, 0, 0, cos(e_ref), -sin(e_ref), 0, sin(e_ref), cos(e_ref));
		R_ref = mul(Rot1, Rot2);
		L_rel = L_0 + PI2 * (MJD_TDB - t0) / T_p;
		Rot3 = _M(cos(L_rel), 0, -sin(L_rel), 0, 1, 0, sin(L_rel), 0, cos(L_rel));
		Rot4 = _M(1, 0, 0, 0, cos(e_rel), -sin(e_rel), 0, sin(e_rel), cos(e_rel));
		R_rel = mul(Rot3, Rot4);
		phi = phi_0 + PI2 * (MJD_TDB - t0) / T_s + (L_0 - L_rel)*cos(e_rel);
		R_rot = _M(cos(phi), 0, -sin(phi), 0, 1, 0, sin(phi), 0, cos(phi));
		Rot = mul(R_rel, R_rot);
		R = mul(R_ref, Rot);
		return R;
	}

	MATRIX3 GetObliquityMatrix(double MJD_TDB, bool earth)
	{
		double t0, T_p, L_0, e_rel, phi_0, T_s, e_ref, L_ref, L_rel, phi, e_ecl, L_ecl;
		MATRIX3 Rot1, Rot2, Rot3, Rot4, Rot5, Rot6, R_ref, R_rel, R_rot, Rot;
		VECTOR3 s;

		if (earth)
		{
			t0 = 51544.5;								//LAN_MJD, MJD of the LAN in the "beginning"
			T_p = -9413040.4;							//Precession Period
			L_0 = 0.0;									//LAN in the "beginning"
			e_rel = 0.4090928023;						//Obliquity / axial tilt of the Earth in radians
			phi_0 = 4.88948754;							//Sidereal Rotational Offset
			T_s = 86164.10132 / 24.0 / 60.0 / 60.0;	//Sidereal Rotational Period
			e_ref = 0;									//Precession Obliquity
			L_ref = 0;									//Precession LAN
		}
		else
		{
			t0 = 51544.5;							//LAN_MJD, MJD of the LAN in the "beginning"
			T_p = -6793.219721;						//Precession Period
			L_0 = 1.71817749;						//LAN in the "beginning"
			e_rel = 0.02692416821;					//Obliquity / axial tilt of the Moon in radians
			phi_0 = 4.769465382;					//Sidereal Rotational Offset
			T_s = 2360588.15 / 24.0 / 60.0 / 60.0;	//Sidereal Rotational Period
			e_ref = 7.259562816e-005;				//Precession Obliquity
			L_ref = 0.4643456618;					//Precession LAN
		}

		L_rel = L_0 + PI2 * (MJD_TDB - t0) / T_p;
		Rot1 = _M(cos(L_ref), 0.0, -sin(L_ref), 0.0, 1.0, 0.0, sin(L_ref), 0.0, cos(L_ref));
		Rot2 = _M(1.0, 0.0, 0.0, 0.0, cos(e_ref), -sin(e_ref), 0.0, sin(e_ref), cos(e_ref));
		R_ref = mul(Rot1, Rot2);
		Rot3 = _M(cos(L_rel), 0.0, -sin(L_rel), 0.0, 1.0, 0.0, sin(L_rel), 0.0, cos(L_rel));
		Rot4 = _M(1.0, 0.0, 0.0, 0.0, cos(e_rel), -sin(e_rel), 0.0, sin(e_rel), cos(e_rel));
		R_rel = mul(Rot3, Rot4);
		phi = phi_0 + PI2 * (MJD_TDB - t0) / T_s + (L_0 - L_rel)*cos(e_rel);
		R_rot = _M(cos(phi), 0.0, -sin(phi), 0.0, 1.0, 0.0, sin(phi), 0.0, cos(phi));
		Rot = mul(R_ref, mul(R_rel, R_rot));
		s = mul(Rot, _V(0.0, 1.0, 0.0));
		e_ecl = acos(s.y);
		L_ecl = atan(-s.x / s.z);
		Rot5 = _M(cos(L_ecl), 0.0, -sin(L_ecl), 0.0, 1.0, 0.0, sin(L_ecl), 0.0, cos(L_ecl));
		Rot6 = _M(1.0, 0.0, 0.0, 0.0, cos(e_ecl), -sin(e_ecl), 0.0, sin(e_ecl), cos(e_ecl));
		return mul(Rot5, Rot6);
	}

	VECTOR3 Polar2Cartesian(double r, double lat, double lng)
	{
		return _V(r*cos(lat)*cos(lng), r*cos(lat)*sin(lng), r*sin(lat));
	}

	VECTOR3 Polar2CartesianVel(double r, double lat, double lng, double r_dot, double lat_dot, double lng_dot)
	{
		return _V(r_dot*cos(lat)*cos(lng) - lat_dot * r*sin(lat)*cos(lng) - r * lng_dot*cos(lat)*sin(lng), r_dot*cos(lat)*sin(lng) - r * lat_dot*sin(lat)*sin(lng) + r * lng_dot*cos(lat)*cos(lng), r_dot*sin(lat) + r * lat_dot*cos(lat));
	}

	void PICSSC(bool vecinp, VECTOR3& R, VECTOR3& V, double& r, double& v, double& lat, double& lng, double& gamma, double& azi)
	{
		// gamma definition: -90 degrees < gamma < 90 degrees
		if (vecinp)
		{
			r = length(R);
			lat = asin(R.z / r);
			lng = atan2(R.y, R.x);
			if (lng < 0)
			{
				lng += PI2;
			}
			VECTOR3 TEMP = mul(_M(cos(lng) * cos(lat), sin(lng) * cos(lat), sin(lat), -sin(lng), cos(lng), 0, -sin(lat) * cos(lng), -sin(lat) * sin(lng), cos(lat)), V);
			v = length(TEMP);
			gamma = asin(TEMP.x / v);
			azi = atan2(TEMP.y, TEMP.z);
			if (azi < 0)
			{
				azi += PI2;
			}
		}
		else
		{
			R = _V(cos(lat) * cos(lng), cos(lat) * sin(lng), sin(lat)) * r;
			V = mul(_M(cos(lat) * cos(lng), -sin(lng), -sin(lat) * cos(lng), cos(lat) * sin(lng), cos(lng), -sin(lat) * sin(lng), sin(lat), 0, cos(lat)), _V(sin(gamma), cos(gamma) * sin(azi), cos(gamma) * cos(azi)) * v);
		}
	}

	template <typename T> int sign(T val) {
		return (T(0) < val) - (val < T(0));
	}

	VECTOR3 rhmul(const MATRIX3 &A, const VECTOR3 &b)	//For the left handed Orbiter matrizes, A is left handed, b is right handed, result is right handed
	{
		return _V(
			A.m11*b.x + A.m12*b.z + A.m13*b.y,
			A.m31*b.x + A.m32*b.z + A.m33*b.y,
			A.m21*b.x + A.m22*b.z + A.m23*b.y);
	}

	VECTOR3 rhtmul(const MATRIX3 &A, const VECTOR3 &b)
	{
		return _V(
			A.m11*b.x + A.m21*b.z + A.m31*b.y,
			A.m13*b.x + A.m23*b.z + A.m33*b.y,
			A.m12*b.x + A.m22*b.z + A.m32*b.y);
	}

	MATRIX3 MatrixRH_LH(MATRIX3 A)
	{
		return _M(A.m11, A.m13, A.m12, A.m31, A.m33, A.m32, A.m21, A.m23, A.m22);
	}

	void rv_from_r0v0(VECTOR3 R0, VECTOR3 V0, double t, VECTOR3 &R1, VECTOR3 &V1, double mu, double x)	//computes the state vector (R,V) from the initial state vector (R0,V0) and the elapsed time
	{
		double r0, v0, vr0, alpha, f, g, fdot, gdot, r, xx, paratol, x0;

		//If absolute value of alpha is smaller than paratol, then the parabolic initial guess is used
		paratol = 0.00000001;

		r0 = length(R0);
		v0 = length(V0);
		vr0 = dotp(R0, V0) / r0;
		alpha = 2.0 / r0 - v0 * v0 / mu;

		//Initial guess supplied by the calling function
		if (x != 0.0)
		{
			x0 = x;
		}
		//Calculate initial guess
		else
		{
			//Initial guess for elliptical and hyperbolic orbits (and nonsensical orbits)
			if (abs(alpha) > paratol || v0 == 0.0)
			{
				x0 = sqrt(mu)*abs(alpha)*t;
			}
			//Initial guess for (near) parabolic orbits
			else
			{
				VECTOR3 H = crossp(R0, V0);
				double hmag = length(H);
				double p = hmag * hmag / mu;
				double s = 0.5  * (PI05 - atan(3.0 *sqrt(mu / (p*p*p))* t));
				double w = atan(power(tan(s), 1.0 / 3.0));
				x0 = sqrt(p) * (2.0 *cot(2.0 *w));
			}
		}

		xx = kepler_U(t, r0, vr0, alpha, mu, x0);
		f_and_g(xx, t, r0, alpha, f, g, mu);
		R1 = R0 * f + V0 * g;
		r = length(R1);
		fDot_and_gDot(xx, r, r0, alpha, fdot, gdot, mu);
		V1 = R0 * fdot + V0 * gdot;
	}

	double kepler_U(double dt, double ro, double vro, double a, double mu, double x0) //This function uses Newton's method to solve the universal Kepler equation for the universal anomaly.
	{
		double error2, ratio, C, S, F, dFdx, x;
		int n, nMax;

		error2 = 1e-8;
		nMax = 1000;
		n = 0;
		ratio = 1;
		C = 0;
		S = 0;
		F = 0;
		dFdx = 0;
		x = x0;
		while ((abs(ratio) > error2) && (n <= nMax)) {
			n = n + 1;
			C = stumpC(a*x*x);
			S = stumpS(a*x*x);
			F = ro * vro / sqrt(mu)*x*x*C + (1.0 - a * ro)*OrbMech::power(x, 3.0)*S + ro * x - sqrt(mu)*dt;
			dFdx = ro * vro / sqrt(mu)*x*(1.0 - a * x*x*S) + (1.0 - a * ro)*x*x*C + ro;
			ratio = F / dFdx;
			x = x - ratio;
		}
		return x;
	}

	double kepler_E(double e, double M, double error2)
	{
		double ratio, E;
		//{
		//	This function uses Newton's method to solve Kepler's
		//		equation E - e*sin(E) = M for the eccentric anomaly,
		//		given the eccentricity and the mean anomaly.
		//		E - eccentric anomaly(radians)
		//		e - eccentricity, passed from the calling program
		//		M - mean anomaly(radians), passed from the calling program
		//}
		// ----------------------------------------------

		ratio = 1.0;

		if (M < PI)
		{
			E = M + e / 2.0;
		}
		else
		{
			E = M - e / 2.0;
		}

		while (abs(ratio) > error2)
		{
			ratio = (E - e * sin(E) - M) / (1.0 - e * cos(E));
			E = E - ratio;
		}
		return E;
	} //kepler_E

	double MeanToTrueAnomaly(double meanAnom, double eccdp, double error2)
	{
		double ta;

		double E = kepler_E(eccdp, meanAnom, error2);
		if (E < 0.0)
			E = E + PI2;
		double c = abs(E - PI);
		if (c >= 1.0e-8)
		{
			ta = 2.0 * atan(sqrt((1.0 + eccdp) / (1.0 - eccdp))*tan(E / 2.0));
		}
		else
		{
			ta = E;
		}

		if (ta < 0)
			ta += PI2;

		return ta;
	}

	double TrueToMeanAnomaly(double ta, double eccdp)
	{
		double ma = 0.0;
		double E = TrueToEccentricAnomaly(ta, eccdp);
		ma = E - eccdp * sin(E);
		if (ma < 0.0)
			ma = ma + PI2;
		return ma;
	}

	double TrueToEccentricAnomaly(double ta, double ecc)
	{
		double ea;
		double cosTa = cos(ta);
		double eccCosTa = ecc * cosTa;
		double sinEa = (sqrt(1.0 - ecc * ecc)*sin(ta)) / (1.0 + eccCosTa);
		double cosEa = (ecc + cosTa) / (1.0 + eccCosTa);
		ea = atan2(sinEa, cosEa);

		if (ea < 0.0)
			ea = ea + PI2;

		return ea;
	}

	void latlong_from_r(VECTOR3 R, double &lat, double &lng)
	{
		VECTOR3 u;

		u = unit(R);
		lat = atan2(u.z, sqrt(u.x*u.x + u.y*u.y));
		lng = atan2(u.y, u.x);
	}

	VECTOR3 r_from_latlong(double lat, double lng)
	{
		return unit(_V(cos(lng) * cos(lat), sin(lng) * cos(lat), sin(lat)));
	}

	VECTOR3 r_from_latlong(double lat, double lng, double r)
	{
		return r_from_latlong(lat, lng) * r;
	}

	MATRIX3 TEG_to_EF_Matrix(double w_E, double gmt)
	{
		double CL, SL;

		CL = cos(gmt * w_E);
		SL = sin(gmt * w_E);

		return _M(CL, SL, 0.0, -SL, CL, 0.0, 0.0, 0.0, 1.0);
	}

	MATRIX3 MM304AttitudeMatrix(VECTOR3 R, VECTOR3 V, double aoa, double beta, double bank)
	{
		// INPUTS
		// R: Inertial position vector
		// V: Inertial velocity vector
		// aoa: Angle-of-attack, rad
		// beta: sideslip angle, rad
		// bank: bank angle, rad

		MATRIX3 M_WB, M_WI, M_BI;
		VECTOR3 V_R;

		// Calculate wind to body matrix
		M_WB = WindToBodyMatrix(aoa, beta);

		// Calculate Earth-relative velocity vector
		V_R = V - crossp(_V(0, 0, 1), R) * w_Earth;

		// Calculate window to inertial matrix
		M_WI = WindToInertialMatrix(R, V_R, bank);

		// Calculate body to inertial matrix
		M_BI = mul(M_WI, tmat(M_WB));

		return M_BI;
	}

	MATRIX3 WindToBodyMatrix(double aoa, double beta)
	{
		MATRIX3 M_WB;
		double CA, SA, CB, SB;

		CA = cos(aoa);
		SA = sin(aoa);
		CB = cos(beta);
		SB = sin(beta);

		M_WB = _M(CA * CB, -CA * SB, -SA, SB, CB, 0.0, SA * CB, -SA * SB, CA);

		return M_WB;
	}

	MATRIX3 WindToInertialMatrix(VECTOR3 R, VECTOR3 V_R, double bank)
	{
		MATRIX3 M_Bank;
		VECTOR3 X_W, Y_W, Z_W;
		double CP, SP;

		X_W = unit(V_R);
		Y_W = unit(crossp(V_R, R));
		Z_W = unit(crossp(X_W, Y_W));

		CP = cos(bank);
		SP = sin(bank);

		M_Bank = _M(1.0, 0.0, 0.0, 0.0, CP, -SP, 0.0, SP, CP);

		return mul(_M(X_W.x, Y_W.x, Z_W.x, X_W.y, Y_W.y, Z_W.y, X_W.z, Y_W.z, Z_W.z), M_Bank);
	}

	VECTOR3 MatrixToPYRAngles(const MATRIX3& M_XXX_BY)
	{
		// INPUTS:
		// M_XXX_BY: Matrix from X coordinate system to body
		// OUTPUTS:
		// Att: Attitude (output is RPY in Pitch, Yaw, Roll extraction sequence), radians

		VECTOR3 Att;

		Att.x = atan2(-M_XXX_BY.m32, M_XXX_BY.m22);
		Att.y = atan2(-M_XXX_BY.m13, M_XXX_BY.m11);
		Att.z = asin(M_XXX_BY.m12);

		if (Att.x < 0.0) Att.x += PI2;
		if (Att.y < 0.0) Att.y += PI2;
		if (Att.z < 0.0) Att.z += PI2;

		return Att;
	}

	VECTOR3 LVLHAttitude(const VECTOR3& R, const VECTOR3& V, const MATRIX3& M_BY_I)
	{
		MATRIX3 M_I_LVLH, M_B_LVLH;

		M_I_LVLH = OrbMech::LVLH_Matrix(R, V);
		M_B_LVLH = mul(M_I_LVLH, M_BY_I);
		return OrbMech::MatrixToPYRAngles(OrbMech::tmat(M_B_LVLH));
	}

	MATRIX3 BurnAttitude(const VECTOR3& RORB, const VECTOR3& VORB, double TV_ROLL, const VECTOR3 &VEC_M50, const VECTOR3 &VEC_BOD)
	{
		// INPUTS
		// RORB: Position vector
		// VORB: Velocity vector
		// TV_ROLL: Roll angle
		// VEC_M50: Pointing direction in inertial coordinates
		// VEC_BOD: Pointing direction in body coordinates
		// OUTPUTS
		// return value: inertial to body matrix

		MATRIX3 MTP;
		VECTOR3 ROLL_REF, YN, YT, vec_A, vec_B;
		double CBETA;

		const double CBETA_EPS = 9.998480e-01;

		ROLL_REF = unit(RORB);

		CBETA = dotp(ROLL_REF, VEC_M50);
		if (abs(CBETA) > CBETA_EPS) ROLL_REF = -VORB * sign(CBETA);
		
		YN = unit(_V(VEC_BOD.z, 0.0, -VEC_BOD.x));
		YT = unit(crossp(VEC_M50, ROLL_REF)) * sin(TV_ROLL) - crossp(VEC_M50, unit(crossp(VEC_M50, ROLL_REF))) * cos(TV_ROLL);
		vec_A = crossp(VEC_BOD, YN);
		vec_B = crossp(VEC_M50, YT);

		MTP = _M(VEC_BOD.x, VEC_BOD.y, VEC_BOD.z, vec_A.x, vec_A.y, vec_A.z, -YN.x, -YN.y, -YN.z);
		MTP = mul(OrbMech::tmat(MTP), _M(VEC_M50.x, VEC_M50.y, VEC_M50.z, vec_B.x, vec_B.y, vec_B.z, -YT.x, -YT.y, -YT.z));

		return MTP;
	}

	void OMSTVC(VECTOR3 CG, bool parallel, double& P, double& LY, double& RY)
	{
		// INPUTS
		// CG: CG location, inches
		// parallel: false = through CG, true = if both OMS engines are used, have them parallel

		const double PITCH_BIAS = 15.82 * RAD;
		const double YAW_BIAS = 6.5 * RAD;

		double A, B, C, D, R1;

		A = 1518.0 - CG.x;
		B = CG.y - 88.0;
		C = 492.0 - CG.z;
		D = CG.y + 88.0;
		R1 = sqrt(A * A + C * C);

		if (parallel == false)
		{
			P = PITCH_BIAS - atan2(C, A);
			LY = -YAW_BIAS + atan2(D, R1);
			RY = YAW_BIAS + atan2(B, R1);
		}
		else
		{
			P = PITCH_BIAS - atan2(C, A);
			LY = -5.7 * RAD + atan2(CG.y, R1);
			RY = 5.7 * RAD + atan2(CG.y, R1);
		}
	}

	void ShuttleBodyBurnDirection(FDODefs::THRUSTERS thrusters, VECTOR3 CG, VECTOR3& u_A, double& P, double& LY, double& RY)
	{
		double p_T, y_T;

		const double PITCH_BIAS = 15.82 * RAD;
		const double YAW_BIAS = 6.5 * RAD;

		if (thrusters == FDODefs::THRUSTERS::OBP)
		{
			// 2 OMS
			OrbMech::OMSTVC(CG, true, P, LY, RY);

			p_T = P - PITCH_BIAS;
			y_T = 0.0;
		}
		else if (thrusters == FDODefs::THRUSTERS::OL || thrusters == FDODefs::THRUSTERS::OR)
		{
			// 1 OMS
			OrbMech::OMSTVC(CG, false, P, LY, RY);

			if (thrusters == FDODefs::THRUSTERS::OL)
			{
				p_T = P - PITCH_BIAS;
				y_T = LY + YAW_BIAS;
			}
			else
			{
				p_T = P - PITCH_BIAS;
				y_T = RY - YAW_BIAS;
			}
		}
		else
		{
			// RCS
			p_T = -10.0 * RAD;
			y_T = 0.0;
		}

		u_A = _V(cos(y_T) * cos(p_T), sin(y_T), -cos(y_T) * sin(p_T));
	}

	void f_and_g(double x, double t, double ro, double a, double &f, double &g, double mu)	//calculates the Lagrange f and g coefficients
	{
		double z;

		z = a * x*x;
		f = 1.0 - x * x / ro * stumpC(z);
		g = t - 1.0 / sqrt(mu)*OrbMech::power(x, 3)*stumpS(z);
	}

	void fDot_and_gDot(double x, double r, double ro, double a, double &fdot, double &gdot, double mu)	//calculates the time derivatives of the Lagrange f and g coefficients
	{
		double z;
		z = a * x*x;
		fdot = sqrt(mu) / r / ro * (z*stumpS(z) - 1.0)*x;
		gdot = 1.0 - x * x / r * stumpC(z);
	}

	int time_theta(VECTOR3 R1, VECTOR3 V1, double dtheta, double mu, double& dt)
	{
		//Wrapper function in case the output state vector isn't needed
		VECTOR3 R2, V2;

		return time_theta(R1, V1, dtheta, mu, R2, V2, dt);
	}

	int MarscherEquationInversion(double sin_theta, double cos_theta, double cot_gamma, double r1, double alpha_N, double p_N, double& x, double& xi, double& c1, double& c2)
	{
		// Marscher equation inversion
		// INPUTS:
		// sin_theta: sine of true anomaly difference
		// cos_theta: cosine of true anomaly difference
		// cot_gamma: cotangent of flight path angle (measured from local vertical)
		// r1: Radius magnitude at initial position
		// alpha_N: Ratio of magnitude of initial position vector to semi-major axis
		// p_N: Ratio of semi-latus rectum to initial position vector magnitude
		// OUTPUTS:
		// x: Universal anomaly
		// xi: Product of alpha_N and x squared
		// c1 and c2: Intermediate variables

		double W[4], a;
		int n;
		bool W1MAX; //W[0] is near infinite

		const double C_A_MAX = 79.0;
		const double C_TOL = 1e-7;

		//Divisor safety
		W[0] = 1.0 - cos_theta;

		W1MAX = false;
		if (abs(W[0]) < 1e-10)
		{
			W1MAX = true;
			if (sin_theta >= 0.0)
			{
				W[0] = 1e10;
			}
			else
			{
				W[0] = -1e10;
			}
		}
		else
		{
			W[0] = sqrt(p_N) * (sin_theta / W[0] - cot_gamma);
		}

		// Error checking for physically impossible solution
		if (alpha_N < 0.0)
		{
			if (W[0] <= 0.0)
			{
				return 1;
			}
			if (!W1MAX && W[0] * W[0] + alpha_N <= 0.0)
			{
				return 2;
			}
		}

		if (abs(W[0]) <= 1.0)
		{
			for (n = 0; n < 3; n++)
			{
				W[n + 1] = sqrt(W[n] * W[n] + alpha_N) + abs(W[n]);
			}
			a = 1.0 / W[3];
		}
		else
		{
			double V[4], W1inv;

			W1inv = abs(sin_theta / (sqrt(p_N) * (1.0 + cos_theta - sin_theta * cot_gamma)));
			V[0] = 1.0;

			for (n = 0; n < 3; n++)
			{
				V[n + 1] = sqrt(V[n] * V[n] + alpha_N * W1inv * W1inv) + V[n];
			}
			a = W1inv / V[3];
		}

		double C_A, C_B, C_C, C_D, X_N;

		C_A = C_B = X_N = 1.0;
		C_C = alpha_N * a * a;
		do
		{
			C_A += 2.0;
			C_B = -C_B * C_C;
			C_D = C_B / C_A;
			X_N = X_N + C_D;
			if (C_A >= C_A_MAX)
			{
				//Series nonconvergent
				return 3;
			}
		} while (abs(C_D) >= C_TOL);

		X_N = 16.0 * a * X_N;
		if (W[0] <= 0.0)
		{
			X_N = PI2 / sqrt(alpha_N) - X_N;
		}
		xi = alpha_N * X_N * X_N;
		x = sqrt(r1) * X_N;
		c1 = sqrt(r1 * p_N) * cot_gamma;
		c2 = 1.0 - alpha_N;

		return 0;
	}

	int time_theta(VECTOR3 R1, VECTOR3 V1, double dtheta, double mu, VECTOR3& R2, VECTOR3& V2, double& dt)
	{
		// INPUTS:
		// R1: Input position vector
		// V1: Input velocity vector
		// dtheta: Change in true anomaly
		// mu: specific gravitation parameter
		// OUTPUTS:
		// return: 0 = no errors, 1 = multiple orbits requested for hyperbolic orbit, 2 = orbit too nearly rectilinear, 3 and 4 = no physically realizable solution (hyperbolic)
		// R2: Output position vector
		// V2: Output velocity vector
		// dt: time equivalent to input angle dtheta

		// Handle zero case first
		if (dtheta == 0.0)
		{
			dt = 0.0;
			R2 = R1;
			V2 = V1;
			return 0;
		}

		// Internally this function will only handle positive dtheta, so set a flag if the angle is negative
		bool negative;

		// Handle negative angle
		if (dtheta < 0)
		{
			dtheta = -dtheta;
			V1 = -V1;
			negative = true;
		}
		else
		{
			negative = false;
		}

		int n;

		// Number of orbits
		n = (int)(dtheta / PI2);
		dtheta = fmod(dtheta, PI2);

		double r1, v1, alpha;

		// Initial position magnitude
		r1 = length(R1);
		// Initial velocity magnitude
		v1 = length(V1);
		// Reciprocal of semi-major axis
		alpha = 2.0 / r1 - v1 * v1 / mu;

		// Error check: Cannot request multiple orbits for hyperbolic orbit
		if (n > 0 && alpha <= 0.0)
		{
			return 1;
		}

		//Geometric parameters
		VECTOR3 I_R_1, I_V_1;
		double sin_gamma, cos_gamma, cot_gamma, C3, alpha_N, p_N, x, xi, c1, c2, S, C, r2;
		int err;

		//Unit position vector
		I_R_1 = R1 / r1;
		//Unit velocity vector
		I_V_1 = V1 / v1;

		//Sine of flight path angle (measured from local vertical)
		sin_gamma = length(crossp(I_R_1, I_V_1));

		//Rectilinear orbit check
		if (abs(sin_gamma) < 1e-12)
		{
			return 2;
		}

		//Cosine of flight path angle (measured from local vertical)
		cos_gamma = dotp(I_R_1, I_V_1);
		//Cotangent of flight path angle (measured from local vertical)
		cot_gamma = cos_gamma / sin_gamma;
		//Energy
		C3 = r1 * v1 * v1 / mu;
		//Ratio of magnitude of initial position vector to semi-major axis
		alpha_N = 2.0 - C3;
		//Ratio of semi-latus rectum to initial position vector magnitude
		p_N = C3 * pow(sin_gamma, 2);

		//Marscher equation inversion
		err = MarscherEquationInversion(sin(dtheta), cos(dtheta), cot_gamma, r1, alpha_N, p_N, x, xi, c1, c2);
		if (err)
		{
			//Error return. Plus 2 so that time_theta returns a unique error code for each error type
			return err + 2;
		}

		//Stumpff functions. TBD: These Stumpff functions can run into numerical trouble very close to parabolic orbits
		S = stumpS(xi);
		C = stumpC(xi);
		dt = (c1 * x * x * C + x * (c2 * x * x * S + r1)) / sqrt(mu);

		//State vector
		R2 = R1 * (1.0 - x * x / r1 * C) + V1 * (dt - x * x * x / sqrt(mu) * S);
		r2 = length(R2);
		V2 = R1 * (sqrt(mu) / (r1 * r2) * x * (xi * S - 1.0)) + V1 * (1.0 - x * x / r2 * C);

		//Multiple orbits
		if (n > 0)
		{
			double P;

			//Calculate orbital period
			P = PI2 / (pow(alpha, 1.5) * sqrt(mu));
			dt = dt + P * (double)n;
		}

		//If input angle was negative, reverse the output
		if (negative)
		{
			dt = -dt;
			V2 = -V2;
		}

		return 0;
	}

	void f_and_g_ta(VECTOR3 R0, VECTOR3 V0, double dt, double &f, double &g, double mu)
	{
		double h, vr0, r0, s, c, r;

		h = length(crossp(R0, V0));
		vr0 = dotp(V0, R0) / length(R0);
		r0 = length(R0);
		s = sin(dt);
		c = cos(dt);
		r = h * h / mu / (1 + (h*h / mu / r0 - 1)*c - h * vr0*s / mu);
		f = 1 - mu * r*(1 - c) / (h*h);
		g = r * r0*s / h;
	}

	void fDot_and_gDot_ta(VECTOR3 R0, VECTOR3 V0, double dt, double &fdot, double &gdot, double mu)
	{
		double h, vr0, r0, c, s;
		h = length(crossp(R0, V0));
		vr0 = dotp(V0, R0) / length(R0);
		r0 = length(R0);
		c = cos(dt);
		s = sin(dt);
		fdot = mu / h * (vr0 / h * (1 - c) - s / r0);
		gdot = 1 - mu * r0 / (h*h) * (1 - c);
	}

	double period(VECTOR3 R, VECTOR3 V, double mu)
	{
		double a, epsilon;

		epsilon = power(length(V), 2.0) / 2.0 - mu / length(R);
		a = -mu / (2.0*epsilon);
		return PI2 * sqrt(power(a, 3.0) / mu);
	}

	void EnckeIntegrator(VECTOR3 R0, VECTOR3 V0, double T0, double dt, VECTOR3 &R1, VECTOR3 &V1)
	{
		bool stop;
		CoastIntegrator coast(R0, V0, T0, dt);
		stop = false;
		while (stop == false)
		{
			stop = coast.iteration();
		}
		R1 = coast.R2;
		V1 = coast.V2;
	}

	VECTOR3 elegant_lambert(VECTOR3 R1, VECTOR3 V1, VECTOR3 R2, double dt, int N, bool prog, double mu)
	{
		double tol, ratio, r1, r2, c, s, theta, lambda, T, l, m, x, h1, h2, B, y, z, x_new, A, root;
		int nMax, n;
		VECTOR3 c12, Vt1, Vt2;

		tol = 1e-8;
		nMax = 1000;
		n = 0;
		ratio = 1;

		r1 = length(R1);
		r2 = length(R2);
		c = length(R2 - R1);
		s = (r1 + r2 + c) / 2;

		c12 = crossp(unit(R1), unit(R2));

		theta = acos(dotp(R1, R2) / r1 / r2);
		if ((prog == true && c12.z < 0) || (prog == false && c12.z >= 0))
		{
			theta = PI2 - theta;
		}

		lambda = sqrt(r1*r2) / s * cos(theta / 2.0);
		T = sqrt(8.0 * mu / OrbMech::power(s, 3.0))*dt;
		l = OrbMech::power((1.0 - lambda) / (1.0 + lambda), 2.0);
		m = OrbMech::power(T, 2.0) / (OrbMech::power(1.0 + lambda, 6.0));

		//T_m = pi*((2 * N + 1) - lambda ^ 5);

		//Low Energy
		x = 1.0 + 4.0 * l;

		while (abs(ratio) > tol && nMax >= n)
		{
			n = n + 1;
			if (N == 0)
			{
				double xi = fraction_xi(x);
				h1 = OrbMech::power(l + x, 2.0)*(1.0 + xi * (1.0 + 3.0*x)) / ((1.0 + 2.0*x + l)*(3.0 + x * (1.0 + 4.0*xi)));
				h2 = m * (1.0 + (x - l)*xi) / ((1.0 + 2.0*x + l)*(3.0 + x * (1.0 + 4.0*xi)));
			}
			else
			{
				h1 = OrbMech::power(l + x, 2.0) / (4.0 * OrbMech::power(x, 2.0) * (1.0 + 2.0 * x + l))*(3.0 * OrbMech::power(1.0 + x, 2.0) * (N*PI / 2.0 + atan(sqrt(x))) / sqrt(x) - (3.0 + 5.0 * x));
				h2 = m / (4.0 * OrbMech::power(x, 2.0) * (1.0 + 2.0 * x + l))*((OrbMech::power(x, 2.0) - (1.0 + l)*x - 3.0 * l)*(N*PI / 2.0 + atan(sqrt(x))) / sqrt(x) + (3.0 * l + x));
			}
			B = 27 * h2 / (4 * OrbMech::power(1 + h1, 3));
			if (B >= 0)
			{
				z = 2.0 * cosh(1.0 / 3.0 * acosh(sqrt(B + 1.0)));
			}
			else
			{
				z = 2.0 * cos(1.0 / 3.0 * acos(sqrt(B + 1.0)));
			}
			y = 2.0 / 3.0 * (1.0 + h1)*(sqrt(B + 1.0) / z + 1.0);
			x_new = sqrt(OrbMech::power((1.0 - l) / 2.0, 2) + m / y / y) - (1.0 + l) / 2.0;
			ratio = x - x_new;
			x = x_new;
		}

		Vt1 = ((R2 - R1) + R1 * s*OrbMech::power(1.0 + lambda, 2.0) * (l + x) / (r1*(1.0 + x))) * 1.0 / (lambda*(1 + lambda))*sqrt(mu*(1.0 + x) / (2.0 * OrbMech::power(s, 3.0) * (l + x)));
		if (N == 0)
		{
			return Vt1;
		}

		//High Energy
		root = OrbMech::power((OrbMech::power((2.0 * m) / (OrbMech::power(N, 2.0)*OrbMech::power(PI, 2.0)), 1.0 / 3.0) - (1.0 + l) / 2.0), 2.0) - 4.0 * l;
		if (root >= 0)
		{
			x = (OrbMech::power(2.0 * m / (OrbMech::power(N, 2.0)*OrbMech::power(PI, 2.0)), 1.0 / 3.0) - (1.0 + l) / 2.0) - sqrt(root);
		}
		else
		{
			x = 0.0001;
		}

		ratio = 1;
		n = 0;
		while (abs(ratio) > tol && nMax >= n)
		{
			n = n + 1;
			h1 = (l + x)*(1.0 + 2.0 * x + l) / (2.0 * (l - OrbMech::power(x, 2.0)));
			h2 = m * sqrt(x) / (2.0 * (l - OrbMech::power(x, 2)))*((l - OrbMech::power(x, 2.0))*(N*PI / 2.0 + atan(sqrt(x))) / sqrt(x) - (l + x));
			B = 27.0 * h2 / (4.0 * OrbMech::power(sqrt(x)*(1 + h1), 3));
			if (B >= 0)
			{
				z = 2.0 * cosh(1.0 / 3.0 * acosh(sqrt(B + 1.0)));
			}
			else
			{
				z = 2.0 * cos(1.0 / 3.0 * acos(sqrt(B + 1.0)));
			}
			A = OrbMech::power((sqrt(B) + sqrt(B + 1.0)), 1.0 / 3.0);
			y = 2.0 / 3.0 * sqrt(x)*(1.0 + h1)*(sqrt(B + 1.0) / (A + 1.0 / A) + 1.0);
			//y = 2 / 3 * (1 + h1)*(sqrt(B + 1) / z + 1);
			x_new = 0.5*((m / y / y - (1.0 + l)) - sqrt(OrbMech::power(m / y / y - (1.0 + l), 2) - 4.0 * l));

			ratio = x - x_new;
			x = x_new;
		}

		Vt2 = ((R2 - R1) + R1 * s*OrbMech::power(1.0 + lambda, 2.0) * (l + x) / (r1*(1.0 + x))) * 1.0 / (lambda*(1.0 + lambda))*sqrt(mu*(1.0 + x) / (2.0 * OrbMech::power(s, 3.0) * (l + x)));

		if (length(V1 - Vt1) > length(V1 - Vt2))
		{
			return Vt2;
		}
		else
		{
			return Vt1;
		}
	}

	void periapo(VECTOR3 R, VECTOR3 V, double mu, double &apo, double &peri)
	{
		double a, e, epsilon;
		VECTOR3 Ex, H;

		H = crossp(R, V);

		Ex = crossp(V, H) / mu - R / length(R);
		e = length(Ex);
		epsilon = 0.5*OrbMech::power(length(V), 2.0) - mu / length(R);
		a = -0.5*mu / epsilon;
		peri = (-e + 1.0)*a;
		apo = (e + 1.0)*a;
		if (apo < 0)
		{
			apo = DBL_MAX;
		}
	}	

	//Analytical sun ephemeris
	VECTOR3 SUN(double MJD)
	{
		//Calculate solar direction vector in ecliptic J2000 coordinates
		VECTOR3 R_Sun;
		double T_UT, lng_mean, T_TDB, M, lng_ecl, obl, r;
		
		T_UT = (MJD - 51544.5) / 36525.0;
		lng_mean = 280.460 + 36000.77*T_UT;
		lng_mean = normalize_angle(lng_mean, 0.0, 360.0);
		T_TDB = T_UT;
		M = 357.5277233 + 35999.05034 *T_TDB;
		M = normalize_angle(M, 0.0, 360.0)*RAD;
		lng_ecl = lng_mean + 1.914666471 *sin(M) + 0.019994643 *sin(2.0*M);
		lng_ecl = lng_ecl - T_UT * 360.0 / 257.715; //Precession term
		lng_ecl = normalize_angle(lng_ecl, 0.0, 360.0)*RAD;
		obl = 0.0;
		r = 1.000140612 - 0.016708617 *cos(M) - 0.000139589 *cos(2.0*M);
		R_Sun = _V(cos(lng_ecl), cos(obl)*sin(lng_ecl), sin(obl)*sin(lng_ecl))*r*AU;
		return R_Sun;
	}

	VECTOR3 SUN(double GMTBASE, double GMT, const MATRIX3& RM)
	{
		//Return sun vector in TEG coordinates
		//RM: TEG to M50 rotation matrix

		VECTOR3 R_Sun;
		double MJD;

		MJD = GMTBASE + GMT / 24.0 / 3600.0;
		R_Sun = SUN(MJD);

		return tmul(RM, mul(M_J2000_to_M50, R_Sun));
	}

	VECTOR3 MOON(double MJD)
	{
		// Input MJD in TDB
		// Coordinate system is geocentric equatorial
		VECTOR3 R_Moon;
		double T_TDB, lng_ecl, lat_ecl, dist, r, obl;

		T_TDB = (MJD - 51544.5) / 36525.0;
		lng_ecl = 218.32 + 481267.8813 * T_TDB
			+ 6.29 * sin((134.9 + 477198.85 * T_TDB) * RAD)
			- 1.27 * sin((259.2 - 413335.38 * T_TDB) * RAD)
			+ 0.66 * sin((235.7 + 890534.23 * T_TDB) * RAD)
			+ 0.21 * sin((269.9 + 954397.70 * T_TDB) * RAD)
			- 0.19 * sin((357.5 + 35999.05 * T_TDB) * RAD)
			- 0.11 * sin((186.6 + 966404.05 * T_TDB) * RAD);
		lat_ecl = 5.13 * sin((93.3 + 483202.03 * T_TDB) * RAD)
			+ 0.28 * sin((228.2 + 960400.87 * T_TDB) * RAD)
			- 0.28 * sin((318.3 + 6003.18 * T_TDB) * RAD)
			- 0.17 * sin((217.6 - 407332.20 * T_TDB) * RAD);
		dist = 0.9508 + 0.0518 * cos((134.9 + 477198.85 * T_TDB)
			* RAD)
			+ 0.0095 * cos((259.2 - 413335.38 * T_TDB) * RAD)
			+ 0.0078 * cos((235.7 + 890534.23 * T_TDB) * RAD)
			+ 0.0028 * cos((269.9 + 954397.70 * T_TDB) * RAD);

		// Convert to radians
		lng_ecl = fmod(lng_ecl * RAD, PI2);
		lat_ecl = fmod(lat_ecl * RAD, PI2);
		dist = fmod(dist * RAD, PI2);

		obl = 0.0;// 23.439291 - 0.0130042 * T_TDB; //Is this the best way to deal with this?
		obl = obl * RAD;

		r = 6378136.3 / sin(dist);
		R_Moon = _V(cos(lat_ecl) * cos(lng_ecl), cos(obl) * cos(lat_ecl) * sin(lng_ecl) - sin(obl) * sin(lat_ecl), sin(obl) * cos(lat_ecl) * sin(lng_ecl) + cos(obl) * sin(lat_ecl)) * r;
		return R_Moon;
	}

	VECTOR3 MOON(double GMTBASE, double GMT, const MATRIX3& RM)
	{
		//Return moon vector in TEG coordinates
		//RM: TEG to M50 rotation matrix

		VECTOR3 R_Moon;
		double MJD;

		MJD = GMTBASE + GMT / 24.0 / 3600.0;
		R_Moon = MOON(MJD);

		return tmul(RM, mul(M_J2000_to_M50, R_Moon));
	}

	void poweredflight(VECTOR3 R, VECTOR3 V, double f_T, double v_ex, double m, VECTOR3 V_G, bool nonspherical, VECTOR3 &R_cutoff, VECTOR3 &V_cutoff, double &m_cutoff, double &t_go)
	{
		double dt, dt_max, a_T, tau, m0, mnow, dV, dVnow, t_remain, t;
		VECTOR3 U_TD, gp, g, R0, V0, Rnow, Vnow, dvdt;

		dV = length(V_G);
		U_TD = unit(V_G);
		R0 = R;
		V0 = V;
		m0 = m;
		t = 0.0;
		Rnow = R0;
		Vnow = V0;
		mnow = m;
		dVnow = dV;

		dt_max = 0.1;
		dt = 1.0;

		gp = gravityroutine(R0, nonspherical);

		while (dt != 0.0)
		{
			a_T = f_T / mnow;
			tau = v_ex / a_T;
			t_remain = tau * (1.0 - exp(-dVnow / v_ex));
			dt = min(dt_max, t_remain);
			dvdt = U_TD * f_T / mnow * dt;

			Rnow = Rnow + (Vnow + gp * dt*0.5 + dvdt * 0.5)*dt;
			g = gravityroutine(Rnow, nonspherical);
			Vnow = Vnow + (g + gp)*dt*0.5 + dvdt;
			gp = g;
			dVnow -= length(dvdt);
			mnow -= f_T / v_ex * dt;
			t += dt;
		}
		R_cutoff = Rnow;
		V_cutoff = Vnow;
		m_cutoff = mnow;
		t_go = t;
	}

	VECTOR3 gravityroutine(VECTOR3 R, bool nonspherical)
	{
		VECTOR3 U_R, U_Z, g;
		double rr;

		U_R = unit(R);
		U_Z = _V(0, 0, 1);

		rr = dotp(R, R);

		if (nonspherical)
		{
			double costheta;
			VECTOR3 g_b;

			costheta = dotp(U_R, U_Z);
			g_b = -(U_R*(1.0 - 5.0*costheta*costheta) + U_Z * 2.0*costheta)*mu_Earth / rr * 3.0 / 2.0* J2_Earth *power(EARTH_RADIUS_GRAV, 2.0) / rr;
			g = -U_R * mu_Earth / rr + g_b;
		}
		else
		{
			g = -U_R * mu_Earth / rr;
		}

		return g;
	}

	double GetSemiMajorAxis(VECTOR3 R, VECTOR3 V, double mu)
	{
		double eps = length(V)*length(V) / 2.0 - mu / length(R);
		return -mu / (2.0*eps);
	}

	double GetMeanMotion(VECTOR3 R, VECTOR3 V, double mu)
	{
		return sqrt(mu / pow(GetSemiMajorAxis(R, V, mu), 3));
	}

	void REL_COMP(VECTOR3 R_T_INER, VECTOR3 V_T_INER, VECTOR3 &R_S_INER, VECTOR3 &R_REL)
	{
		VECTOR3 V_S_INER, V_REL;
		V_REL = _V(0, 0, 0);
		REL_COMP(false, R_T_INER, V_T_INER, R_S_INER, V_S_INER, R_REL, V_REL);
	}

	void REL_COMP(bool INER_TO_LVC, VECTOR3 R_T_INER, VECTOR3 V_T_INER, VECTOR3 &R_S_INER, VECTOR3 &V_S_INER, VECTOR3 &R_REL, VECTOR3 &V_REL)
	{
		MATRIX3 MAT_M50_LVIR;
		VECTOR3 V1, V2, V3, OMEGA_LV_PROX, RTS_M50, VTS_M50, RTS_LVIR, VTS_LVIR, RTS_LV, VTS_LV, VTAN;
		double RT_MAG, ZCON, THETA, THETA_DOT, OMEGA_PROX;

		RT_MAG = length(R_T_INER);
		V1 = unit(crossp(crossp(R_T_INER, V_T_INER), R_T_INER));
		V2 = -unit(crossp(R_T_INER, V_T_INER));
		V3 = -unit(R_T_INER);
		MAT_M50_LVIR = _M(V1.x, V1.y, V1.z, V2.x, V2.y, V2.z, V3.x, V3.y, V3.z);
		VTAN = V_T_INER - unit(R_T_INER)*dotp(R_T_INER, V_T_INER) / RT_MAG;
		OMEGA_PROX = length(VTAN) / RT_MAG;
		OMEGA_LV_PROX = _V(0, -1, 0)*OMEGA_PROX;
		if (INER_TO_LVC)
		{
			RTS_M50 = R_S_INER - R_T_INER;
			VTS_M50 = V_S_INER - V_T_INER;
			RTS_LVIR = mul(MAT_M50_LVIR, RTS_M50);
			VTS_LVIR = mul(MAT_M50_LVIR, VTS_M50);
			RTS_LV = RTS_LVIR;
			VTS_LV = VTS_LVIR - crossp(OMEGA_LV_PROX, RTS_LVIR);
			ZCON = RT_MAG - RTS_LV.z;
			THETA = atan2(RTS_LV.x, ZCON);
			R_REL = _V(RT_MAG*THETA, RTS_LV.y, RT_MAG - ZCON / cos(THETA));
			THETA_DOT = pow(cos(THETA), 2)*(VTS_LV.x*ZCON + RTS_LV.x*VTS_LV.z) / (pow(ZCON, 2));
			V_REL = _V(RT_MAG*THETA_DOT, VTS_LV.y, (VTS_LV.z - ZCON * THETA_DOT*tan(THETA)) / cos(THETA));
		}
		else
		{
			THETA = R_REL.x / RT_MAG;
			THETA_DOT = V_REL.x / RT_MAG;
			ZCON = RT_MAG - R_REL.z;
			RTS_LV = _V(ZCON*sin(THETA), R_REL.y, RT_MAG - ZCON * cos(THETA));
			VTS_LV = _V(ZCON*THETA_DOT*cos(THETA) - V_REL.z*sin(THETA), V_REL.y, RTS_LV.x*THETA_DOT + V_REL.z*cos(THETA));
			RTS_LVIR = RTS_LV;
			VTS_LVIR = VTS_LV + crossp(OMEGA_LV_PROX, RTS_LVIR);
			RTS_M50 = tmul(MAT_M50_LVIR, RTS_LVIR);
			VTS_M50 = tmul(MAT_M50_LVIR, VTS_LVIR);
			R_S_INER = R_T_INER + RTS_M50;
			V_S_INER = V_T_INER + VTS_M50;
		}
	}

	void PCHAPE(double R1, double R2, double R3, double U1, double U2, double U3, double &RAP, double RPE)
	{
		double alpha, beta, gamma, delta, ARG1, ARG2, U0, XR, R_av;
		
		alpha = R1 - R3;
		delta = R1 - R2;
		ARG1 = sin(U1) - sin(U2) - delta / alpha * (sin(U1) - sin(U3));
		ARG2 = delta / alpha * (cos(U3) - cos(U1)) - (cos(U2) - cos(U1));
		U0 = atan2(ARG1, ARG2);
		beta = sin(U1 - U0);
		gamma = sin(U3 - U0);
		XR = alpha / (beta - gamma);
		R_av = (R1 + R3 - XR * (beta + gamma)) / 2.0;
		XR = abs(XR);
		RAP = R_av + XR;
		RPE = R_av - XR;
	}

	void ApsidesMagnitudeDetermination(SV sv0, double &r_A, double &r_P)
	{
		OrbMech::OELEMENTS coe;
		double r, a, u;

		coe = OrbMech::coe_from_sv(sv0.R, sv0.V, mu_Earth);
		a = OrbMech::GetSemiMajorAxis(sv0.R, sv0.V, mu_Earth);
		r = length(sv0.R);
		u = coe.TA + coe.w;

		PIFAAP(a, coe.e, coe.i, coe.TA, u, r, OrbMech::EARTH_RADIUS_GRAV, r_A, r_P);
	}

	void PIFAAP(double a, double e, double i, double f, double u, double r, double R_E, double &r_A, double &r_P)
	{
		double J, a_ref, e_ref, p_ref, p, K1, K2, df, r_1, r_2;

		J = 1623.45e-6;

		a_ref = r + J * R_E * (1.0 - 3.0 / 2.0*pow(sin(i), 2) + 5.0 / 6.0*pow(sin(i), 2)*cos(2.0*u));
		e_ref = 1.0 - r / a_ref;
		p_ref = a_ref * (1.0 - e_ref * e_ref);
		p = a * (1.0 - e * e);
		K1 = e / sqrt(p);
		K2 = e_ref / sqrt(p_ref);
		df = atan2(K1*sin(f), K2 - K1 * cos(f));
		r_1 = p / (1.0 + e * cos(f + df)) - p_ref / (1.0 + e_ref * cos(df)) + r;
		r_2 = p / (1.0 - e * cos(f + df)) - p_ref / (1.0 - e_ref * cos(df)) + r;
		if (r_1 >= r_2)
		{
			r_A = r_1;
			r_P = r_2;
		}
		else
		{
			r_A = r_2;
			r_P = r_1;
		}
	}

	SV coast_auto(SV sv0, double dt, bool precision)
	{
		if (precision)
		{
			return coast(sv0, dt);
		}
		else
		{
			return coast_osc(sv0, dt, mu_Earth);
		}
	}

	SV coast(SV sv0, double dt)
	{
		SV sv1;

		OrbMech::EnckeIntegrator(sv0.R, sv0.V, sv0.GMT, dt, sv1.R, sv1.V);
		sv1.mass = sv0.mass;
		sv1.GMT = sv0.GMT + dt;

		return sv1;
	}

	SV coast_osc(SV sv0, double dt, double mu)
	{
		SV sv1;

		OrbMech::rv_from_r0v0(sv0.R, sv0.V, dt, sv1.R, sv1.V, mu);
		sv1.mass = sv0.mass;
		sv1.GMT = sv0.GMT + dt;

		return sv1;
	}

	int GeneralTrajectoryPropagation(SV sv0, int opt, double param, double DN, bool precision, SV& sv1)
	{
		//Update to the given time
		if (opt == 0)
		{
			double GMT1, dt;

			GMT1 = param;
			dt = GMT1 - sv0.GMT;
			sv1 = coast_auto(sv0, dt, precision);
			return 0;
		}
		//Update to the given mean anomaly
		else
		{
			OrbMech::CELEMENTS osc0, osc1;
			double DX_L, X_L, X_L_dot, dt, ddt, L_D, ll_dot, n0, g_dot;
			int LINE, COUNT;
			bool DH;
			
			sv1 = sv0;
			osc0 = OrbMech::CartesianToKeplerian(sv0.R, sv0.V, mu_Earth);

			n0 = sqrt(mu_Earth / (osc0.a*osc0.a*osc0.a));
			ll_dot = n0;

			if (precision)
			{
				double J20 = 1082.6269e-6;
				g_dot = n0 * ((3.0 / 4.0)*(J20*EARTH_RADIUS_GRAV*EARTH_RADIUS_GRAV*(5.0*cos(osc0.i)*cos(osc0.i) - 1.0)) / (osc0.a*osc0.a*pow(1.0 - osc0.e*osc0.e, 2.0)));
			}
			else
			{
				g_dot = 0.0;
			}

			osc1 = osc0;
			if (opt != 3)
			{
				L_D = param;
			}
			else
			{
				double u = OrbMech::MeanToTrueAnomaly(osc1.l, osc1.e) + osc1.g;
				u = fmod(u, PI2);
				if (u < 0)
					u += PI2;
				L_D = u;
			}
			DX_L = 1.0;
			DH = DN > 0.0;
			dt = 0.0;
			LINE = 0;
			COUNT = 24;

			do
			{
				//Mean anomaly
				if (opt == 1)
				{
					X_L = osc1.l;
					X_L_dot = ll_dot;
				}
				//Argument of latitude
				else if (opt == 2)
				{
					double u = OrbMech::MeanToTrueAnomaly(osc1.l, osc1.e) + osc1.g;
					u = fmod(u, PI2);
					if (u < 0)
						u += PI2;

					X_L = u;
					X_L_dot = ll_dot + g_dot;
				}
				//Maneuver line
				else
				{
					double u = OrbMech::MeanToTrueAnomaly(osc1.l, osc1.e) + osc1.g;
					u = fmod(u, PI2);
					if (u < 0)
						u += PI2;

					X_L = u;
					X_L_dot = ll_dot + g_dot;
					LINE = 2;
				}

				if (DH)
				{
					double DN_apo = DN * PI2;
					ddt = DN_apo / ll_dot;
					DH = false;

					if (LINE != 0)
					{
						L_D = L_D + g_dot * ddt + DN_apo;
						while (L_D < 0) L_D += PI2;
						while (L_D >= PI2) L_D -= PI2;
					}
					else
					{
						ddt += (L_D - X_L) / X_L_dot;
					}
				}
				else
				{
					DX_L = L_D - X_L;
					if (abs(DX_L) - PI >= 0)
					{
						if (DX_L > 0)
						{
							DX_L -= PI2;
						}
						else
						{
							DX_L += PI2;
						}
					}
					ddt = DX_L / X_L_dot;
					if (LINE != 0)
					{
						L_D = L_D + ddt * g_dot;
					}
				}


				dt += ddt;
				sv1 = coast_auto(sv1, ddt, precision);
				osc1 = OrbMech::CartesianToKeplerian(sv1.R, sv1.V, mu_Earth);

				COUNT--;

			} while (abs(DX_L) > 1e-4 && COUNT > 0);

			return 0;
		}

		return 1;
	}

	InvariantElements CalculateInvariantElementsBlock(SV sv, double mu, double Area, bool precision)
	{
		InvariantElements elem;

		CELEMENTS coe = CartesianToKeplerian(sv.R, sv.V, mu);

		elem.TIMV = sv.GMT;
		elem.a = coe.a;
		elem.e = coe.e;
		elem.i = coe.i;
		elem.g = coe.g;
		elem.h = coe.h;
		elem.l = coe.l;
		elem.CD = 2.0;
		elem.Mass = sv.mass;
		elem.Area = Area;

		if (precision)
		{
			double esing, ecosg, L, u, sin_lat, ainv;

			esing = elem.e*sin(elem.g);
			ecosg = elem.e*cos(elem.g);
			L = elem.l + elem.g;
			u = L + (2.0*ecosg*sin(L) - 2.0*esing*cos(L))*(1.0 + 5.0 / 4.0*ecosg*cos(L) + esing * sin(L));
			sin_lat = sin(u)*sin(elem.i);
			ainv = 1.0 / elem.a + J2_Earth * pow(EARTH_RADIUS_GRAV, 2) / pow(length(sv.R), 3)*(1.0 - 3.0*pow(sin_lat, 2));
			elem.l_dot = sqrt(mu*pow(ainv, 3));

			elem.h_dot = -(3.0 / 2.0*sqrt(mu)*J2_Earth*pow(EARTH_RADIUS_GRAV, 2.0) / (pow(1.0 - elem.e*elem.e, 2)*pow(elem.a, 3.5)))*cos(elem.i);
			elem.g_dot = elem.h_dot*((5.0 / 2.0)*pow(sin(elem.i), 2) - 2.0) / cos(elem.i);
		}
		else
		{
			elem.g_dot = 0.0;
			elem.h_dot = 0.0;
			elem.l_dot = sqrt(mu / pow(elem.a, 3));
		}
		return elem;
	}

	VECTOR3 PROJCT(VECTOR3 U1, VECTOR3 U2, VECTOR3 X)
	{
		VECTOR3 N, X1, X_PROJ;

		N = unit(crossp(U1, U2));
		X1 = X - N * dotp(X, N);
		X_PROJ = unit(X1)*length(X);
		return X_PROJ;
	}

	double PHSANG(VECTOR3 R, VECTOR3 V, VECTOR3 RD)
	{
		VECTOR3 H1, H2, R_PROJ;
		double theta, PHSANG;

		H1 = unit(crossp(R, V));
		H2 = unit(crossp(RD, R));

		R_PROJ = PROJCT(R, V, RD);
		theta = acos2(dotp(unit(R), unit(R_PROJ)));
		PHSANG = theta;
		if (dotp(H1, H2) < 0)
		{
			PHSANG = -PHSANG;
		}
		return PHSANG;
	}

	double REVTIM(VECTOR3 R, VECTOR3 V, bool SPERT)
	{
		double AINV, r, eta;

		r = length(R);
		AINV = 2.0 / r - pow(length(V), 2) / mu_Earth;
		if (SPERT)
		{
			double SINLAT;

			SINLAT = R.z / r;
			AINV = AINV + J2_Earth * pow(EARTH_RADIUS_GRAV, 2) / pow(r, 3)*(1.0 - 3.0*pow(SINLAT, 2)) +
				J3_Earth * pow(EARTH_RADIUS_GRAV, 3) / pow(r, 4)*(3.0*SINLAT - 5.0*pow(SINLAT, 3)) +
				J4_Earth * pow(EARTH_RADIUS_GRAV, 4) / pow(r, 5)*(3.0 - 30.0*pow(SINLAT, 2) + 35.0*pow(SINLAT, 4));
		}
		eta = sqrt(mu_Earth*pow(AINV, 3));
		return PI2 / eta;
	}

	bool LineOfSight(VECTOR3 R, VECTOR3 u_star, double R_E)
	{
		// Line-of-sight with unit direction vector
		// INPUTS:
		// R: Position vector of spacecraft
		// u_star: unit direction vector
		// OUTPUTS:
		// return value: true = line-of-sight exists, false = no line-of-sight

		double cos_theta;

		cos_theta = dotp(unit(R), u_star);

		// In AOS?
		if (cos_theta > 0.0) return true;

		double cos_beta;

		cos_beta = sqrt(1.0 - pow(cos_theta, 2));
		if (length(R) * cos_beta >= R_E)
		{
			//In AOS
			return true;
		}
		else
		{
			//Not AOS
			return false;
		}
	}

	double calculateDifferenceBetweenAngles(double firstAngle, double secondAngle)
	{
		if (firstAngle > PI2)
		{
			firstAngle -= PI2;
		}
		else if (firstAngle < 0)
		{
			firstAngle += PI2;
		}

		if (secondAngle > PI2)
		{
			secondAngle -= PI2;
		}
		else if (secondAngle < 0)
		{
			secondAngle += PI2;
		}

		double difference = secondAngle - firstAngle;
		while (difference < -PI) difference += PI2;
		while (difference > PI) difference -= PI2;
		return difference;
	}

	double normalize_angle(const double value, const double start, const double end)
	{
		const double width = end - start;
		const double offsetValue = value - start;

		return (offsetValue - (floor(offsetValue / width) * width)) + start;
	}

	MATRIX3 tmat(MATRIX3 a)
	{
		MATRIX3 b;

		b = _M(a.m11, a.m21, a.m31, a.m12, a.m22, a.m32, a.m13, a.m23, a.m33);
		return b;
	}

	double MJDToDate(double MJD)
	{
		double JD, temp, JDint, JDfrac, tu, year, leapyrs, days;

		JD = mjd2jd(MJD);
		JDfrac = modf(JD, &JDint);
		temp = JDint - 2415019.5;
		tu = temp / 365.25;
		year = 1900 + (int)floor(tu);
		leapyrs = (int)floor((year - 1901) * 0.25);
		days = floor(temp - ((year - 1900) * 365.0 + leapyrs));

		return (days + JDfrac - 0.5)*24.0*3600.0;
	}

	MATRIX3 LVLH_Matrix(VECTOR3 R, VECTOR3 V)
	{
		VECTOR3 i, j, k;
		j = unit(crossp(V, R));
		k = unit(-R);
		i = crossp(j, k);
		return _M(i.x, i.y, i.z, j.x, j.y, j.z, k.x, k.y, k.z); //rotation matrix to LVLH
	}

	MATRIX3 LOS_Matrix(VECTOR3 R_A, VECTOR3 V_A, VECTOR3 R_P, VECTOR3 V_P)
	{
		VECTOR3 H, i, j, k;

		H = -unit(crossp(R_A, V_A));
		i = unit(R_P - R_A);
		k = unit(crossp(i, H));
		j = unit(crossp(k, i));

		return _M(i.x, i.y, i.z, j.x, j.y, j.z, k.x, k.y, k.z); //rotation matrix to LOS
	}

	int Date2JD(int Y, int M, int D)
	{
		return (1461 * (Y + 4800 + (M - 14) / 12)) / 4 + (367 * (M - 2 - 12 * ((M - 14) / 12))) / 12 - (3 * ((Y + 4900 + (M - 14) / 12) / 100)) / 4 + D - 32075;
	}

	double Date2MJD(int Y, int D, int H, int M, double S)
	{
		double MJD, timeofday;
		int JD;

		JD = Date2JD(Y, 1, 1);
		JD = JD + D - 1;
		MJD = (double)JD - 2400000.5;
		timeofday = 3600.0*(double)H + 60.0*(double)M + S;
		timeofday /= 24.0*3600.0;
		MJD = MJD + timeofday - 0.5;
		return MJD;
	}

	void mjd2date(double mjd, int &year, int &month, int &day, int &hour, int &minute, double &second)
	{
		double jd, fmjd;

		jd = mjd2jd(mjd);
		jd2date(jd, year, month, day);

		fmjd = mjd - floor(mjd);
		days2hms(fmjd, hour, minute, second);
	}

	void jd2date(double jd, int &year, int &month, int &day)
	{
		double ijd, a, b, c, d, e, m;

		ijd = floor(jd + 0.5);
		a = ijd + 32044.0;
		b = floor((4.0*a + 3.0) / 146097.0);
		c = a - floor((b*146097.0) / 4.0);

		d = floor((4.0*c + 3.0) / 1461);
		e = c - floor((1461.0*d) / 4.0);
		m = floor((5.0*e + 2.0) / 153.0);
		day = (int)(e - floor((153.0*m + 2.0) / 5.0) + 1.0);
		month = (int)(m + 3.0 - 12.0*floor(m / 10.0));
		year = (int)(b * 100.0 + d - 4800.0 + floor(m / 10.0));
	}

	void days2hms(double days, int &hour, int &minute, double &second)
	{
		second = 86400.0*days;
		hour = (int)(floor(second / 3600.0));
		second = second - 3600.0*(double)hour;
		minute = (int)(floor(second / 60.0));
		second = second - 60.0*minute;
	}

	void mjd2ydoy(double mjd, int &Y, int &D, int &H, int &M, double &S)
	{
		int MO, DA;

		mjd2date(mjd, Y, MO, DA, H, M, S);
		D = dayofyear(Y, MO, DA);
	}

	int dayofyear(int year, int month, int day)
	{
		static const int days_in_prev_months[12] = { 0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334 };

		return days_in_prev_months[month - 1] + (isleapyear(year) && (month > 2)) + day;
	}

	bool isleapyear(int a)
	{
		return ((a % 4 == 0 && a % 100 != 0) || a % 400 == 0);
	}

	double jd2mjd(double jd)
	{
		return jd - 2400000.5;
	}

	double mjd2jd(double mjd)
	{
		return mjd + 2400000.5;
	}

	int GetEphemerisDT(double GMTBASE, double& EDT)
	{
		// INPUTS:
		// GMTBASE: MJD at midnight before liftoff, days
		// OUTPUTS:
		// EDT: Ephemeris delta time, seconds
		// return value: non-zero if out-of-range of leap seconds table

		static const double MJD[] = { 41317.0, 41499.0, 41683.0, 42048.0, 42413.0, 42778.0, 43144.0, 43509.0, 43874.0, 44239.0, 44786.0, 45151.0, 45516.0, 46247.0,
			47161.0, 47892.0, 48257.0, 48804.0, 49169.0, 49534.0, 50083.0, 50630.0, 51179.0, 53736.0, 54832.0, 56109.0, 57204.0, 57754.0 };
		static const int NMAX = 28;

		// Out of bounds check
		if (GMTBASE < MJD[0])
		{
			return 1;
		}

		double DAT;
		int i;

		i = 0;
		DAT = 9.0;

		while (i < NMAX && GMTBASE > MJD[i])
		{
			DAT += 1.0;
			i++;
		}

		// TAI to TT
		EDT = DAT + 32.184;

		return 0;
	}

	OELEMENTS coe_from_sv(VECTOR3 R, VECTOR3 V, double mu)
	{
		/*% ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
		%{
		% This function computes the classical orbital elements(coe)
		% from the state vector(R, V) using Algorithm 4.1.
		%
		mu - gravitational parameter(km ^ 3 / s ^ 2)
		R - position vector in the geocentric equatorial frame(km)
		V - velocity vector in the geocentric equatorial frame(km)
		r, v - the magnitudes of R and V
		vr - radial velocity component(km / s)
		H - the angular momentum vector(km ^ 2 / s)
		h - the magnitude of H(km ^ 2 / s)
		incl - inclination of the orbit(rad)
		N - the node line vector(km ^ 2 / s)
		n - the magnitude of N
		cp - cross product of N and R
		RA - right ascension of the ascending node(rad)
		E - eccentricity vector
		e - eccentricity(magnitude of E)
		eps - a small number below which the eccentricity is considered
		to be zero
		w - argument of perigee(rad)
		TA - true anomaly(rad)
		a - semimajor axis(km)
		pi - 3.1415926...
		coe - vector of orbital elements[h e RA incl w TA a]
		User M - functions required : None
		%}
		% -------------------------------------------- -*/
		double eps, r, v, vr, h, incl, n, RA, e, w, TA;
		VECTOR3 H, N, E, cp;
		OELEMENTS coe;

		eps = 1.e-10;
		r = length(R);
		v = length(V);
		vr = dotp(R, V) / r;
		H = crossp(R, V);
		h = length(H);
		incl = acos(H.z / h);
		N = crossp(_V(0, 0, 1), H);
		n = length(N);
		if (n != 0)
		{
			RA = acos(N.x / n);
			if (N.y < 0)
			{
				RA = PI2 - RA;
			}
		}
		else
		{
			RA = 0;
		}

		E = (R*(OrbMech::power(v, 2) - mu / r) - V * r*vr) * 1.0 / mu;
		e = length(E);

		if (n != 0)
		{
			if (e > eps)
			{
				w = acos(dotp(N, E) / n / e);
				if (E.z < 0)
				{
					w = PI2 - w;
				}
			}
			else
			{
				w = 0;
			}
		}
		else
		{
			w = 0;
		}
		if (e > eps)
		{
			TA = acos2(dotp(unit(E), unit(R)));
			if (vr < 0.0)
			{
				TA = PI2 - TA;
			}
		}
		else
		{
			cp = crossp(N, R);
			if (cp.z >= 0)
			{
				TA = acos2(dotp(unit(N), unit(R)));
			}
			else
			{
				TA = PI2 - acos2(dotp(unit(N), unit(R)));
			}
		}
		//a = OrbMech::power(h,2) / mu / (1 - OrbMech::power(e,2));
		coe.e = e;
		coe.h = h;
		coe.i = incl;
		coe.RA = RA;
		coe.TA = TA;
		coe.w = w;
		return coe;
	}

	void sv_from_coe(OELEMENTS el, double mu, VECTOR3 &R, VECTOR3 &V)	//computes the state vector(R, V) from the classical orbital elements
	{
		double e, h, RA, incl, TA, w, rp_factor, vp_factor;
		VECTOR3 rp, vp;
		MATRIX3 R3_W, R1_i, R3_w, R2, Q_Xp;

		e = el.e;
		//a = el.a;
		//r_p = (1 - e)*a;
		h = el.h;// sqrt(r_p*mu*(1 + e));
		RA = el.RA;
		incl = el.i;
		TA = el.TA;
		w = el.w;// el.omegab - el.theta;
		rp_factor = h * h / (mu*(1.0 + e * cos(TA)));
		rp.x = rp_factor * cos(TA);
		rp.y = rp_factor * sin(TA);
		rp.z = 0;
		vp_factor = mu / h;
		vp.x = -vp_factor * sin(TA);
		vp.y = vp_factor * (e + cos(TA));
		vp.z = 0;
		R3_W = _M(cos(RA), sin(RA), 0.0, -sin(RA), cos(RA), 0.0, 0.0, 0.0, 1.0);
		R1_i = _M(1, 0, 0, 0, cos(incl), sin(incl), 0, -sin(incl), cos(incl));
		R3_w = _M(cos(w), sin(w), 0, -sin(w), cos(w), 0, 0, 0, 1);
		R2 = mul(R3_w, R1_i);
		Q_Xp = mul(R2, R3_W);
		R = tmul(Q_Xp, rp);
		V = tmul(Q_Xp, vp);
	}

	CELEMENTS CartesianToKeplerian(VECTOR3 R, VECTOR3 V, double mu)
	{
		CELEMENTS out;
		OELEMENTS coe = coe_from_sv(R, V, mu);

		out.a = coe.h*coe.h / (mu*(1.0 - coe.e*coe.e));
		out.e = coe.e;
		out.i = coe.i;
		out.g = coe.w;
		out.h = coe.RA;
		out.l = TrueToMeanAnomaly(coe.TA, coe.e);

		return out;
	}

	double ArgLat(VECTOR3 R, VECTOR3 V)
	{
		VECTOR3 K, h, n;
		double u;

		K = _V(0, 0, 1);
		h = unit(crossp(R, V));
		n = crossp(K, h);
		u = acos2(dotp(unit(n), unit(R)));
		if (R.z < 0)
		{
			u = PI2 - u;
		}
		return u;
	}

	void KeplerianToCartesian(CELEMENTS coe, double mu, VECTOR3 &R, VECTOR3 &V)
	{
		OELEMENTS el;

		el.e = coe.e;
		el.h = sqrt(coe.a*mu*(1.0 - coe.e*coe.e));
		el.i = coe.i;
		el.RA = coe.h;
		el.TA = MeanToTrueAnomaly(coe.l, coe.e);
		el.w = coe.g;

		sv_from_coe(el, mu, R, V);
	}

	CELEMENTS BrouwerMeanLongToOsculatingElements(CELEMENTS mean)
	{
		CELEMENTS out = mean;

		int pseudostate = 0;

		//Earth radius
		double re = 6.37101e6;
		double j2 = 1082.6269e-6;
		double j3 = -2.51e-6;
		double j4 = -1.60e-6;
		double j5 = -0.15e-6;

		//GMAT
		/*double re = 6.3781363e6;
		double j2 = 1.082626925638815e-03;
		double j3 = -0.2532307818191774e-5;
		double j4 = -0.1620429990000000e-5;
		double j5 = -0.2270711043920343e-6;*/

		//Earth radius
		double ae = 1.0;
		//Semi-major axis in Earth radii
		double smadp = mean.a / re;
		double eccdp = mean.e;
		double incdp = mean.i;
		double raandp = mean.h;
		double aopdp = mean.g;
		double meanAnom = mean.l;

		if (incdp > 175.0*RAD)
		{
			incdp = PI - incdp;
			raandp = -raandp;
			pseudostate = 1;
		}
		if (eccdp > 0.99)
		{
			//Error
			return out;
		}
		double radper = mean.a*(1.0 - mean.e);
		if (radper < 3000.0e3)
		{
			//Error
			return out;
		}
		if (mean.i > PI)
		{
			//Error
			return out;
		}
		raandp = fmod(raandp, PI2);
		aopdp = fmod(aopdp, PI2);
		meanAnom = fmod(meanAnom, PI2);
		if (raandp < 0.0)
		{
			raandp = raandp + PI2;
		}
		if (aopdp < 0.0)
		{
			aopdp = aopdp + PI2;
		}
		if (meanAnom < 0.0)
		{
			meanAnom = meanAnom + PI2;
		}

		double bk2 = (1.0 / 2.0)*(j2*ae*ae);
		double bk3 = -j3 * pow(ae, 3.0);
		double bk4 = -(3.0 / 8.0)*j4*pow(ae, 4.0);
		double bk5 = -j5 * pow(ae, 5.0);
		double eccdp2 = eccdp * eccdp;
		double cn2 = 1.0 - eccdp2;
		double cn = sqrt(cn2);

		double gm2 = bk2 / pow(smadp, 2.0);
		double gmp2 = gm2 / (cn2*cn2);
		double gm3 = bk3 / pow(smadp, 3.0);
		double gmp3 = gm3 / (cn2*cn2*cn2);
		double gm4 = bk4 / pow(smadp, 4.0);
		double gmp4 = gm4 / pow(cn, 8.0);
		double gm5 = bk5 / pow(smadp, 5.0);
		double gmp5 = gm5 / pow(cn, 10.0);

		double g3dg2 = gmp3 / gmp2;
		double g4dg2 = gmp4 / gmp2;
		double g5dg2 = gmp5 / gmp2;

		double theta = cos(incdp);
		double theta2 = theta * theta;
		double theta4 = theta2 * theta2;

		double sinMADP = sin(meanAnom);
		double cosMADP = cos(meanAnom);
		double sinraandp = sin(raandp);
		double cosraandp = cos(raandp);

		double tadp = MeanToTrueAnomaly(meanAnom, eccdp, 1e-12);

		double rp = smadp * (1.0 - eccdp * eccdp) / (1.0 + eccdp * cos(tadp));
		double adr = smadp / rp;
		double sinta = sin(tadp);
		double costa = cos(tadp);
		double cs2gta = cos(2.0*aopdp + 2.0*tadp);
		double adr2 = adr * adr;
		double adr3 = adr2 * adr;
		double costa2 = costa * costa;

		double a1 = ((1.0 / 8.0)*gmp2*cn2)*(1.0 - 11.0*theta2 - ((40.0*theta4) / (1.0 - 5.0*theta2)));
		double a2 = ((5.0 / 12.0)*g4dg2*cn2)*(1.0 - ((8.0*theta4) / (1.0 - 5.0*theta2)) - 3.0*theta2);
		double a3 = g5dg2 * ((3.0*eccdp2) + 4.0);
		double a4 = g5dg2 * (1.0 - (24.0*theta4) / (1.0 - 5.0*theta2) - 9.0*theta2);
		double a5 = (g5dg2*(3.0*eccdp2 + 4.0))*(1.0 - (24.0*theta4) / (1.0 - 5.0*theta2) - 9.0*theta2);
		double a6 = g3dg2 * (1.0 / 4.0);
		double sinI = sin(incdp);
		double a10 = cn2 * sinI;
		double a7 = a6*a10;
		double a8p = g5dg2 * eccdp*(1.0 - (16.0*theta4) / (1.0 - 5.0*theta2) - 5.0*theta2);
		double a8 = a8p * eccdp;

		double b13 = eccdp * (a1 - a2);
		double b14 = a7 + (5.0 / 64.0)*a5*a10;
		double b15 = a8 * a10*(35.0 / 384.0);

		double a11 = 2.0 + eccdp2;
		double a12 = 3.0*eccdp2 + 2.0;
		double a13 = theta2 * a12;
		double a14 = (5.0*eccdp2 + 2.0)*(theta4 / (1.0 - 5.0*theta2));
		double a17 = theta4 / ((1.0 - 5.0*theta2)*(1.0 - 5.0*theta2));
		double a15 = (eccdp2*theta4*theta2) / ((1.0 - 5.0*theta2)*(1.0 - 5.0*theta2));
		double a16 = theta2 / (1.0 - 5.0*theta2);
		double a18 = eccdp * sinI;
		double a19 = a18 / (1.0 + cn);
		double a21 = eccdp * theta;
		double a22 = eccdp2 * theta;
		double sinI2 = sin(incdp / 2.0);
		double cosI2 = cos(incdp / 2.0);
		double tanI2 = tan(incdp / 2.0);
		double a26 = 16.0*a16 + 40.0*a17 + 3.0;
		double a27 = a22 * (1.0 / 8.0)*(11.0 + 200.0*a17 + 80.0*a16);

		double b1 = cn * (a1 - a2) - ((a11 - 400.0*a15 - 40.0*a14 - 11.0*a13)*(1.0 / 16.0) + (11.0 + 200.0*a17 + 80.0*a16)*a22*(1.0 / 8.0))*gmp2 + ((-80.0*a15 - 8.0*a14 - 3.0*a13 + a11)*(5.0 / 24.0) + (5.0 / 12.0)*a26*a22)*g4dg2;
		double b2 = a6 * a19*(2.0 + cn - eccdp2) + (5.0 / 64.0)*a5*a19*cn2 - (15.0 / 32.0)*a4*a18*cn*cn2 + ((5.0 / 64.0)*a5 + a6)*a21*tanI2 + (9.0*eccdp2 + 26.0)*(5.0 / 64.0)*a4*a18 + (15.0 / 32.0)*a3*a21*a26*sinI*(1.0 - theta);
		double b3 = ((80.0*a17 + 5.0 + 32.0*a16)*a22*sinI*(theta - 1.0)*(35.0 / 576.0)*g5dg2*eccdp) - ((a22*tanI2 + (2.0*eccdp2 + 3.0*(1.0 - cn2 * cn))*sinI)*(35.0 / 1152.0)*a8p);
		double b4 = cn * eccdp*(a1 - a2);
		double b5 = ((9.0*eccdp2 + 4.0)*a10*a4*(5.0 / 64.0) + a7)*cn;
		double b6 = (35.0 / 384.0)*a8*cn2*cn*sinI;
		double b7 = ((cn2*a18) / (1.0 - 5.0*theta2))*((1.0 / 8.0)*gmp2*(1.0 - 15.0*theta2) + (1.0 - 7.0*theta2)*g4dg2*(-(5.0 / 12.0)));
		double b8 = (5.0 / 64.0)*(a3*cn2*(1.0 - 9.0*theta2 - (24.0*theta4 / (1.0 - 5.0*theta2)))) + a6 * cn2;
		double b9 = a8 * (35.0 / 384.0)*cn2;
		double b10 = sinI * (a22*a26*g4dg2*(5.0 / 12.0) - a27 * gmp2);
		double b11 = a21 * (a5*(5.0 / 64.0) + a6 + a3 * a26*(15.0 / 32.0)*sinI*sinI);
		double b12 = -((80.0*a17 + 32.0*a16 + 5.0)*(a22*eccdp*sinI*sinI*(35.0 / 576.0)*g5dg2) + (a8*a21*(35.0 / 1152.0)));

		double sma = smadp * (1.0 + gm2 * ((3.0*theta2 - 1.0)*(eccdp2 / (cn2*cn2*cn2))*(cn + (1.0 / (1.0 + cn))) + ((3.0*theta2 - 1.0) / (cn2*cn2*cn2))*(eccdp*costa)*(3.0 + 3.0*eccdp*costa + eccdp2 * costa2) + 3.0*(1.0 - theta2)*adr3*cs2gta));
		
		double sn2gta = sin(2.0*aopdp + 2.0*tadp);
		double snf2gd = sin(2.0*aopdp + tadp);
		double csf2gd = cos(2.0*aopdp + tadp);
		double sn2gd = sin(2.0*aopdp);
		double cs2gd = cos(2.0*aopdp);
		double sin3gd = sin(3.0*aopdp);
		double cs3gd = cos(3.0*aopdp);
		double sn3fgd = sin(3.0*tadp + 2.0*aopdp);
		double cs3fgd = cos(3.0*tadp + 2.0*aopdp);
		double sinGD = sin(aopdp);
		double cosGD = cos(aopdp);		

		double bisubc = pow((1.0 - 5.0*theta2), -2.0)*((25.0*theta4*theta)*(gmp2*eccdp2));
		double blghp, eccdpdl, dltI, sinDH, dlt1e;

		if (bisubc >= 0.001)
		{
			dlt1e = 0.0;
			blghp = 0.0;
			eccdpdl = 0.0;
			dltI = 0.0;
			sinDH = 0.0;
		}
		else
		{
			blghp = raandp + aopdp + meanAnom + b3 * cs3gd + b1 * sn2gd + b2 * cosGD;
			blghp = fmod(blghp, PI2);
			if (blghp < 0.0)
			{
				blghp = blghp + PI2;
			}
			dlt1e = b14 * sinGD + b13 * cs2gd - b15 * sin3gd;
			eccdpdl = b4 * sn2gd - b5 * cosGD + b6 * cs3gd - (1.0 / 4.0)*cn2*cn*gmp2*(2.0*(3.0*theta2 - 1.0)*(adr2*cn2 + adr + 1.0)*sinta + 3.0*(1.0 - theta2)*((-adr2 * cn2 - adr + 1.0)*snf2gd + (adr2*cn2 + adr + (1.0 / 3.0))*sn3fgd));
			dltI = (1.0 / 2.0)*theta*gmp2*sinI*(eccdp*cs3fgd + 3.0*(eccdp*csf2gd + cs2gta)) - (a21 / cn2)*(b8*sinGD + b7 * cs2gd - b9 * sin3gd);
			sinDH = (1.0 / cosI2)*((1.0 / 2.0)*(b12*cs3gd + b11 * cosGD + b10 * sn2gd - ((1.0 / 2.0)*gmp2*theta*sinI*(6.0*(eccdp*sinta - meanAnom + tadp) - (3.0*(sn2gta + eccdp * snf2gd) + eccdp * sn3fgd)))));
		}

		double blgh = blghp + ((1.0 / (cn + 1.0))*(1.0 / 4.0)*eccdp*gmp2*cn2*(3.0*(1.0 - theta2)*(sn3fgd*((1.0 / 3.0) + adr2 * cn2 + adr) + snf2gd * (1.0 - (adr2*cn2 + adr))) + 2.0*sinta*(3.0*theta2 - 1.0)*(adr2*cn2 + adr + 1.0)))
			+ gmp2 * (3.0 / 2.0)*((-2.0*theta - 1.0 + 5.0*theta2)*(eccdp*sinta + tadp - meanAnom)) + (3.0 + 2.0*theta - 5.0*theta2)*(gmp2*(1.0 / 4.0)*(eccdp*sn3fgd + 3.0*(sn2gta + eccdp * snf2gd)));
		blgh = fmod(blgh, PI2);
		if (blgh < 0.0)
		{
			blgh = blgh + PI2;
		}

		double dlte = dlt1e + ((1.0 / 2.0)*cn2*((3.0*(1.0 / (cn2*cn2*cn2))*gm2*(1.0 - theta2)*cs2gta*(3.0*eccdp*costa2 + 3.0*costa + eccdp2 * costa*costa2 + eccdp))
			- (gmp2*(1.0 - theta2)*(3.0*csf2gd + cs3fgd)) + (3.0*theta2 - 1.0)*gm2*(1.0 / (cn2*cn2*cn2))*(eccdp*cn + (eccdp / (1.0 + cn)) + 3.0*eccdp*costa2 + 3.0*costa + eccdp2 * costa*costa2)));
		double eccdpdl2 = eccdpdl * eccdpdl;
		double eccdpde2 = (eccdp + dlte)*(eccdp + dlte);

		double ecc = sqrt(eccdpdl2 + eccdpde2);
		double sinDH2 = sinDH * sinDH;
		double squar = (dltI*cosI2*(1.0 / 2.0) + sinI2)*(dltI*cosI2*(1.0 / 2.0) + sinI2);
		double sqrI = sqrt(sinDH2 + squar);

		double inc = 2 * asin(sqrI);
		inc = fmod(inc, PI2);

		double ma, raan, aop;
		if (ecc <= 1.0e-11)
		{
			aop = 0.0;
			if (inc <= 1.0e-7)
			{
				raan = 0.0;
				ma = blgh;
			}
			else
			{
				double arg1 = sinDH * cosraandp + sinraandp * ((1.0 / 2.0)*dltI*cosI2 + sinI2);
				double arg2 = cosraandp * ((1.0 / 2.0)*dltI*cosI2 + sinI2) - (sinDH*sinraandp);
				raan = atan2(arg1, arg2);
				ma = blgh - aop - raan;
			}
		}
		else
		{
			double arg1 = eccdpdl * cosMADP + (eccdp + dlte)*sinMADP;
			double arg2 = (eccdp + dlte)*cosMADP - (eccdpdl*sinMADP);
			ma = atan2(arg1, arg2);
			ma = fmod(ma, PI2);

			if (inc <= 1.0e-7)
			{
				raan = 0.0;
				aop = blgh - raan - ma;
			}
			else
			{
				double arg1 = sinDH * cosraandp + sinraandp * ((1.0 / 2.0)*dltI*cosI2 + sinI2);
				double arg2 = cosraandp * ((1.0 / 2.0)*dltI*cosI2 + sinI2) - (sinDH*sinraandp);
				raan = atan2(arg1, arg2);
				aop = blgh - ma - raan;
			}
		}

		if (ma < 0.0)
		{
			ma = ma + PI2;
		}

		raan = fmod(raan, PI2);
		if (raan < 0)
		{
			raan = raan + PI2;
		}

		aop = fmod(aop, PI2);
		if (aop < 0.0)
		{
			aop = aop + PI2;
		}

		/*
		//Lyddane Cohen Correction
		double cosI2osc = cos(inc)*cos(inc);
		double taosc = MeanToTrueAnomaly(ma, ecc);
		double cs2gtaosc = cos(2.0*aop + 2.0*taosc);
		double cnosc = sqrt(1.0 - ecc * ecc);
		double adrosc = (1.0 + ecc * cos(taosc)) / (1.0 - ecc * ecc);
		double adrosc3 = adrosc*adrosc*adrosc;
		double Xi = (-1.0 + 3.0*cosI2osc)*(adrosc3 - cnosc*cnosc*cnosc) + 3.0*(1.0 - cosI2osc)*adrosc3*cs2gtaosc;

		double ecc2 = ecc * ecc;
		double SARG = 1.0 - ecc2;
		double AFPRIM = MeanToTrueAnomaly(ma, ecc);
		theta = cos(inc);
		theta2 = theta * theta;
		cn = sqrt(SARG);
		cn2 = cn * cn;
		double cn3 = cn2 * cn;
		double SARG3 = 1.0 - 3.0*theta2;
		double DA1 = 102.0*SARG3;

		double DA2 = cos(aop);
		double DA3 = sin(aop);
		double DA4 = cos(AFPRIM);
		double DA5 = sin(AFPRIM);
		double ADVERR = (1.0 + ecc * DA4) / SARG;
		double DA7 = DA3 * DA4 + DA2 * DA5;
		double DA72 = DA7 * DA7;
		double PH20 = ADVERR * ADVERR*ADVERR;
		double Xitest = DA1 + (302.0*(1.0 - theta2)*(1.0 - DA72 * DA72) - DA1)*PH20*cn3;

		double A0 = -5016.0*(cn2*(1.0-theta2*(3.6-theta2))+0.8*cn*(1.0-theta2*(6.0-DA12))-(1.0-theta2*(12.0+D10)));
		double A1 = 203.0/PGAM52+cn*SARG3;
		double A6 = 108.0*ecc2*(1.0-theta2*(16.0-15.0*theta2));
		double A4 = 2.0*ecc*DA8;
		double CAPC=DA9/cn3*(A0+XI*(A1-cn*XI)+(302.0*DA8+A4*DA4)*(1.0-2.0*DA12)+A4*DA5*DA6*DA7*A6*(1.0-2.0*DA32));


		//double Xi = (-1.0 + 3.0*theta2)*(adr3 - cn * cn*cn) + 3.0*(1.0 - cosI2)*adr3*cs2gta;
		double cn7 = cn2*cn2*cn2*cn;
		double test = (1.0 / (sma*sma*sma))*(bk2*Xi*(sma*sma - bk2 * Xi + (3.0 / 2.0)*bk2 / (cn*cn*cn)*(1.0 - 3.0*theta2)) - (bk2*bk2 / (16.0*cn7))*(15.0*cn2*(1.0 - (18.0 / 5.0)*theta2 + theta4)
			+ 12.0*cn*(1.0 - 6.0*theta2 + 9.0*theta4) - 15.0*(1.0 - 2.0*theta2 - 7.0*theta4) + 6.0*eccdp2*(1.0 - 16.0*theta2 + 15.0*theta4)*cs2gd)
			+ (9.0*bk2*bk2 / (2.0*cn7))*(1.0 - 6.0*theta2 + 5.0*theta4)*(cs2gta + eccdp * csf2gd + (1.0 / 3.0)*eccdp*cs3fgd));

		sma = smadp + test;*/

		out.a = sma * re;
		out.e = ecc;
		out.g = aop;
		out.h = raan;
		out.i = inc;
		out.l = ma;

		if (pseudostate != 0)
		{
			out.i = PI - out.i;
			out.h = PI2 - out.h;
		}

		return out;
	}

	void BrouwerSecularRates(CELEMENTS coe_osc, CELEMENTS coe_mean, double &l_dot, double &g_dot, double &h_dot)
	{
		double mu, n0, eccdp2, cn, cn2, theta, theta2, theta3, theta4, k2, k4, gm2, gm4, gmp2, gmp4, J2, J3, J4, R_e;
		double esing, ecosg, L, u, f, sin_lat, R, ainv;

		mu = mu_Earth;
		J2 = J2_Earth;
		J3 = J3_Earth;
		J4 = J4_Earth;
		R_e = EARTH_RADIUS_GRAV;

		n0 = sqrt(mu / pow(coe_mean.a, 3));
		eccdp2 = coe_mean.e * coe_mean.e;
		cn2 = 1.0 - eccdp2;
		cn = sqrt(cn2);
		theta = cos(coe_mean.i);
		theta2 = theta * theta;
		theta3 = theta2 * theta;
		theta4 = theta2 * theta2;
		k2 = J2 * pow(R_e, 2) / 2.0;
		k4 = -3.0 * J4*pow(R_e, 4) / 8.0;
		gm2 = k2 / pow(coe_mean.a, 2);
		gm4 = k4 / pow(coe_mean.a, 4);
		gmp2 = gm2 / pow(cn2, 2);
		gmp4 = gm4 / pow(cn2, 4);

		esing = coe_osc.e*sin(coe_osc.g);
		ecosg = coe_osc.e*cos(coe_osc.g);
		L = coe_osc.l + coe_osc.g;
		u = L + (2.0*ecosg*sin(L) - 2.0*esing*cos(L))*(1.0 + 5.0 / 4.0*ecosg*cos(L) + esing * sin(L));
		f = u - coe_osc.g;
		sin_lat = sin(u)*sin(coe_osc.i);
		R = coe_osc.a*(1.0 - coe_osc.e*coe_osc.e) / (1.0 + coe_osc.e*cos(f));
		ainv = 1.0 / coe_osc.a + J2 * pow(R_e, 2) / pow(R, 3)*(1.0 - 3.0*pow(sin_lat, 2)) + J3 * pow(R_e, 3) / pow(R, 4)*(3.0*sin_lat - 5.0*pow(sin_lat, 3)) -
			J4 * pow(R_e, 4) / pow(R, 5)*(1.0 - 10.0*pow(sin_lat, 2) + 35.0 / 3.0*pow(sin_lat, 4));
		l_dot = sqrt(mu*pow(ainv, 3));

		//l_dot = n0 + n0 * cn*(gmp2*(3.0 / 2.0*(3.0*theta2 - 1.0) + 3.0 / 32.0*gmp2*(25.0*cn2 + 16.0*cn - 15.0 + (30.0 - 96.0*cn - 90.0*cn2)*theta2
		//	+ (105.0 + 144.0*cn + 25.0*cn2)*theta4)) + 15.0 / 16.0*gmp4*eccdp2*(3.0 - 30.0*theta2 + 35.0*theta4));
		g_dot = n0 * (gmp2*(3.0 / 2.0*(5.0*theta2 - 1.0) + 3.0 / 32.0*gmp2*(25.0*cn2 + 24.0*cn - 35.0
			+ (90.0 - 192.0*cn - 126.0*cn2)*theta2 + (385.0 + 360.0*cn + 45.0*cn2)*theta4))
			+ 5.0 / 16.0*gmp4*(21.0 - 9.0*cn2 + (126.0*cn2 - 270.0)*theta2 + (385.0 - 189.0*cn2)*theta4));
		h_dot = n0 * (gmp2*(3.0 / 8.0*gmp2*((9.0*cn2 + 12.0*cn - 5.0)*theta - (35.0 + 36.0*cn + 5.0*cn2)*theta3) - 3.0*theta)
			+ 5.0 / 4.0*gmp4*theta*(5.0 - 3.0*cn2)*(3.0 - 7.0*theta2));
	}

	CELEMENTS OsculatingToBrouwerMeanLong(CELEMENTS osc, double mu)
	{
		VECTOR3 R, V;
		KeplerianToCartesian(osc, mu, R, V);
		return CartesianToBrouwerMeanLong(R, V, mu);
	}

	CELEMENTS CartesianToBrouwerMeanLong(VECTOR3 R, VECTOR3 V, double mu)
	{
		VECTOR3 R0, V0;
		CELEMENTS out;
		double tol = 1.0e-8;
		int maxiter = 75;
		R0 = R;
		V0 = V;

		CELEMENTS kep = CartesianToKeplerian(R, V, mu);
		out = kep;

		if ((kep.e > 0.99) || (kep.e < 0.0))
		{
			//Error
			return out;
		}
		double radper = (kep.a*(1.0 - kep.e));
		if (radper < 3000.0e3)
		{
			//Error
			return out;
		}
		if (kep.i > PI)
		{
			//Error
			return out;
		}
		int pseudostate = 0;
		if (kep.i > 175.0*RAD)
		{
			kep.i = PI - kep.i;
			kep.h = -kep.h;
			KeplerianToCartesian(kep, mu, R0, V0);
			pseudostate = 1;
		}

		CELEMENTS blmean = kep;
		CELEMENTS kep2;
		kep2 = BrouwerMeanLongToOsculatingElements(kep);
		CELEMENTS blmean2;

		CELEMENTS aeq, aeq2, aeqmean, aeqmean2;

		aeq.a = kep.a;
		aeq.e = kep.e*sin(kep.g + kep.h);
		aeq.i = kep.e*cos(kep.g + kep.h);
		aeq.h = sin(kep.i / 2.0)*sin(kep.h);
		aeq.g = sin(kep.i / 2.0)*cos(kep.h);
		aeq.l = kep.h + kep.g + kep.l;

		aeq2.a = kep2.a;
		aeq2.e = kep2.e*sin(kep2.g + kep2.h);
		aeq2.i = kep2.e*cos(kep2.g + kep2.h);
		aeq2.h = sin(kep2.i / 2.0)*sin(kep2.h);
		aeq2.g = sin(kep2.i / 2.0)*cos(kep2.h);
		aeq2.l = kep2.h + kep2.g + kep2.l;

		aeqmean.a = blmean.a;
		aeqmean.e = blmean.e*sin(blmean.g + blmean.h);
		aeqmean.i = blmean.e*cos(blmean.g + blmean.h);
		aeqmean.h = sin(blmean.i / 2.0)*sin(blmean.h);
		aeqmean.g = sin(blmean.i / 2.0)*cos(blmean.h);
		aeqmean.l = blmean.h + blmean.g + blmean.l;

		aeqmean2 = aeqmean + (aeq - aeq2);

		double emag = 0.9;
		double emag_old = 1.0;
		int ii = 0;
		VECTOR3 R2, V2, Rtemp, Vtemp;

		while (emag > tol)
		{
			blmean2.a = aeqmean2.a;
			blmean2.e = sqrt(aeqmean2.e*aeqmean2.e + aeqmean2.i*aeqmean2.i);
			if ((aeqmean2.h*aeqmean2.h + aeqmean2.g*aeqmean2.g) <= 1.0)
				blmean2.i = acos2(1.0 - 2.0*(aeqmean2.h*aeqmean2.h + aeqmean2.g*aeqmean2.g));
			if ((aeqmean2.h*aeqmean2.h + aeqmean2.g*aeqmean2.g) > 1.0)
				blmean2.i = acos2(1.0 - 2.0*1.0);

			blmean2.h = atan2(aeqmean2.h, aeqmean2.g);
			if (blmean2.h < 0)
			{
				blmean2.h = blmean2.h + PI2;
			}
			blmean2.g = atan2(aeqmean2.e, aeqmean2.i) - blmean2.h;
			blmean2.l = aeqmean2.l - atan2(aeqmean2.e, aeqmean2.i);

			kep2 = BrouwerMeanLongToOsculatingElements(blmean2);
			KeplerianToCartesian(kep2, mu, R2, V2);
			Rtemp = R0 - R2;
			Vtemp = V0 - V2;

			emag = sqrt(pow(Rtemp.x, 2.0) + pow(Rtemp.y, 2.0) + pow(Rtemp.z, 2.0) + pow(Vtemp.x, 2.0) + pow(Vtemp.y, 2.0) + pow(Vtemp.z, 2.0)) / sqrt(pow(R0.x, 2.0) + pow(R0.y, 2.0)
				+ pow(R0.z, 2.0) + pow(V0.x, 2.0) + pow(V0.y, 2.0) + pow(V0.z, 2.0));

			if (emag_old > emag)
			{
				emag_old = emag;

				aeq2.a = kep2.a;
				aeq2.e = kep2.e*sin(kep2.g + kep2.h);
				aeq2.i = kep2.e*cos(kep2.g + kep2.h);
				aeq2.h = sin(kep2.i / 2.0)*sin(kep2.h);
				aeq2.g = sin(kep2.i / 2.0)*cos(kep2.h);
				aeq2.l = kep2.h + kep2.g + kep2.l;

				aeqmean = aeqmean2;
				aeqmean2 = aeqmean + (aeq - aeq2);
			}
			else
			{
				//Error
				break;
			}
			if (ii > maxiter)
			{
				//Error
				break;
			}
			ii = ii + 1;
		}

		blmean.a = aeqmean.a;
		blmean.e = sqrt(aeqmean.e*aeqmean.e + aeqmean.i*aeqmean.i);
		if ((aeqmean.h*aeqmean.h + aeqmean.g*aeqmean.g) <= 1.0)
			blmean.i = acos2(1.0 - 2.0*(aeqmean.h*aeqmean.h + aeqmean.g*aeqmean.g));
		if ((aeqmean.h*aeqmean.h + aeqmean.g*aeqmean.g) > 1.0)
			blmean.i = acos2(1.0 - 2.0*1.0);

		blmean.h = atan2(aeqmean.h, aeqmean.g);
		if (blmean.h < 0)
		{
			blmean.h = blmean.h + PI2;
		}
		blmean.g = atan2(aeqmean.e, aeqmean.i) - blmean.h;
		blmean.l = aeqmean.l - atan2(aeqmean.e, aeqmean.i);

		if (pseudostate != 0)
		{
			blmean.i = PI - blmean.i;
			blmean.h = -blmean.h;
		}

		blmean.h = fmod(blmean.h, PI2);
		blmean.g = fmod(blmean.g, PI2);
		blmean.l = fmod(blmean.l, PI2);
		if (blmean.h < 0.0)
		{
			blmean.h = blmean.h + PI2;
		}
		if (blmean.g < 0.0)
		{
			blmean.g = blmean.g + PI2;
		}
		if (blmean.l < 0.0)
		{
			blmean.l = blmean.l + PI2;
		}

		return blmean;
	}

	double timetoapo(VECTOR3 R, VECTOR3 V, double mu, int s)
	{
		//s = 1: ensure the next apoapsis is returned

		OELEMENTS coe;
		double a, chi, alpha, r0, vr0, dt;

		coe = coe_from_sv(R, V, mu);
		//[h e RA incl w TA a]

		a = coe.h*coe.h / mu / (1.0 - coe.e*coe.e);

		double E_0;
		E_0 = 2 * atan(sqrt((1.0 - coe.e) / (1.0 + coe.e))*tan(coe.TA / 2.0));
		chi = sqrt(a)*(PI - E_0);

		alpha = 1.0 / a;

		r0 = length(R);
		vr0 = dotp(R, V) / r0;
		dt = kepler_U_equation(chi, r0, vr0, alpha, mu);

		if (s == 0 || dt >= 0)
		{
			return dt;
		}

		double T_P = period(R, V, mu);

		return dt + T_P;
	}

	double timetoperi(VECTOR3 R, VECTOR3 V, double mu, int s)
	{
		OELEMENTS coe;
		double a, chi, alpha, r0, vr0, dt;

		coe = coe_from_sv(R, V, mu);
		//[h e RA incl w TA a]

		a = coe.h*coe.h / mu / (1.0 - coe.e*coe.e);

		if (coe.e > 1.0)
		{
			double F;
			F = log((sqrt(coe.e + 1.0) + sqrt(coe.e - 1.0)*tan(coe.TA / 2.0)) / (sqrt(coe.e + 1.0) - sqrt(coe.e - 1.0)*tan(coe.TA / 2.0)));
			chi = -sqrt(-a)*F;
		}
		else if (coe.e == 1)
		{
			chi = -coe.h / sqrt(mu)*tan(coe.TA / 2.0);
		}
		else
		{
			double E_0;
			E_0 = 2.0 * atan(sqrt((1.0 - coe.e) / (1.0 + coe.e))*tan(coe.TA / 2.0));
			chi = -sqrt(a)*E_0;
		}

		alpha = 1.0 / a;

		r0 = length(R);
		vr0 = dotp(R, V) / r0;
		dt = kepler_U_equation(chi, r0, vr0, alpha, mu);

		if (s == 0 || dt >= 0)
		{
			return dt;
		}

		double T_P = period(R, V, mu);

		return dt + T_P;
	}

	double kepler_U_equation(double x, double ro, double vro, double a, double mu)
	{
		return (ro*vro / sqrt(mu)*x*x*stumpC(a*x*x) + (1.0 - a * ro)*x*x*x*stumpS(a*x*x) + ro * x) / sqrt(mu);
	}

	void RADUP(VECTOR3 R_W, VECTOR3 V_W, VECTOR3 R_C, double mu, VECTOR3 &R_W1, VECTOR3 &V_W1)
	{
		double theta, dt;

		theta = sign(dotp(crossp(R_W, R_C), crossp(R_W, V_W)))*acos2(dotp(R_W / length(R_W), R_C / length(R_C)));
		time_theta(R_W, V_W, theta, mu, R_W1, V_W1, dt);
	}

	void ITER(double &c, int &s, double e, double &p, double &x, double &eo, double &xo, double dx0)
	{
		double dx;

		if (c == 0)
		{
			dx = dx0;
			c = c + 1.0;eo = e;xo = x;x = x - dx;
		}
		else if (c == 0.5)
		{
			dx = e / p;
			c = c + 1.0;eo = e;xo = x;x = x - dx;
		}
		else
		{
			if (e - eo == 0)
			{
				dx = 3.0*dx0;
				c = c + 1.0;eo = e;xo = x;x = x - dx;
			}
			else
			{
				p = (e - eo) / (x - xo);
				if (c > 30)
				{
					s = 1;
				}
				else
				{
					dx = e / p;
					c = c + 1.0;eo = e;xo = x;x = x - dx;
				}
			}
		}
	}

	CELEMENTS CELEMENTS::operator+(const CELEMENTS& c) const
	{
		CELEMENTS result;

		result.a = this->a + c.a;
		result.e = this->e + c.e;
		result.i = this->i + c.i;
		result.h = this->h + c.h;
		result.g = this->g + c.g;
		result.l = this->l + c.l;

		return result;
	}

	CELEMENTS CELEMENTS::operator-(const CELEMENTS& c) const
	{
		CELEMENTS result;

		result.a = this->a - c.a;
		result.e = this->e - c.e;
		result.i = this->i - c.i;
		result.h = this->h - c.h;
		result.g = this->g - c.g;
		result.l = this->l - c.l;

		return result;
	}

	void SS2HHMMSS(double val, double& hh, double& mm, double& ss)
	{
		val = round(val);
		hh = floor(val / 3600.0);
		mm = floor(fmod(val, 3600.0) / 60.0);
		ss = fmod(val, 60.0);
	}

	void GMT2String(char* buf, double GMT, int Day)
	{
		//Format: DDD:HH:MM:SS.SSS
		GMT = round(GMT * 1000.0) / 1000.0;
		sprintf_s(buf, 100, "%03.0lf:%02.0lf:%02.0lf:%06.3lf", floor(GMT / 86400.0) + (double)Day, floor(fmod(GMT, 86400.0) / 3600.0), floor(fmod(GMT, 3600.0) / 60.0), fmod(GMT, 60.0));
	}

	void GMT2String2(char* buf, double GMT, int Day)
	{
		//Format: DDD:HH:MM:SS.SS
		GMT = round(GMT * 100.0) / 100.0;
		sprintf_s(buf, 100, "%03.0lf:%02.0lf:%02.0lf:%05.2lf", floor(GMT / 86400.0) + (double)Day, floor(fmod(GMT, 86400.0) / 3600.0), floor(fmod(GMT, 3600.0) / 60.0), fmod(GMT, 60.0));
	}

	void MET2String(char* buf, double MET)
	{
		// Format: DDD:HH:MM:SS.SSS

		bool neg = (MET < 0.0);

		MET = round(abs(MET) * 1000.0) / 1000.0;

		if (neg == false)
		{
			sprintf_s(buf, 100, "%03.0f:%02.0f:%02.0f:%06.3f", floor(MET / 86400.0), floor(fmod(MET, 86400.0) / 3600.0), floor(fmod(MET, 3600.0) / 60.0), fmod(MET, 60.0));
		}
		else
		{
			sprintf_s(buf, 100, "-%03.0f:%02.0f:%02.0f:%06.3f", floor(MET / 86400.0), floor(fmod(MET, 86400.0) / 3600.0), floor(fmod(MET, 3600.0) / 60.0), fmod(MET, 60.0));
		}
	}

	void MET2String2(char* buf, double MET)
	{
		// Format: HHH:MM:SS

		MET = round(MET);

		sprintf_s(buf, 100, "%03.0f:%02.0f:%02.0f", floor(MET / 3600.0), floor(fmod(MET, 3600.0) / 60.0), fmod(MET, 60.0));
	}

	CoastIntegrator::CoastIntegrator(VECTOR3 R00, VECTOR3 V00, double T0, double deltat)
	{
		K = 0.3;
		dt_lim = 4000;

		R_E = OrbMech::EARTH_RADIUS_GRAV;
		mu = OrbMech::mu_Earth;
		JCoeff[0] = OrbMech::J2_Earth;
		JCoeff[1] = OrbMech::J3_Earth;
		JCoeff[2] = OrbMech::J4_Earth;

		this->R00 = R00;
		this->V00 = V00;
		R0 = R00;
		V0 = V00;
		t_0 = T0;
		t = T0;
		tau = 0;
		t_F = t_0 + deltat;
		delta = _V(0, 0, 0);
		nu = _V(0, 0, 0);
		R_CON = R0;
		V_CON = V0;
		x = 0;
		rect1 = 0.75*OrbMech::power(2.0, 22.0);
		rect2 = 0.75*OrbMech::power(2.0, 3.0);

		U_Z = _V(0, 0, 1);
		R2 = V2 = _V(0, 0, 0);
	}

	CoastIntegrator::~CoastIntegrator()
	{

	}

	bool CoastIntegrator::iteration()
	{
		double rr, dt_max, dt, h, x_apo, gamma, s, alpha_N, x_t, Y;
		VECTOR3 alpha, R_apo, V_apo, R, a_d, ff;
		VECTOR3 k[3];

		R = R_CON;
		rr = length(R_CON);

		dt_max = 0.3*min(dt_lim, K*OrbMech::power(rr, 1.5) / sqrt(mu));
		Y = OrbMech::sign(t_F - t);
		dt = Y * min(abs(t_F - t), dt_max);

		if (length(delta) / length(R_CON) > 0.01 || length(delta) > rect1 || length(nu) > rect2)
		{
			R0 = R_CON + delta;
			V0 = V_CON + nu;
			R_CON = R0;
			V_CON = V0;
			delta = _V(0, 0, 0);
			nu = _V(0, 0, 0);// [0 0 0]';
			x = 0;
			tau = 0;
		}
		h = 0;
		alpha = delta;
		R_apo = R_CON;
		V_apo = V_CON;
		x_apo = x;
		for (int j = 0; j < 3; j++)
		{
			R = R_CON + alpha;
			a_d = adfunc(R);
			ff = f(alpha, R, a_d);
			k[j] = ff;
			if (j < 2)
			{
				h = h + 0.5*dt;
				alpha = delta + (nu + ff * h*0.5)*h;
				t = t + 0.5*dt;
				tau = tau + 0.5*dt;
				s = sqrt(mu) / length(R_apo)*0.5*dt;
				gamma = dotp(R_apo, V_apo) / (length(R_apo)*sqrt(mu)*2.0);
				alpha_N = 2.0 / length(R0) - OrbMech::power(length(V0), 2.0) / mu;
				x_t = x_apo + s * (1.0 - gamma * s*(1.0 - 2.0 * gamma*s) - 1.0 / 6.0 * (1.0 / length(R_apo) - alpha_N)*s*s);
				OrbMech::rv_from_r0v0(R0, V0, tau, R_CON, V_CON, mu, x_t);
			}
		}
		delta = delta + (nu + (k[0] + k[1] * 2.0)*dt*1.0 / 6.0)*dt;
		nu = nu + (k[0] + k[1] * 4.0 + k[2]) * 1.0 / 6.0 *dt;

		if (abs(t - t_F) < 1e-6)
		{
			R2 = R_CON + delta;
			V2 = V_CON + nu;

			return true;
		}
		return false;
	}

	VECTOR3 CoastIntegrator::f(VECTOR3 alpha, VECTOR3 R, VECTOR3 a_d) const
	{
		VECTOR3 R_CON;
		double q;

		R_CON = R - alpha;
		q = dotp((alpha - R * 2.0), alpha) / (OrbMech::power(length(R), 2.0));
		return -(R*fq(q) + alpha)*mu / OrbMech::power(length(R_CON), 3.0) + a_d;
	}

	double CoastIntegrator::fq(double q) const
	{
		return q * (3.0 + 3.0 * q + q * q) / (1.0 + OrbMech::power(1.0 + q, 1.5));
	}

	VECTOR3 CoastIntegrator::adfunc(VECTOR3 R) const
	{
		double r, costheta, P2, P3, P4, P5;
		VECTOR3 U_R, a_dP, a_d;
		a_dP = _V(0, 0, 0);
		r = length(R);
		U_R = unit(R);
		costheta = dotp(U_R, U_Z);
		P2 = 3.0 * costheta;
		P3 = 0.5 * (15.0 * costheta * costheta - 3.0);
		P4 = 1.0 / 3.0 * (7.0 * costheta * P3 - 4.0 * P2);
		P5 = 0.25 * (9.0 * costheta * P4 - 5.0 * P3);

		a_dP += (U_R * P3 - U_Z * P2) * JCoeff[0] * OrbMech::power(R_E / r, 2.0);
		a_dP += (U_R * P4 - U_Z * P3) * JCoeff[1] * OrbMech::power(R_E / r, 3.0);
		a_dP += (U_R * P5 - U_Z * P4) * JCoeff[2] * OrbMech::power(R_E / r, 4.0);

		a_dP *= mu / OrbMech::power(r, 2.0);

		a_d = a_dP;

		return a_d;
	}

	KeplerBeta::KeplerBeta()
	{
		R0 = V0 = _V(0, 0, 0);
		r0 = alpha = sqrt_alpha = sigma = sqrt_mu = 0.0;
		w = z = u = U0 = U1 = U2 = r = 0.0;
	}

	void KeplerBeta::Init(const VECTOR3& R0, const VECTOR3& V0, double sqrt_mu)
	{
		this->sqrt_mu = sqrt_mu;
		this->R0 = R0;
		this->V0 = V0;

		r0 = length(R0);
		alpha = 2.0 / r0 - dotp(V0, V0) / (sqrt_mu * sqrt_mu);
		sigma = dotp(R0, V0) / sqrt_mu;

		if (alpha > 0.0)
		{
			sqrt_alpha = sqrt(alpha);
		}
		else if (alpha < 0.0)
		{
			sqrt_alpha = sqrt(-alpha);
		}
		else
		{
			sqrt_alpha = 0.0;
		}
	}

	void KeplerBeta::Update(double beta, VECTOR3& R1, VECTOR3& V1, double& dt)
	{
		// Calculate Shepperd's w function
		if (alpha > 0.0)
		{
			// Elliptical
			w = tan(sqrt_alpha * beta * 0.25) / sqrt_alpha;
		}
		else if (alpha < 0.0)
		{
			// Hyperbolic
			w = tanh(sqrt_alpha * beta * 0.25) / sqrt_alpha;
		}
		else
		{
			// Parabolic
			w = beta * 0.25;
		}

		// Intermediate calculations
		z = alpha * w * w;
		z = z / (1.0 + z);
		U0 = 1.0 - 8.0 * z * (1.0 - z);
		U1 = 4.0 * (1.0 - 2.0 * z) * (1.0 - z) * w;
		U2 = 8.0 * pow(1.0 - z, 2) * w * w;

		// Final state
		R1 = R0 * (1.0 - 1.0 / r0 * U2) + V0 / sqrt_mu * (r0 * U1 + sigma * U2);
		r = length(R1);
		V1 = R0 * (-sqrt_mu / (r * r0) * U1) + V0 * (1.0 - 1.0 / r * U2);

		// Final time
		if (alpha != 0.0)
		{
			// Elliptical and hyperbolic
			dt = 1.0 / alpha * (beta - (1.0 - z) * (-8.0 * sigma * z + 4.0 * (1.0 - alpha * r0) * (1.0 - 2.0 * z) * w));
		}
		else
		{
			// Parabolic
			dt = r0 * beta + sigma * 0.5 * beta * beta + (1.0 / 6.0) * beta * beta * beta;
		}
		dt = dt / sqrt_mu;
	}

	PinesGravity::PinesGravity()
	{
		G_VEC = UR = R_EF = _V(0, 0, 0);
		R_INV = R0_ZERO = R0_N = F1 = F2 = F3 = F4 = DNM = AUXILIARY = 0.0;
		I = J = L = N = N1 = 0;
		for (int i = 0; i < 8; i++)
		{
			ZETA_REAL[i] = ZETA_IMAG[i] = 0.0;
			for (int j = 0; j < 2; j++)
			{
				MAT_A[i][j] = 0.0;
			}
		}
	}

	VECTOR3 PinesGravity::Calc(const MATRIX3& Rot, const VECTOR3& RSTATE, const double& MU, const double& R_E, const int& GMO, const int& GMD, const double* ZONAL, const double* CCOEF, const double* SCOEF)
	{
		//This function is based on the Space Shuttle onboard navigation (JSC internal note 79-FM-10)
		//INPUTS: Rot and RSTATE
		//OUTPUTS: G_VEC and R_EF

		//Null gravitation acceleration vector
		G_VEC = _V(0, 0, 0);
		//Transform position vector to planet fixed coordinates
		R_EF = mul(Rot, RSTATE);
		//Components of the planet fixed position unit vector
		R_INV = 1.0 / length(RSTATE);
		UR = R_EF * R_INV;
		//Starting values for recursive relations used in Pines formulation
		R0_ZERO = R_E * R_INV;
		R0_N = R0_ZERO * MU * R_INV * R_INV;
		MAT_A[0][1] = 3.0 * UR.z;
		MAT_A[1][1] = 3.0;
		ZETA_REAL[0] = 1.0;
		ZETA_IMAG[0] = 0.0;
		L = 1;
		AUXILIARY = 0.0;
		//Effects of tesseral harmonics, terms that depend on the vehicle's longitude
		for (I = 1; I <= GMO; I++)
		{
			ZETA_REAL[I] = UR.x * ZETA_REAL[I - 1] - UR.y * ZETA_IMAG[I - 1];
			ZETA_IMAG[I] = UR.x * ZETA_IMAG[I - 1] + UR.y * ZETA_REAL[I - 1];
		}
		for (N = 2; N <= GMD; N++)
		{
			//Derived Legendre functions by means of recursion formulas, multiplied by appropiate combinations of tesseral harmonics (Legendre polynomials shall be multiplied by
			//zonal harmonics coefficients), and stored as certain auxiliary variables F1-F4.
			MAT_A[N][0] = 0.0;
			MAT_A[N][1] = (2.0 * (double)N + 1.0) * MAT_A[N - 1][1];
			MAT_A[N - 1][0] = MAT_A[N - 1][1];
			MAT_A[N - 1][1] = UR.z * MAT_A[N][1];
			for (J = 2; J <= N; J++)
			{
				MAT_A[N - J][0] = MAT_A[N - J][1];
				MAT_A[N - J][1] = (UR.z * MAT_A[N - J + 1][1] - MAT_A[N - J + 1][0]) / ((double)J);
			}
			F1 = 0.0;
			F2 = 0.0;
			F3 = -MAT_A[0][0] * ZONAL[N - 1];
			F4 = -MAT_A[0][1] * ZONAL[N - 1];
			//If the maximum order of tesserals wanted has not been attained, do for N1=1 to N (these take into account contributions of tesseral and sectorial harmonics):
			if (N <= GMO)
			{
				for (N1 = 1; N1 <= N; N1++)
				{
					F1 = F1 + (double)N1 * MAT_A[N1 - 1][0] * (CCOEF[L - 1] * ZETA_REAL[N1 - 1] + SCOEF[L - 1] * ZETA_IMAG[N1 - 1]);
					F2 = F2 + (double)N1 * MAT_A[N1 - 1][0] * (SCOEF[L - 1] * ZETA_REAL[N1 - 1] - CCOEF[L - 1] * ZETA_IMAG[N1 - 1]);
					DNM = CCOEF[L - 1] * ZETA_REAL[N1] + SCOEF[L - 1] * ZETA_IMAG[N1];
					F3 = F3 + DNM * MAT_A[N1][0];
					F4 = F4 + DNM * MAT_A[N1][1];
					L++;
				}
			}
			//Multiply the sum of zonal and tesseral effects by appropiate distance-related factors, store the results as components of the acceleration vector G_VEC, and prepare for 
			//final computation by obtaining the intermediate scalar variable AUXILIARY, which accounts for an additional effect proportional to the unit radius vector UR.
			R0_N = R0_N * R0_ZERO;
			G_VEC.x = G_VEC.x + R0_N * F1;
			G_VEC.y = G_VEC.y + R0_N * F2;
			G_VEC.z = G_VEC.z + R0_N * F3;
			AUXILIARY = AUXILIARY + R0_N * F4;
		}
		//Lastly, the planet fixed acceleration vector shall be obtained and rotated to inertial coordinates
		G_VEC = G_VEC - UR * AUXILIARY;
		G_VEC = tmul(Rot, G_VEC);

		return G_VEC;
	}

	CoastIntegratorNewInputs::CoastIntegratorNewInputs()
	{
		R0 = V0 = _V(0, 0, 0);
		GMT0 = 0.0;
		dt_min = 0.0;
		dt_max = 24.0 * 3600.0;
		HMULT = 1.0;
		KFactor = 1.0;
		DRAG = false;
		IntegTermInd = 0;
		STOPVA = 0.0;
		GMD = 7;
		GMO = 7;

		sescnst = NULL;
	}

	CoastIntegratorNew::CoastIntegratorNew()
	{
		H = T = HRK = HP = HD2 = H2D2 = H2D8 = HD6 = 0.0;
		Y = YP = YPP = A_D = _V(0, 0, 0);
		RSTATE = VSTATE = _V(0, 0, 0);
		R_EM = R_ES = _V(0, 0, 0);
		TSTART = TIME = TRECT = DELT = 0.0;
		Q = RTBMAG = SIGMAC = 0.0;
		RTB = RDTB = _V(0, 0, 0);
		FUNCT = POLD = PNEW = GOLD = TS = 0.0;
		ISTOPS = INITE = 0;
		INITF = IEND = false;
		Rot = _M(0, 0, 0, 0, 0, 0, 0, 0, 0);

		MU = 3.98601e14;// OrbMech::mu_Earth;
		SQRT_MU = sqrt(MU);
		R_E = OrbMech::EARTH_RADIUS_GRAV;

		ZONAL[0] = -0.000000000e+00;
		ZONAL[1] = 1.082626684e-03;
		ZONAL[2] = -2.532656485e-06;
		ZONAL[3] = -1.619621591e-06;
		ZONAL[4] = -2.272960829e-07;
		ZONAL[5] = 5.406812391e-07;
		ZONAL[6] = -3.523599084e-07;

		CCOEF[0] = -2.414000000e-10;
		CCOEF[1] = 1.574460375e-06;
		CCOEF[2] = 2.192638529e-06;
		CCOEF[3] = 3.089892069e-07;
		CCOEF[4] = 1.005487781e-07;
		CCOEF[5] = -5.087993604e-07;
		CCOEF[6] = 7.841758598e-08;
		CCOEF[7] = 5.920994026e-08;
		CCOEF[8] = -3.984074118e-09;
		CCOEF[9] = -5.318030150e-08;
		CCOEF[10] = 1.055871684e-07;
		CCOEF[11] = -1.493006375e-08;
		CCOEF[12] = -2.299300290e-09;
		CCOEF[13] = 4.308224621e-10;
		CCOEF[14] = -5.986566987e-08;
		CCOEF[15] = 5.992912385e-09;
		CCOEF[16] = 1.185420727e-09;
		CCOEF[17] = -3.263617781e-10;
		CCOEF[18] = -2.155941069e-10;
		CCOEF[19] = 2.254349708e-12;
		CCOEF[20] = 2.048459953e-07;
		CCOEF[21] = 3.284327027e-08;
		CCOEF[22] = 3.527091516e-09;
		CCOEF[23] = -5.842135770e-10;
		CCOEF[24] = 6.857781011e-13;
		CCOEF[25] = -2.490816435e-11;
		CCOEF[26] = 2.025442967e-14;

		SCOEF[0] = 1.543100000e-09;
		SCOEF[1] = -9.038038066e-07;
		SCOEF[2] = 2.684248903e-07;
		SCOEF[3] = -2.114376124e-07;
		SCOEF[4] = 1.972225590e-07;
		SCOEF[5] = -4.491448728e-07;
		SCOEF[6] = 1.481778683e-07;
		SCOEF[7] = -1.200776676e-08;
		SCOEF[8] = 6.525714254e-09;
		SCOEF[9] = -8.085869477e-08;
		SCOEF[10] = -5.232919362e-08;
		SCOEF[11] = -7.097342369e-09;
		SCOEF[12] = 3.867123359e-10;
		SCOEF[13] = -1.648182626e-09;
		SCOEF[14] = 2.068411751e-08;
		SCOEF[15] = -4.649303571e-08;
		SCOEF[16] = 1.871636850e-10;
		SCOEF[17] = -1.784502850e-09;
		SCOEF[18] = -4.329813372e-10;
		SCOEF[19] = -5.526093665e-11;
		SCOEF[20] = 6.985030964e-08;
		SCOEF[21] = 9.269671138e-09;
		SCOEF[22] = -3.059438805e-09;
		SCOEF[23] = -2.628938427e-10;
		SCOEF[24] = 6.277781719e-12;
		SCOEF[25] = 1.053569303e-11;
		SCOEF[26] = 4.534042272e-13;
	}

	void CoastIntegratorNew::CALC(const CoastIntegratorNewInputs& in, CoastIntegratorNewOutputs& out)
	{
		Init(in);
		//Initialization pass in forcing function and editor
		EffectiveForcesRoutine();
		IntegrationTerminationControlRoutine();
		while (IEND == false)
		{
			//Step
			Step();
			//Edit
			IntegrationTerminationControlRoutine();
		}

		out.R1 = RSTATE;
		out.V1 = VSTATE;
		out.GMT1 = TIME;
		out.ISTOPS = ISTOPS;
		out.IERROR = 0;
	}

	void CoastIntegratorNew::Init(const CoastIntegratorNewInputs& in)
	{
		inp = in;

		IEND = false;

		H = 0.0625 * sqrt(6378165.0) * in.HMULT;
		HP = HD2 = H2D2 = H2D8 = HD6 = 0.0;

		TSTART = in.GMT0;
		T = 0.0;
		TRECT = 0.0;
		Y = YP = _V(0, 0, 0);
		INITF = false;
		INITE = 0;
		ISTOPS = in.IntegTermInd;

		kepler.Init(in.R0, in.V0, SQRT_MU);
	}

	void CoastIntegratorNew::IntegrationTerminationControlRoutine()
	{
		if (INITE != 1)
		{
			// Check for rectification
			double TEMP1;
			if (dotp(Y, Y) / dotp(RSTATE, RSTATE) > EPSQR)
			{
				Rectification();
			}
			else
			{
				TEMP1 = dotp(YP, YP);
				TEMP1 *= MU / dotp(RTB, RTB);

				if (TEMP1 / dotp(VSTATE, VSTATE) > EPSQV)
				{
					Rectification();
				}
			}
		}

		// Write ephemeris here?

		// TERMINATION CONTROL
		// Calculate total time since TSTART
		double TTIME = abs(TRECT + DELT);
		if (TTIME < inp.dt_min)
		{
			IEND = false;
			return;
		}

		// Branch on stop indicator
		if (ISTOPS == 0)
		{
			// Time
			PNEW = TTIME - inp.dt_max;
		}
		else if (ISTOPS == 4 || ISTOPS == 5)
		{
			if (ISTOPS == 4)
			{
				// Argument of latitude
				FUNCT = OrbMech::ArgLat(RSTATE, VSTATE);
				PNEW = FUNCT - inp.STOPVA;
			}
			else
			{
				// Longitude
				double lat;
				OrbMech::latlong_from_r(RSTATE, lat, FUNCT);
				PNEW = FUNCT - inp.STOPVA - OrbMech::w_Earth * TIME;
			}

			// Modulo between -PI and PI
			if (PNEW > 0)
			{
				PNEW = fmod(PNEW + PI, PI2) - PI;
			}
			else
			{
				PNEW = fmod(PNEW - PI, PI2) + PI;
			}
		}
		else
		{
			if (ISTOPS == 1)
			{
				// Radius
				FUNCT = length(RSTATE);
			}
			else if (ISTOPS == 2)
			{
				// Altitude
				FUNCT = length(RSTATE) - OrbMech::EARTH_RADIUS_ORBITER;
			}
			else if (ISTOPS == 3)
			{
				// Sine of flight path angle
				FUNCT = dotp(unit(RSTATE), unit(VSTATE));
			}
			else
			{
				// Latitude
				double lng;
				OrbMech::latlong_from_r(RSTATE, FUNCT, lng);
			}
			PNEW = FUNCT - inp.STOPVA;
		}

		// Check if RCALC or H is small enough
		if (abs(PNEW) < 3.6e-7 || abs(H) < 1e-8)
		{
			IEND = true;
			return;
		}

		POLD = GOLD;
		GOLD = PNEW;

		if (INITE == 0)
		{
			// First pass
			INITE = -1;
		}
		else if (INITE == -1)
		{
			// Not bounded
			if (PNEW * POLD < 0.0)
			{
				// Found it
				INITE = 1;
				// Calculate new step
				H = -H * (1.0 + POLD / (PNEW - POLD));
				// Perform rectification
				Rectification();
			}
			else
			{
				// Bound has not occured
				// Check for maximum time
				if (TTIME > inp.dt_max)
				{
					// Switch to time mode
					ISTOPS = 0;
					// Step back
					POLD = GOLD = TTIME - inp.dt_max;
					H = -H;
				}
			}
		}
		else
		{
			// Bounded
			// Calculate new step
			H = -H * (1.0 + POLD / (PNEW - POLD));
		}
	}

	void CoastIntegratorNew::Step()
	{
		// Take 4 steps
		HRK = H / 4.0;

		NystromLear();
		NystromLear();
		NystromLear();
		NystromLear();
	}

	void CoastIntegratorNew::NystromLear()
	{
		VECTOR3 YS, YPS, F1, F2, F3;

		// Fourth-order Runge-Kutta method
		if (HRK != HP)
		{
			HD2 = HRK / 2.0;
			H2D2 = HD2 * HRK;
			H2D8 = H2D2 / 4.0;
			HD6 = HRK / 6.0;
			HP = HRK;
		}

		// Save base and build state for 2nd derivative (2nd term)
		F1 = YPP;
		YS = Y;
		YPS = YP;
		Y = YS + YPS * HD2 + F1 * H2D8;
		YP = YPS + F1 * HD2;
		T = T + HD2;
		// Get 2nd derivative (F2)
		EffectiveForcesRoutine();
		//Save F2 and build state for 2nd deriv evaluation F3
		F2 = YPP;
		YP = YPS + F2 * HD2;
		EffectiveForcesRoutine();
		F3 = YPP;
		Y = YS + YPS * HRK + F3 * H2D2;
		YP = YPS + F3 * HRK;
		T = T + HD2;
		// Get 2nd deriv F4
		EffectiveForcesRoutine();
		// Weighted sum for state at T + HRK
		Y = YS + (YPS + (F1 + F2 + F3) * HD6) * HRK;
		YP = YPS + (F1 + (F2 + F3) * 2.0 + YPP) * HD6;
		// Final acceleration
		EffectiveForcesRoutine();
	}

	void CoastIntegratorNew::EffectiveForcesRoutine()
	{
		//Calculates YPP (acceleration vector) and other derived variables

		//First calculate the real state vector
		UpdateState();
		//Then update the perturbing acceleration vector A_D
		AccelerationRoutine();
		//Finally calculate YPP
		CalculateSecondDerivative();
	}

	void CoastIntegratorNew::UpdateState()
	{
		//Given Y, YP and T calculate RSTATE, VSTATE, TIME, Rot and solar/lunar ephemerides
		if (INITF == false || T != TS)
		{
			if (INITF == false)
			{
				// TBD
				INITF = true;
			}

			// Store current independent variable
			TS = T;

			// Update two-body solution
			kepler.Update(T, RTB, RDTB, DELT);
			RTBMAG = length(RTB);

			// Calculate current time
			TIME = TSTART + TRECT + DELT;
			// Update ephemerides, rotation matrices etc.
			UpdateEphemerides();
		}

		// Calculate actual position vector
		RSTATE = RTB + Y;
		// Encke-Beta
		VSTATE = RDTB + YP * SQRT_MU / RTBMAG;
	}

	void CoastIntegratorNew::AccelerationRoutine()
	{
		// Given RSTATE, VSTATE, TIME, calculate disturbing acceleration A_D
		A_D = _V(0, 0, 0);
		A_D += GeopotentialRoutine();
		A_D += MoonAcceleration();
		A_D += SunAcceleration();
		A_D += DragAcceleration();
	}

	void CoastIntegratorNew::CalculateSecondDerivative()
	{
		Q = dotp((Y - RSTATE * 2.0), Y) / pow(length(RSTATE), 2.0);
		SIGMAC = dotp(RTB, RDTB) / SQRT_MU;
		YPP = (YP * SIGMAC - Y - RSTATE * fq(Q)) / RTBMAG + A_D * RTBMAG * RTBMAG / MU;
	}

	VECTOR3 CoastIntegratorNew::GeopotentialRoutine()
	{
		return pines.Calc(Rot, RSTATE, MU, R_E, inp.GMO, inp.GMD, ZONAL, CCOEF, SCOEF);
	}

	VECTOR3 CoastIntegratorNew::MoonAcceleration()
	{
		VECTOR3 R_MC, a_dM;
		double q_M;

		R_MC = RSTATE - R_EM;
		q_M = dotp(RSTATE - R_EM * 2.0, RSTATE) / dotp(R_EM, R_EM);
		a_dM = -(R_EM * fq(q_M) + RSTATE) * mu_Moon / pow(length(R_MC), 3);
		return a_dM;
	}

	VECTOR3 CoastIntegratorNew::SunAcceleration()
	{
		VECTOR3 R_SC, a_dS;
		double q_S;

		R_SC = RSTATE - R_ES;
		q_S = dotp(RSTATE - R_ES * 2.0, RSTATE) / dotp(R_ES, R_ES);
		a_dS = -(R_ES * fq(q_S) + RSTATE) * mu_Sun / pow(length(R_SC), 3);
		return a_dS;
	}

	VECTOR3 CoastIntegratorNew::DragAcceleration()
	{
		// TBD
		return _V(0, 0, 0);
	}

	void CoastIntegratorNew::UpdateEphemerides()
	{
		// Rotation matrix from inertial to Earth-fixed
		Rot = OrbMech::TEG_to_EF_Matrix(OrbMech::w_Earth, TIME);
		// Ephemerides
		R_ES = OrbMech::SUN(inp.sescnst->GMTBASE, TIME, inp.sescnst->M_TEG_TO_M50);
		R_EM = OrbMech::MOON(inp.sescnst->GMTBASE, TIME, inp.sescnst->M_TEG_TO_M50);
	}

	void CoastIntegratorNew::Rectification()
	{
		kepler.Init(RSTATE, VSTATE, SQRT_MU);
		Y = YP = _V(0, 0, 0);
		TRECT = TRECT + DELT;
		T = 0.0;
		INITF = false;
		EffectiveForcesRoutine();
	}

	double CoastIntegratorNew::fq(double q) const
	{
		//Encke-Term
		return q * (3.0 + 3.0 * q + q * q) / (1.0 + pow(1.0 + q, 1.5));
	}
}