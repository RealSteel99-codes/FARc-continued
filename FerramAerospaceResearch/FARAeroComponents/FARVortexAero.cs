using System;

namespace FerramAerospaceResearch.FARAeroComponents
{
    /// <summary>
    /// Modernized vortex lift, LERX (Leading Edge Root Extension), and winglet aerodynamics model.
    /// Implements the Polhamus Leading-Edge Suction Analogy, vortex burst criteria,
    /// downstream boundary layer energization (stall delay), ground effect calculations,
    /// and Whitcomb wingtip vortex diffusion (effective AR and Oswald efficiency boost).
    /// </summary>
    public static class FARVortexAero
    {
        public enum StrakeMode
        {
            Auto = 0,
            ForceLERX = 1,
            ForceWinglet = 2,
            ForceConventional = 3,
            ForceWaverider = 4
        }

        /// <summary>
        /// Geometric heuristic check for LERX / strakes:
        /// Low aspect ratio (slender) and sharp leading edge sweep (Lambda >= 48 deg).
        /// </summary>
        public static bool IsGeometricStrake(double aspectRatio, double sweepAngleDeg)
        {
            return aspectRatio > 0.05 && aspectRatio <= 1.85 && sweepAngleDeg >= 48.0;
        }

        /// <summary>
        /// Geometric check for winglets:
        /// Significant cant/dihedral angle relative to main wing (>= 35 deg, e.g. vertical or canted),
        /// moderate aspect ratio, and height-to-span ratio typical of wingtip devices.
        /// </summary>
        public static bool IsGeometricWinglet(double dihedralAngleDeg, double wingletSpan, double mainWingSpan)
        {
            if (mainWingSpan <= 0.1)
                return false;

            double heightRatio = wingletSpan / mainWingSpan;
            double absDihedral = Math.Abs(dihedralAngleDeg);

            // Canted/vertical surface (35° to 90°) with height ratio 0.04 to 0.45
            return absDihedral >= 35.0 && heightRatio >= 0.04 && heightRatio <= 0.45;
        }

        /// <summary>
        /// Calculates the effective Aspect Ratio multiplier and Oswald efficiency boost provided by a winglet.
        /// Uses Whitcomb's semi-empirical winglet formulation:
        /// Delta AR_eff = 1.8 * (h_winglet / b_wing) * sin(cantAngle)
        /// Delta e = 0.14 * sin(cantAngle) * (h_over_b / 0.15)
        /// </summary>
        public static void CalculateWingletEffect(
            double wingletSpan,
            double mainWingSpan,
            double cantAngleRad,
            out double arMultiplier,
            out double oswaldEfficiencyMultiplier)
        {
            if (mainWingSpan <= 0.1 || wingletSpan <= 0.01)
            {
                arMultiplier = 1.0;
                oswaldEfficiencyMultiplier = 1.0;
                return;
            }

            double h_over_b = Math.Min(0.40, wingletSpan / mainWingSpan);
            double sinCant = Math.Sin(Math.Abs(cantAngleRad));
            sinCant = Math.Max(0.2, sinCant); // clamp for canted winglets

            // Whitcomb's classical winglet AR increment: 1.8 * (h / b) * sin(cant)
            double deltaArFraction = 1.8 * h_over_b * sinCant;
            // Cap at 35% boost for extreme winglet heights to keep within physical limits
            deltaArFraction = Math.Min(0.35, Math.Max(0.0, deltaArFraction));
            arMultiplier = 1.0 + deltaArFraction;

            // Oswald efficiency factor increase from vortex diffusion at tip
            double deltaE = 0.14 * sinCant * (h_over_b / 0.15);
            deltaE = Math.Min(0.20, Math.Max(0.0, deltaE));
            oswaldEfficiencyMultiplier = 1.0 + deltaE;
        }

        private static double SmoothStep(double edge0, double edge1, double x)
        {
            double t = Math.Max(0.0, Math.Min(1.0, (x - edge0) / (edge1 - edge0)));
            return t * t * (3.0 - 2.0 * t);
        }

        /// <summary>
        /// Calculates the Polhamus vortex lift coefficient factor Kv based on sweep angle and Mach number.
        /// Slender deltas approach ~pi at low speed; vortex lift fades smoothly as M * cos(sweep) approaches 1.
        /// </summary>
        public static double CalculateKv(double sweepRad, double mach)
        {
            double absSweep = Math.Abs(sweepRad);
            double cosSweep = Math.Cos(absSweep);
            double sinSweep = Math.Sin(absSweep);

            // Slender delta baseline ~ pi, scaled by sin(sweep) so unswept wings have minimal vortex lift
            double baseKv = Math.PI * (0.35 + 0.65 * sinSweep);

            // Leading-edge normal Mach number: M_n = M * cos(sweep)
            // As M_n approaches 1.0, the leading edge becomes supersonic and leading-edge vortex lift fades
            double mn = Math.Abs(mach) * cosSweep;
            double fade = 1.0 - SmoothStep(0.75, 1.05, mn);

            return baseKv * fade;
        }

        /// <summary>
        /// Calculates the potential lift slope factor Kp:
        /// Subsonic uses Helmbold: pi*AR / (1 + sqrt(1 + (beta*AR/2)^2)), beta = sqrt(1 - M^2).
        /// Supersonic uses Ackeret 4/sqrt(M^2 - 1) (bounded by slender-wing limit), with a continuous transonic blend.
        /// </summary>
        public static double CalculateKp(double aspectRatio, double mach)
        {
            double ar = Math.Max(0.1, aspectRatio);
            double m = Math.Abs(mach);

            // Subsonic Helmbold
            double betaSub = Math.Sqrt(Math.Max(0.0, 1.0 - m * m));
            double halfBetaAr = 0.5 * betaSub * ar;
            double kpSub = (Math.PI * ar) / (1.0 + Math.Sqrt(1.0 + halfBetaAr * halfBetaAr));

            if (m <= 0.85)
                return kpSub;

            // Supersonic Ackeret (bounded at low supersonic Mach by slender-wing pi*AR/2)
            double betaSup = Math.Sqrt(Math.Max(0.25, m * m - 1.0));
            double kpSup = Math.Min(4.0 / betaSup, Math.PI * ar * 0.5);

            if (m >= 1.25)
                return kpSup;

            double blend = SmoothStep(0.85, 1.25, m);
            return kpSub * (1.0 - blend) + kpSup * blend;
        }

        /// <summary>
        /// Calculates the critical vortex burst (breakdown) angle of attack in radians.
        /// Higher sweep delays breakdown to higher angles of attack.
        /// Transonic shock-induced adverse pressure gradient lowers the burst angle.
        /// </summary>
        public static double CalculateBurstAoA(double sweepRad, double mach)
        {
            double sweepDeg = Math.Abs(sweepRad) * (180.0 / Math.PI);
            // Empirical baseline at M=0: 18 + 0.35*sweepDeg (60° -> 39°, 75° -> 44.25°).
            double baseBurstDeg = 18.0 + 0.35 * sweepDeg;

            // Transonic Mach compression lowers burst threshold
            double machFactor = 1.0 / Math.Sqrt(1.0 + 0.5 * mach * mach);
            double burstDeg = baseBurstDeg * machFactor;

            return burstDeg * (Math.PI / 180.0);
        }

        /// <summary>
        /// Computes the fraction of vortex breakdown (0 = fully coherent, 1 = fully burst).
        /// </summary>
        public static double CalculateBurstFraction(double absAoA, double burstAoA)
        {
            if (absAoA <= burstAoA)
                return 0.0;

            const double burstTransitionWidthRad = 15.0 * (Math.PI / 180.0);
            double burstFrac = (absAoA - burstAoA) / burstTransitionWidthRad;
            return Math.Min(1.0, Math.Max(0.0, burstFrac));
        }

        /// <summary>
        /// Computes Polhamus non-linear aerodynamic coefficients for a strake / LERX.
        /// Normal force: Cn = Kp * sin(alpha) * cos(alpha) + Kv * sin^2(alpha)
        /// Lift: Cl = Cn * cos(alpha)
        /// Induced Drag: Cdi = Cn * sin(alpha)
        /// </summary>
        public static void CalculateStrakeAero(
            double aoa,
            double mach,
            double aspectRatio,
            double sweepRad,
            out double cl,
            out double cdInduced,
            out double burstFraction,
            out double acShiftFraction)
        {
            double absAoA = Math.Abs(aoa);
            double sign = Math.Sign(aoa);
            if (sign == 0) sign = 1;

            double cosAoA = Math.Cos(absAoA);
            double sinAoA = Math.Sin(absAoA);

            double kp = CalculateKp(aspectRatio, mach);
            double kv = CalculateKv(sweepRad, mach);

            double burstAoA = CalculateBurstAoA(sweepRad, mach);
            burstFraction = CalculateBurstFraction(absAoA, burstAoA);

            // As vortex breaks down, suction lift collapses
            double effectiveKv = kv * (1.0 - 0.75 * burstFraction);

            // Normal force decomposition: CN = Kp*sin(a)*cos(a) + Kv*sin^2(a)
            double cnPotential = kp * sinAoA * cosAoA;
            double cnVortex = effectiveKv * sinAoA * sinAoA;
            double cnTotal = cnPotential + cnVortex;

            // Wind axes
            cl = sign * cnTotal * cosAoA;
            cdInduced = cnTotal * sinAoA;

            // Post-burst separated flow drag jump
            if (burstFraction > 0.0)
            {
                cdInduced += 1.3 * burstFraction * sinAoA * sinAoA;
            }

            // Aerodynamic Center shift: coherent vortex pulls AC aft;
            // burst causes loss of suction over the rear of the strake, causing pitch-up (shift forward).
            acShiftFraction = burstFraction * 0.25;
        }

        /// <summary>
        /// Calculates the stall angle delay bonus (in radians) provided to downstream main wing segments.
        /// Coherent leading-edge vortex energizes the downstream boundary layer and induces favorable axial pressure.
        /// </summary>
        public static double CalculateStallDelay(
            double strakeArea,
            double mainWingArea,
            double alignmentFactor,
            double strakeBurstFraction)
        {
            // Typical maximum stall delay for LERX-wing configurations (e.g. F/A-18, F-16) is ~+12° to +18°
            const double maxDelayRad = 15.0 * (Math.PI / 180.0);
            double areaWeight = Math.Min(1.0, (strakeArea * 2.2) / Math.Max(0.1, mainWingArea));
            double coherence = Math.Max(0.0, 1.0 - strakeBurstFraction);

            return maxDelayRad * areaWeight * Math.Max(0.0, alignmentFactor) * coherence;
        }

        /// <summary>
        /// Calculates Wieselsberger mirror-vortex ground effect parameters.
        /// </summary>
        /// <param name="altitudeAboveGround">Height of wing above surface (m)</param>
        /// <param name="wingSpan">Total wing span (m)</param>
        /// <param name="dragFactor">Induced drag reduction factor (<= 1.0)</param>
        /// <param name="liftSlopeMultiplier">Lift slope augmentation multiplier (>= 1.0)</param>
        public static void CalculateGroundEffect(
            double altitudeAboveGround,
            double wingSpan,
            out double dragFactor,
            out double liftSlopeMultiplier)
        {
            if (wingSpan <= 0.1 || altitudeAboveGround >= wingSpan * 1.5)
            {
                dragFactor = 1.0;
                liftSlopeMultiplier = 1.0;
                return;
            }

            double h_over_b = Math.Max(0.02, altitudeAboveGround / wingSpan);

            // Wieselsberger ground effect induced drag reduction formula:
            // x = (16 * h/b)^2, sigma = x / (1 + x)
            double x = 16.0 * h_over_b;
            double xSq = x * x;
            dragFactor = xSq / (1.0 + xSq);
            dragFactor = Math.Min(1.0, Math.Max(0.15, dragFactor));

            // Lift slope augmentation from reduced downwash
            liftSlopeMultiplier = 1.0 + (1.0 - dragFactor) * 0.22;
        }

        private static double CalculateHingeCompressibilityFactor(double mach)
        {
            double m = Math.Abs(mach);
            if (m <= 0.8)
                return 1.0 / Math.Sqrt(1.0 - m * m);

            if (m >= 1.25)
                return 1.0 / Math.Sqrt(Math.Max(0.25, m * m - 1.0));

            // Continuous transonic blend between M=0.8 (1.667) and M=1.25 (1.333)
            double fSub = 1.0 / Math.Sqrt(1.0 - 0.8 * 0.8);
            double fSup = 1.0 / Math.Sqrt(1.25 * 1.25 - 1.0);
            double t = SmoothStep(0.8, 1.25, m);
            return fSub * (1.0 - t) + fSup * t;
        }

        /// <summary>
        /// Calculates aerodynamic hinge moment (torque in N*m) on a control surface.
        /// H = Ch * q * S_tab * c_tab
        /// where Ch represents the aerodynamic moment required to deflect the surface away from trail:
        /// Ch = |Ch_delta| * |delta| + |Ch_alpha| * |alpha|
        /// </summary>
        /// <param name="dynamicPressurekPa">Dynamic pressure in kPa</param>
        /// <param name="surfaceArea">Area of control surface in m^2</param>
        /// <param name="chord">Mean chord of control surface in m</param>
        /// <param name="aoaRad">Angle of attack of the surface in radians</param>
        /// <param name="deflectionRad">Surface deflection in radians</param>
        /// <param name="mach">Flight Mach number</param>
        /// <returns>Aerodynamic hinge moment restoring torque in N*m</returns>
        public static double CalculateHingeMoment(
            double dynamicPressurekPa,
            double surfaceArea,
            double chord,
            double aoaRad,
            double deflectionRad,
            double mach)
        {
            // Dynamic pressure in Pascals (N/m^2)
            double q_Pa = dynamicPressurekPa * 1000.0;
            if (q_Pa <= 1.0 || surfaceArea <= 0.001 || chord <= 0.01)
                return 0.0;

            double prandtl = CalculateHingeCompressibilityFactor(mach);

            // Standard NACA empirical hinge moment derivative:
            // Ch_delta ~ -0.45 * prandtl, Ch_alpha ~ -0.20 * prandtl
            double ch_delta = 0.45 * prandtl;
            double ch_alpha = 0.20 * prandtl;

            // Torque required to hold deflection against dynamic air stream and angle of attack
            double Ch = (ch_delta * Math.Abs(deflectionRad)) + (ch_alpha * Math.Abs(aoaRad));

            return Ch * q_Pa * surfaceArea * chord;
        }

        /// <summary>
        /// Calculates the dynamic blowback allowable deflection limit given available actuator torque.
        /// Solves |delta_max| = (maxTorque/(q*S*c) - Ch_alpha*|alpha|) / Ch_delta,
        /// clamped between 0 and |desiredDeflectionDeg|, preserving sign.
        /// </summary>
        /// <param name="desiredDeflectionDeg">Pilot/SAS commanded deflection in degrees</param>
        /// <param name="dynamicPressurekPa">Dynamic pressure in kPa</param>
        /// <param name="surfaceArea">Area of control surface in m^2</param>
        /// <param name="chord">Mean chord of control surface in m</param>
        /// <param name="aoaRad">Angle of attack in radians</param>
        /// <param name="mach">Flight Mach number</param>
        /// <param name="maxTorqueNm">Actuator stall torque in N*m</param>
        /// <param name="blowbackRatio">Output fraction of commanded deflection achieved (0.0 to 1.0)</param>
        /// <returns>Allowed deflection in degrees</returns>
        public static double CalculateBlowbackDeflection(
            double desiredDeflectionDeg,
            double dynamicPressurekPa,
            double surfaceArea,
            double chord,
            double aoaRad,
            double mach,
            double maxTorqueNm,
            out double blowbackRatio)
        {
            double absDesiredDeg = Math.Abs(desiredDeflectionDeg);
            if (absDesiredDeg < 0.01 || maxTorqueNm <= 0.0)
            {
                blowbackRatio = 1.0;
                return desiredDeflectionDeg;
            }

            double q_Pa = dynamicPressurekPa * 1000.0;
            if (q_Pa <= 1.0 || surfaceArea <= 0.001 || chord <= 0.01)
            {
                blowbackRatio = 1.0;
                return desiredDeflectionDeg;
            }

            double prandtl = CalculateHingeCompressibilityFactor(mach);
            double ch_delta = 0.45 * prandtl;
            double ch_alpha = 0.20 * prandtl;

            double chMax = maxTorqueNm / (q_Pa * surfaceArea * chord);
            double maxDeltaRad = (chMax - ch_alpha * Math.Abs(aoaRad)) / ch_delta;
            double maxDeltaDeg = maxDeltaRad * (180.0 / Math.PI);

            double clampedDeg = Math.Max(0.0, Math.Min(absDesiredDeg, maxDeltaDeg));
            blowbackRatio = clampedDeg / absDesiredDeg;
            return Math.Sign(desiredDeflectionDeg) * clampedDeg;
        }

        /// <summary>
        /// Heuristic check for waverider geometry:
        /// Swept delta / wedge geometry (Lambda >= 44 deg) and moderate aspect ratio (AR &lt;= 3.2).
        /// Captures classic deltas (MiG-21, Concorde, F-106, XB-70) and lifting bodies.
        /// </summary>
        public static bool IsGeometricWaverider(double aspectRatio, double sweepAngleDeg)
        {
            return aspectRatio > 0.05 && aspectRatio <= 3.2 && sweepAngleDeg >= 44.0;
        }

        /// <summary>
        /// Calculates supersonic/hypersonic waverider compression lift and wave drag reduction.
        /// When Mach >= 1.8 and sweep angle exceeds or matches the Mach angle (mu = asin(1/M)),
        /// the planar oblique shock attaches to the leading edge. The post-shock high pressure is
        /// trapped completely beneath the lower wedge, creating compression lift with minimal tip leakage.
        /// </summary>
        /// <param name="aoaRad">Angle of attack in radians</param>
        /// <param name="mach">Flight Mach number</param>
        /// <param name="sweepRad">Leading edge sweep angle in radians</param>
        /// <param name="clCompression">Output compression lift coefficient</param>
        /// <param name="cdWave">Output wave drag coefficient</param>
        /// <param name="shockAttached">Whether the oblique shock is attached to the leading edge</param>
        public static void CalculateWaveriderHypersonicAero(
            double aoaRad,
            double mach,
            double sweepRad,
            out double clCompression,
            out double cdWave,
            out bool shockAttached)
        {
            double absAoA = Math.Abs(aoaRad);
            double signAoA = Math.Sign(aoaRad);
            if (signAoA == 0) signAoA = 1.0;

            if (mach < 1.8 || absAoA < 1e-4)
            {
                clCompression = 0.0;
                cdWave = 0.0;
                shockAttached = false;
                return;
            }

            // Normal Mach component relative to the swept leading edge
            double normalMach = mach * Math.Cos(sweepRad);

            // Maximum wedge angle before shock detachment (theta_max approximation for gamma=1.4)
            double thetaMaxRad = Math.Max(30.0 * (Math.PI / 180.0), 45.0 * (Math.PI / 180.0) * (1.0 - 1.0 / (mach * mach)));

            // Shock attachment: leading-edge normal Mach >= 0.55 (relaxed supersonic LE) and AoA <= thetaMax
            shockAttached = (normalMach >= 0.55) && (absAoA <= thetaMaxRad);

            const double gamma = 1.4;

            // Attached compression-lift branch
            double mTheta = mach * Math.Max(0.01, absAoA);
            double betaOverTheta = ((gamma + 1.0) / 4.0) + Math.Sqrt(Math.Pow((gamma + 1.0) / 4.0, 2) + 1.0 / Math.Max(0.01, mTheta * mTheta));
            double betaRad = Math.Min(Math.PI * 0.48, absAoA * betaOverTheta);
            double m1n = Math.Max(1.0, mach * Math.Sin(betaRad));
            double pRatioLower = 1.0 + (2.0 * gamma / (gamma + 1.0)) * (m1n * m1n - 1.0);
            double cpLower = (2.0 / (gamma * mach * mach)) * (pRatioLower - 1.0);
            double cpUpper = -Math.Min(2.0 / (gamma * mach * mach), 0.5 * cpLower);
            double deltaCp = cpLower - cpUpper;
            const double entrapmentFactor = 0.90;

            double clAttached = deltaCp * Math.Cos(absAoA) * entrapmentFactor * signAoA;
            double tareWaveDrag = 0.003 / Math.Sqrt(Math.Max(1.0, mach));
            double cdAttached = (deltaCp * Math.Sin(absAoA) * entrapmentFactor) + tareWaveDrag;

            // Detached Newtonian spillage branch
            double sinAoA = Math.Sin(absAoA);
            double cpNewtonian = 2.0 * sinAoA * sinAoA;
            double clNewtonian = cpNewtonian * Math.Cos(absAoA) * signAoA;
            double cdNewtonian = cpNewtonian * sinAoA;

            // Smoothly blend between attached and Newtonian branches across detachment boundaries
            double machAttachBlend = SmoothStep(0.45, 0.65, normalMach);
            double aoaAttachBlend = 1.0 - SmoothStep(thetaMaxRad * 0.90, thetaMaxRad * 1.10, absAoA);
            double attachWeight = machAttachBlend * aoaAttachBlend;

            clCompression = clAttached * attachWeight + clNewtonian * (1.0 - attachWeight);
            cdWave = cdAttached * attachWeight + cdNewtonian * (1.0 - attachWeight);
        }

        /// <summary>
        /// Calculates the induced slipstream velocity increment (m/s) from Actuator Disk Theory
        /// for a propeller or jet engine, plus the effective dynamic pressure multiplier on a
        /// downstream wing/control surface.
        /// </summary>
        public static void CalculatePropwashEffect(
            double thrustNewtons,
            double airDensity,
            double diskArea,
            double freestreamSpeed,
            double immersionFactor,
            out double slipstreamSpeed,
            out double qMultiplier)
        {
            if (thrustNewtons <= 1.0 || airDensity <= 0.001 || diskArea <= 0.05 || immersionFactor <= 0.001)
            {
                slipstreamSpeed = freestreamSpeed;
                qMultiplier = 1.0;
                return;
            }

            // Actuator disk theory: v_i = sqrt((v_inf/2)^2 + T / (2 * rho * A)) - v_inf/2
            double halfV = freestreamSpeed * 0.5;
            double vInduced = Math.Sqrt(halfV * halfV + thrustNewtons / (2.0 * airDensity * diskArea)) - halfV;

            // Fully developed downstream slipstream is v_inf + 2 * v_i
            double fullSlip = freestreamSpeed + 2.0 * vInduced;
            slipstreamSpeed = freestreamSpeed + (fullSlip - freestreamSpeed) * immersionFactor;

            double vRef = Math.Max(1.0, freestreamSpeed);
            double ratio = slipstreamSpeed / vRef;
            // Cap qMultiplier to prevent numerical spikes at near-zero freestream
            qMultiplier = Math.Min(16.0, ratio * ratio);
        }
    }
}
