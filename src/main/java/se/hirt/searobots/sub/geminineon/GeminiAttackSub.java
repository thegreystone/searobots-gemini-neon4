/*
 * Copyright (C) 2026 Marcus Hirt
 */
package se.hirt.searobots.sub.geminineon;

import se.hirt.searobots.api.FiringSolution;
import se.hirt.searobots.api.MatchContext;
import se.hirt.searobots.api.Purpose;
import se.hirt.searobots.api.SonarTrack;
import se.hirt.searobots.api.StrategicWaypoint;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.SubmarineOutput;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoLaunchCommand;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.Waypoint;

import java.util.ArrayList;
import java.util.List;

/**
 * Green-field autonomous attack submarine controller for Gemini.
 * <p>
 * Key design pillars:
 * <ol>
 * <li><b>Silent Pulse-and-Glide Stalking &amp; Disciplined Active Pinging:</b> Cruises below the
 * thermocline with disengaged clutch glides to minimize radiated noise and maximize passive sonar
 * horizon, taking terrain-checked snapshot pings only when TMA stalls or an enemy pings first.</li>
 * <li><b>Staggered Two-Torpedo Kill-Salvo:</b> Fires a tight-fuse primary ({@code 5.0m}) followed
 * 7.2s later by a wider-fuse follow-up ({@code 13.0m}), plus a {@code 22.0m} {@code FINISHER} mode
 * against already damaged targets, eliminating enemy retaliation windows.</li>
 * <li><b>Exact-Range Fuel-Starvation Evasion:</b> Pings during flank evasion to measure exact
 * incoming torpedo ranges, holding straight-line {@code 15 m/s} sprint to starve distant torpedoes
 * of fuel and triggering crisp 3D beam-cut jukes only at genuine point-blank range (&lt;260m).</li>
 * <li><b>Island-Safe A* Navigation:</b> Projects bearing-only/stale tracks and mandatory navigation
 * objectives through {@link se.hirt.searobots.api.PathPlanner} with lateral hull clearance.</li>
 * </ol>
 */
public final class GeminiAttackSub implements SubmarineController {

	private enum CombatState {
		OBJECTIVES, PATROL, STALK_TMA, ALIGN_FIRE, TUBE_CLEAR, SALVO_WAIT, EGRESS, EVADE
	}

	private MatchContext context;
	private GeminiSubmarineHelm helm;
	private GeminiSonarSuite sonar;

	private final List<StrategicWaypoint> objectives = new ArrayList<>();
	private int objectiveIndex;
	private double navSpawnDepth = Double.NaN;

	private CombatState state = CombatState.PATROL;
	private double tmaLegSide = 1.0;
	private long lastTmaFlipTick = -10_000;
	private int tmaLegSubPhase;

	private long pendingLaunchTick = -10_000;
	private double fireAimBearing;
	private double fireAimDepth;
	private double salvoWaitBearing;
	private boolean salvoSecondPending;
	private long salvoSecondDueTick = -10_000;
	private double salvoSecondPincerRad;
	private double egressBearing;
	private double egressThreatBearing;
	private long egressSprintUntilTick = -10_000;
	private long egressUntilTick = -10_000;
	private long lastTacticalPingTick = -10_000;

	private long counterSalvoSecondDueTick = -10_000;
	private double evadeJukeSign = 1.0;
	private double evadeDepthSign = 1.0;
	private long jukeBurstStartTick = -10_000;
	private long jukeCooldownUntilTick = -10_000;
	private long evadeStartTick = -10_000;
	private double cachedSprintBearing = Double.NaN;
	private long lastSprintBearingTick = -100;

	private Vec3 cachedDogleg;
	private long lastDoglegTick = -10_000;
	private double lastDoglegTx = Double.NaN;
	private double lastDoglegTy = Double.NaN;

	private Vec3 patrolTarget;
	private long patrolAnchorTick = -10_000;
	private double patrolAnchorX = Double.NaN;
	private double patrolAnchorY = Double.NaN;
	private int patrolSectorIndex;
	private long lastSweepTick = -10_000;
	private boolean sweepingUpperLayer;
	private long sweepStartTick;
	private long lastProbePingTick = -10_000;

	@Override
	public String name() {
		return "Gemini Neon 4";
	}

	@Override
	public String shortName() {
		return "N4";
	}

	@Override
	public TorpedoController createTorpedoController() {
		return new GeminiTorpedoController();
	}

	@Override
	public void setObjectives(List<StrategicWaypoint> objectives) {
		this.objectives.clear();
		if (objectives != null) {
			this.objectives.addAll(objectives);
		}
		this.objectiveIndex = 0;
	}

	@Override
	public void onMatchStart(MatchContext context) {
		this.context = context;
		this.helm = new GeminiSubmarineHelm(context);
		this.sonar = new GeminiSonarSuite(context);
		this.state = objectives.isEmpty() ? CombatState.PATROL : CombatState.OBJECTIVES;
		this.patrolTarget = null;
		this.patrolAnchorTick = -10_000;
		this.patrolAnchorX = Double.NaN;
		this.patrolAnchorY = Double.NaN;
		this.patrolSectorIndex = 0;
		this.counterSalvoSecondDueTick = -10_000;
		this.egressSprintUntilTick = -10_000;
		this.egressUntilTick = -10_000;
		this.lastTmaFlipTick = 0;
		this.lastSweepTick = 0;
		this.lastProbePingTick = 0;
		this.lastTacticalPingTick = -10_000;
		this.salvoSecondPending = false;
		this.navSpawnDepth = Double.NaN;
		this.cachedDogleg = null;
		this.lastDoglegTick = -10_000;
		this.lastDoglegTx = Double.NaN;
		this.lastDoglegTy = Double.NaN;
	}

	@Override
	public void onTick(SubmarineInput input, SubmarineOutput output) {
		if (helm == null) {
			return;
		}
		long tick = input.tick();
		var self = input.self();
		var pos = self.pose().position();
		if (Double.isNaN(navSpawnDepth)) {
			navSpawnDepth = pos.z();
		}

		// 1. Update sonar intelligence
		sonar.update(input, output, !helm.isGlidingSilently());

		// 2. Mandatory navigation objectives mode
		if (objectiveIndex < objectives.size()) {
			state = CombatState.OBJECTIVES;
			runObjectives(input, output);
			return;
		}

		// 3. Brief tube-clearance hold (1.1s, matching DOOR_SECONDS=1.0s) while turning smoothly toward escape!
		if (tick - pendingLaunchTick < 55) {
			state = CombatState.TUBE_CLEAR;
			double holdBrg = salvoSecondPending ? salvoWaitBearing : egressBearing;
			double holdSpd = salvoSecondPending ? 8.8 : 11.0;
			helm.steerDirect(input, output, holdBrg, fireAimDepth, GeminiSubmarineHelm.PropulsionMode.STEADY_CRUISE,
					holdSpd, false);
			output.setStatus("LAUNCH CLEAR");
			return;
		}

		// 4. Staggered 2nd-torpedo kill-salvo (6.8s = ~160m separation -> ZERO salvo fratricide!)
		// If enemy already fired, IMMEDIATELY transfer Torp #2 into EVADE SPRINT counter-fire (zero escape delay!)
		var threats = sonar.threatPicture(tick, self.pose().heading(), self.surgeSpeed());
		if (salvoSecondPending) {
			if (self.torpedoesRemaining() <= 0) {
				salvoSecondPending = false;
			} else if (threats != null) {
				counterSalvoSecondDueTick = salvoSecondDueTick;
				salvoSecondPending = false;
			} else if (tick >= salvoSecondDueTick) {
				var estOpt = sonar.bestEnemyEstimate();
				if (estOpt.isPresent()) {
					double secondFuse = Math.min(12.5, context.config().maxFuseRadius());
					launchSingleTorpedo(input, output, estOpt.get(), GeminiMission.Mode.KILL, secondFuse, false,
							salvoSecondPincerRad);
					salvoSecondPending = false;
					return;
				} else {
					salvoSecondPending = false;
				}
			} else {
				state = CombatState.SALVO_WAIT;
				helm.steerDirect(input, output, salvoWaitBearing, fireAimDepth,
						GeminiSubmarineHelm.PropulsionMode.STEADY_CRUISE, 9.4, false);
				output.setStatus("SALVO SPACING");
				return;
			}
		}

		// 5. Highest combat priority: Incoming torpedo defense
		if (threats != null) {
			if (state != CombatState.EVADE) {
				state = CombatState.EVADE;
				evadeStartTick = tick;
				evadeJukeSign = (GeminiMath.angleDiff(threats.swarmBearing(), self.pose().heading()) >= 0) ? -1.0 : 1.0;
				evadeDepthSign = (pos.z() > -230.0) ? -1.0 : 1.0;
				cachedSprintBearing = Double.NaN;
			}
			runEvade(input, output, threats);
			return;
		} else if (state == CombatState.EVADE) {
			state = CombatState.PATROL;
			helm.clearRoute();
		}

		// 6. Post-launch rapid-sprint egress (30s 15 m/s breakaway to beat enemy counter-salvos, then 20s silent glide!)
		if (tick < egressUntilTick) {
			state = CombatState.EGRESS;
			if (tick < egressSprintUntilTick) {
				if (input.activeSonarCooldownTicks() <= 0 && tick - lastTacticalPingTick >= 250L) {
					output.activeSonarPing();
					lastTacticalPingTick = tick;
				}
				double runBrg = helm.findBestEscapeSprintBearing(pos.x(), pos.y(), egressThreatBearing,
						self.pose().heading());
				double floorHere = context.terrain().elevationAt(pos.x(), pos.y());
				double safeEgressZ = Math.clamp(Math.max(-175.0, floorHere + 75.0), helm.maxSafeDepth(), -70.0);
				helm.steerDirect(input, output, runBrg, safeEgressZ, GeminiSubmarineHelm.PropulsionMode.FLANK_SPRINT,
						15.0, true, egressThreatBearing);
				output.setStatus("EGRESS SPRINT");
			} else {
				double egressDepth = chooseStealthDepth(pos.x(), pos.y(), true);
				helm.steerDirect(input, output, egressBearing, egressDepth,
						GeminiSubmarineHelm.PropulsionMode.STEALTH_GLIDE, 7.6, false);
				output.setStatus("EGRESS");
			}
			return;
		}

		// 7. Target engagement / stalking / TMA
		// Only expire a track back to PATROL if genuinely ancient (>360s) AND far/uncertain (>4500m),
		// so we NEVER drop a close opponent (Argon/Opus) and wander bow-on into them!
		var estOpt = sonar.bestEnemyEstimate();
		boolean hasBearing = Double.isFinite(sonar.lastKnownBearing()) && sonar.ticksSinceLastContact(tick) < 2500;
		boolean usableEst = false;
		if (estOpt.isPresent()) {
			var e = estOpt.get();
			double dEst = GeminiMath.dist2D(pos.x(), pos.y(), e.x(), e.y());
			boolean ancientFar = e.secondsSinceFix() > 360.0
					&& (dEst > 4800.0 || e.uncertainty().uncertaintyRadius() > 4500.0);
			usableEst = hasBearing || !ancientFar || e.solutionQuality() >= 0.08;
		}

		if (usableEst || hasBearing) {
			runEngage(input, output, usableEst ? estOpt.get() : null);
			return;
		}

		// 8. Silent deep search & patrol
		state = CombatState.PATROL;
		runPatrol(input, output);
	}

	private void runObjectives(SubmarineInput input, SubmarineOutput output) {
		var pos = input.self().pose().position();
		var obj = objectives.get(objectiveIndex);

		output.publishStrategicWaypoint(new Waypoint(obj.x(), obj.y(), obj.preferredDepth(), true), obj.purpose());

		double floorHere = context.terrain().elevationAt(pos.x(), pos.y());
		double deepTarget = Math.max(helm.maxSafeDepth(), floorHere + 38.0);
		deepTarget = Math.min(deepTarget, Math.min(navSpawnDepth, obj.preferredDepth()));
		deepTarget = Math.max(deepTarget, helm.maxSafeDepth());

		double dist = helm.navigateTo(input, output, obj.x(), obj.y(), deepTarget,
				GeminiSubmarineHelm.PropulsionMode.NAV_GLIDE, 8.4, false);
		if (dist < Math.max(obj.arrivalRadius(), 320.0)) {
			objectiveIndex++;
			helm.clearRoute();
		}
		output.setStatus("TRANSIT WP" + (objectiveIndex + 1));
	}

	private void runEvade(SubmarineInput input, SubmarineOutput output, GeminiSonarSuite.ThreatPicture threats) {
		long tick = input.tick();
		var self = input.self();
		var pos = self.pose().position();
		double heading = self.pose().heading();

		// During flank evasion we are already cavitating at 100 dB, so ping every cooldown (15s)
		// to keep uninterrupted active range on every chasing torpedo (never let stern baffles blind us!).
		if (input.activeSonarCooldownTicks() <= 0 && tick - lastTacticalPingTick >= 250L) {
			output.activeSonarPing();
			lastTacticalPingTick = tick;
		}

		// Zero-delay Snap Counter-Fire: if ambushed inside lethal range while our bow is ALREADY off-axis
		// and incoming threat isn't point-blank, snap-fire WITHOUT pausing or slowing EVADE SPRINT!
		tryEvadeCounterFire(input, output, threats);

		if (Double.isNaN(cachedSprintBearing) || tick - lastSprintBearingTick >= 40) {
			cachedSprintBearing = helm.findBestEscapeSprintBearing(pos.x(), pos.y(), threats.swarmBearing(), heading);
			lastSprintBearingTick = tick;
		}

		// Terminal vertical break ONLY at genuine point-blank (<125m): NEVER cut 84 deg horizontally (which
		// destroys 15 m/s away-speed and hands the torpedo a kill!). Instead hold 15 m/s escape heading
		// (<=18 deg weave) while pitching sharply up/down to induce torpedo drag and vertical separation!
		boolean inJukeBurst = tick - jukeBurstStartTick < 350;
		if (!inJukeBurst && threats.anyImminent() && tick >= jukeCooldownUntilTick) {
			jukeBurstStartTick = tick;
			jukeCooldownUntilTick = tick + 600;
			evadeJukeSign = -evadeJukeSign;
			evadeDepthSign = (pos.z() > -210.0) ? -1.0 : 1.0;
			inJukeBurst = true;
		}

		double floorHere = context.terrain().elevationAt(pos.x(), pos.y());
		if (inJukeBurst) {
			double cutBearing = GeminiMath.normalizeBearing(cachedSprintBearing + evadeJukeSign * Math.toRadians(18));
			double targetZ = evadeDepthSign < 0 ? Math.max(helm.maxSafeDepth(), floorHere + 65.0)
					: Math.min(-75.0, pos.z() + 130.0);
			if (Math.abs(pos.z() - targetZ) < 25.0) {
				targetZ = Math.max(helm.maxSafeDepth(), floorHere + 65.0);
			}
			helm.steerDirect(input, output, cutBearing, targetZ, GeminiSubmarineHelm.PropulsionMode.FLANK_SPRINT, 15.0,
					true, threats.swarmBearing());
			output.setStatus("TORP V-BREAK");
		} else {
			double gentleWeave = Math.sin((tick - evadeStartTick) * 0.0020) * Math.toRadians(5);
			double runBearing = GeminiMath.normalizeBearing(cachedSprintBearing + gentleWeave);
			// Stay at safe mid-depth (-175m) during 15 m/s sprint so underwater seamounts don't ambush us!
			double safeEvadeZ = Math.clamp(Math.max(-175.0, floorHere + 75.0), helm.maxSafeDepth(), -70.0);

			helm.steerDirect(input, output, runBearing, safeEvadeZ, GeminiSubmarineHelm.PropulsionMode.FLANK_SPRINT,
					15.0, true, threats.swarmBearing());
			output.setStatus("EVADE SPRINT");
		}
	}

	private void runEngage(SubmarineInput input, SubmarineOutput output, SonarTrack.Estimate est) {
		long tick = input.tick();
		var self = input.self();
		var pos = self.pose().position();
		double heading = self.pose().heading();
		int torpsLeft = self.torpedoesRemaining();

		double contactBearing = sonar.currentActiveEnemy() != null ? sonar.currentActiveEnemy().bearing()
				: (sonar.currentPassiveEnemy() != null ? sonar.currentPassiveEnemy().bearing() : (est != null
						? GeminiMath.bearing(pos.x(), pos.y(), est.x(), est.y()) : sonar.lastKnownBearing()));

		double estRange = est != null ? GeminiMath.dist2D(pos.x(), pos.y(), est.x(), est.y()) : Double.NaN;
		double uncRadius = est != null ? est.uncertainty().uncertaintyRadius() : Double.MAX_VALUE;
		double quality = est != null ? est.solutionQuality() : 0.0;
		double fixAge = est != null ? est.secondsSinceFix() : 999.0;

		boolean isFinisher = sonar.enemyEstimatedHp() <= 450;
		double minSafeFireRange = isFinisher ? 280.0 : 480.0;

		// Physics-based dynamic effective kill range against a 15 m/s fleeing target!
		double maxFireRange = computeDynamicKillRange(est, contactBearing, torpsLeft, isFinisher);

		// 1. Evaluate firing solution matched to our torpedo's wide active-sonar acquisition envelope
		boolean hasActiveFix = est != null && fixAge < 34.0 && uncRadius < 620.0 && estRange <= maxFireRange;
		boolean hasMaturePassive = est != null && fixAge < 18.0 && quality >= 0.62 && estRange <= maxFireRange
				&& uncRadius < Math.max(360.0, estRange * 0.24);
		boolean hasCloseSnap = est != null && fixAge < 16.0 && estRange < Math.min(1650.0, maxFireRange)
				&& quality >= 0.35 && uncRadius < 520.0;

		boolean firingSolutionReady = est != null && (hasActiveFix || hasMaturePassive || hasCloseSnap)
				&& estRange >= minSafeFireRange;

		// 2. Disciplined, stealth-first active ping policy:
		// Only suppress long-range pings when a REAL active echo confirms the enemy is still far away!
		// NEVER trust a low-quality Q5 passive estimate to suppress range-finding pings!
		boolean enemyPingedRecently = sonar.ticksSinceEnemyPing(tick) < 350;
		boolean canPingNow = torpsLeft > 0 && input.activeSonarCooldownTicks() <= 0
				&& sonar.activeOwnTorpedoCount(tick) == 0;

		double minPossRange = sonar.minPossibleEnemyRange(tick);
		boolean confirmedFarAway = Double.isFinite(minPossRange) && minPossRange > maxFireRange + 550.0;
		boolean reliableRange = est != null && uncRadius < 950.0 && quality >= 0.30;
		boolean fastPinger = sonar.enemyIsActivePinger(tick);

		if (canPingNow) {
			boolean inKillEnvelope = !confirmedFarAway && ((reliableRange && estRange <= maxFireRange + 650.0)
					|| (Double.isFinite(minPossRange) && minPossRange <= maxFireRange + 650.0));
			long minPingSpacing = (isFinisher || (inKillEnvelope && (enemyPingedRecently || (reliableRange && estRange < 2200.0))))
					? 750L : (inKillEnvelope ? 1250L : 2000L);
			if (tick - lastTacticalPingTick >= minPingSpacing && !confirmedFarAway) {
				double contSec = sonar.continuousContactSeconds(tick);
				boolean needInitialRange = (!reliableRange || fixAge > 55.0)
						&& (contSec > 20.0 || tick - lastTacticalPingTick >= 2250L);
				boolean counterPunchPing = enemyPingedRecently && (!firingSolutionReady || uncRadius > 300.0);
				boolean finishingDamaged = isFinisher && sonar.ticksSinceOwnHit(tick) < 3000 && uncRadius > 220.0;
				boolean inKillZoneNeedFix = inKillEnvelope && (!firingSolutionReady || fixAge > 18.0)
						&& (contSec > 10.0 || fixAge > 20.0);
				boolean refreshDuringAlign = state == CombatState.ALIGN_FIRE && fixAge > 15.0 && uncRadius > 300.0;
				boolean probeSilentStale = est != null && fixAge > 45.0 && estRange < 4600.0
						&& tick - lastTacticalPingTick >= 2000L;

				if (needInitialRange || counterPunchPing || finishingDamaged || inKillZoneNeedFix
						|| refreshDuringAlign || probeSilentStale) {
					double probeRange = (reliableRange && Double.isFinite(estRange)) ? Math.min(estRange, 3600.0)
							: 2600.0;
					double tx = pos.x() + Math.sin(contactBearing) * probeRange;
					double ty = pos.y() + Math.cos(contactBearing) * probeRange;
					double tz = estimateTargetDepth(tx, ty, pos.z(), tick);
					double occDb = GeminiMath.estimateTerrainOcclusionDb(context.terrain(), pos, new Vec3(tx, ty, tz));
					if (occDb < 80.0 || enemyPingedRecently) {
						output.activeSonarPing();
						lastTacticalPingTick = tick;
					}
				}
			}
		}

		if (firingSolutionReady) {
			output.publishFiringSolution(
					new FiringSolution(est.x(), est.y(), est.estimatedHeading(), est.estimatedSpeed(), quality));
		}

		// 3. Weapon slot check & OFF-AXIS BEAM-FIRE (grants +700m to +850m evasion head start!)
		boolean canFireNewSalvo = torpsLeft > 0 && sonar.ticksSinceLastOwnLaunch(tick) > 360
				&& (sonar.activeOwnTorpedoCount(tick) == 0 || (isFinisher && sonar.activeOwnTorpedoCount(tick) < 2
						&& sonar.ticksSinceLastOwnLaunch(tick) > 450));

		if (firingSolutionReady && canFireNewSalvo) {
			double tgtVx = (Double.isFinite(est.estimatedHeading()) && est.estimatedSpeed() > 0)
					? est.estimatedSpeed() * Math.sin(est.estimatedHeading()) : 0.0;
			double tgtVy = (Double.isFinite(est.estimatedHeading()) && est.estimatedSpeed() > 0)
					? est.estimatedSpeed() * Math.cos(est.estimatedHeading()) : 0.0;
			double targetZ = estimateTargetDepth(est.x(), est.y(), pos.z(), tick);
			var current = input.environment().currentField().currentAt(pos.z());

			Vec3 dogleg = getCachedDogleg(tick, pos, est.x(), est.y(), targetZ);
			Vec3 intercept = GeminiMath.solveIntercept3D(pos.x(), pos.y(), pos.z(), current.x(), current.y(), 22.0,
					est.x(), est.y(), targetZ, tgtVx, tgtVy, 0.0, Math.min(40.0, estRange / 19.0));

			double aimX = dogleg != null ? dogleg.x() : intercept.x();
			double aimY = dogleg != null ? dogleg.y() : intercept.y();
			double desiredShotBearing = GeminiMath.bearing(pos.x(), pos.y(), aimX, aimY);
			double bowError = Math.abs(GeminiMath.angleDiff(desiredShotBearing, heading));
			double pitchAbs = Math.abs(self.pose().pitch());

			// Generous off-axis shot cone: torpedo loses <180m turning 90 deg, while our sub gains +846m escape!
			// Inside 1750m widen to 110 deg so surprise close contacts (Claude/Haiku) never stall in ALIGN SHOT!
			double maxBowErr = estRange < 680.0 ? Math.toRadians(52)
					: (estRange < 1750.0 ? Math.toRadians(110)
							: (estRange > 2250.0 ? Math.toRadians(68) : Math.toRadians(92)));
			// Make sure range STILL holds after the off-axis torpedo turn penalty!
			double offAxisPenalty = Math.max(0.0, bowError - Math.toRadians(20)) * 125.0;
			boolean withinOffAxisRange = estRange <= maxFireRange - offAxisPenalty || isFinisher;

			boolean clearImmediateFront = GeminiMath.maxFloorAlongSegment(context.terrain(), pos.x(), pos.y(),
					pos.x() + Math.sin(heading) * 230.0, pos.y() + Math.cos(heading) * 230.0, 35.0) < pos.z() - 14.0;
			// Also verify the midpoint of the initial off-axis torpedo sweep is clear of islands!
			double midSweepBrg = GeminiMath.normalizeBearing(
					heading + 0.5 * GeminiMath.angleDiff(desiredShotBearing, heading));
			boolean clearTurnArc = GeminiMath.maxFloorAlongSegment(context.terrain(), pos.x(), pos.y(),
					pos.x() + Math.sin(midSweepBrg) * 240.0, pos.y() + Math.cos(midSweepBrg) * 240.0, 40.0) < -18.0;

			if (bowError <= maxBowErr && withinOffAxisRange && pitchAbs < Math.toRadians(18) && clearImmediateFront
					&& clearTurnArc) {
				GeminiMission.Mode mode = isFinisher ? GeminiMission.Mode.FINISHER
						: (hasCloseSnap && !hasActiveFix ? GeminiMission.Mode.SNAP : GeminiMission.Mode.KILL);
				// Primary 8.0m fuse (~847 HP -> cripples speed to 8.4 m/s);
				// Finisher uses wide 24.0m fuse (~324 HP -> virtually undodgeable!).
				double fuseR = isFinisher ? Math.min(24.0, context.config().maxFuseRadius()) : 8.0;

				boolean scheduleFollowup = !isFinisher && torpsLeft >= 2 && (hasActiveFix || hasMaturePassive);
				launchSingleTorpedo(input, output, est, mode, fuseR, scheduleFollowup, 0.0);
				return;
			} else if (estRange <= maxFireRange) {
				// Align to BEAM-QUARTERING aspect (45-64 deg toward our safer escape flank), NEVER straight 0 deg!
				state = CombatState.ALIGN_FIRE;
				double alignOffset = withinOffAxisRange ? Math.toRadians(64) : Math.toRadians(40);
				double escSide = chooseSaferFlank(pos.x(), pos.y(), desiredShotBearing);
				double targetAlignBrg = GeminiMath.normalizeBearing(desiredShotBearing + escSide * alignOffset);
				double altAlignBrg = GeminiMath.normalizeBearing(desiredShotBearing - escSide * alignOffset);
				if (Math.abs(GeminiMath.angleDiff(altAlignBrg, heading)) + Math.toRadians(25) < Math
						.abs(GeminiMath.angleDiff(targetAlignBrg, heading))) {
					targetAlignBrg = altAlignBrg;
				}
				double alignDepth = chooseStealthDepth(pos.x(), pos.y(), false);
				helm.steerDirect(input, output, targetAlignBrg, alignDepth,
						GeminiSubmarineHelm.PropulsionMode.STEADY_CRUISE, 7.6, false);
				output.setStatus("ALIGN SHOT");
				return;
			}
		}

		// 4. SILENT OBLIQUE STALK & CLOSE (ALWAYS non-cavitating STEALTH_GLIDE -> full 55 dB torpedo warning!)
		// Beyond 4500m: A* close cleanly. Inside 4500m: ALWAYS approach on 52-82 deg oblique/beam flank so we NEVER
		// get caught pointing 0 deg bow-on into an enemy salvo!
		state = CombatState.STALK_TMA;

		if (tick - lastTmaFlipTick > 1100) {
			tmaLegSubPhase = (tmaLegSubPhase + 1) % 3;
			if (tmaLegSubPhase == 0) {
				tmaLegSide = chooseSaferFlank(pos.x(), pos.y(), contactBearing);
			}
			lastTmaFlipTick = tick;
		}

		// Against active pingers (Fable/Sol/Carbon), ride deep (-260m -> cavSpeed=10.2 m/s) so we can
		// STEALTH_GLIDE up to 9.4 m/s while staying 100% clutch-disengaged and non-cavitating!
		double stalkDepth = chooseStealthDepth(pos.x(), pos.y(), fastPinger);
		if (!fastPinger && sonar.hasRecentDepth(tick) && sonar.ticksSinceLastContact(tick) > 150) {
			stalkDepth = Math.clamp(sonar.lastKnownDepth(), helm.maxSafeDepth(), -65.0);
		}

		double knownRange = reliableRange ? estRange : minPossRange;
		// Only trigger A* bypass for TRUE islands/shoals (>-32m), NOT -60m ridges that drove us bow-on in gemini-g08!
		boolean islandBlocksDirect = est != null
				&& GeminiMath.maxFloorAlongSegment(context.terrain(), pos.x(), pos.y(), est.x(), est.y(), 65.0) > -32.0;
		boolean needAstarApproach = est == null || fixAge > 95.0 || islandBlocksDirect
				|| (Double.isFinite(knownRange) && knownRange > 4500.0);
		if (needAstarApproach) {
			double goalX, goalY;
			double flankAngle = (tmaLegSubPhase == 1 ? 0.72 : 0.45) * tmaLegSide;
			if (est != null && fixAge <= 95.0 && reliableRange) {
				double leadSec = Math.clamp(estRange / 18.0, 20.0, 120.0);
				double predX = est.x();
				double predY = est.y();
				if (Double.isFinite(est.estimatedHeading()) && est.estimatedSpeed() > 0.5) {
					predX += Math.sin(est.estimatedHeading()) * est.estimatedSpeed() * leadSec * 0.70;
					predY += Math.cos(est.estimatedHeading()) * est.estimatedSpeed() * leadSec * 0.70;
				}
				double approachBrg = GeminiMath.bearing(pos.x(), pos.y(), predX, predY);
				goalX = predX + Math.sin(GeminiMath.normalizeBearing(approachBrg + Math.PI + flankAngle)) * 1650.0;
				goalY = predY + Math.cos(GeminiMath.normalizeBearing(approachBrg + Math.PI + flankAngle)) * 1650.0;
			} else {
				double approachBrg = GeminiMath.normalizeBearing(contactBearing + flankAngle * 0.85);
				goalX = pos.x() + Math.sin(approachBrg) * 2400.0;
				goalY = pos.y() + Math.cos(approachBrg) * 2400.0;
			}
			double r = Math.hypot(goalX, goalY);
			double maxR = context.config().battleArea().extent() - 950.0;
			if (r > maxR && r > 1.0) {
				goalX *= maxR / r;
				goalY *= maxR / r;
			}
			double approachSpeed = fastPinger ? 9.4 : ((confirmedFarAway || est == null) ? 8.4 : 7.6);
			output.publishStrategicWaypoint(new Waypoint(goalX, goalY, stalkDepth, true), Purpose.INTERCEPT);
			helm.navigateTo(input, output, goalX, goalY, stalkDepth, GeminiSubmarineHelm.PropulsionMode.STEALTH_GLIDE,
					approachSpeed, false);
		} else {
			// Inside 4500m: NEVER drive 0 deg bow-on! Approach on 52-84 deg oblique/beam flank (+700m escape bonus!)
			double effRange = Double.isFinite(knownRange) ? knownRange : 3200.0;
			double relativeAngle;
			if (effRange > maxFireRange + 250.0) {
				relativeAngle = (tmaLegSubPhase == 1) ? Math.toRadians(64) : Math.toRadians(52);
			} else if (effRange < 720.0) {
				relativeAngle = Math.toRadians(115);
			} else {
				relativeAngle = (tmaLegSubPhase == 1) ? Math.toRadians(84) : Math.toRadians(70);
			}
			double desiredBearing = GeminiMath.normalizeBearing(contactBearing + tmaLegSide * relativeAngle);
			double obliqueSpeed = fastPinger ? 9.2 : 7.4;
			helm.steerDirect(input, output, desiredBearing, stalkDepth,
					GeminiSubmarineHelm.PropulsionMode.STEALTH_GLIDE, obliqueSpeed, false);
		}
		output.setStatus("TMA Q" + Math.round(quality * 100.0));
	}

	private double computeDynamicKillRange(
		SonarTrack.Estimate est, double contactBearing, int torpsLeft, boolean isFinisher) {
		double hpFrac = Math.clamp(sonar.enemyEstimatedHp() / (double) context.config().startingHp(), 0.05, 1.0);
		double enemyMaxSpd = context.config().maxSubSpeed() * Math.sqrt(0.3 + 0.7 * hpFrac * hpFrac);

		double baseRange = torpsLeft >= 5 ? 2480.0 : 2300.0;
		if (est != null && Double.isFinite(est.estimatedHeading()) && est.estimatedSpeed() >= 0.0) {
			double tgtSpd = est.estimatedSpeed();
			double vOpening = tgtSpd * Math.cos(GeminiMath.angleDiff(est.estimatedHeading(), contactBearing));
			if (tgtSpd > 9.0) {
				// Fast cavitating cruiser: Fable orbits/kites (need <=2280m), Sol charges straight in (vOpening<-6 -> 2700m)!
				baseRange = vOpening < -6.0 ? 2700.0 : (vOpening < -2.0 ? 2400.0 : (vOpening > 2.5 ? 2020.0 : 2250.0));
			} else if (vOpening < -2.2) {
				// Target closing toward us: needs 40-60s to turn 180 deg -> range bonus!
				baseRange = torpsLeft >= 4 ? 2750.0 : 2520.0;
			} else if (vOpening > 2.5) {
				baseRange = 2120.0;
			}
		}

		// Damaged enemies have permanently reduced max speed -> much longer effective kill range!
		if (enemyMaxSpd < 14.0) {
			baseRange += (15.0 - enemyMaxSpd) * 190.0;
		}
		if (isFinisher) {
			baseRange = Math.max(baseRange, 3150.0);
		}
		if (torpsLeft <= 2 && !isFinisher) {
			baseRange -= 140.0;
		}
		return Math.clamp(baseRange, 1980.0, 3450.0);
	}

	private Vec3 getCachedDogleg(long tick, Vec3 pos, double tx, double ty, double tz) {
		boolean stale = (tick - lastDoglegTick) >= 25 || Double.isNaN(lastDoglegTx)
				|| GeminiMath.dist2D(tx, ty, lastDoglegTx, lastDoglegTy) > 180.0;
		if (stale) {
			cachedDogleg = helm.findTorpedoDoglegWaypoint(pos.x(), pos.y(), pos.z(), tx, ty, tz);
			lastDoglegTick = tick;
			lastDoglegTx = tx;
			lastDoglegTy = ty;
		}
		return cachedDogleg;
	}

	private void launchSingleTorpedo(
		SubmarineInput input, SubmarineOutput output, SonarTrack.Estimate est, GeminiMission.Mode mode,
		double fuseRadius, boolean scheduleSecondSalvo, double pincerOffsetRad) {
		long tick = input.tick();
		var self = input.self();
		var pos = self.pose().position();
		double heading = self.pose().heading();
		double contactBearing = GeminiMath.bearing(pos.x(), pos.y(), est.x(), est.y());
		double targetZ = estimateTargetDepth(est.x(), est.y(), pos.z(), tick);
		Vec3 dogleg = getCachedDogleg(tick, pos, est.x(), est.y(), targetZ);

		// Choose escape bearing away from enemy on the side our bow is ALREADY turned toward!
		double relBow = GeminiMath.angleDiff(heading, contactBearing);
		double escSide = Math.abs(relBow) > Math.toRadians(20) ? Math.signum(relBow)
				: chooseSaferFlank(pos.x(), pos.y(), contactBearing);
		double escBrg = GeminiMath.normalizeBearing(contactBearing + escSide * Math.toRadians(152));

		var mission = new GeminiMission(mode, est.x(), est.y(), targetZ, sonar.hasRecentDepth(tick),
				est.estimatedHeading(), est.estimatedSpeed(), est.uncertainty().uncertaintyRadius(), pos.x(), pos.y(),
				pos.z(), escBrg, dogleg != null ? dogleg.x() : Double.NaN, dogleg != null ? dogleg.y() : Double.NaN,
				tick, pincerOffsetRad);

		output.launchTorpedo(new TorpedoLaunchCommand(heading, 0.0, fuseRadius, mission.encode()));
		sonar.registerOwnLaunch(tick, pos, heading, est.x(), est.y(), fuseRadius);

		pendingLaunchTick = tick;
		fireAimBearing = heading;
		fireAimDepth = pos.z();
		egressBearing = escBrg;
		egressThreatBearing = contactBearing;
		double launchRange = GeminiMath.dist2D(pos.x(), pos.y(), est.x(), est.y());

		if (scheduleSecondSalvo) {
			salvoSecondPending = true;
			// 6.8s spacing (~160m separation) + turning aggressively toward 96 deg beam-away -> ZERO fratricide!
			salvoSecondDueTick = tick + 340;
			salvoSecondPincerRad = 0.0;
			salvoWaitBearing = GeminiMath.normalizeBearing(contactBearing + escSide * Math.toRadians(96));
			egressSprintUntilTick = launchRange < 2750.0 ? tick + 1850 : tick;
			egressUntilTick = tick + 2500;
		} else {
			// After final torpedo of salvo: immediately 30s 15 m/s breakaway sprint if inside retaliation range,
			// then 20s silent glide to regain passive warning with +400m free separation!
			egressSprintUntilTick = launchRange < 2750.0 ? tick + 1500 : tick;
			egressUntilTick = tick + 2500;
		}

		state = CombatState.TUBE_CLEAR;
		helm.steerDirect(input, output, scheduleSecondSalvo ? salvoWaitBearing : egressBearing, fireAimDepth,
				GeminiSubmarineHelm.PropulsionMode.STEADY_CRUISE, scheduleSecondSalvo ? 8.8 : 11.0, false);
		output.setStatus("FIRE " + mode.name());
	}

	private void tryEvadeCounterFire(
		SubmarineInput input, SubmarineOutput output, GeminiSonarSuite.ThreatPicture threats) {
		long tick = input.tick();
		var self = input.self();
		int torpsLeft = self.torpedoesRemaining();
		if (torpsLeft <= 0 || threats.anyImminent()) {
			counterSalvoSecondDueTick = -10_000;
			return;
		}
		if (Double.isFinite(threats.minActiveRange()) && threats.minActiveRange() < 1100.0) {
			counterSalvoSecondDueTick = -10_000;
			return;
		}
		var estOpt = sonar.bestEnemyEstimate();
		if (estOpt.isEmpty()) {
			return;
		}
		var est = estOpt.get();
		var pos = self.pose().position();
		double heading = self.pose().heading();
		double estRange = GeminiMath.dist2D(pos.x(), pos.y(), est.x(), est.y());
		if (est.secondsSinceFix() > 24.0 || est.uncertainty().uncertaintyRadius() > 540.0 || estRange < 450.0) {
			return;
		}

		boolean isSecond = counterSalvoSecondDueTick > 0 && tick >= counterSalvoSecondDueTick
				&& tick - counterSalvoSecondDueTick < 250;
		boolean canFirst = counterSalvoSecondDueTick < 0 && sonar.activeOwnTorpedoCount(tick) == 0
				&& sonar.ticksSinceLastOwnLaunch(tick) > 400;
		if (!isSecond && !canFirst) {
			if (counterSalvoSecondDueTick > 0 && tick - counterSalvoSecondDueTick >= 250) {
				counterSalvoSecondDueTick = -10_000;
			}
			return;
		}

		boolean isFinisher = sonar.enemyEstimatedHp() <= 450;
		double maxCounterRange = isFinisher ? 3050.0 : (isSecond ? 2650.0 : 2550.0);
		if (estRange > maxCounterRange) {
			return;
		}

		double contactBearing = GeminiMath.bearing(pos.x(), pos.y(), est.x(), est.y());
		double bowErr = Math.abs(GeminiMath.angleDiff(contactBearing, heading));
		double maxBowErr = isSecond ? Math.toRadians(132)
				: (estRange < 2000.0 ? Math.toRadians(120) : Math.toRadians(104));
		if (bowErr > maxBowErr || Math.abs(self.pose().pitch()) > Math.toRadians(20)) {
			return;
		}

		boolean clearFront = GeminiMath.maxFloorAlongSegment(context.terrain(), pos.x(), pos.y(),
				pos.x() + Math.sin(heading) * 230.0, pos.y() + Math.cos(heading) * 230.0, 35.0) < pos.z() - 14.0;
		double midBrg = GeminiMath.normalizeBearing(heading + 0.5 * GeminiMath.angleDiff(contactBearing, heading));
		boolean clearArc = GeminiMath.maxFloorAlongSegment(context.terrain(), pos.x(), pos.y(),
				pos.x() + Math.sin(midBrg) * 240.0, pos.y() + Math.cos(midBrg) * 240.0, 40.0) < -18.0;
		if (!clearFront || !clearArc) {
			return;
		}

		double targetZ = estimateTargetDepth(est.x(), est.y(), pos.z(), tick);
		Vec3 dogleg = getCachedDogleg(tick, pos, est.x(), est.y(), targetZ);
		double escBrg = GeminiMath.normalizeBearing(threats.swarmBearing() + Math.PI);
		GeminiMission.Mode mode = isFinisher ? GeminiMission.Mode.FINISHER : GeminiMission.Mode.KILL;
		double fuseR = isFinisher ? Math.min(24.0, context.config().maxFuseRadius()) : (isSecond ? 12.5 : 8.0);

		var mission = new GeminiMission(mode, est.x(), est.y(), targetZ, sonar.hasRecentDepth(tick),
				est.estimatedHeading(), est.estimatedSpeed(), est.uncertainty().uncertaintyRadius(), pos.x(), pos.y(),
				pos.z(), escBrg, dogleg != null ? dogleg.x() : Double.NaN, dogleg != null ? dogleg.y() : Double.NaN,
				tick, 0.0);
		output.launchTorpedo(new TorpedoLaunchCommand(heading, 0.0, fuseR, mission.encode()));
		sonar.registerOwnLaunch(tick, pos, heading, est.x(), est.y(), fuseR);

		if (!isSecond && !isFinisher && torpsLeft >= 2) {
			counterSalvoSecondDueTick = tick + 340;
		} else {
			counterSalvoSecondDueTick = -10_000;
		}
	}

	private void runPatrol(SubmarineInput input, SubmarineOutput output) {
		long tick = input.tick();
		var pos = input.self().pose().position();
		double silenceSeconds = sonar.ticksSinceLastContact(tick) * 0.02;

		double shallowTop = GeminiMath.shallowestThermoclineTop(context.thermalLayers());
		boolean hasLayer = Double.isFinite(shallowTop);
		if (hasLayer && !sweepingUpperLayer && silenceSeconds > 85.0 && (tick - lastSweepTick) > 6000) {
			sweepingUpperLayer = true;
			sweepStartTick = tick;
		}
		if (sweepingUpperLayer && (tick - sweepStartTick) > 2000) {
			sweepingUpperLayer = false;
			lastSweepTick = tick;
		}

		if (silenceSeconds > 160.0 && (tick - lastProbePingTick) > 7500 && input.activeSonarCooldownTicks() <= 0) {
			output.activeSonarPing();
			lastProbePingTick = tick;
			lastTacticalPingTick = tick;
		}

		double curPatrolDist = patrolTarget != null
				? GeminiMath.dist2D(pos.x(), pos.y(), patrolTarget.x(), patrolTarget.y()) : Double.POSITIVE_INFINITY;
		boolean patrolStuck = false;
		if (patrolTarget != null && tick - patrolAnchorTick >= 9000) {
			double moved = Double.isFinite(patrolAnchorX)
					? GeminiMath.dist2D(pos.x(), pos.y(), patrolAnchorX, patrolAnchorY) : 9999.0;
			if (moved < 450.0) {
				patrolStuck = true;
			} else {
				patrolAnchorTick = tick;
				patrolAnchorX = pos.x();
				patrolAnchorY = pos.y();
			}
		}
		if (patrolTarget == null || curPatrolDist < 480.0 || patrolStuck) {
			patrolTarget = pickNextPatrolWaypoint(pos);
			patrolAnchorTick = tick;
			patrolAnchorX = pos.x();
			patrolAnchorY = pos.y();
			helm.clearRoute();
		}

		double patrolDepth;
		if (sweepingUpperLayer && hasLayer) {
			patrolDepth = Math.clamp(shallowTop + 15.0, -140.0, -55.0);
		} else {
			patrolDepth = chooseStealthDepth(pos.x(), pos.y(), false);
		}

		output.publishStrategicWaypoint(new Waypoint(patrolTarget.x(), patrolTarget.y(), patrolDepth, true),
				Purpose.PATROL);
		helm.navigateTo(input, output, patrolTarget.x(), patrolTarget.y(), patrolDepth,
				GeminiSubmarineHelm.PropulsionMode.STEALTH_GLIDE, 7.8, false);
		output.setStatus(sweepingUpperLayer ? "LAYER SWEEP" : "SILENT PATROL");
	}

	private Vec3 pickNextPatrolWaypoint(Vec3 currentPos) {
		double extent = context.config().battleArea().extent();
		// Systematically sweep all 4 quadrants across mid & outer rings, relaxing floor to -95m
		// (while ALWAYS requiring pathPlanner.isSafe so we never wedge into shallow terrain!)
		for (int attempt = 0; attempt < 36; attempt++) {
			int idx = patrolSectorIndex++;
			int quad = idx & 3;
			int ringStep = (idx >> 2) % 3;
			double baseDeg = quad * 90.0 + 35.0 + ((idx * 29) % 45);
			double angle = Math.toRadians(baseDeg);
			double rFrac = switch (ringStep) {
			case 0 -> 0.58;
			case 1 -> 0.34;
			default -> 0.72;
			};
			double r = extent * rFrac;
			double wx = Math.sin(angle) * r;
			double wy = Math.cos(angle) * r;
			if (GeminiMath.dist2D(currentPos.x(), currentPos.y(), wx, wy) < 2000.0)
				continue;
			if (!helm.pathPlanner().isSafe(wx, wy))
				continue;
			double floor = context.terrain().elevationAt(wx, wy);
			if (floor > -95.0)
				continue;
			double wz = Math.clamp(Math.max(floor + 60.0, helm.maxSafeDepth()), helm.maxSafeDepth(), -60.0);
			return new Vec3(wx, wy, wz);
		}
		return new Vec3(0.0, 0.0, -180.0);
	}

	private double chooseStealthDepth(double x, double y, boolean preferDeepCover) {
		double floor = context.terrain().elevationAt(x, y);
		double maxPermitted = Math.max(helm.maxSafeDepth(), floor + 60.0);
		double deepBottom = GeminiMath.deepestThermoclineBottom(context.thermalLayers());

		double desired;
		if (preferDeepCover) {
			desired = helm.maxSafeDepth();
		} else if (Double.isFinite(deepBottom)) {
			desired = Math.min(deepBottom - 35.0, -240.0);
		} else {
			desired = -260.0;
		}
		return Math.clamp(Math.max(desired, maxPermitted), helm.maxSafeDepth(), -60.0);
	}

	private double estimateTargetDepth(double tx, double ty, double ownZ, long tick) {
		if (sonar.hasRecentDepth(tick)) {
			return sonar.lastKnownDepth();
		}
		double floorAtTarget = context.terrain().elevationAt(tx, ty);
		double deepBottom = GeminiMath.deepestThermoclineBottom(context.thermalLayers());
		double guess = Double.isFinite(deepBottom) ? Math.min(deepBottom - 30.0, -180.0) : -180.0;
		return Math.clamp(Math.max(guess, floorAtTarget + 45.0), context.config().ratedDepth() + 20.0, -40.0);
	}

	private double chooseSaferFlank(double x, double y, double refBearing) {
		double scorePos = scoreFlank(x, y, GeminiMath.normalizeBearing(refBearing + Math.PI / 2));
		double scoreNeg = scoreFlank(x, y, GeminiMath.normalizeBearing(refBearing - Math.PI / 2));
		return scorePos >= scoreNeg ? 1.0 : -1.0;
	}

	private double scoreFlank(double x, double y, double brg) {
		double score = 0.0;
		for (double d : new double[] {400.0, 900.0, 1400.0}) {
			double px = x + Math.sin(brg) * d;
			double py = y + Math.cos(brg) * d;
			double bDist = context.config().battleArea().distanceToBoundary(px, py);
			if (bDist < 500.0)
				score -= 400.0;
			else
				score += Math.min(bDist, 1500.0) * 0.05;
			double floor = context.terrain().elevationAt(px, py);
			if (floor > -90.0)
				score -= 350.0;
			else
				score += Math.min(-floor, 400.0) * 0.3;
		}
		return score;
	}
}
