/*
 * Copyright (C) 2026 Marcus Hirt
 */
package se.hirt.searobots.sub.geminineon;

import se.hirt.searobots.api.ExplosionEvent;
import se.hirt.searobots.api.MatchContext;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.SonarTrack;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.SubmarineOutput;
import se.hirt.searobots.api.Vec2;
import se.hirt.searobots.api.Vec3;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.Optional;

/**
 * Acoustic intelligence suite providing dual-anchor enemy submarine tracking, explosion hit
 * confirmation and HP tracking, own-torpedo launch ledger, exact submarine vs. torpedo contact
 * separation, and active-range multi-torpedo threat analysis with baffle-transition filtering.
 */
public final class GeminiSonarSuite {

	/** Tracked incoming torpedo threat. */
	public static final class TorpedoThreat {
		public double bearing;
		public double signalExcess;
		public double maxObservedSe;
		public double smoothedSeRate; // dB/s (positive = closing!)
		public double smoothedBearingRate; // rad/s (near zero = collision course!)
		public double estimatedSpeed;
		public double activeRange = Double.NaN;
		public double closingSpeed = Double.NaN; // m/s (positive = closing!)
		public long activeRangeTick = -10_000;
		public long firstSeenTick;
		public long lastSeenTick;
		public long lastPingTick = -10_000;
		public boolean possiblyOwnDeparting;
		public boolean confirmedOwn;
		public int matchedOwnIndex = -1;
		public double initialSe;
		public boolean isActiveThreat;
		public double threatScore;

		private double prevSe;
		private double prevBearing;
		private boolean prevInBaffles;
		private long prevSampleTick;
	}

	/** Aggregated threat summary across all active incoming torpedoes. */
	public record ThreatPicture(TorpedoThreat primary, double swarmBearing, int activeCount, double maxSe,
			double maxSeRate, double maxSpeed, double minActiveRange, boolean anyImminent) {
	}

	/** Record of an own torpedo launch for departing-weapon filtering and hit/salvo tracking. */
	public static final class OwnTorpedoRecord {
		public final long launchTick;
		public final Vec3 launchPos;
		public final double launchBearing;
		public final double targetX, targetY;
		public final double fuseRadius;
		public final long expectedFlightTicks;
		public double estX, estY;
		public double dirX, dirY;
		public boolean active = true;

		OwnTorpedoRecord(long launchTick, Vec3 launchPos, double launchBearing, double targetX, double targetY,
				double fuseRadius, long expectedFlightTicks) {
			this.launchTick = launchTick;
			this.launchPos = launchPos;
			this.launchBearing = launchBearing;
			this.targetX = targetX;
			this.targetY = targetY;
			this.fuseRadius = fuseRadius;
			this.expectedFlightTicks = expectedFlightTicks;
			this.estX = launchPos.x() + Math.sin(launchBearing) * 35.0;
			this.estY = launchPos.y() + Math.cos(launchBearing) * 35.0;
			double brg = GeminiMath.bearing(launchPos.x(), launchPos.y(), targetX, targetY);
			this.dirX = Math.sin(brg);
			this.dirY = Math.cos(brg);
		}
	}

	private final MatchContext context;
	private final SonarTrack passiveTrack;
	private final SonarTrack anchorTrack;

	private SonarContact currentPassiveEnemy;
	private SonarContact currentActiveEnemy;

	private double lastKnownBearing = Double.NaN;
	private long lastContactTick = -10_000;
	private long firstContinuousContactTick = -1;
	private double lastKnownDepth = Double.NaN;
	private long lastDepthTick = -10_000;
	private double lastActiveEnemyRange = Double.NaN;
	private long lastActiveEnemyTick = -100_000;
	private long lastEnemyPingTick = -10_000;
	private long prevEnemyPingTick = -10_000;
	private long lastOwnHitTick = -10_000;
	private int enemyEstimatedHp;
	private double contactAliveBelief = 0.0;

	private final List<TorpedoThreat> torpedoThreats = new ArrayList<>();
	private final List<OwnTorpedoRecord> ownTorpedoes = new ArrayList<>();

	public GeminiSonarSuite(MatchContext context) {
		this.context = context;
		this.passiveTrack = new SonarTrack(context.config().maxSubSpeed());
		this.anchorTrack = new SonarTrack(context.config().maxSubSpeed());
		this.enemyEstimatedHp = context.config().startingHp();
	}

	public void registerOwnLaunch(
		long tick, Vec3 pos, double heading, double targetX, double targetY, double fuseRadius) {
		double dist = GeminiMath.dist2D(pos.x(), pos.y(), targetX, targetY);
		long expectedTicks = (long) ((dist / 19.0 + 50.0) * 50.0);
		ownTorpedoes.add(new OwnTorpedoRecord(tick, pos, heading, targetX, targetY, fuseRadius,
				Math.clamp(expectedTicks, 4000L, 13_500L)));
	}

	public int activeOwnTorpedoCount(long currentTick) {
		int count = 0;
		for (var r : ownTorpedoes) {
			if (r.active && currentTick - r.launchTick < r.expectedFlightTicks) {
				count++;
			}
		}
		return count;
	}

	public long ticksSinceLastOwnLaunch(long currentTick) {
		if (ownTorpedoes.isEmpty())
			return 1_000_000;
		return currentTick - ownTorpedoes.getLast().launchTick;
	}

	public void update(SubmarineInput input, SubmarineOutput output) {
		update(input, output, true);
	}

	public void update(SubmarineInput input, SubmarineOutput output, boolean clutchEngaged) {
		long tick = input.tick();
		double dt = input.deltaTimeSeconds();
		var pos = input.self().pose().position();
		double ownHeading = input.self().pose().heading();
		double ownSpeed = input.self().surgeSpeed();

		currentPassiveEnemy = null;
		currentActiveEnemy = null;

		// 1. Handle explosion events first
		processExplosions(tick, pos, input.explosionEvents());

		// Advance dead-reckoned positions of active own torpedoes
		for (var rec : ownTorpedoes) {
			if (!rec.active)
				continue;
			double elapsed = (tick - rec.launchTick) * dt;
			if (elapsed > 265.0) {
				rec.active = false;
				continue;
			}
			if (elapsed >= 2.5) {
				double spd = elapsed < 8.0 ? 14.0 : 22.0;
				double toTgtBrg = GeminiMath.bearing(rec.estX, rec.estY, rec.targetX, rec.targetY);
				double distToTgt = GeminiMath.dist2D(rec.estX, rec.estY, rec.targetX, rec.targetY);
				if (distToTgt > 120.0) {
					rec.dirX = Math.sin(toTgtBrg);
					rec.dirY = Math.cos(toTgtBrg);
				}
				rec.estX += rec.dirX * spd * dt;
				rec.estY += rec.dirY * spd * dt;
			}
		}

		// 2. Partition passive contacts into enemy submarine vs torpedoes (ZERO false positives!)
		double ownNl = estimateOwnNoiseLevelDb(ownSpeed, pos.z(), clutchEngaged);
		double maxNonPingSubSe = 126.0 - ownNl;
		List<SonarContact> torpContacts = new ArrayList<>();
		for (var c : input.sonarContacts()) {
			if (isPassiveTorpedoContact(c)) {
				torpContacts.add(c);
			} else {
				if (c.signalExcess() > maxNonPingSubSe) {
					if (tick - lastEnemyPingTick > 100) {
						prevEnemyPingTick = lastEnemyPingTick;
					}
					lastEnemyPingTick = tick;
				}
				if (currentPassiveEnemy == null || scoreSubContact(c) > scoreSubContact(currentPassiveEnemy)) {
					currentPassiveEnemy = c;
				}
			}
		}

		// 3. Partition active returns into enemy submarine vs torpedoes
		for (var c : input.activeSonarReturns()) {
			if (isActiveTorpedoContact(c)) {
				torpContacts.add(c);
			} else {
				if (currentActiveEnemy == null || c.range() < currentActiveEnemy.range()) {
					currentActiveEnemy = c;
				}
			}
		}

		// 4. Update dual-anchor enemy submarine tracks
		SonarContact bestFeed = currentActiveEnemy != null ? currentActiveEnemy : currentPassiveEnemy;
		passiveTrack.update(pos, bestFeed, dt);
		anchorTrack.update(pos, currentActiveEnemy, dt);

		if (currentActiveEnemy != null && Double.isFinite(currentActiveEnemy.estimatedDepth())) {
			lastKnownDepth = currentActiveEnemy.estimatedDepth();
			lastDepthTick = tick;
		}
		if (currentActiveEnemy != null && currentActiveEnemy.range() > 0.0) {
			lastActiveEnemyRange = currentActiveEnemy.range();
			lastActiveEnemyTick = tick;
		}
		if (bestFeed != null) {
			// Tolerate brief (<15s) acoustic flickers without resetting engagement timer
			if (firstContinuousContactTick < 0 || tick - lastContactTick > 750) {
				firstContinuousContactTick = tick;
			}
			lastKnownBearing = bestFeed.bearing();
			lastContactTick = tick;
			contactAliveBelief = 1.0;

			if (currentActiveEnemy == null && currentPassiveEnemy != null
					&& Double.isFinite(currentPassiveEnemy.estimatedHeading())
					&& currentPassiveEnemy.estimatedSpeed() >= 0) {
				anchorTrack.observeMotion(currentPassiveEnemy.estimatedHeading(), currentPassiveEnemy.estimatedSpeed());
			}
		} else {
			double age = (tick - lastContactTick) * dt;
			if (age > 45.0) {
				contactAliveBelief = Math.max(0.25, Math.exp(-(age - 45.0) / 180.0));
			}
		}

		// 5. Update multi-torpedo threat tracks
		updateTorpedoThreats(tick, dt, pos, ownHeading, ownSpeed, ownNl, torpContacts);

		// 6. Publish viewer contact estimate
		bestEnemyEstimate().ifPresent(est -> {
			output.publishContactEstimate(est.toContactEstimate(contactAliveBelief, "enemy"));
		});
	}

	private void processExplosions(long tick, Vec3 pos, List<ExplosionEvent> explosions) {
		if (explosions == null || explosions.isEmpty())
			return;
		for (var ev : explosions) {
			if (ev.ownTorpedo()) {
				OwnTorpedoRecord bestRec = null;
				double bestRecDiff = Double.POSITIVE_INFINITY;
				for (var rec : ownTorpedoes) {
					if (!rec.active)
						continue;
					double brg = GeminiMath.bearing(pos.x(), pos.y(), rec.estX, rec.estY);
					double diff = Math.abs(GeminiMath.angleDiff(brg, ev.bearing()));
					if (diff < bestRecDiff) {
						bestRecDiff = diff;
						bestRec = rec;
					}
				}
				if (bestRec != null) {
					bestRec.active = false;
					if (ev.submarineHit()) {
						double blastR = context.config().blastRadius();
						double falloff = Math.max(0.0, 1.0 - bestRec.fuseRadius / blastR);
						int estDmg = (int) (1200.0 * falloff * falloff);
						enemyEstimatedHp = Math.max(10, enemyEstimatedHp - Math.max(200, estDmg));
					}
				}
			}

			TorpedoThreat closestThreat = null;
			double bestDiff = Math.toRadians(24);
			for (var t : torpedoThreats) {
				double d = Math.abs(GeminiMath.angleDiff(t.bearing, ev.bearing()));
				if (d < bestDiff) {
					bestDiff = d;
					closestThreat = t;
				}
			}
			if (closestThreat != null) {
				torpedoThreats.remove(closestThreat);
			}

			if (ev.ownTorpedo() && ev.submarineHit()) {
				lastOwnHitTick = tick;
				double ex = pos.x() + Math.sin(ev.bearing()) * ev.rangeMetres();
				double ey = pos.y() + Math.cos(ev.bearing()) * ev.rangeMetres();
				var ellipse = new SonarTrack.Ellipse(45.0, 45.0, ev.bearing());
				anchorTrack.observePosition(new Vec2(ex, ey), ellipse, Double.NaN, -1.0, 0.96);
				passiveTrack.observePosition(new Vec2(ex, ey), ellipse, Double.NaN, -1.0, 0.96);
				lastKnownBearing = ev.bearing();
				lastContactTick = tick;
				contactAliveBelief = 1.0;
			}
		}
	}

	private static double estimateOwnNoiseLevelDb(double speed, double z, boolean clutchEngaged) {
		double absSpd = Math.abs(speed);
		double sl = 90.0 - (clutchEngaged ? 0.0 : 15.0) + 2.0 * absSpd;
		double cavSpd = 5.0 + 0.02 * Math.max(0.0, -z);
		if (absSpd > cavSpd) {
			sl += Math.min(15.0, (absSpd - cavSpd) * 5.0);
		}
		if (z > -20.0) {
			sl += 10.0 * Math.clamp((20.0 + z) / 20.0, 0.0, 1.0);
		}
		return Math.max(55.0, sl - 35.0);
	}

	private void updateTorpedoThreats(
		long tick, double dt, Vec3 pos, double ownHeading, double ownSpeed, double ownNl,
		List<SonarContact> torpContacts) {
		int existingCount = torpedoThreats.size();
		boolean[] matched = new boolean[existingCount];
		double maxNonPingTorpSe = 124.0 - ownNl;

		for (var c : torpContacts) {
			int bestIdx = -1;
			double bestDiff = Math.toRadians(16);
			for (int i = 0; i < existingCount; i++) {
				if (matched[i])
					continue;
				var existing = torpedoThreats.get(i);
				// Range-gated association: never let a 110m own counter-torpedo echo overwrite a 1800m enemy threat!
				if (c.isActive() && c.range() > 0.0 && Double.isFinite(existing.activeRange)
						&& (tick - existing.activeRangeTick) < 1850) {
					double maxShift = Math.max(450.0, (tick - existing.activeRangeTick) * dt * 42.0 + 250.0);
					if (Math.abs(c.range() - existing.activeRange) > maxShift) {
						continue;
					}
				}
				// Don't merge a close (<380m) active echo right after our own launch into an older enemy track!
				if (!existing.confirmedOwn && c.isActive() && c.range() > 0.0 && c.range() < 380.0
						&& ticksSinceLastOwnLaunch(tick) < 600 && (tick - existing.firstSeenTick) > 650) {
					continue;
				}
				double diff = Math.abs(GeminiMath.angleDiff(c.bearing(), existing.bearing));
				if (diff < bestDiff) {
					bestDiff = diff;
					bestIdx = i;
				}
			}

			TorpedoThreat prevMatch = bestIdx >= 0 ? torpedoThreats.get(bestIdx) : null;
			boolean isPingTick = !c.isActive() && (c.signalExcess() > maxNonPingTorpSe
					|| (prevMatch != null && c.signalExcess() > prevMatch.prevSe + 22.0));
			boolean inBaffles = Math.abs(GeminiMath.angleDiff(c.bearing(), ownHeading)) > Math.toRadians(128);
			TorpedoThreat t;
			if (bestIdx >= 0) {
				matched[bestIdx] = true;
				t = prevMatch;
				if (c.isActive() && c.range() > 0.0) {
					double rangeDt = (tick - t.activeRangeTick) * dt;
					if (Double.isFinite(t.activeRange) && rangeDt >= 2.0 && rangeDt <= 30.0) {
						double instClose = (t.activeRange - c.range()) / rangeDt;
						t.closingSpeed = Double.isFinite(t.closingSpeed) ? 0.55 * t.closingSpeed + 0.45 * instClose
								: instClose;
					}
					t.activeRange = c.range();
					t.activeRangeTick = tick;
				}
				double sampleDt = (tick - t.prevSampleTick) * dt;
				if (sampleDt >= 0.4) {
					if (!c.isActive() && !isPingTick && t.prevSe <= maxNonPingTorpSe && inBaffles == t.prevInBaffles) {
						double dSe = (c.signalExcess() - t.prevSe) / sampleDt;
						t.smoothedSeRate = 0.70 * t.smoothedSeRate + 0.30 * dSe;
					}
					double dBrg = GeminiMath.angleDiff(c.bearing(), t.prevBearing) / sampleDt;
					t.smoothedBearingRate = 0.65 * t.smoothedBearingRate + 0.35 * dBrg;
					if (!c.isActive() && !isPingTick) {
						t.prevSe = c.signalExcess();
					}
					t.prevBearing = c.bearing();
					t.prevInBaffles = inBaffles;
					t.prevSampleTick = tick;
				}
				t.bearing = c.bearing();
				if (!c.isActive()) {
					if (!isPingTick) {
						t.signalExcess = c.signalExcess();
						if (c.signalExcess() > t.maxObservedSe)
							t.maxObservedSe = c.signalExcess();
					} else {
						t.lastPingTick = tick;
					}
				}
				if (c.estimatedSpeed() > 0)
					t.estimatedSpeed = 0.6 * t.estimatedSpeed + 0.4 * c.estimatedSpeed();
				t.lastSeenTick = tick;
			} else {
				t = new TorpedoThreat();
				t.bearing = c.bearing();
				if (c.isActive() && c.range() > 0.0) {
					t.activeRange = c.range();
					t.activeRangeTick = tick;
					t.signalExcess = 20.0;
				} else {
					t.signalExcess = isPingTick ? 20.0 : c.signalExcess();
				}
				t.maxObservedSe = t.signalExcess;
				t.estimatedSpeed = c.estimatedSpeed() > 0 ? c.estimatedSpeed() : 16.0;
				t.firstSeenTick = tick;
				t.lastSeenTick = tick;
				if (isPingTick)
					t.lastPingTick = tick;
				t.prevSe = t.signalExcess;
				t.initialSe = t.signalExcess;
				t.prevBearing = c.bearing();
				t.prevInBaffles = inBaffles;
				t.prevSampleTick = tick;
				int ownIdx = matchFreshOwnTorpedo(tick, pos, ownNl, t, c);
				if (ownIdx >= 0) {
					t.confirmedOwn = true;
					t.matchedOwnIndex = ownIdx;
				}
				torpedoThreats.add(t);
			}

			if (t.confirmedOwn && t.matchedOwnIndex >= 0 && t.matchedOwnIndex < ownTorpedoes.size()) {
				var rec = ownTorpedoes.get(t.matchedOwnIndex);
				if (c.isActive() && c.range() > 0.0 && rec.active) {
					rec.estX = pos.x() + Math.sin(c.bearing()) * c.range();
					rec.estY = pos.y() + Math.cos(c.bearing()) * c.range();
				}
			}

			t.possiblyOwnDeparting = isLikelyOwnDepartingTorpedo(tick, pos, ownNl, t);
			evaluateThreat(tick, dt, t);
		}

		Iterator<TorpedoThreat> it = torpedoThreats.iterator();
		while (it.hasNext()) {
			var t = it.next();
			long unseen = tick - t.lastSeenTick;
			// Active sonar cooldown is 15s (750 ticks); keep active incoming threats alive up to 60s (4 ping cycles)
			// through stern-baffle / ridge shadows while sprinting straight away, expiring only on fuel exhaustion!
			double age = (tick - t.firstSeenTick) * dt;
			long maxUnseen = (t.isActiveThreat && !t.confirmedOwn && !t.possiblyOwnDeparting) ? 3000L : 900L;
			if (unseen > maxUnseen || age > 248.0) {
				it.remove();
			} else if (unseen > 0) {
				if (t.possiblyOwnDeparting && unseen > 150) {
					t.isActiveThreat = false;
					t.threatScore = 0.0;
				} else if (unseen > 600) {
					t.threatScore *= 0.998;
				}
			}
		}
	}

	private void evaluateThreat(long tick, double dt, TorpedoThreat t) {
		double age = (tick - t.firstSeenTick) * dt;
		double remFuelMax = Math.max(0.0, 242.0 - age);
		boolean recentPing = (tick - t.lastPingTick) < 100;
		boolean closingSe = t.smoothedSeRate > 0.05;
		boolean constantBearing = Math.abs(t.smoothedBearingRate) < Math.toRadians(4.5);
		// Active sonar cooldown is 15s (750 ticks): allow 2.4 cycles (37s) before expiring active range!
		boolean hasFreshRange = Double.isFinite(t.activeRange) && (tick - t.activeRangeTick) < 1850;

		if (t.confirmedOwn) {
			boolean stillActiveOwn = t.matchedOwnIndex >= 0 && t.matchedOwnIndex < ownTorpedoes.size()
					&& ownTorpedoes.get(t.matchedOwnIndex).active;
			// Only revoke confirmedOwn if fresh ACTIVE sonar range proves it is close AND closing fast on us!
			boolean clearlyClosingOnUs = hasFreshRange && t.activeRange < 650.0
					&& Double.isFinite(t.closingSpeed) && t.closingSpeed > 4.0;
			if (stillActiveOwn && !clearlyClosingOnUs) {
				t.isActiveThreat = false;
				t.threatScore = 0.0;
				return;
			}
			if (clearlyClosingOnUs) {
				t.confirmedOwn = false;
			}
		}

		if (t.possiblyOwnDeparting) {
			boolean closingThreat = (hasFreshRange && Double.isFinite(t.closingSpeed) && t.closingSpeed > 2.5)
					|| (!hasFreshRange && age > 20.0 && t.smoothedSeRate > 0.25 && t.signalExcess > 38.0);
			if (!closingThreat) {
				t.isActiveThreat = false;
				t.threatScore = 0.0;
				return;
			}
		}

		// Dead/sinking fuel-exhausted torpedo filter (fuel is 240s max; dead torps sink at <5 m/s for 2 min!)
		if (age > 246.0 || (age > 25.0 && t.estimatedSpeed > 0.0 && t.estimatedSpeed < 5.5
				&& (!hasFreshRange || t.activeRange > 250.0))) {
			t.isActiveThreat = false;
			t.threatScore = 0.0;
			return;
		}

		// Conservative physics fuel-starvation filter: ONLY dismiss a torpedo if it genuinely CANNOT catch us
		// even if we stop sprinting and turn straight toward it!
		if (hasFreshRange) {
			boolean cannotReachEvenIfWeSlow = t.activeRange > remFuelMax * 35.0 + 500.0;
			if (cannotReachEvenIfWeSlow) {
				t.isActiveThreat = false;
				t.threatScore = 0.0;
				return;
			}
		} else {
			// Only ignore ultra-distant (>5400m) spam shots that literally exceed max 240s torpedo range (~5470m)!
			double minEnemyRange = minPossibleEnemyRange(tick);
			if (Double.isFinite(minEnemyRange) && minEnemyRange > 5400.0 && age < 45.0 && t.signalExcess < 30.0) {
				t.isActiveThreat = false;
				t.threatScore = 0.0;
				return;
			}
		}

		boolean clearlyReceding = age > 18.0 && t.smoothedSeRate < -0.45 && t.signalExcess < 32.0 && !recentPing
				&& (!hasFreshRange || (t.activeRange > 2200.0 && (!Double.isFinite(t.closingSpeed) || t.closingSpeed < -2.0)));
		t.isActiveThreat = !clearlyReceding
				&& (t.signalExcess > 16.0 || closingSe || recentPing || (!t.possiblyOwnDeparting && age < 15.0)
						|| (hasFreshRange && t.activeRange < remFuelMax * 25.0));

		if (!t.isActiveThreat) {
			t.threatScore = 0.0;
			return;
		}

		double score = t.signalExcess;
		if (closingSe)
			score += 16.0 + Math.min(25.0, t.smoothedSeRate * 22.0);
		if (constantBearing && age > 2.5)
			score += 12.0;
		if (recentPing)
			score += 15.0;
		if (t.signalExcess > 46.0)
			score += 18.0;
		if (hasFreshRange && t.activeRange < 1500.0)
			score += 25.0;
		t.threatScore = score;
	}

	private boolean isOwnRecordAlreadyClaimed(int ownIdx) {
		for (var existing : torpedoThreats) {
			if (existing.confirmedOwn && existing.matchedOwnIndex == ownIdx) {
				return true;
			}
		}
		return false;
	}

	private int matchFreshOwnTorpedo(long tick, Vec3 pos, double ownNl, TorpedoThreat t, SonarContact c) {
		int bestIdx = -1;
		double bestDiff = Double.POSITIVE_INFINITY;
		double minOwnSe = Math.max(6.0, 80.0 - ownNl);
		for (int i = ownTorpedoes.size() - 1; i >= 0; i--) {
			var rec = ownTorpedoes.get(i);
			if (!rec.active || isOwnRecordAlreadyClaimed(i))
				continue;
			double elapsed = (tick - rec.launchTick) * 0.02;
			if (elapsed < 1.6 || elapsed > 12.0)
				continue;
			double expBrg = GeminiMath.bearing(pos.x(), pos.y(), rec.estX, rec.estY);
			double tgtBrg = GeminiMath.bearing(pos.x(), pos.y(), rec.targetX, rec.targetY);
			double diffEst = Math.abs(GeminiMath.angleDiff(t.bearing, expBrg));
			double diffLaunch = Math.abs(GeminiMath.angleDiff(t.bearing, rec.launchBearing));
			double diffTgt = Math.abs(GeminiMath.angleDiff(t.bearing, tgtBrg));
			double bestAngle = Math.min(Math.min(diffEst, diffLaunch), diffTgt);
			// Off-axis launches curve up to 90 deg from launchBearing -> targetBearing; check mid-arc too!
			double midArcBrg = GeminiMath.normalizeBearing(
					rec.launchBearing + 0.5 * GeminiMath.angleDiff(tgtBrg, rec.launchBearing));
			bestAngle = Math.min(bestAngle, Math.abs(GeminiMath.angleDiff(t.bearing, midArcBrg)));
			if (bestAngle >= Math.toRadians(52))
				continue;

			boolean closeEnough;
			if (c.isActive() && c.range() > 0.0) {
				closeEnough = c.range() < elapsed * 25.0 + 200.0;
			} else {
				// Just exited bow tube (1.6-12s): self-noise-aware SE threshold so 15 m/s launches match cleanly!
				boolean speedConsistent = c.estimatedSpeed() <= 0.0 || c.estimatedSpeed() < 19.5 || elapsed > 6.0;
				closeEnough = c.signalExcess() >= minOwnSe && speedConsistent;
			}
			if (closeEnough && bestAngle < bestDiff) {
				bestDiff = bestAngle;
				bestIdx = i;
			}
		}
		return bestIdx;
	}

	private boolean isLikelyOwnDepartingTorpedo(long tick, Vec3 pos, double ownNl, TorpedoThreat t) {
		double minInitSe = Math.max(8.0, 93.0 - ownNl);
		for (int i = ownTorpedoes.size() - 1; i >= 0; i--) {
			var rec = ownTorpedoes.get(i);
			if (!rec.active)
				continue;
			double elapsed = (tick - rec.launchTick) * 0.02;
			if (elapsed < 0.0 || elapsed > 255.0)
				continue;
			double expectedBrg = GeminiMath.bearing(pos.x(), pos.y(), rec.estX, rec.estY);
			double distToUs = GeminiMath.dist2D(pos.x(), pos.y(), rec.estX, rec.estY);
			double brgTol = elapsed < 12.0 ? Math.toRadians(38) : Math.toRadians(18);
			double diff = Math.abs(GeminiMath.angleDiff(t.bearing, expectedBrg));
			if (elapsed < 12.0) {
				diff = Math.min(diff, Math.abs(GeminiMath.angleDiff(t.bearing, rec.launchBearing)));
			}
			if (diff >= brgTol)
				continue;

			boolean hasFreshRange = Double.isFinite(t.activeRange) && (tick - t.activeRangeTick) < 1850;
			if (hasFreshRange) {
				boolean rangeMatches = Math.abs(t.activeRange - distToUs) < 480.0;
				boolean receding = !Double.isFinite(t.closingSpeed) || t.closingSpeed < -1.0;
				if (rangeMatches && receding) {
					return true;
				}
			} else {
				// Passive only: self-noise-aware initial SE when just launched (<12s) OR strictly receding SE later!
				if (elapsed < 12.0 && t.initialSe >= minInitSe && t.smoothedSeRate <= 0.15) {
					return true;
				}
				if (elapsed >= 12.0 && distToUs > 550.0 && t.smoothedSeRate < -0.08) {
					return true;
				}
			}
		}
		return false;
	}

	/**
	 * Submarine vs torpedo classification for passive sonar contacts.
	 * <p>
	 * Uses SeaRobots 0.1.4+ blade-rate acoustic classification ({@link SonarContact.Classification})
	 * together with the TMA tracker contract so faint (&lt;8 dB SE, {@code UNKNOWN}) or nearly
	 * stopped coasting torpedoes are still separated reliably from submarines.
	 */
	static boolean isPassiveTorpedoContact(SonarContact c) {
		if (c.isActive()) {
			return false;
		}
		if (c.solutionQuality() > 0.0 || c.rangeUncertainty() > 0.0) {
			return false; // Submarine with active TMA tracker
		}
		if (c.classification() == SonarContact.Classification.TORPEDO) {
			return true;
		}
		return c.range() == 0.0 && c.rangeUncertainty() == 0.0 && c.solutionQuality() == 0.0
				&& Double.isNaN(c.estimatedSourceLevel());
	}

	/**
	 * Submarine vs torpedo classification for active sonar returns, combining 0.1.4+ echo-length
	 * classification with TMA solution-quality separation for faint {@code UNKNOWN} returns.
	 */
	static boolean isActiveTorpedoContact(SonarContact c) {
		if (!c.isActive()) {
			return false;
		}
		if (c.solutionQuality() > 0.0) {
			return false; // Submarine active echo carries TMA tracker quality
		}
		if (c.classification() == SonarContact.Classification.TORPEDO) {
			return true;
		}
		return c.solutionQuality() == 0.0;
	}

	private static double scoreSubContact(SonarContact c) {
		return c.solutionQuality() * 100.0 + c.signalExcess();
	}

	public Optional<SonarTrack.Estimate> bestEnemyEstimate() {
		var p = passiveTrack.estimate();
		var a = anchorTrack.estimate();
		if (a.isEmpty())
			return p;
		if (p.isEmpty())
			return a;
		var ae = a.get();
		var pe = p.get();
		if (ae.uncertainty().uncertaintyRadius() <= pe.uncertainty().uncertaintyRadius() * 1.15) {
			return a;
		}
		return p;
	}

	/**
	 * Aggregates all active incoming torpedo threats into a single tactical picture. Uses exact
	 * active-sonar range whenever available so Gemini NEVER breaks a winning 15 m/s fuel-starvation
	 * sprint for a premature beam juke at 800-1200m!
	 */
	public ThreatPicture threatPicture(long tick, double ownHeading, double ownSpeed) {
		TorpedoThreat primary = null;
		double sumX = 0.0, sumY = 0.0;
		int count = 0;
		double maxSe = 0.0;
		double maxRate = -10.0;
		double maxSpd = 0.0;
		double minRange = Double.POSITIVE_INFINITY;
		boolean anyImminent = false;

		for (var t : torpedoThreats) {
			if (!t.isActiveThreat)
				continue;
			count++;
			double w = Math.max(1.0, t.threatScore);
			sumX += Math.sin(t.bearing) * w;
			sumY += Math.cos(t.bearing) * w;
			if (t.signalExcess > maxSe)
				maxSe = t.signalExcess;
			if (t.smoothedSeRate > maxRate)
				maxRate = t.smoothedSeRate;
			if (t.estimatedSpeed > maxSpd)
				maxSpd = t.estimatedSpeed;

			// Active sonar cooldown is 15s (750 ticks): keep active range valid for 28s (1400 ticks)!
			boolean hasFreshRange = Double.isFinite(t.activeRange) && (tick - t.activeRangeTick) < 1400;

			if (hasFreshRange) {
				if (t.activeRange < minRange) {
					minRange = t.activeRange;
				}
				// True point-blank vertical break ONLY below 125m on a genuinely established (>10s) closing threat!
				boolean fastOrClosing = t.estimatedSpeed > 15.2
						|| (Double.isFinite(t.closingSpeed) && t.closingSpeed > 1.2);
				boolean established = (tick - t.firstSeenTick) > 500;
				boolean notReceding = !Double.isFinite(t.closingSpeed) || t.closingSpeed > 0.5;
				if (t.activeRange < 125.0 && fastOrClosing && established && notReceding) {
					anyImminent = true;
				}
			}
			if (primary == null || t.threatScore > primary.threatScore) {
				primary = t;
			}
		}

		if (primary == null)
			return null;
		double swarmBrg = (Math.hypot(sumX, sumY) > 1e-4) ? GeminiMath.normalizeBearing(Math.atan2(sumX, sumY))
				: primary.bearing;
		return new ThreatPicture(primary, swarmBrg, count, maxSe, maxRate, maxSpd, minRange, anyImminent);
	}

	public SonarContact currentPassiveEnemy() {
		return currentPassiveEnemy;
	}

	public SonarContact currentActiveEnemy() {
		return currentActiveEnemy;
	}

	public double lastKnownBearing() {
		return lastKnownBearing;
	}

	public long ticksSinceLastContact(long tick) {
		return tick - lastContactTick;
	}

	public double continuousContactSeconds(long tick) {
		if (firstContinuousContactTick < 0 || tick - lastContactTick > 750)
			return 0.0;
		return (tick - firstContinuousContactTick) * 0.02;
	}

	public double lastKnownDepth() {
		return lastKnownDepth;
	}

	public boolean hasRecentDepth(long tick) {
		return Double.isFinite(lastKnownDepth) && (tick - lastDepthTick) < 3000;
	}

	public long ticksSinceEnemyPing(long tick) {
		return tick - lastEnemyPingTick;
	}

	/** True if enemy has actively pinged at least twice within the last 65s (active-sonar hunter). */
	public boolean enemyIsActivePinger(long tick) {
		return (tick - lastEnemyPingTick) < 2000 && (tick - prevEnemyPingTick) < 3500;
	}

	/**
	 * Conservative lower bound on current enemy range from our last real active sonar echo, assuming
	 * max combined closing speed of 18 m/s. Returns NaN if no recent active echo exists.
	 */
	public double minPossibleEnemyRange(long tick) {
		if (!Double.isFinite(lastActiveEnemyRange) || (tick - lastActiveEnemyTick) > 6500) {
			return Double.NaN;
		}
		double elapsedSec = (tick - lastActiveEnemyTick) * 0.02;
		return Math.max(0.0, lastActiveEnemyRange - elapsedSec * 18.0);
	}

	public long ticksSinceOwnHit(long tick) {
		return tick - lastOwnHitTick;
	}

	public int enemyEstimatedHp() {
		return enemyEstimatedHp;
	}
}
