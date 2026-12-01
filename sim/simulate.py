# simulate.py — loop utama simulator, setia pada state machine LineFollowerFin.ino.
#
# Pakai:
#   python3 simulate.py                       # run headless + lap summary
#   python3 simulate.py --render out.mp4      # run + rekam video
#   python3 simulate.py --kp 7 --kd 2.0       # eksperimen gain
#   python3 simulate.py --durasi 60           # detik simulasi
import argparse
import math
import os

import numpy as np

from robot import (Penggerak, SensorGaris, fisika_step, sensor_pos, noise,
                   set_gain, SPEED_MAKS_DEFAULT, SPEED_MIN_DEFAULT,
                   SERVO_MAKS_DIPAKAI, BELOK_TIMEOUT_MS, RECOVERY_TIMEOUT_MS)
from track import Track, SPEED_TO_V, WHEELBASE, SENSOR_AHEAD, SENSOR_OFFSET_LATERAL
from track_classifier import (TrackClassifier, ProfileManager, TrackProfile,
                               SegmentType, TrackClass, PROBE_LAP_SPEED,
                               MIN_LEARNING_LAPS, MAX_LEARNING_LAPS,
                               SIGNATURE_MATCH_THRESHOLD)
from robot import KP, KI, KD

DT = 0.01  # detik, setia pada PID_INTERVAL_MS = 10 ms


class Simulasi:
    def __init__(self, durasi=60.0, mode="auto", profile_name="AutoTrack"):
        self.track = Track()
        self.durasi = durasi
        self.gerak = Penggerak()
        self.sensor = SensorGaris()
        self.jalan = True
        self.recovery_mulai = None
        self.telemetry = []  # (t, err, pid, dasar, vk, vn, bk, bn)
        # Lap ala LapTimer: min 3 detik per lap (LAP_MIN_LAP_MS).
        self.lap_min_ms = 3000
        self.laps = []
        self.lap_mulai = 0.0
        self.arc = 0.0
        self.idx_terakhir = None
        self.last_crossing_time = 0.0
        self.last_crossing_id = None  # "top_right" or "bottom_left"

        # Start tepat di garis (loop[0]), hadap searah tangent loop.
        # (Di lapangan operator meletakkan robot di atas garis; recovery
        # pivot hanya bisa berputar di tempat, tidak bisa translasi.)
        d = self.track.loop[5] - self.track.loop[0]
        th0 = math.atan2(d[1], d[0])
        # offset 3 mm ke kiri garis: robot mulai dalam mode PID (satu sensor di pita)
        nx, ny = -math.sin(th0), math.cos(th0)
        
        # For B-shape track, the right straight is at x=1.4 going up.
        # The left normal points LEFT (away from track line at x=1.4).
        # We need to offset to the RIGHT so right sensor is on tape.
        start_x, start_y = self.track.loop[0]
        if abs(start_x) > 1.0 and abs(start_y) < 0.1:  # Right straight
            # Use right normal (opposite of left normal) to move toward track center
            nx, ny = math.sin(th0), -math.cos(th0)
            offset = 0.003
        else:
            offset = 0.003
        
        self.pose = (start_x + offset * nx,
                     start_y + offset * ny, th0)
        self.led = "normal"
        
        # Auto-calibrate thresholds by sampling around the track
        self._calibrate_thresholds()
        
        # --- Track Recognition System ---
        self.mode = mode  # "auto", "probe", "learning", "racing"
        self.profile_name = profile_name
        self.track_classifier = TrackClassifier()
        self.profile_manager = ProfileManager("profiles.json", max_profiles=2)
        self.learning_lap_count = 0
        self.probe_lap_done = False
        self.active_profile: TrackProfile = None
        
        # Initialize mode based on saved profiles
        self._init_mode()

    # --- baca sensor dengan derau ---
    def baca_sensor(self):
        pk = sensor_pos(self.pose, True)
        pn = sensor_pos(self.pose, False)
        rk = self.track.baca_mentah(pk) + noise()
        rn = self.track.baca_mentah(pn) + noise()
        return self.sensor.baca(rk, rn)

    # --- manuver blocking, setia pada penggerak.cpp ---
    def maju_manual(self, speed, durasi):
        t_akhir = self.t + durasi / 1000.0
        while self.t < t_akhir:
            self.pose = fisika_step(self.pose, speed, speed, DT)
            self.t += DT

    def _pivot(self, ccw, cek, t0):
        """Belok 90: 300 ms kick lalu pivot sampai sensor target melihat garis.

        Setia pada belokKiri90/belokKanan90: timeout BELOK_TIMEOUT_MS.
        """
        t_akhir = self.t + BELOK_TIMEOUT_MS / 1000.0
        kick = self.t + 0.3
        while self.t < t_akhir:
            speed = int(SPEED_MIN_DEFAULT * 0.8)
            # pivot: roda berlawanan arah, v linier ~0
            om = (1 if ccw else -1) * speed * SPEED_TO_V * 2.0 / WHEELBASE
            x, y, th = self.pose
            self.pose = (x, y, th + om * DT)
            self.t += DT
            if self.t > kick:
                bk, bn = self.baca_sensor()
                if cek(bk, bn):
                    return True
        return False  # timeout: garis tak ketemu

    def belok_kiri90(self):
        return self._pivot(True, lambda bk, bn: bk >= self.sensor.ambang_kiri, self.t)

    def belok_kanan90(self):
        return self._pivot(False, lambda bk, bn: bn >= self.sensor.ambang_kanan, self.t)

    def putar_cari_garis(self, last_err, t_mulai):
        """Lost-line recovery: putar ke arah lastErr, timeout -> berhenti."""
        t_akhir = t_mulai + RECOVERY_TIMEOUT_MS / 1000.0
        while self.t < t_akhir:
            speed = int(SPEED_MIN_DEFAULT * 0.8)
            ccw = last_err > 0  # konsisten putarCariGaris: lastErr>0 = arah "kiri"
            om = (1 if ccw else -1) * speed * SPEED_TO_V * 2.0 / WHEELBASE
            x, y, th = self.pose
            self.pose = (x, y, th + om * DT)
            self.t += DT
            bk, bn = self.baca_sensor()
            if bk >= self.sensor.ambang_kiri or bn >= self.sensor.ambang_kanan:
                return True
        self.jalan = False
        self.led = "merah"
        return False

    # --- lap timer via akumulasi arc-length (tahan terhadap jump indeks) ---
    def cek_lap(self):
        # Primary: arc-length accumulation
        idx = self.track.indeks_loop(self.pose[:2])
        if self.idx_terakhir is not None:
            d = idx - self.idx_terakhir
            n = self.track.n_loop
            # hanya terima pergeseran kecil; lompatan besar (pivot) diabaikan
            if 0 < abs(d) < n * 0.02:
                self.arc += d / n * self.track.panjang_loop()
                if self.arc >= self.track.panjang_loop():
                    self.arc -= self.track.panjang_loop()
                    ms = (self.t - self.lap_mulai) * 1000
                    if ms >= self.lap_min_ms:
                        self.laps.append(ms)
                    self.lap_mulai = self.t
        self.idx_terakhir = idx
        
        # Fallback: crossing-based lap detection
        # A valid lap requires visiting both crossings in order: top_right -> bottom_left -> top_right
        if not hasattr(self, 'crossing_sequence'):
            self.crossing_sequence = []
        
        crossing_id = self._at_crossing()
        if crossing_id and (not self.crossing_sequence or self.crossing_sequence[-1] != crossing_id):
            self.crossing_sequence.append(crossing_id)
            # Keep only last 3 crossings
            if len(self.crossing_sequence) > 3:
                self.crossing_sequence.pop(0)
            
            # Check for full lap: top_right -> bottom_left -> top_right
            # Minimum lap time: 30 seconds (realistic for 15m track at racing speeds)
            MIN_LAP_TIME_SEC = 30.0
            if len(self.crossing_sequence) >= 3:
                recent = self.crossing_sequence[-3:]
                lap_time_sec = self.t - self.lap_mulai
                if recent == ["top_right", "bottom_left", "top_right"] and lap_time_sec > 30.0:
                    ms = lap_time_sec * 1000
                    if ms >= self.lap_min_ms:
                        self.laps.append(ms)
                        print(f"Lap detected via crossing sequence at t={self.t:.1f}s: {lap_time_sec:.2f}s")
                    self.lap_mulai = self.t
                    self.crossing_sequence = []

    def _at_crossing(self):
        """Check if robot is near a crossing segment. Returns crossing ID or None."""
        x, y = self.pose[0], self.pose[1]
        # Top right crossing: near (1.4, 1.3)
        if abs(x - 1.4) < 0.1 and abs(y - 1.3) < 0.1:
            return "top_right"
        # Bottom left crossing: near (-1.3, -0.1)
        if abs(x + 1.3) < 0.1 and abs(y + 0.1) < 0.1:
            return "bottom_left"
        return None
    
    def _init_mode(self):
        """Initialize operating mode based on saved profiles."""
        if self.mode == "probe":
            # Force probe lap
            self.mode = "probe"
            print("MODE: PROBE (forced)")
            return
        
        # Check for existing profiles
        active = self.profile_manager.get_active_profile()
        if active and self.mode == "auto":
            # Try to match current track with active profile
            # We'll do this after probe lap
            self.mode = "probe"
            print(f"MODE: PROBE (checking against saved profile: {active.name})")
        elif self.mode == "auto":
            # No profiles, start learning
            self.mode = "learning"
            print("MODE: LEARNING (no saved profiles)")
        else:
            print(f"MODE: {self.mode.upper()}")
    
    def _apply_profile(self, profile: TrackProfile):
        """Apply profile parameters to controller."""
        from robot import KP, KI, KD
        # Note: In simulator, we'd need to modify global KP/KI/KD
        # For now, just track it
        self.active_profile = profile
        self.gerak.speed_maks = profile.speed_max
        self.gerak.speed_min = profile.speed_min
        print(f"Applied profile: {profile.name} (Kp={profile.Kp}, Kd={profile.Kd}, speed={profile.speed_min}-{profile.speed_max})")
    
    def _on_lap_complete(self, lap_time_ms: int):
        """Handle lap completion for track classification."""
        current_time_ms = self.t * 1000
        
        # Finalize current segment
        self.track_classifier.on_lap_complete(lap_time_ms, current_time_ms)
        
        if self.mode == "probe":
            # Probe lap complete - extract features and try match
            features = self.track_classifier.finalize()
            print(f"Probe lap done: {len(features.segments)} segments, "
                  f"straight_ratio={features.straight_ratio:.2f}, "
                  f"curve_radius={features.avg_curve_radius_m:.2f}m, "
                  f"intersections={features.intersection_count}")
            print(f"Signature: 0x{features.segment_hash:08X}, Class: {features.track_class}")
            
            # Try match against saved profiles
            match_idx = self.profile_manager.find_matching_profile(
                features.segment_hash, SIGNATURE_MATCH_THRESHOLD)
            
            if match_idx >= 0:
                # Match found - activate profile and race
                profile = self.profile_manager.profiles[match_idx]
                self.profile_manager.activate_profile(match_idx)
                self._apply_profile(profile)
                self.mode = "racing"
                print(f"TRACK MATCHED: {profile.name} (similarity > {SIGNATURE_MATCH_THRESHOLD}%)")
                print("MODE: RACING")
            else:
                # No match - start learning
                self.mode = "learning"
                self.learning_lap_count = 0
                print("TRACK UNKNOWN: Starting learning mode...")
                print("MODE: LEARNING")
            
            self.probe_lap_done = True
            self.track_classifier.reset()
        
        elif self.mode == "learning":
            self.learning_lap_count += 1
            features = self.track_classifier.finalize()
            print(f"Learning lap {self.learning_lap_count}: {lap_time_ms/1000:.2f}s")
            
            if self.learning_lap_count >= MIN_LEARNING_LAPS:
                # Save profile with current parameters
                profile = self.track_classifier.to_profile(features, KP, KI, KD,
                    self.gerak.speed_maks, self.gerak.speed_min,
                    self.sensor.ambang_kiri, self.sensor.ambang_kanan,
                    self.profile_name)
                slot = self.profile_manager.add_profile(profile)
                self.profile_manager.activate_profile(slot)
                self._apply_profile(profile)
                self.mode = "racing"
                print(f"PROFILE SAVED to slot {slot}: {profile.name}")
                print("MODE: RACING")
            
            self.track_classifier.reset()
        
        elif self.mode == "racing":
            # Update performance stats
            if self.active_profile:
                self.active_profile.lap_count += 1
                if self.active_profile.best_lap_ms == 0 or lap_time_ms < self.active_profile.best_lap_ms:
                    self.active_profile.best_lap_ms = lap_time_ms
                self.active_profile.avg_lap_ms = int(
                    (self.active_profile.avg_lap_ms * (self.active_profile.lap_count - 1) + lap_time_ms)
                    / self.active_profile.lap_count
                )
                self.profile_manager.save()
                print(f"Racing lap {self.active_profile.lap_count}: {lap_time_ms/1000:.2f}s "
                      f"(best: {self.active_profile.best_lap_ms/1000:.2f}s)")
    
    def _calibrate_thresholds(self):
        """Calibrate sensor thresholds by sampling the track."""
        print("Calibrating sensor thresholds...")
        kiri_readings = []
        kanan_readings = []
        
        # Sample 100 points around the loop
        for i in range(0, len(self.track.loop), max(1, len(self.track.loop) // 100)):
            p = self.track.loop[i]
            # Estimate tangent direction
            next_idx = (i + 5) % len(self.track.loop)
            d = self.track.loop[next_idx] - p
            th = math.atan2(d[1], d[0])
            
            # Sensor positions
            pk = (p[0] + SENSOR_AHEAD * math.cos(th) - SENSOR_OFFSET_LATERAL * math.sin(th),
                  p[1] + SENSOR_AHEAD * math.sin(th) + SENSOR_OFFSET_LATERAL * math.cos(th))
            pn = (p[0] + SENSOR_AHEAD * math.cos(th) + SENSOR_OFFSET_LATERAL * math.sin(th),
                  p[1] + SENSOR_AHEAD * math.sin(th) - SENSOR_OFFSET_LATERAL * math.cos(th))
            
            rk = self.track.baca_mentah(pk)
            rn = self.track.baca_mentah(pn)
            kiri_readings.append(rk)
            kanan_readings.append(rn)
        
        # Compute thresholds: min + 0.3 * (max - min), clamped 3-18
        if kiri_readings and kanan_readings:
            min_k, max_k = min(kiri_readings), max(kiri_readings)
            min_n, max_n = min(kanan_readings), max(kanan_readings)
            ambang_k = int(min_k + 0.3 * (max_k - min_k) + 0.5)
            ambang_n = int(min_n + 0.3 * (max_n - min_n) + 0.5)
            ambang_k = max(3, min(18, ambang_k))
            ambang_n = max(3, min(18, ambang_n))
            self.sensor.ambang_kiri = ambang_k
            self.sensor.ambang_kanan = ambang_n
            print(f"Calibrated thresholds: kiri={ambang_k}, kanan={ambang_n} "
                  f"(kiri range: {min_k:.1f}-{max_k:.1f}, kanan range: {min_n:.1f}-{max_n:.1f})")
    
    # --- loop utama: setia pada loop() di .ino ---
    def run(self, on_frame=None):
        self.t = 0.0
        prev_pid_ok = True
        last_lap_count = 0
        
        # For probe/learning: run at fixed low speed
        if self.mode in ("probe", "learning"):
            self.gerak.speed_maks = PROBE_LAP_SPEED
            self.gerak.speed_min = PROBE_LAP_SPEED
        elif self.mode == "racing":
            # Racing mode: use higher speeds if no profile loaded
            if self.gerak.speed_maks <= PROBE_LAP_SPEED:
                self.gerak.speed_maks = 85
                self.gerak.speed_min = 40
        
        while self.t < self.durasi and self.jalan:
            bk, bn = self.baca_sensor()
            ak, an = self.sensor.ambang_kiri, self.sensor.ambang_kanan

            # Intersection detection: both sensors above threshold AND at crossing segment
            crossing_id = self._at_crossing()
            at_crossing = crossing_id is not None
            
            # Cooldown: prevent multiple detections at same crossing within 2 seconds
            crossing_cooldown = (crossing_id == self.last_crossing_id and 
                                self.t - self.last_crossing_time < 2.0)
            
            if bk >= ak and bn >= an and at_crossing and not crossing_cooldown:
                # --- KONDISI A: persimpangan ---
                self.led = "putih"
                self.last_crossing_time = self.t
                self.last_crossing_id = crossing_id
                self.maju_manual(SPEED_MIN_DEFAULT, 150)
                bk, bn = self.baca_sensor()
                
                # Determine turn action for learning
                action = 0  # straight
                if bk > bn:
                    action = 2  # right
                    self.belok_kanan90()
                elif bn > bk:
                    action = 1  # left
                    self.belok_kiri90()
                else:
                    self.maju_manual(SPEED_MIN_DEFAULT, 100)
                
                # Record intersection for track classifier
                if self.mode in ("probe", "learning"):
                    self.track_classifier.on_intersection(action)
                
                self.led = "normal"
            elif bk < ak and bn < an:
                # --- KONDISI B: lost line recovery (NON-BLOCKING, setia .ino):
                # set servo pivot sekali per loop, loop tetap jalan; berhenti
                # total hanya setelah 2 dtk tanpa menemukan garis.
                if self.recovery_mulai is None:
                    self.recovery_mulai = self.t
                self.led = "magenta"
                if self.t - self.recovery_mulai > RECOVERY_TIMEOUT_MS / 1000.0:
                    self.led = "merah"
                    self.jalan = False
                    break
                ccw = self.gerak.last_error > 0
                om = (1 if ccw else -1) * SPEED_MIN_DEFAULT * SPEED_TO_V * 2.0 / WHEELBASE
                x, y, th = self.pose
                self.pose = (x, y, th + om * DT)
            else:
                # --- KONDISI C: PID tracer ---
                self.led = "normal"
                dari_recovery = self.recovery_mulai is not None
                self.recovery_mulai = None
                if dari_recovery:
                    self.gerak.reset_integral_setelah_recovery((bk - bn) / 2.0)
                if self.gerak.hitung(bk, bn, self.t, paksa=dari_recovery):
                    self.pose = fisika_step(self.pose, self.gerak.vk,
                                            self.gerak.vn, DT)
                else:
                    self.pose = fisika_step(self.pose, *self.gerak.terapkan_terakhir(), DT)
                self.cek_lap()
                prev_pid_ok = True

            # Update track classifier during probe/learning
            if self.mode in ("probe", "learning"):
                current_time_ms = self.t * 1000
                self.track_classifier.update(
                    bk, bn, 
                    self.gerak.error, 
                    self.gerak.pid,
                    self.gerak.vk,
                    self.gerak.vn,
                    0.0,  # No IMU in sim
                    current_time_ms
                )
            
            # Check for lap completion
            if len(self.laps) > last_lap_count:
                self._on_lap_complete(self.laps[-1])
                last_lap_count = len(self.laps)

            self.telemetry.append((self.t, self.gerak.error, self.gerak.pid,
                                   self.gerak.dasar, self.gerak.vk,
                                   self.gerak.vn, bk, bn))
            if on_frame is not None:
                on_frame(self)
            self.t += DT
        return self


def ringkas(sim):
    laps = ", ".join(f"{ms/1000:.2f}s" for ms in sim.laps) or "-"
    out = sim.gerak
    if sim.laps:
        best = min(sim.laps)
        return f"Lap: [{laps}]  best={best/1000:.2f}s  akhir t={sim.t:.1f}s"
    status = "SELESAI (durasi habis)" if sim.jalan else "BERHENTI (garis hilang)"
    return f"Tidak ada lap penuh ({status}) t={sim.t:.1f}s"


# --- render video ---
def render(sim, path, fps=25, tangkap_per=2):
    """Rekam video dari run(): butuh sim.pose_history (lihat main)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter

    poses = sim.pose_history
    loop = sim.track.loop
    fig, ax = plt.subplots(figsize=(6, 6), dpi=110)
    ax.plot(loop[:, 0], loop[:, 1], color="0.15", lw=3)
    ax.set_aspect("equal")
    ax.set_title("Simulasi line follower uKit (port config.h)")
    m = 1.4 + 0.42 + 0.4
    ax.set_xlim(-m, m)
    ax.set_ylim(-m, m)

    arah, = ax.plot([], [], "r-", lw=2)
    sensor_k, = ax.plot([], [], "o", ms=5, color="tab:blue")
    sensor_n, = ax.plot([], [], "o", ms=5, color="tab:orange")
    jejak, = ax.plot([], [], "-", lw=0.6, color="0.6")
    info = ax.text(0.02, 0.98, "", transform=ax.transAxes, va="top",
                   family="monospace", fontsize=8)
    writer = FFMpegWriter(fps=fps, bitrate=2400)

    n_frame = len(poses) // tangkap_per
    with writer.saving(fig, path, dpi=110):
        for i in range(n_frame):
            idx = i * tangkap_per
            x, y, th = poses[idx]
            t, err, pid, dasar, vk, vn, bk, bn = sim.telemetry[min(idx, len(sim.telemetry) - 1)]
            arah.set_data([x, x + 0.12 * math.cos(th)],
                          [y, y + 0.12 * math.sin(th)])
            jejak.set_data([p[0] for p in poses[max(0, idx - 300):idx + 1]],
                           [p[1] for p in poses[max(0, idx - 300):idx + 1]])
            pk = sensor_pos((x, y, th), True)
            pn = sensor_pos((x, y, th), False)
            sensor_k.set_data([pk[0]], [pk[1]])
            sensor_n.set_data([pn[0]], [pn[1]])
            info.set_text(f"t={t:5.1f}s err={err:+5.2f} pid={pid:+6.2f}\n"
                          f"dasar={dasar:3.0f} kiri={vk:3.0f} kanan={vn:3.0f}\n"
                          f"senK={bk:2d} senN={bn:2d} laps={len(sim.laps)}")
            writer.grab_frame()
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--durasi", type=float, default=90.0)
    ap.add_argument("--kp", type=float, default=None)
    ap.add_argument("--ki", type=float, default=None)
    ap.add_argument("--kd", type=float, default=None)
    ap.add_argument("--render", type=str, default=None, help="path output .mp4")
    ap.add_argument("--mode", type=str, default="auto", 
                    choices=["auto", "probe", "learning", "racing"],
                    help="Operating mode: auto (default), probe, learning, racing")
    ap.add_argument("--profile-name", type=str, default="AutoTrack",
                    help="Name for new track profile")
    args = ap.parse_args()

    set_gain(args.kp, args.ki, args.kd)
    sim = Simulasi(durasi=args.durasi, mode=args.mode, profile_name=args.profile_name)
    if args.render:
        sim.pose_history = []

        def catat(s):
            sim.pose_history.append(s.pose)
        sim.run(on_frame=catat)
        render(sim, args.render)
    else:
        sim.run()

    print(ringkas(sim))
    # CSV ala telemetri robot: t,err,pid,dasar,kiri,kanan,senK,senN
    csv_path = os.environ.get("SIM_CSV")
    if csv_path:
        with open(csv_path, "w") as f:
            f.write("t,err,pid,dasar,kiri,kanan,senK,senN\n")
            for row in sim.telemetry:
                f.write(",".join(f"{v:.3f}" if isinstance(v, float) else str(v)
                                 for v in row) + "\n")
        print(f"CSV: {csv_path}")


if __name__ == "__main__":
    main()
