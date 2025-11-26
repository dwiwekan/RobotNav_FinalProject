#!/usr/bin/env python
import rospy
import tf
import math
import csv
import numpy as np

class TrajectoryComparator(object):
    def __init__(self):
        self.map_frame  = rospy.get_param("~map_frame", "map")
        self.base_frame = rospy.get_param("~base_frame", "base_footprint")
        self.rate_hz    = rospy.get_param("~rate", 20.0)
        self.ref_file   = rospy.get_param("~reference_file", "hard_ref_trajectory.csv")
        
        # RPE parameters: how many steps between poses
        self.rpe_delta_steps = int(rospy.get_param("~rpe_delta_steps", 20))

        self.listener = tf.TransformListener()

        # Load reference trajectory
        self.ref_times = []
        self.ref_x = []
        self.ref_y = []
        self.load_reference()

        # Current trajectory
        self.has_start = False
        self.x0 = self.y0 = None
        self.start_time = None
        
        # Errors (ATE)
        self.count = 0
        self.err_sq_sum = 0.0
        self.err_max = 0.0
        self.err_last = None
        
        # Trajectory history for RPE
        self.current_hist = []  # List of (x_rel, y_rel)
        self.ref_interp_hist = []  # Corresponding reference positions

        rospy.loginfo("TrajectoryComparator started.")
        rospy.loginfo("Reference file: %s with %d samples", self.ref_file, len(self.ref_times))
        rospy.loginfo("RPE delta steps: %d (at %.1f Hz -> ~%.2f s interval)",
                      self.rpe_delta_steps, self.rate_hz,
                      float(self.rpe_delta_steps) / float(self.rate_hz))

    def load_reference(self):
        """Load reference trajectory from CSV."""
        with open(self.ref_file, "r") as f:
            reader = csv.DictReader(f)
            for row in reader:
                self.ref_times.append(float(row["time"]))
                self.ref_x.append(float(row["x_rel"]))
                self.ref_y.append(float(row["y_rel"]))
        
        if not self.ref_times:
            rospy.logerr("Reference trajectory is empty!")
            return
        
        rospy.loginfo("Loaded reference: %.1f seconds, %.2f meters traveled",
                      self.ref_times[-1], 
                      math.sqrt(self.ref_x[-1]**2 + self.ref_y[-1]**2))

    def interpolate_reference(self, t_rel):
        """Interpolate reference position at given relative time."""
        if not self.ref_times or t_rel < 0:
            return None, None
        
        # If beyond reference trajectory, use last point
        if t_rel >= self.ref_times[-1]:
            return self.ref_x[-1], self.ref_y[-1]
        
        # Find surrounding points
        idx = np.searchsorted(self.ref_times, t_rel)
        if idx == 0:
            return self.ref_x[0], self.ref_y[0]
        
        # Linear interpolation
        t0, t1 = self.ref_times[idx-1], self.ref_times[idx]
        x0, x1 = self.ref_x[idx-1], self.ref_x[idx]
        y0, y1 = self.ref_y[idx-1], self.ref_y[idx]
        
        alpha = (t_rel - t0) / (t1 - t0)
        x_interp = x0 + alpha * (x1 - x0)
        y_interp = y0 + alpha * (y1 - y0)
        
        return x_interp, y_interp

    def spin(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            try:
                (trans, _) = self.listener.lookupTransform(
                    self.map_frame, self.base_frame, rospy.Time(0))
                x, y, _ = trans

                if not self.has_start:
                    self.x0 = x
                    self.y0 = y
                    self.start_time = rospy.Time.now().to_sec()
                    self.has_start = True
                    rospy.loginfo("==============================================")
                    rospy.loginfo("Started comparing with reference!")
                    rospy.loginfo("  Current start: x=%.3f, y=%.3f", x, y)
                    rospy.loginfo("==============================================")

                # Current relative position
                x_rel = x - self.x0
                y_rel = y - self.y0
                t_rel = rospy.Time.now().to_sec() - self.start_time

                # Get reference position at this time
                ref_x, ref_y = self.interpolate_reference(t_rel)
                
                if ref_x is not None:
                    # Store histories for RPE
                    self.current_hist.append((x_rel, y_rel))
                    self.ref_interp_hist.append((ref_x, ref_y))
                    
                    # Compute error (ATE)
                    dx = x_rel - ref_x
                    dy = y_rel - ref_y
                    err = math.sqrt(dx*dx + dy*dy)

                    # Accumulate
                    self.err_sq_sum += err * err
                    self.count += 1
                    self.err_max = max(self.err_max, err)
                    self.err_last = err

                    # Periodic reporting (every 200 samples ~ 10 sec)
                    if self.count % 200 == 0:
                        rmse = math.sqrt(self.err_sq_sum / self.count)
                        rospy.loginfo("[Progress] t=%.1fs | Error: %.3f m | RMSE: %.3f m | Max: %.3f m",
                                      t_rel, err, rmse, self.err_max)

            except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                if not self.has_start:
                    rospy.loginfo_throttle(5, "Waiting for TF...")
                pass
            except rospy.exceptions.ROSTimeMovedBackwardsException:
                rospy.logwarn("Time moved backwards. Resetting...")
                self.has_start = False
                self.x0 = self.y0 = None
                self.start_time = None
                self.count = 0
                self.err_sq_sum = 0.0
                self.err_max = 0.0
                self.err_last = None
                self.current_hist = []
                self.ref_interp_hist = []
                continue

            rate.sleep()

    def report(self):
        if self.count == 0:
            rospy.logwarn("No comparison data collected.")
            return

        # ---------- ATE (Absolute Trajectory Error) ----------
        ate_rmse = math.sqrt(self.err_sq_sum / self.count)

        # ---------- RPE (Relative Pose Error) ----------
        if self.count > self.rpe_delta_steps:
            n_rpe = self.count - self.rpe_delta_steps
            rpe_sq_sum = 0.0
            rpe_max = 0.0

            for i in range(n_rpe):
                j = i + self.rpe_delta_steps

                # Relative motion in reference
                ref_dx = self.ref_interp_hist[j][0] - self.ref_interp_hist[i][0]
                ref_dy = self.ref_interp_hist[j][1] - self.ref_interp_hist[i][1]

                # Relative motion in current
                cur_dx = self.current_hist[j][0] - self.current_hist[i][0]
                cur_dy = self.current_hist[j][1] - self.current_hist[i][1]

                # RPE error
                rpe = math.sqrt((cur_dx - ref_dx)**2 + (cur_dy - ref_dy)**2)
                rpe_sq_sum += rpe * rpe
                rpe_max = max(rpe_max, rpe)

            rpe_rmse = math.sqrt(rpe_sq_sum / n_rpe)
        else:
            rospy.logwarn("Not enough samples (%d) to compute RPE with delta_steps=%d.",
                          self.count, self.rpe_delta_steps)
            rpe_rmse = float('nan')
            rpe_max = float('nan')

        rospy.loginfo("==============================================")
        rospy.loginfo("Current Trajectory vs Reference:")
        rospy.loginfo("  Samples:       %d", self.count)
        rospy.loginfo("  ATE RMSE:      %.3f m", ate_rmse)
        rospy.loginfo("  ATE Max error: %.3f m", self.err_max)
        rospy.loginfo("  ATE Final:     %.3f m", self.err_last if self.err_last else 0.0)
        rospy.loginfo("  RPE RMSE:      %.3f m (delta_steps=%d)", rpe_rmse, self.rpe_delta_steps)
        rospy.loginfo("  RPE Max error: %.3f m", rpe_max)
        rospy.loginfo("==============================================")

def main():
    rospy.init_node("trajectory_comparator")

    comparator = TrajectoryComparator()

    def on_shutdown():
        comparator.report()

    rospy.on_shutdown(on_shutdown)

    comparator.spin()

if __name__ == "__main__":
    main()
