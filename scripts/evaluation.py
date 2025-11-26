#!/usr/bin/env python
import rospy
import tf
import math
from gazebo_msgs.msg import ModelStates

class SlamVsGroundTruthEvaluator(object):
    def __init__(self):
        # Parameters
        self.model_name = rospy.get_param("~model_name", "turtlebot3_burger")
        self.map_frame  = rospy.get_param("~map_frame", "map")
        self.odom_frame = rospy.get_param("~odom_frame", "odom")
        self.base_frame = rospy.get_param("~base_frame", "base_footprint")
        self.rate_hz    = rospy.get_param("~rate", 20.0)

        # RPE parameters: how many steps between poses for relative error
        # e.g. 20 steps at 20 Hz ≈ 1 second interval
        self.rpe_delta_steps = int(rospy.get_param("~rpe_delta_steps", 20))

        self.listener = tf.TransformListener()

        # Ground truth state
        self.gt_x = None
        self.gt_y = None
        self.gt_ready = False
        self.gt_index = None

        # Initial poses (for alignment)
        self.has_start = False
        self.gt_x0 = self.gt_y0 = None
        self.slam_x0 = self.slam_y0 = None
        self.odom_x0 = self.odom_y0 = None

        # Error accumulators (ATE)
        self.count = 0
        self.slam_err_sq_sum = 0.0
        self.odom_err_sq_sum = 0.0

        self.slam_err_max = 0.0
        self.odom_err_max = 0.0

        self.slam_err_last = None
        self.odom_err_last = None

        # Trajectory histories (for RPE, in relative coordinates)
        # Lists of (x_rel, y_rel)
        self.gt_hist = []
        self.slam_hist = []
        self.odom_hist = []

        rospy.Subscriber("/gazebo/model_states", ModelStates, self.model_states_cb)

        rospy.loginfo("SlamVsGroundTruthEvaluator started.")
        rospy.loginfo("Model name: '%s'", self.model_name)
        rospy.loginfo("Frames: map='%s', odom='%s', base='%s'",
                      self.map_frame, self.odom_frame, self.base_frame)
        rospy.loginfo("RPE delta steps: %d (at %.1f Hz -> ~%.2f s interval)",
                      self.rpe_delta_steps, self.rate_hz,
                      float(self.rpe_delta_steps) / float(self.rate_hz))

    def reset_stats(self):
        """Reset alignment, errors, and histories (used when time goes backwards)."""
        self.has_start = False
        self.gt_x0 = self.gt_y0 = None
        self.slam_x0 = self.slam_y0 = None
        self.odom_x0 = self.odom_y0 = None

        self.count = 0
        self.slam_err_sq_sum = 0.0
        self.odom_err_sq_sum = 0.0
        self.slam_err_max = 0.0
        self.odom_err_max = 0.0
        self.slam_err_last = None
        self.odom_err_last = None

        self.gt_hist = []
        self.slam_hist = []
        self.odom_hist = []

    def model_states_cb(self, msg):
        # Find the index of the robot model once
        if self.gt_index is None:
            try:
                self.gt_index = msg.name.index(self.model_name)
                rospy.loginfo("Found model '%s' at index %d", self.model_name, self.gt_index)
            except ValueError:
                # Model not in this message
                return

        pose = msg.pose[self.gt_index]
        self.gt_x = pose.position.x
        self.gt_y = pose.position.y
        self.gt_ready = True

    def spin(self):
        rate = rospy.Rate(self.rate_hz)
        last_print_time = rospy.Time(0)

        while not rospy.is_shutdown():
            # Wait until we have some ground truth
            if not self.gt_ready:
                rospy.logdebug("Waiting for /gazebo/model_states...")
                try:
                    rate.sleep()
                except rospy.exceptions.ROSTimeMovedBackwardsException:
                    rospy.logwarn("ROS time moved backwards while waiting for GT. Ignoring.")
                continue

            try:
                # SLAM pose: map -> base_footprint
                (slam_trans, _) = self.listener.lookupTransform(
                    self.map_frame, self.base_frame, rospy.Time(0))

                # Odom pose: odom -> base_footprint
                (odom_trans, _) = self.listener.lookupTransform(
                    self.odom_frame, self.base_frame, rospy.Time(0))

                slam_x, slam_y, _ = slam_trans
                odom_x, odom_y, _ = odom_trans
                gt_x, gt_y = self.gt_x, self.gt_y

                # Initialize alignment on first valid data
                if not self.has_start:
                    self.gt_x0 = gt_x
                    self.gt_y0 = gt_y
                    self.slam_x0 = slam_x
                    self.slam_y0 = slam_y
                    self.odom_x0 = odom_x
                    self.odom_y0 = odom_y
                    self.has_start = True
                    rospy.loginfo("Start alignment:")
                    rospy.loginfo("  GT   start: x=%.3f, y=%.3f", gt_x, gt_y)
                    rospy.loginfo("  SLAM start: x=%.3f, y=%.3f", slam_x, slam_y)
                    rospy.loginfo("  ODOM start: x=%.3f, y=%.3f", odom_x, odom_y)

                # Relative positions (subtract initial pose)
                gt_rx   = gt_x   - self.gt_x0
                gt_ry   = gt_y   - self.gt_y0
                slam_rx = slam_x - self.slam_x0
                slam_ry = slam_y - self.slam_y0
                odom_rx = odom_x - self.odom_x0
                odom_ry = odom_y - self.odom_y0

                # Store histories for RPE computation later
                self.gt_hist.append((gt_rx, gt_ry))
                self.slam_hist.append((slam_rx, slam_ry))
                self.odom_hist.append((odom_rx, odom_ry))

                # Errors vs GT (ATE at this time)
                slam_dx = slam_rx - gt_rx
                slam_dy = slam_ry - gt_ry
                odom_dx = odom_rx - gt_rx
                odom_dy = odom_ry - gt_ry

                slam_err = math.sqrt(slam_dx * slam_dx + slam_dy * slam_dy)
                odom_err = math.sqrt(odom_dx * odom_dx + odom_dy * odom_dy)

                # Accumulate for ATE RMSE
                self.slam_err_sq_sum += slam_err * slam_err
                self.odom_err_sq_sum += odom_err * odom_err
                self.count += 1

                # Track max & last
                self.slam_err_max = max(self.slam_err_max, slam_err)
                self.odom_err_max = max(self.odom_err_max, odom_err)
                self.slam_err_last = slam_err
                self.odom_err_last = odom_err

                # Periodic status print (about once per second)
                now = rospy.Time.now()
                if now - last_print_time > rospy.Duration(1.0):
                    last_print_time = now
                    rospy.loginfo("Samples: %d  |  SLAM last ATE = %.3f m  |  ODOM last ATE = %.3f m",
                                  self.count, slam_err, odom_err)

            except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                # TF not ready; skip this cycle
                pass
            except rospy.exceptions.ROSTimeMovedBackwardsException:
                # Time jumped backwards (bag restarted or /clock reset).
                rospy.logwarn("ROS time moved backwards. Resetting alignment and error statistics.")
                self.reset_stats()
                continue

            # Sleep, with time-backwards protection
            try:
                rate.sleep()
            except rospy.exceptions.ROSTimeMovedBackwardsException:
                rospy.logwarn("ROS time moved backwards during sleep. Resetting alignment and error statistics.")
                self.reset_stats()
                continue

    def report(self):
        if self.count == 0:
            rospy.logwarn("No data collected. Cannot compute errors.")
            return

        # ---------- ATE (Absolute Trajectory Error) ----------
        slam_ate_rmse = math.sqrt(self.slam_err_sq_sum / self.count)
        odom_ate_rmse = math.sqrt(self.odom_err_sq_sum / self.count)

        # ---------- RPE (Relative Pose Error) ----------
        # Translational RPE in XY, over a fixed index interval (rpe_delta_steps)
        if self.count > self.rpe_delta_steps:
            n_rpe = self.count - self.rpe_delta_steps

            slam_rpe_sq_sum = 0.0
            odom_rpe_sq_sum = 0.0
            slam_rpe_max = 0.0
            odom_rpe_max = 0.0

            for i in range(n_rpe):
                j = i + self.rpe_delta_steps

                # Relative motion in GT
                gt_dx = self.gt_hist[j][0] - self.gt_hist[i][0]
                gt_dy = self.gt_hist[j][1] - self.gt_hist[i][1]

                # Relative motion in SLAM
                slam_dx = self.slam_hist[j][0] - self.slam_hist[i][0]
                slam_dy = self.slam_hist[j][1] - self.slam_hist[i][1]

                # Relative motion in ODOM
                odom_dx = self.odom_hist[j][0] - self.odom_hist[i][0]
                odom_dy = self.odom_hist[j][1] - self.odom_hist[i][1]

                # RPE errors (difference between relative motions)
                slam_rpe = math.sqrt((slam_dx - gt_dx)**2 + (slam_dy - gt_dy)**2)
                odom_rpe = math.sqrt((odom_dx - gt_dx)**2 + (odom_dy - gt_dy)**2)

                slam_rpe_sq_sum += slam_rpe * slam_rpe
                odom_rpe_sq_sum += odom_rpe * odom_rpe

                slam_rpe_max = max(slam_rpe_max, slam_rpe)
                odom_rpe_max = max(odom_rpe_max, odom_rpe)

            slam_rpe_rmse = math.sqrt(slam_rpe_sq_sum / n_rpe)
            odom_rpe_rmse = math.sqrt(odom_rpe_sq_sum / n_rpe)
        else:
            rospy.logwarn("Not enough samples (%d) to compute RPE with delta_steps=%d.",
                          self.count, self.rpe_delta_steps)
            slam_rpe_rmse = float('nan')
            odom_rpe_rmse = float('nan')
            slam_rpe_max = float('nan')
            odom_rpe_max = float('nan')

        # ---------- PRINT RESULTS ----------
        rospy.loginfo("==============================================")
        rospy.loginfo("SLAM vs Ground Truth (aligned at start pose):")
        rospy.loginfo("  ATE RMSE:      %.3f m", slam_ate_rmse)
        rospy.loginfo("  ATE Max error: %.3f m", self.slam_err_max)
        rospy.loginfo("  ATE Final:     %.3f m", self.slam_err_last if self.slam_err_last is not None else float('nan'))
        rospy.loginfo("  RPE RMSE:      %.3f m (delta_steps=%d)", slam_rpe_rmse, self.rpe_delta_steps)
        rospy.loginfo("  RPE Max error: %.3f m", slam_rpe_max)
        rospy.loginfo("----------------------------------------------")
        rospy.loginfo("ODOM vs Ground Truth (aligned at start pose):")
        rospy.loginfo("  ATE RMSE:      %.3f m", odom_ate_rmse)
        rospy.loginfo("  ATE Max error: %.3f m", self.odom_err_max)
        rospy.loginfo("  ATE Final:     %.3f m", self.odom_err_last if self.odom_err_last is not None else float('nan'))
        rospy.loginfo("  RPE RMSE:      %.3f m (delta_steps=%d)", odom_rpe_rmse, self.rpe_delta_steps)
        rospy.loginfo("  RPE Max error: %.3f m", odom_rpe_max)
        rospy.loginfo("==============================================")

def main():
    rospy.init_node("slam_vs_groundtruth_evaluator")

    evaluator = SlamVsGroundTruthEvaluator()

    def on_shutdown():
        evaluator.report()

    rospy.on_shutdown(on_shutdown)

    evaluator.spin()

if __name__ == "__main__":
    main()
