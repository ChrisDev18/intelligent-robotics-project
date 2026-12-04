#!/usr/bin/env python3
"""Pose-accuracy logger: SLAM vs Gazebo ground truth. Names are missing on the
bridged pose topic, so the robot is identified as the entity nearest the SLAM
estimate and then tracked by continuity. Read-only; autosaves every 15 s."""
import csv, math
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener


def ate(est, gt):
    return float(np.sqrt(((est - gt) ** 2).sum(1).mean()))


def align_se2(est, gt):
    me, mg = est.mean(0), gt.mean(0)
    U, _, Vt = np.linalg.svd((est - me).T @ (gt - mg))
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1] *= -1
        R = Vt.T @ U.T
    return (R @ (est - me).T).T + mg


class EvalLogger(Node):
    def __init__(self):
        super().__init__('eval_logger')
        self.declare_parameter('out_dir', 'eval_run')
        self.declare_parameter('spawn_x', 19.21)
        self.declare_parameter('spawn_y', 0.79)
        self.declare_parameter('lock_radius', 1.5)
        self.out = Path(self.get_parameter('out_dir').value)
        self.out.mkdir(parents=True, exist_ok=True)
        self.sx = float(self.get_parameter('spawn_x').value)
        self.sy = float(self.get_parameter('spawn_y').value)
        self.lock_r = float(self.get_parameter('lock_radius').value)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.ents = []          # latest [x, y] per index, map frame
        self.disp = {}          # cumulative displacement per index
        self.last = {}
        self.robot_i = None
        self.rows = []
        self.create_subscription(TFMessage, '/eval/gz_dynamic_poses', self.on_gz, 10)
        self.create_timer(0.5, self.tick)
        self.create_timer(15.0, self.autosave)
        self.t0 = self.get_clock().now()
        self.get_logger().info(f'logging to {self.out.resolve()}')

    def on_gz(self, msg):
        ents = []
        for k, tr in enumerate(msg.transforms):
            t = tr.transform.translation
            p = (t.x - self.sx, t.y - self.sy)
            ents.append(p)
            if k in self.last:
                self.disp[k] = self.disp.get(k, 0.0) + math.dist(p, self.last[k])
            self.last[k] = p
        self.ents = ents

    def slam(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time())
            return (t.transform.translation.x, t.transform.translation.y)
        except Exception:
            return None

    def odom(self):
        try:
            t = self.tf.lookup_transform('odom', 'base_footprint', Time())
            return (t.transform.translation.x, t.transform.translation.y)
        except Exception:
            return None

    def tick(self):
        s = self.slam()
        if s is None or not self.ents:
            return
        if self.robot_i is None:
            d = [math.dist(s, e) for e in self.ents]
            i = int(np.argmin(d))
            if d[i] > self.lock_r:
                return
            self.robot_i = i
            self.get_logger().info(f'robot locked to entity {i} ({len(self.ents)} entities)')
        if self.robot_i >= len(self.ents):
            return
        g = self.ents[self.robot_i]
        if math.dist(s, g) > 3.0:                     # re-lock if clearly wrong
            self.robot_i = None
            return
        others = [math.dist(g, e) for k, e in enumerate(self.ents)
                  if k != self.robot_i and self.disp.get(k, 0.0) > 0.5]
        clr = min(others) if others else float('nan')
        o = self.odom() or (float('nan'), float('nan'))
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        self.rows.append([t, g[0], g[1], s[0], s[1], o[0], o[1], clr])

    def autosave(self):
        if len(self.rows) >= 3:
            self.finish(quiet=True)
            self.get_logger().info(f'{len(self.rows)} samples saved')
        elif self.robot_i is None:
            self.get_logger().warn(f'robot not locked yet ({len(self.ents)} entities seen)')

    def finish(self, quiet=False):
        if len(self.rows) < 3:
            self.get_logger().warn('too few samples')
            return
        with open(self.out / 'poses.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'gt_x', 'gt_y', 'slam_x', 'slam_y', 'odom_x', 'odom_y', 'min_ped_clearance'])
            w.writerows(self.rows)
        a = np.array(self.rows)
        gt, sl = a[:, 1:3], a[:, 3:5]
        err = np.linalg.norm(sl - gt, axis=1)
        n = min(5, len(a))
        end_gt, end_sl = gt[-n:].mean(0), sl[-n:].mean(0)
        ate_raw, ate_al = ate(sl, gt), ate(align_se2(sl, gt), gt)
        home = math.hypot(end_gt[0], end_gt[1])
        lines = [f'samples: {len(a)}  duration: {a[-1, 0]:.0f} s',
                 f'Absolute Trajectory Error RMSE (m), raw: {ate_raw:.3f}',
                 f'Absolute Trajectory Error RMSE (m), SE(2)-aligned: {ate_al:.3f}',
                 f'Maximum Position Error (m): {err.max():.3f}  (mean {err.mean():.3f})',
                 f'Final Return-to-Home Drift (m): {home:.3f}',
                 f'Final SLAM-vs-truth error (m): {float(np.linalg.norm(end_sl - end_gt)):.3f}']
        od = a[:, 5:7]
        if not np.isnan(od).any():
            lines.append(f'Odometry-only ATE RMSE (m), SE(2)-aligned: {ate(align_se2(od, gt), gt):.3f}')
        c = a[:, 7]
        if not np.isnan(c).all():
            lines.append(f'min pedestrian clearance (m): {np.nanmin(c):.2f}, mean: {np.nanmean(c):.2f}')
        (self.out / 'metrics.csv').write_text(
            'ate_rmse_m,max_error_m,final_home_drift_m\n'
            f'{ate_raw:.4f},{err.max():.4f},{home:.4f}\n')
        (self.out / 'summary.txt').write_text('\n'.join(lines) + '\n')
        if not quiet:
            print('\n' + '\n'.join(lines))


def main():
    rclpy.init()
    n = EvalLogger()
    try:
        rclpy.spin(n)
    except BaseException:
        pass
    finally:
        try:
            n.finish()
        except BaseException as e:
            print('finish failed:', e)
        n.destroy_node()
        try:
            rclpy.try_shutdown()
        except BaseException:
            pass


if __name__ == '__main__':
    main()
