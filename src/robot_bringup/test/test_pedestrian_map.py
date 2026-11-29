import math
from types import SimpleNamespace as NS
import unittest

import numpy as np

from robot_bringup.patrol import Patrol
from robot_bringup.pedestrian_map import planning_grid


class PlanningMapTests(unittest.TestCase):
    def test_refresh_preserves_slam_and_opens_the_previous_crossing(self):
        patrol = Patrol(0., 0., 1., 0., 6., 8., 9., .5)
        source = np.zeros(160*80, dtype=np.int8)
        source[0], source[1] = -1, 100
        info = NS(width=160, height=80, resolution=.05, origin=NS(
            position=NS(x=-1., y=-2.), orientation=NS(x=0., y=0., z=0., w=1.)))
        def read(t):
            return np.frombuffer(planning_grid(source, info, [patrol], t, (0,0)), np.int8).reshape(80,160)
        first, later = read(2.), read(8.)
        self.assertEqual(first[40,60],100)
        self.assertEqual(later[40,60],0)
        self.assertTrue(all(g[40,20] == g[40,140] == 100 for g in (first,later)))
        self.assertEqual(first[0,:2].tolist(),[-1,100])
        self.assertEqual(source[40*160+60],0)

    def test_rotated_map_and_spawn(self):
        p = Patrol(7., 0., 0., 1., 3., 5., 6., 0.)
        info = NS(width=80,height=80,resolution=.1,origin=NS(position=NS(x=2.,y=-3.),
                  orientation=NS(x=0.,y=0.,z=math.sin(math.pi/4),w=math.cos(math.pi/4))))
        out = np.frombuffer(planning_grid(bytes(6400),info,[p],0,(6.,3.)),np.int8)
        self.assertEqual(out.reshape(80,80)[10,1],100)
