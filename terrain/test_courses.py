"""Regression checks for missing tile rows, transformed top faces and descent landmarks."""
import unittest

import mujoco as mj
import numpy as np

from terrain.course import COURSES, surfaces, world


class TerrainGeometry(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = world()
        cls.d = mj.MjData(cls.m)
        mj.mj_forward(cls.m, cls.d)

    def test_every_shallow_tile_is_in_a_trainable_row_pair(self):
        expected = {f'rough_tile_{row}_{col}' for row in range(1,10) for col in range(1,13)}
        used = set()
        for row in range(1,9):
            pair = surfaces(self.m,'rough-tiles',row)
            self.assertEqual(len(pair),24)
            for col,(left,right) in enumerate(zip(pair[::2],pair[1::2]),1):
                self.assertEqual((left.name,right.name),(f'rough_tile_{row+1}_{col}',f'rough_tile_{row}_{col}'))
            used.update(s.name for s in pair)
        self.assertEqual(used,expected)

    def test_each_world_contains_only_its_own_obstacles(self):
        families={'rough-tiles':('rough_tile_',108),'piles':('plum_pile_',20),
                  'stairs':('stairs_',51),'ramps':('ramp_',6)}
        prefixes=tuple(prefix for prefix,_ in families.values())
        for family,(prefix,count) in families.items():
            model=world(family)
            obstacles=[model.geom(i).name for i in range(model.ngeom)
                       if model.geom(i).name.startswith(prefixes)]
            self.assertEqual(model.nu,31)
            self.assertEqual(len(obstacles),count)
            self.assertTrue(all(name.startswith(prefix) for name in obstacles))

    def test_compiled_surfaces_match_footstep_heights_and_normals(self):
        groups = [surfaces(self.m,'rough-tiles',row) for row in range(1,9)]
        groups.extend(surfaces(self.m,'piles',row) for row in range(1,5))
        groups.extend(surfaces(self.m,c,2) for c in COURSES if c.startswith(('stairs-','ramp-')))
        patches = {s.name:s for group in groups for s in group}
        self.assertEqual(len(patches),185)
        for s in patches.values():
            geom = self.m.geom(s.name)
            self.assertTrue(geom.contype[0] and geom.conaffinity[0])
            self.assertAlmostEqual(geom.friction[0],1.5)
            # An off-centre probe catches treating a tilted tile as a flat top.
            dx,dy=.034,-.027
            pos=np.array([s.x+dx,s.y+dy,4.])
            hit=np.array([-1],dtype=np.int32)
            dist=mj.mj_ray(self.m,self.d,pos,np.array([0.,0.,-1.]),None,True,-1,hit)
            self.assertEqual(hit[0],geom.id,s.name)
            self.assertAlmostEqual(4.-dist,s.height(s.x+dx)+s.cross_slope*dy,places=6,msg=s.name)

    def test_all_stairs_and_slopes_include_a_descent(self):
        for name,count,rise in [('low',13,.08),('mid',17,.12),('high',21,.18)]:
            a=surfaces(self.m,'stairs-'+name,2)
            self.assertEqual(len(a),count)
            np.testing.assert_allclose(np.diff([s.z for s in a]),
                                       [rise]*(count//2)+[-rise]*(count//2))
        for angle in (10,20,30):
            a=surfaces(self.m,f'ramp-{angle}',2)
            np.testing.assert_allclose(np.rad2deg(np.arctan([s.slope for s in a])),
                                       [angle,-angle],atol=.001)


if __name__=='__main__':
    unittest.main()
