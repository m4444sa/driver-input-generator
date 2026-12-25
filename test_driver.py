import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.io import loadmat
from driver import Settings, export, generate, read_track


class DriverTests(unittest.TestCase):
    def scenario(self, name, **kwargs):
        p = read_track(Path("tracks", name+".csv"))
        d = generate(p, **kwargs)
        self.assertEqual(len({len(a) for a in d.values()}), 1)
        self.assertTrue(np.isfinite(list(d.values())).all())
        dt = np.diff(d["t"])
        self.assertTrue((dt > 0).all())
        np.testing.assert_allclose(dt[:-1], .01)
        self.assertLessEqual(dt[-1], .010000001)
        for key, lo, hi in [("throttle",0,1),("brake",0,1),("v_ref",0,30),("a_ref",-7,4)]:
            self.assertTrue(np.all((lo <= d[key]) & (d[key] <= hi)))
        self.assertFalse(np.any(d["brake"]*d["throttle"]))
        return d

    def test_straight(self):
        d = self.scenario("acceleration")
        np.testing.assert_allclose(d["steering_deg"], 0, atol=1e-10)
        self.assertAlmostEqual(d["t"][-1], np.sqrt(150/4))

    def test_oval(self):
        d = self.scenario("oval", closed=True)
        for key in ["x","y","curvature"]:
            self.assertAlmostEqual(d[key][0], d[key][-1])
        self.assertGreater(d["steering_deg"].min(), 0)
        self.assertTrue(d["brake"].any() and d["throttle"].any())

    def test_slalom(self):
        d = self.scenario("slalom", end=0)
        self.assertEqual(d["v_ref"][-1], 0)
        self.assertLess(d["steering_deg"].min(), 0)
        self.assertGreater(d["steering_deg"].max(), 0)

    def test_export(self):
        d = self.scenario("slalom")
        with tempfile.TemporaryDirectory() as tmp:
            folder = export(d, Path(tmp))
            for name in ["driver_inputs."+ext for ext in ("csv","mat","m","png")] + ["track_profile.png"]:
                self.assertGreater((folder/name).stat().st_size, 0)
            mat = loadmat(folder/"driver_inputs.mat")
            for key, a in d.items():
                np.testing.assert_array_equal(mat[key], a[:, None])
            np.testing.assert_array_equal(np.loadtxt(folder/"driver_inputs.csv", delimiter=",", skiprows=1), np.column_stack(list(d.values())))

    def test_csv(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"bad.csv"
            for data in ["a,b\n1,2","x,y\n1,a","x,y\n0,0\n1,inf","x,y\n1,2,3","x,y\n"]:
                path.write_text(data)
                with self.assertRaises(ValueError):
                    generate(read_track(path))

    def test_boundaries(self):
        for kw in [dict(start=10,end=0),dict(end=10),dict(start=-1),dict(start=31),dict(cfg=Settings(dt=0))]:
            with self.assertRaises(ValueError):
                generate([[0,0],[1,0]], **kw)
        d = generate([[0,0],[0,0],[30,0]], start=2, end=1, cfg=Settings(vmax=3))
        self.assertEqual(d["v_ref"].max(), 3)
        self.assertEqual(d["s"][-1], 30)
        self.assertTrue(np.any((d["brake"]==0)&(d["throttle"]==0)))

    def test_geometry(self):
        for p in [[[0,0],[0,0]], [[0,0],[1,0],[0,0]], [[0,0],[.1,0],[.1,.1]]]:
            with self.assertRaises(ValueError):
                generate(p)

    def test_skidpad(self):
        from skidpad import skidpad, run
        points = skidpad()
        np.testing.assert_allclose(points, read_track(Path("tracks/skidpad.csv")))
        with tempfile.TemporaryDirectory() as tmp:
            folder = run(Path(tmp))
            np.testing.assert_array_equal(points, read_track(folder/"skidpad.csv"))
            d = loadmat(folder/"driver_inputs.mat", squeeze_me=True)
            self.assertEqual(d["v_ref"][-1], 0)
            for start, sign in [(15, -1), (129, 1)]:
                section = (d["s"] > start+5) & (d["s"] < start+108)
                self.assertGreater(np.min(sign*d["steering_deg"][section]), 0)
